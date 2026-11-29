//! Драйвер ADS1256. Короткие SPI-транзакции блокирующие, ожидание DRDY
//! при настройке отдаёт управление executor между проверками.

use embassy_time::{
    Duration,
    Instant,
    Timer,
};
use esp_hal::gpio::{
    Input,
    Output,
};
use esp_hal::spi::Error as SpiError;
use esp_hal::spi::master::SpiDma;
use vibro_protocol::CaptureFault;
use vibro_types::{
    AdcCount,
    SampleRateHz,
};

use crate::ads1256_settings::ConfigurationIo;

const CMD_RDATA: u8 = 0x01;
const CMD_SDATAC: u8 = 0x0f;
const CMD_RREG: u8 = 0x10;
const CMD_WREG: u8 = 0x50;
const CMD_SELFCAL: u8 = 0xf0;
const CMD_RESET: u8 = 0xfe;

// АЦП может завершать предыдущую операцию на минимальной частоте 5 SPS.
const READY_TIMEOUT: Duration = Duration::from_millis(800);

#[derive(Debug)]
pub enum Ads1256Error {
    Spi(SpiError),
    DrdyTimeout(&'static str),
    RegisterMismatch {
        reg:      u8,
        expected: u8,
        actual:   u8,
        mask:     u8,
    },
}

impl From<SpiError> for Ads1256Error {
    fn from(err: SpiError) -> Self {
        Self::Spi(err)
    }
}

impl Ads1256Error {
    pub(crate) fn fault(&self) -> CaptureFault {
        match self {
            Self::Spi(_) => CaptureFault::Spi,
            Self::DrdyTimeout(_) => CaptureFault::DrdyTimeout,
            Self::RegisterMismatch { .. } => CaptureFault::RegisterMismatch,
        }
    }
}

fn delay_us(us: u64) {
    let start = esp_hal::time::Instant::now();
    let target = esp_hal::time::Duration::from_micros(us);
    while start.elapsed() < target {}
}

pub struct Ads1256<'a> {
    spi:             SpiDma<'a, esp_hal::Blocking>,
    cs:              Output<'a>,
    pub(crate) drdy: Input<'a>,
}

impl<'a> Ads1256<'a> {
    pub fn new(spi: SpiDma<'a, esp_hal::Blocking>, cs: Output<'a>, drdy: Input<'a>) -> Self {
        Self { spi, cs, drdy }
    }

    fn transaction<T>(
        &mut self,
        transact: impl FnOnce(&mut SpiDma<'a, esp_hal::Blocking>) -> Result<T, SpiError>,
    ) -> Result<T, Ads1256Error> {
        self.cs.set_low();
        let result = transact(&mut self.spi);
        self.cs.set_high();
        Ok(result?)
    }

    fn command(&mut self, cmd: u8) -> Result<(), Ads1256Error> {
        self.transaction(|spi| spi.write(&[cmd]))
    }

    async fn wait_drdy_low(&mut self, timeout: Duration, phase: &'static str) -> Result<(), Ads1256Error> {
        let deadline = Instant::now() + timeout;
        while self.drdy.is_high() {
            if Instant::now() >= deadline {
                return Err(Ads1256Error::DrdyTimeout(phase));
            }
            Timer::after_micros(50).await;
        }
        Ok(())
    }

    pub(crate) fn read_data(&mut self) -> Result<AdcCount, Ads1256Error> {
        let raw = self.transaction(|spi| {
            spi.write(&[CMD_RDATA])?;
            delay_us(7); // t6
            let mut bytes = [0; 3];
            spi.read(&mut bytes)?;
            Ok(bytes)
        })?;
        let sign = (raw[0] as i8 >> 7) as u8;
        Ok(AdcCount(i32::from_be_bytes([sign, raw[0], raw[1], raw[2]])))
    }

    fn write_register(&mut self, reg: u8, value: u8) -> Result<(), Ads1256Error> {
        self.transaction(|spi| spi.write(&[CMD_WREG | reg, 0, value]))?;
        delay_us(10);
        Ok(())
    }

    fn read_register(&mut self, reg: u8) -> Result<u8, Ads1256Error> {
        self.transaction(|spi| {
            spi.write(&[CMD_RREG | reg, 0])?;
            delay_us(10); // t6
            let mut bytes = [0];
            spi.read(&mut bytes)?;
            Ok(bytes[0])
        })
    }
}

impl ConfigurationIo for Ads1256<'_> {
    type Error = Ads1256Error;

    async fn reset(&mut self) -> Result<(), Self::Error> {
        // В командном режиме посылаем RESET даже при HIGH. Иначе застрявший
        // DRDY исключил бы саму попытку восстановления. SDATAC допустима при LOW.
        self.command(CMD_RESET)?;
        Timer::after_millis(5).await;
        self.wait_drdy_low(READY_TIMEOUT, "RESET").await?;
        self.command(CMD_SDATAC)?;
        delay_us(10);
        Ok(())
    }

    async fn wait_before_configure(&mut self) -> Result<(), Self::Error> {
        self.wait_drdy_low(READY_TIMEOUT, "before WREG").await
    }

    fn check_register(&mut self, reg: u8, value: u8, mask: u8, write: bool) -> Result<(), Self::Error> {
        // Чтение MISO могло попасть под помеху Wi-Fi. После SELFCAL только
        // повторяем RREG: новая запись потребовала бы ещё одной калибровки.
        let mut attempt = 0;
        loop {
            if write && attempt % 4 == 0 {
                self.write_register(reg, value)?;
            }
            let actual = self.read_register(reg)?;
            if actual & mask == value {
                return Ok(());
            }
            attempt += 1;
            if attempt == 12 {
                return Err(Ads1256Error::RegisterMismatch {
                    reg,
                    expected: value,
                    actual,
                    mask,
                });
            }
            delay_us(50);
        }
    }

    async fn self_calibrate(&mut self, rate: SampleRateHz) -> Result<(), Self::Error> {
        let rate = u64::from(rate.0);
        // Таблица 21 в SBAS288K: до 613,8 мс при 5 SPS. Четыре периода
        // с нижним пределом 20 мс покрывают все поддерживаемые частоты.
        let timeout = Duration::from_millis(4000u64.div_ceil(rate).max(20));
        self.wait_drdy_low(timeout, "before SELFCAL").await?;
        self.command(CMD_SELFCAL)?;
        // DRDY сначала поднимается при старте SELFCAL, затем падает, когда
        // готов установившийся отсчёт. Старый LOW не подтверждает калибровку.
        let start = esp_hal::time::Instant::now();
        loop {
            if self.drdy.is_high() {
                // При обычном обновлении данных HIGH короче 3 мкс (t17).
                delay_us(10);
                if self.drdy.is_high() {
                    break;
                }
            }
            if start.elapsed().as_micros() >= 100 {
                return Err(Ads1256Error::DrdyTimeout("SELFCAL start"));
            }
        }
        self.wait_drdy_low(timeout, "SELFCAL completion").await
    }

    fn discard_pending(&mut self) -> Result<bool, Self::Error> {
        // При LOW накопленный результат уже не имеет тика фронта ISR.
        if self.drdy.is_low() {
            self.read_data()?;
            return Ok(true);
        }
        Ok(false)
    }
}
