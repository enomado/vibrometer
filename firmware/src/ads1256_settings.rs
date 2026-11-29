use vibro_protocol::Command;
use vibro_types::SampleRateHz;

pub(crate) const REG_STATUS: u8 = 0x00;
pub(crate) const REG_MUX: u8 = 0x01;
pub(crate) const REG_ADCON: u8 = 0x02;
pub(crate) const REG_DRATE: u8 = 0x03;

pub(crate) trait ConfigurationIo {
    type Error;

    async fn reset(&mut self) -> Result<(), Self::Error>;
    async fn wait_before_configure(&mut self) -> Result<(), Self::Error>;
    fn check_register(&mut self, reg: u8, value: u8, mask: u8, write: bool) -> Result<(), Self::Error>;
    async fn self_calibrate(&mut self, rate: SampleRateHz) -> Result<(), Self::Error>;
    fn discard_pending(&mut self) -> Result<bool, Self::Error>;
}

pub(crate) fn encode_pga(gain: u8) -> Option<u8> {
    match gain {
        1 | 2 | 4 | 8 | 16 | 32 | 64 => Some(gain.trailing_zeros() as u8),
        _ => None,
    }
}

pub(crate) fn drate_from_sps(sps: u16) -> Option<u8> {
    match sps {
        30000 => Some(0xF0),
        15000 => Some(0xE0),
        7500 => Some(0xD0),
        3750 => Some(0xC0),
        2000 => Some(0xB0),
        1000 => Some(0xA1),
        500 => Some(0x92),
        100 => Some(0x82),
        60 => Some(0x72),
        50 => Some(0x63),
        30 => Some(0x53),
        25 => Some(0x43),
        15 => Some(0x33),
        10 => Some(0x20),
        5 => Some(0x13),
        _ => None,
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) struct Ads1256Settings {
    pub(crate) rate: SampleRateHz,
    pub(crate) pga:  u8,
}

impl Ads1256Settings {
    pub(crate) const STARTUP: Self = Self {
        rate: SampleRateHz(500),
        pga:  1,
    };

    pub(crate) async fn apply<I: ConfigurationIo>(self, io: &mut I, reset: bool) -> Result<bool, I::Error> {
        if reset {
            io.reset().await?;
        } else {
            io.wait_before_configure().await?;
        }
        let registers = [
            // ID и DRDY в STATUS доступны только для чтения.
            (REG_STATUS, 0x00, 0x0e),
            (REG_MUX, 0x01, 0xff), // AIN0–AIN1
            (REG_ADCON, encode_pga(self.pga).expect("проверенный PGA"), 0xff),
            (
                REG_DRATE,
                drate_from_sps(self.rate.0).expect("проверенная частота"),
                0xff,
            ),
        ];
        for (reg, value, mask) in registers {
            io.check_register(reg, value, mask, true)?;
        }
        io.self_calibrate(self.rate).await?;
        for (reg, value, mask) in registers {
            io.check_register(reg, value, mask, false)?;
        }
        io.discard_pending()
    }
}

#[derive(Debug, Eq, PartialEq)]
pub(crate) enum Reconfiguration {
    Apply(Ads1256Settings),
    Unchanged,
    Unsupported,
}

impl Reconfiguration {
    /// Повтор настройки пропускается только при подтверждённой конфигурации.
    pub(crate) fn for_command(cmd: Command, last: Ads1256Settings, active: bool) -> Self {
        let requested = match cmd {
            Command::SetPga(v) if encode_pga(v).is_none() => return Self::Unsupported,
            Command::SetDataRate(v) if drate_from_sps(v.0).is_none() => return Self::Unsupported,
            Command::SetPga(pga) => Ads1256Settings { pga, ..last },
            Command::SetDataRate(rate) => Ads1256Settings { rate, ..last },
            Command::RetryCapture => last,
            Command::SubscribeCaptureStatus
            | Command::SubscribeCaptureTimeline
            | Command::SubscribeCaptureJournalBoundaries => return Self::Unsupported,
        };
        if active && requested == last {
            Self::Unchanged
        } else {
            Self::Apply(requested)
        }
    }
}
