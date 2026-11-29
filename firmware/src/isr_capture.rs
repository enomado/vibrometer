//! GPIO ISR Priority2. DRDY и keyphasor используют одни часы SystemTimer.
//! Командная задача забирает только часть состояния, принадлежащую АЦП.

use core::cell::RefCell;
use core::sync::atomic::{
    AtomicU16,
    Ordering,
};

use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use esp_hal::gpio::{
    Event,
    Input,
};
use esp_hal::ram;
use esp_hal::timer::systimer::SystemTimer;
use heapless::spsc::Producer;
use vibro_protocol::{
    KpEvent,
    Sample,
};

use crate::ads1256::Ads1256;
use crate::capture_stream::{
    CaptureConfig,
    CapturedSample,
};

pub(crate) struct AdcCapture {
    pub(crate) adc: Ads1256<'static>,
    tx:             Producer<'static, CapturedSample>,
    /// После сбоя АЦП остаётся доступен для следующей команды при выключенном DRDY ISR.
    config:         Option<CaptureConfig>,
}

struct IsrState {
    adc:         Option<AdcCapture>,
    kp_pin:      Input<'static>,
    kp_producer: Producer<'static, KpEvent>,
    kp_level:    bool,
}

static ISR_STATE: Mutex<CriticalSectionRawMutex, RefCell<Option<IsrState>>> = Mutex::new(RefCell::new(None));

/// Счётчики событий и переполнений очередей за интервал диагностики.
pub static ISR_COUNT: AtomicU16 = AtomicU16::new(0);
pub static ISR_DROP_COUNT: AtomicU16 = AtomicU16::new(0);
pub static KP_COUNT: AtomicU16 = AtomicU16::new(0);
pub static KP_DROP_COUNT: AtomicU16 = AtomicU16::new(0);

#[esp_hal::handler(priority = esp_hal::interrupt::Priority::Priority2)]
#[ram]
fn drdy_isr() {
    critical_section::with(|cs| {
        let mut guard = ISR_STATE.borrow(cs).borrow_mut();
        let Some(st) = guard.as_mut() else {
            return;
        };

        let adc_ready = st.adc.as_mut().and_then(|adc| {
            let config = adc.config?;
            adc.adc.drdy.is_interrupt_set().then_some((adc, config))
        });
        let kp_fired = st.kp_pin.is_interrupt_set();
        if adc_ready.is_none() && !kp_fired {
            return;
        }

        // Снимок обоих источников и общий тик до блокирующего RDATA. Фронт
        // метки во время SPI получит свой тик на следующем входе в ISR.
        let tick = SystemTimer::unit_value(esp_hal::timer::systimer::Unit::Unit0);
        if let Some((adc, config)) = adc_ready {
            adc.adc.drdy.clear_interrupt();
            let ch0 = adc.adc.read_data().expect("ADS1256 RDATA in ISR");
            let flags = if st.kp_level {
                Sample::KEYPHASOR_LEVEL_FLAG
            } else {
                0
            };
            ISR_COUNT.store(
                ISR_COUNT.load(Ordering::Relaxed).wrapping_add(1),
                Ordering::Relaxed,
            );
            if adc.tx.enqueue(config.sample(tick, ch0, flags)).is_err() {
                ISR_DROP_COUNT.store(
                    ISR_DROP_COUNT.load(Ordering::Relaxed).wrapping_add(1),
                    Ordering::Relaxed,
                );
            }
        }

        if kp_fired {
            st.kp_pin.clear_interrupt();
            st.kp_level = st.kp_pin.is_high();
            if st.kp_level {
                KP_COUNT.store(
                    KP_COUNT.load(Ordering::Relaxed).wrapping_add(1),
                    Ordering::Relaxed,
                );
                if st.kp_producer.enqueue(KpEvent { tick }).is_err() {
                    KP_DROP_COUNT.store(
                        KP_DROP_COUNT.load(Ordering::Relaxed).wrapping_add(1),
                        Ordering::Relaxed,
                    );
                }
            }
        }
    });
}

/// Передать периферию после подтверждения стартовой конфигурации ADS1256.
pub fn start(
    adc: Ads1256<'static>,
    tx: Producer<'static, CapturedSample>,
    kp_pin: Input<'static>,
    kp_producer: Producer<'static, KpEvent>,
    io: &mut esp_hal::gpio::Io<'_>,
) {
    io.set_interrupt_handler(drdy_isr);
    critical_section::with(|cs| {
        let kp_level = kp_pin.is_high();
        let mut guard = ISR_STATE.borrow(cs).borrow_mut();
        *guard = Some(IsrState {
            adc: None,
            kp_pin,
            kp_producer,
            kp_level,
        });
        let st = guard.as_mut().unwrap();
        st.kp_pin.clear_interrupt();
        st.kp_pin.listen(Event::AnyEdge);
    });
    give_back(
        AdcCapture {
            adc,
            tx,
            config: None,
        },
        Some(CaptureConfig::STARTUP),
    );
}

pub(crate) fn take_adc() -> AdcCapture {
    critical_section::with(|cs| {
        let mut guard = ISR_STATE.borrow(cs).borrow_mut();
        let mut capture = guard.as_mut().unwrap().adc.take().unwrap();
        capture.adc.drdy.unlisten();
        capture.adc.drdy.clear_interrupt();
        capture
    })
}

pub(crate) fn give_back(mut capture: AdcCapture, config: Option<CaptureConfig>) {
    critical_section::with(|cs| {
        capture.config = config;
        let mut guard = ISR_STATE.borrow(cs).borrow_mut();
        let capture = guard.as_mut().unwrap().adc.insert(capture);
        // Публикуем весь снимок до listen(). Pending-фронт относится к паузе.
        capture.adc.drdy.clear_interrupt();
        if config.is_some() {
            capture.adc.drdy.listen(Event::FallingEdge);
        }
    });
}
