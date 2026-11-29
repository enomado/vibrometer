//! GPIO ISR Priority2. DRDY и keyphasor используют одни часы SystemTimer.
//! Командная задача забирает только часть состояния, принадлежащую АЦП.

use core::cell::RefCell;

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
    CaptureStatus,
    Command,
    KpEvent,
    Sample,
};

use crate::ads1256::{
    Ads1256,
    Ads1256Error,
};
use crate::capture_control::{
    CaptureControl,
    CaptureJournalItem,
    CaptureWork,
};
use crate::capture_stream::CapturedSample;

pub(crate) struct AdcCapture {
    pub(crate) adc: Ads1256<'static>,
    tx:             Producer<'static, CapturedSample>,
}

struct IsrState {
    adc:         Option<AdcCapture>,
    kp_pin:      Input<'static>,
    kp_producer: Producer<'static, KpEvent>,
    kp_level:    bool,
    control:     CaptureControl,
    drdy_count:  u32,
    kp_count:    u32,
}

static ISR_STATE: Mutex<CriticalSectionRawMutex, RefCell<Option<IsrState>>> = Mutex::new(RefCell::new(None));

fn now_tick() -> u64 {
    SystemTimer::unit_value(esp_hal::timer::systimer::Unit::Unit0)
}

fn pause_drdy(capture: &mut AdcCapture, control: &mut CaptureControl) {
    capture.adc.drdy.unlisten();
    if capture.adc.drdy.is_interrupt_set() {
        control.discard_edge(now_tick());
    }
    capture.adc.drdy.clear_interrupt();
}

#[esp_hal::handler(priority = esp_hal::interrupt::Priority::Priority2)]
#[ram]
fn drdy_isr() {
    critical_section::with(|cs| {
        let mut guard = ISR_STATE.borrow(cs).borrow_mut();
        let Some(st) = guard.as_mut() else {
            return;
        };

        let adc_ready = st.adc.as_mut().and_then(|adc| {
            let config = st.control.config()?;
            adc.adc.drdy.is_interrupt_set().then_some((adc, config))
        });
        let kp_fired = st.kp_pin.is_interrupt_set();
        if adc_ready.is_none() && !kp_fired {
            return;
        }

        // Снимок обоих источников и общий тик до блокирующего RDATA. Фронт
        // метки во время SPI получит свой тик на следующем входе в ISR.
        let tick = now_tick();
        if let Some((adc, config)) = adc_ready {
            adc.adc.drdy.clear_interrupt();
            st.drdy_count += 1;
            match adc.adc.read_data() {
                Ok(ch0) => {
                    let flags = if st.kp_level {
                        Sample::KEYPHASOR_LEVEL_FLAG
                    } else {
                        0
                    };
                    st.control
                        .sample_read(adc.tx.enqueue(config.sample(tick, ch0, flags)).is_ok(), tick);
                }
                Err(_) => {
                    st.control.sample_read_failed(tick);
                    pause_drdy(adc, &mut st.control);
                }
            }
        }

        if kp_fired {
            st.kp_pin.clear_interrupt();
            st.kp_level = st.kp_pin.is_high();
            if st.kp_level {
                st.kp_count += 1;
                st.control
                    .keyphasor_received(st.kp_producer.enqueue(KpEvent { tick }).is_ok(), tick);
            }
        }
    });
}

/// Запустить keyphasor сразу. DRDY разрешит задача АЦП после readback.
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
            adc: Some(AdcCapture { adc, tx }),
            kp_pin,
            kp_producer,
            kp_level,
            control: CaptureControl::new(now_tick()),
            drdy_count: 0,
            kp_count: 0,
        });
        let st = guard.as_mut().unwrap();
        st.kp_pin.clear_interrupt();
        st.kp_pin.listen(Event::AnyEdge);
    });
}

pub(crate) fn take_startup_adc() -> AdcCapture {
    critical_section::with(|cs| {
        let mut guard = ISR_STATE.borrow(cs).borrow_mut();
        guard.as_mut().unwrap().adc.take().unwrap()
    })
}

pub(crate) fn next_work(cmd: Option<Command>) -> Option<(AdcCapture, CaptureWork)> {
    critical_section::with(|cs| {
        let mut guard = ISR_STATE.borrow(cs).borrow_mut();
        let st = guard.as_mut().unwrap();
        let adc = st.adc.as_mut().unwrap();
        let tick = now_tick();
        let timed_out = st.control.check_drdy(tick, adc.adc.drdy.is_interrupt_set());
        let work = cmd
            .and_then(|cmd| st.control.command(cmd, tick))
            .or_else(|| st.control.next_reset());
        if timed_out || work.is_some() {
            pause_drdy(adc, &mut st.control);
        }
        work.map(|work| (st.adc.take().unwrap(), work))
    })
}

pub(crate) fn give_back(capture: AdcCapture, work: CaptureWork, result: Result<bool, Ads1256Error>) {
    critical_section::with(|cs| {
        let mut guard = ISR_STATE.borrow(cs).borrow_mut();
        let st = guard.as_mut().unwrap();
        st.control
            .complete(work, result.map_err(|err| err.fault()), now_tick());
        let adc = st.adc.insert(capture);
        // Pending-фронт относится к паузе. Новый увидит уже подтверждённый снимок.
        adc.adc.drdy.clear_interrupt();
        if st.control.config().is_some() {
            adc.adc.drdy.listen(Event::FallingEdge);
        }
    });
}

pub(crate) fn capture_status() -> Option<CaptureStatus> {
    critical_section::with(|cs| {
        ISR_STATE
            .borrow(cs)
            .borrow()
            .as_ref()
            .map(|st| st.control.status())
    })
}

pub(crate) fn take_capture_journal_item(boundary_due: bool) -> Option<CaptureJournalItem> {
    critical_section::with(|cs| {
        let mut guard = ISR_STATE.borrow(cs).borrow_mut();
        let st = guard.as_mut()?;
        // Проверяем пустоту и читаем часы под тем же замком, под которым
        // ставятся тики событий. Следующее событие получит тик >= границы.
        st.control.take_journal_item(boundary_due, now_tick)
    })
}

pub(crate) fn take_isr_stats() -> (u32, u32, CaptureStatus) {
    critical_section::with(|cs| {
        let mut guard = ISR_STATE.borrow(cs).borrow_mut();
        let st = guard.as_mut().unwrap();
        (
            core::mem::take(&mut st.drdy_count),
            core::mem::take(&mut st.kp_count),
            st.control.status(),
        )
    })
}
