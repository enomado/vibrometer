use vibro_protocol::{
    CaptureFault,
    CaptureLosses,
    CapturePhase,
    CaptureStatus,
    Command,
};

use crate::ads1256_settings::{
    Ads1256Settings,
    ConfigurationIo,
    Reconfiguration,
};
use crate::capture_stream::CaptureConfig;

const TICKS_PER_SECOND: u64 = 16_000_000;
const MAX_AUTO_RESETS: u8 = 2;

#[derive(Clone, Copy)]
pub(crate) enum CaptureWork {
    Configure(Ads1256Settings),
    Reset(Ads1256Settings),
}

impl CaptureWork {
    pub(crate) const STARTUP: Self = Self::Reset(Ads1256Settings::STARTUP);

    fn settings(self) -> Ads1256Settings {
        match self {
            Self::Configure(settings) | Self::Reset(settings) => settings,
        }
    }

    pub(crate) async fn verify<I: ConfigurationIo>(self, io: &mut I) -> Result<bool, I::Error> {
        self.settings().apply(io, matches!(self, Self::Reset(_))).await
    }
}

pub(crate) struct CaptureControl {
    confirmed:          CaptureConfig,
    armed:              bool,
    last_data_tick:     u64,
    drdy_timeout_ticks: u64,
    auto_resets:        u8,
    status:             CaptureStatus,
}

impl CaptureControl {
    pub(crate) fn new(tick: u64) -> Self {
        Self {
            confirmed:          CaptureConfig::STARTUP,
            armed:              false,
            last_data_tick:     tick,
            drdy_timeout_ticks: 0,
            auto_resets:        0,
            status:             CaptureStatus {
                phase:          CapturePhase::Configuring,
                since_tick:     tick,
                reset_attempts: 0,
                losses:         CaptureLosses::default(),
            },
        }
    }

    pub(crate) fn status(&self) -> CaptureStatus {
        self.status
    }

    pub(crate) fn config(&self) -> Option<CaptureConfig> {
        self.armed.then_some(self.confirmed)
    }

    fn set_phase(&mut self, phase: CapturePhase, tick: u64) {
        if self.status.phase != phase {
            self.status.phase = phase;
            self.status.since_tick = tick;
        }
    }

    pub(crate) fn command(&mut self, cmd: Command, tick: u64) -> Option<CaptureWork> {
        if matches!(cmd, Command::RetryCapture) && !matches!(self.status.phase, CapturePhase::Stopped(_)) {
            return None;
        }
        let Reconfiguration::Apply(settings) =
            Reconfiguration::for_command(cmd, self.confirmed.settings(), self.armed)
        else {
            return None;
        };
        let work = if self.armed {
            CaptureWork::Configure(settings)
        } else {
            self.status.reset_attempts += 1;
            CaptureWork::Reset(settings)
        };
        self.armed = false;
        self.auto_resets = 0;
        self.set_phase(CapturePhase::Configuring, tick);
        Some(work)
    }

    pub(crate) fn next_reset(&mut self) -> Option<CaptureWork> {
        if self.armed || !matches!(self.status.phase, CapturePhase::Recovering(_)) {
            return None;
        }
        self.auto_resets += 1;
        self.status.reset_attempts += 1;
        Some(CaptureWork::Reset(self.confirmed.settings()))
    }

    pub(crate) fn complete(&mut self, work: CaptureWork, result: Result<bool, CaptureFault>, tick: u64) {
        match result {
            Ok(discarded) => {
                let settings = work.settings();
                self.confirmed = self.confirmed.next(settings);
                // Для 5 SPS ждём до 800 мс. На высоких частотах оставляем запас на задержки ISR.
                self.drdy_timeout_ticks = (4 * TICKS_PER_SECOND)
                    .div_ceil(u64::from(settings.rate.0))
                    .max(TICKS_PER_SECOND / 50);
                self.last_data_tick = tick;
                self.armed = true;
                self.status.losses.sample_untimed += u64::from(discarded);
            }
            Err(fault) => self.fail(fault, tick),
        }
    }

    fn fail(&mut self, fault: CaptureFault, tick: u64) {
        self.armed = false;
        self.status.losses.drdy_timeouts += u64::from(fault == CaptureFault::DrdyTimeout);
        let phase = if self.auto_resets < MAX_AUTO_RESETS {
            CapturePhase::Recovering(fault)
        } else {
            CapturePhase::Stopped(fault)
        };
        self.set_phase(phase, tick);
    }

    /// Проверяется под тем же замком, что DRDY ISR. У ожидающего GPIO-фронта
    /// ещё есть шанс быть обслуженным аппаратным обработчиком.
    pub(crate) fn check_drdy(&mut self, tick: u64, edge_pending: bool) -> bool {
        let timed_out =
            self.armed && !edge_pending && tick.wrapping_sub(self.last_data_tick) >= self.drdy_timeout_ticks;
        if timed_out {
            self.fail(CaptureFault::DrdyTimeout, tick);
        }
        timed_out
    }

    pub(crate) fn sample_read(&mut self, enqueued: bool, tick: u64) {
        self.status.losses.sample_queue += u64::from(!enqueued);
        self.last_data_tick = tick;
        // Сброс проверен трактом захвата только после успешного RDATA.
        self.auto_resets = 0;
        self.set_phase(CapturePhase::Running, tick);
    }

    pub(crate) fn sample_read_failed(&mut self, tick: u64) {
        self.status.losses.sample_spi += 1;
        self.fail(CaptureFault::Spi, tick);
    }

    pub(crate) fn discard_edge(&mut self) {
        self.status.losses.sample_untimed += 1;
    }

    pub(crate) fn keyphasor_received(&mut self, enqueued: bool) {
        self.status.losses.keyphasor_queue += u64::from(!enqueued);
    }
}
