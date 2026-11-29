use heapless::Deque;
use vibro_protocol::{
    CaptureEvent,
    CaptureFault,
    CaptureJournalGap,
    CaptureLoss,
    CaptureLossKind,
    CaptureLosses,
    CapturePause,
    CapturePhase,
    CaptureState,
    CaptureStatus,
    Command,
};

use super::ads1256_settings::{
    Ads1256Settings,
    ConfigurationIo,
    Reconfiguration,
};
use super::capture_stream::CaptureConfig;

const TICKS_PER_SECOND: u64 = 16_000_000;
const MAX_AUTO_RESETS: u8 = 2;
const JOURNAL_CAPACITY: usize = 64;

pub(crate) enum CaptureJournalItem {
    Event(CaptureEvent),
    Boundary(u64),
}

#[derive(Default)]
struct CaptureJournal {
    events:       Deque<CaptureEvent, JOURNAL_CAPACITY>,
    gap:          Option<CaptureJournalGap>,
    sample_drops: Option<CaptureLoss>,
    kp_drops:     Option<CaptureLoss>,
}

impl CaptureJournal {
    fn push(&mut self, event: CaptureEvent) {
        if self.gap.is_none() && self.events.push_back(event).is_ok() {
            return;
        }
        // Пока недостающий интервал не забран, новые события расширяют его.
        // Это сохраняет порядок переходов по обе стороны разрыва журнала.
        let (first_tick, last_tick, loss) = match event {
            CaptureEvent::Transition { tick, .. } => (tick, tick, None),
            CaptureEvent::Loss(loss) => (loss.first_tick, loss.last_tick, Some(loss)),
            CaptureEvent::JournalGap(_) => unreachable!("разрыв создаётся при чтении журнала"),
        };
        let gap = self.gap.get_or_insert(CaptureJournalGap {
            first_tick,
            last_tick,
            omitted_transitions: 0,
            losses: CaptureLosses::default(),
        });
        gap.first_tick = gap.first_tick.min(first_tick);
        gap.last_tick = gap.last_tick.max(last_tick);
        if let Some(loss) = loss {
            gap.losses.record(loss.kind, loss.count);
        } else {
            gap.omitted_transitions += 1;
        }
    }

    fn take_event(&mut self) -> Option<CaptureEvent> {
        self.events
            .pop_front()
            .or_else(|| self.gap.take().map(CaptureEvent::JournalGap))
            .or_else(|| self.sample_drops.take().map(CaptureEvent::Loss))
            .or_else(|| self.kp_drops.take().map(CaptureEvent::Loss))
    }

    fn transition(&mut self, tick: u64, state: CaptureState) {
        for loss in [self.sample_drops.take(), self.kp_drops.take()]
            .into_iter()
            .flatten()
        {
            self.push(CaptureEvent::Loss(loss));
        }
        self.push(CaptureEvent::Transition { tick, state });
    }

    fn queue_result(&mut self, kind: CaptureLossKind, enqueued: bool, tick: u64) {
        let pending = match kind {
            CaptureLossKind::SampleQueue => &mut self.sample_drops,
            CaptureLossKind::KeyphasorQueue => &mut self.kp_drops,
            _ => unreachable!("свёртка предназначена для потерь в очереди"),
        };
        if enqueued {
            if let Some(loss) = pending.take() {
                self.push(CaptureEvent::Loss(loss));
            }
        } else {
            // Между потерями одного источника могут успешно проходить события другого.
            // Каждый источник хранит свой диапазон до первого успешного enqueue.
            let loss = pending.get_or_insert(CaptureLoss {
                kind,
                first_tick: tick,
                last_tick: tick,
                count: 0,
            });
            loss.last_tick = tick;
            loss.count += 1;
        }
    }

    fn loss(&mut self, kind: CaptureLossKind, tick: u64) {
        self.push(CaptureEvent::Loss(CaptureLoss {
            kind,
            first_tick: tick,
            last_tick: tick,
            count: 1,
        }));
    }
}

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
    journal:            CaptureJournal,
    status:             CaptureStatus,
}

impl CaptureControl {
    pub(crate) fn new(tick: u64) -> Self {
        let mut journal = CaptureJournal::default();
        journal.transition(tick, CaptureState::Paused(CapturePause::Startup));
        Self {
            confirmed: CaptureConfig::STARTUP,
            armed: false,
            last_data_tick: tick,
            drdy_timeout_ticks: 0,
            auto_resets: 0,
            journal,
            status: CaptureStatus {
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

    pub(crate) fn take_event(&mut self) -> Option<CaptureEvent> {
        self.journal.take_event()
    }

    pub(crate) fn take_journal_item(
        &mut self,
        boundary_due: bool,
        now_tick: impl FnOnce() -> u64,
    ) -> Option<CaptureJournalItem> {
        self.take_event()
            .map(CaptureJournalItem::Event)
            .or_else(|| boundary_due.then(|| CaptureJournalItem::Boundary(now_tick())))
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
        let reason = if matches!(cmd, Command::RetryCapture) {
            CapturePause::Retry
        } else {
            CapturePause::Reconfiguration
        };
        self.journal.transition(tick, CaptureState::Paused(reason));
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
                if discarded {
                    self.discard_edge(tick);
                }
                self.journal.transition(
                    tick,
                    CaptureState::Armed {
                        epoch:       self.confirmed.epoch(),
                        sample_rate: settings.rate,
                        pga:         settings.pga,
                    },
                );
            }
            Err(fault) => self.fail(fault, tick),
        }
    }

    fn fail(&mut self, fault: CaptureFault, tick: u64) {
        if fault == CaptureFault::DrdyTimeout {
            self.note_loss(CaptureLossKind::DrdyTimeout, tick);
        }
        let (phase, pause) = if self.auto_resets < MAX_AUTO_RESETS {
            (CapturePhase::Recovering(fault), CapturePause::Recovering(fault))
        } else {
            (CapturePhase::Stopped(fault), CapturePause::Stopped(fault))
        };
        // Между readback и первым успешным RDATA статус ещё Recovering,
        // хотя журнал уже открыл новый период.
        if self.armed || self.status.phase != phase {
            self.journal.transition(tick, CaptureState::Paused(pause));
        }
        self.armed = false;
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
        self.journal
            .queue_result(CaptureLossKind::SampleQueue, enqueued, tick);
        self.last_data_tick = tick;
        // Сброс проверен трактом захвата только после успешного RDATA.
        self.auto_resets = 0;
        self.set_phase(CapturePhase::Running, tick);
    }

    pub(crate) fn sample_read_failed(&mut self, tick: u64) {
        self.note_loss(CaptureLossKind::SampleSpi, tick);
        self.fail(CaptureFault::Spi, tick);
    }

    pub(crate) fn discard_edge(&mut self, tick: u64) {
        self.note_loss(CaptureLossKind::SampleUntimed, tick);
    }

    pub(crate) fn keyphasor_received(&mut self, enqueued: bool, tick: u64) {
        self.status.losses.keyphasor_queue += u64::from(!enqueued);
        self.journal
            .queue_result(CaptureLossKind::KeyphasorQueue, enqueued, tick);
    }

    fn note_loss(&mut self, kind: CaptureLossKind, tick: u64) {
        self.status.losses.record(kind, 1);
        self.journal.loss(kind, tick);
    }
}
