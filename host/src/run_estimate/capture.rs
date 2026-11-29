use std::fmt;
use std::ops::Range;

use vibro_protocol::{
    CaptureEvent,
    CaptureFault,
    CaptureJournalGap,
    CaptureLoss,
    CaptureLossKind,
    CapturePause,
    CaptureState,
};

use crate::recording_file::{
    Recording,
    RecordingCapture,
    SYSTIMER_HZ,
};

/// Статус успешной оценки пуска. В старых файлах проверка по журналу невозможна.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CaptureIntegrity {
    Verified,
    Unknown,
}

impl fmt::Display for CaptureIntegrity {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Verified => "Целостность подтверждена",
            Self::Unknown => "Целостность неизвестна (в записи нет журнала захвата)",
        })
    }
}

/// Границы, переданные проверке захвата. Выделение на графике может
/// начинаться между тиками, а полные обороты занимают только часть окна.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CaptureWindow {
    pub(crate) recording_start_tick: u64,
    pub(crate) from: f64,
    pub(crate) to: f64,
}

impl fmt::Display for CaptureWindow {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "тики окна {}–{}", self.from, self.to)
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CaptureIssue {
    Transition {
        tick:  u64,
        state: CaptureState,
    },
    PeriodBoundary {
        previous_sample_tick: u64,
        next_sample_tick:     u64,
    },
    MissingPeriod,
    Loss(CaptureLoss),
    JournalGap(CaptureJournalGap),
    IncompleteJournal {
        coverage: Option<Range<u64>>,
    },
    Disconnected {
        last_sample_tick: u64,
    },
    UnorderedSamples {
        previous_tick: u64,
        next_tick:     u64,
    },
    SampleGap {
        previous_tick: u64,
        next_tick:     u64,
    },
    ZeroSampleRate,
}

impl fmt::Display for CaptureIssue {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Transition { tick, state } => {
                match state {
                    CaptureState::Paused(reason) => {
                        let reason = match reason {
                            CapturePause::Startup => "запуск АЦП",
                            CapturePause::Reconfiguration => "смена настроек",
                            CapturePause::Retry => "повторный запуск захвата",
                            CapturePause::Recovering(fault) | CapturePause::Stopped(fault) => {
                                capture_fault_label(*fault)
                            }
                        };
                        write!(f, "пауза захвата ({reason}), тик {tick}")
                    }
                    CaptureState::Armed { .. } => write!(f, "начало эпохи захвата, тик {tick}"),
                }
            }
            Self::PeriodBoundary { next_sample_tick, .. } => {
                write!(
                    f,
                    "смена эпохи или настроек, первый сэмпл нового периода на тике {next_sample_tick}"
                )
            }
            Self::MissingPeriod => write!(f, "окно не покрыто одним периодом захвата"),
            Self::Loss(loss) => {
                let kind = match loss.kind {
                    CaptureLossKind::SampleQueue => "переполнение очереди сэмплов",
                    CaptureLossKind::KeyphasorQueue => "переполнение очереди меток оборота",
                    CaptureLossKind::SampleSpi => "ошибки чтения RDATA",
                    CaptureLossKind::SampleUntimed => "отсчёты без тика",
                    CaptureLossKind::DrdyTimeout => "таймауты DRDY",
                };
                write!(
                    f,
                    "{kind} ({}) на тиках {}–{}",
                    loss.count, loss.first_tick, loss.last_tick,
                )
            }
            Self::JournalGap(gap) => {
                write!(f, "пропуск журнала на тиках {}–{}", gap.first_tick, gap.last_tick)
            }
            Self::IncompleteJournal { coverage: Some(coverage) } => write!(
                f,
                "журнал захвата подтверждён на тиках от {} до {} (верхняя граница исключена)",
                coverage.start, coverage.end
            ),
            Self::IncompleteJournal { coverage: None } => write!(f, "нет подтверждённого интервала журнала захвата"),
            Self::Disconnected { last_sample_tick } => {
                write!(
                    f,
                    "запись прервана обрывом связи, последний сэмпл на тике {last_sample_tick}"
                )
            }
            Self::UnorderedSamples {
                previous_tick,
                next_tick,
            } => {
                write!(
                    f,
                    "тики сэмплов идут не по возрастанию: {previous_tick}, {next_tick}"
                )
            }
            Self::SampleGap {
                previous_tick,
                next_tick,
            } => {
                write!(f, "разрыв между сэмплами на тиках {previous_tick}–{next_tick}")
            }
            Self::ZeroSampleRate => write!(f, "частота дискретизации периода равна нулю"),
        }
    }
}

pub fn capture_fault_label(fault: CaptureFault) -> &'static str {
    match fault {
        CaptureFault::Spi => "ошибка SPI",
        CaptureFault::DrdyTimeout => "таймаут DRDY",
        CaptureFault::RegisterMismatch => "регистры не совпали",
    }
}

impl CaptureIssue {
    pub(super) fn selection_hint(&self, window: CaptureWindow, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let seconds = |tick: u64| {
            let offset = i128::from(tick) - i128::from(window.recording_start_tick);
            offset as f64 / SYSTIMER_HZ
        };
        match self {
            Self::Transition {
                tick,
                state: CaptureState::Armed { .. },
            } => {
                write!(
                    f,
                    "Выберите окно в пределах одной эпохи по одну сторону от {:.6} с.",
                    seconds(*tick)
                )
            }
            Self::Transition {
                tick,
                state: CaptureState::Paused(_),
            } => {
                write!(
                    f,
                    "Выберите окно до {:.6} с или после возобновления захвата.",
                    seconds(*tick)
                )
            }
            Self::Loss(CaptureLoss {
                first_tick,
                last_tick,
                ..
            })
            | Self::JournalGap(CaptureJournalGap {
                first_tick,
                last_tick,
                ..
            }) => {
                write!(
                    f,
                    "Закончите выделение до {:.6} с или начните его после {:.6} с.",
                    seconds(*first_tick),
                    seconds(*last_tick)
                )
            }
            Self::IncompleteJournal {
                coverage: Some(coverage),
            } => {
                write!(
                    f,
                    "Начните выделение с {:.6} с или позже и закончите до {:.6} с.",
                    seconds(coverage.start),
                    seconds(coverage.end)
                )
            }
            Self::Disconnected { last_sample_tick } => {
                write!(f, "Закончите выделение до {:.6} с.", seconds(*last_sample_tick))
            }
            Self::SampleGap {
                previous_tick,
                next_tick,
            }
            | Self::PeriodBoundary {
                previous_sample_tick: previous_tick,
                next_sample_tick: next_tick,
            } => {
                write!(
                    f,
                    "Закончите выделение не позднее {:.6} с или начните с {:.6} с или позже.",
                    seconds(*previous_tick),
                    seconds(*next_tick)
                )
            }
            Self::MissingPeriod | Self::ZeroSampleRate => {
                f.write_str("Выберите окно между сэмплами одного периода с известной частотой захвата.")
            }
            Self::IncompleteJournal { coverage: None } => {
                f.write_str("Выберите запись с подтверждённым журналом захвата.")
            }
            Self::UnorderedSamples { .. } => f.write_str("Выберите другую запись."),
        }
    }
}

pub(super) fn validate_capture(
    rec: &Recording,
    from: f64,
    to: f64,
) -> Result<(u8, CaptureIntegrity), CaptureIssue> {
    let Some(capture) = &rec.capture else {
        return Ok((rec.pga, CaptureIntegrity::Unknown));
    };

    check_events(capture, from, to)?;
    let mut periods = capture
        .periods
        .iter()
        .filter(|period| intersects(*period.ticks.start(), *period.ticks.end(), from, to));
    let period = periods.next().ok_or(CaptureIssue::MissingPeriod)?;
    if let Some(next) = periods.next() {
        return Err(CaptureIssue::PeriodBoundary {
            previous_sample_tick: *period.ticks.end(),
            next_sample_tick: *next.ticks.start(),
        });
    }
    if *period.ticks.start() as f64 > from || (*period.ticks.end() as f64) < to {
        return Err(CaptureIssue::MissingPeriod);
    }

    let last_sample_tick = rec.samples.last().unwrap().tick;
    if capture.ended_by_disconnect && to == last_sample_tick as f64 {
        return Err(CaptureIssue::Disconnected { last_sample_tick });
    }
    if !capture
        .journal_coverage
        .as_ref()
        .is_some_and(|range| range.start as f64 <= from && (range.end as f64) > to)
    {
        return Err(CaptureIssue::IncompleteJournal {
            coverage: capture.journal_coverage.clone(),
        });
    }

    if period.sample_rate.as_f64() == 0.0 {
        return Err(CaptureIssue::ZeroSampleRate);
    }
    // При регулярном DRDY один пропуск удваивает интервал. Половина
    // периода оставляет запас на джиттер. По тикам виден разрыв, а его
    // причину и число потерянных отсчётов берём только из журнала.
    let max_step = 1.5 * SYSTIMER_HZ / period.sample_rate.as_f64();
    for pair in rec.samples.windows(2) {
        let previous_tick = pair[0].tick;
        let next_tick = pair[1].tick;
        if next_tick <= previous_tick {
            return Err(CaptureIssue::UnorderedSamples {
                previous_tick,
                next_tick,
            });
        }
        if (previous_tick as f64) < to
            && next_tick as f64 > from
            && (next_tick - previous_tick) as f64 > max_step
        {
            return Err(CaptureIssue::SampleGap {
                previous_tick,
                next_tick,
            });
        }
    }
    Ok((period.pga, CaptureIntegrity::Verified))
}

fn intersects(first: u64, last: u64, from: f64, to: f64) -> bool {
    first as f64 <= to && last as f64 >= from
}

fn check_events(capture: &RecordingCapture, from: f64, to: f64) -> Result<(), CaptureIssue> {
    let mut preceding_transition = None;
    let mut omitted_transitions_through = None;
    for &event in &capture.events {
        match event {
            // Переход в точке начала задаёт состояние внутри окна.
            CaptureEvent::Transition { tick, state } if tick as f64 <= from => {
                if preceding_transition.is_none_or(|(previous, _)| tick >= previous) {
                    preceding_transition = Some((tick, state));
                }
            }
            CaptureEvent::Transition { tick, state } if tick as f64 <= to => {
                return Err(CaptureIssue::Transition { tick, state });
            }
            CaptureEvent::Loss(loss) if intersects(loss.first_tick, loss.last_tick, from, to) => {
                return Err(CaptureIssue::Loss(loss));
            }
            CaptureEvent::JournalGap(gap) if intersects(gap.first_tick, gap.last_tick, from, to) => {
                return Err(CaptureIssue::JournalGap(gap));
            }
            CaptureEvent::JournalGap(gap) if gap.omitted_transitions > 0 && (gap.last_tick as f64) < from => {
                omitted_transitions_through = omitted_transitions_through.max(Some(gap.last_tick));
            }
            _ => {}
        }
    }
    if let Some((tick, state @ CaptureState::Paused(_))) = preceding_transition
        && omitted_transitions_through.is_none_or(|last| last < tick)
    {
        return Err(CaptureIssue::Transition { tick, state });
    }
    Ok(())
}
