use std::fmt;
use std::ops::Range;

use vibro_protocol::{
    CaptureEvent,
    CaptureJournalGap,
    CaptureLoss,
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

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CaptureIssue {
    Transition { tick: u64, state: CaptureState },
    PeriodBoundary { next_sample_tick: u64 },
    MissingPeriod,
    Loss(CaptureLoss),
    JournalGap(CaptureJournalGap),
    IncompleteJournal { coverage: Option<Range<u64>> },
    Disconnected { last_sample_tick: u64 },
    UnorderedSamples { previous_tick: u64, next_tick: u64 },
    SampleGap { previous_tick: u64, next_tick: u64 },
    ZeroSampleRate,
}

impl fmt::Display for CaptureIssue {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Transition { tick, state } => {
                match state {
                    CaptureState::Paused(reason) => write!(f, "пауза захвата ({reason:?}), тик {tick}"),
                    CaptureState::Armed { .. } => write!(f, "начало эпохи захвата, тик {tick}"),
                }
            }
            Self::PeriodBoundary { next_sample_tick } => {
                write!(
                    f,
                    "смена эпохи или настроек, первый сэмпл нового периода на тике {next_sample_tick}"
                )
            }
            Self::MissingPeriod => write!(f, "окно не покрыто одним периодом захвата"),
            Self::Loss(loss) => {
                write!(
                    f,
                    "потери {:?} ({}) на тиках {}–{}",
                    loss.kind, loss.count, loss.first_tick, loss.last_tick,
                )
            }
            Self::JournalGap(gap) => {
                write!(f, "пропуск журнала на тиках {}–{}", gap.first_tick, gap.last_tick)
            }
            Self::IncompleteJournal { .. } => write!(f, "журнал захвата не покрывает окно целиком"),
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
