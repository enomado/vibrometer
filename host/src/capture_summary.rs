//! Сводка целостности по всей записи для панели и CLI.
use std::collections::BTreeMap;
use std::fmt;
use std::ops::{
    Range,
    RangeInclusive,
};

use vibro_protocol::{
    CaptureEpoch,
    CaptureEvent,
    CaptureLosses,
    CaptureState,
    Sample,
};
use vibro_types::SampleRateHz;

use crate::recording_file::RecordingCapture;
use crate::run_estimate::capture::{
    CaptureIssue,
    journal_cuts,
    journal_spans,
};

pub struct CaptureSummary<'a> {
    capture:               &'a RecordingCapture,
    samples:               &'a [Sample],
    recording_ticks:       Range<u64>,
    pub confirmed_journal: Vec<Range<u64>>,
}

impl<'a> CaptureSummary<'a> {
    pub fn new(capture: &'a RecordingCapture, samples: &'a [Sample]) -> Self {
        let recording_ticks = match (samples.first(), samples.last()) {
            (Some(first), Some(last)) => first.tick..last.tick.saturating_add(1),
            _ => 0..0,
        };
        Self {
            capture,
            samples,
            confirmed_journal: confirmed_journal(capture, &recording_ticks),
            recording_ticks,
        }
    }

    pub fn coverage_title(&self) -> &'static str {
        match self.confirmed_journal.as_slice() {
            [] => "нет подтверждённого покрытия журнала",
            [span] if *span == self.recording_ticks => "полное покрытие журнала",
            _ => "неполное покрытие журнала",
        }
    }

    pub fn periods(&self) -> Vec<Period<'a>> {
        periods(self.capture, self.samples)
    }

    /// У пустой записи нет границ, в которых можно считать потери.
    pub fn losses(&self) -> Option<[LossCount; 5]> {
        (!self.samples.is_empty()).then(|| count_losses(&self.capture.events, &self.recording_ticks))
    }
}

pub struct Period<'a> {
    epoch:        Option<CaptureEpoch>,
    sample_rate:  SampleRateHz,
    pga:          u8,
    armed_at:     Option<u64>,
    sample_ticks: Option<&'a RangeInclusive<u64>>,
    sample_count: usize,
}

impl fmt::Display for Period<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.epoch {
            Some(epoch) => write!(f, "Эпоха {}", epoch.0)?,
            None => f.write_str("Эпоха неизвестна")?,
        }
        write!(f, " · PGA ×{} · {} Гц", self.pga, self.sample_rate)?;
        if let Some(tick) = self.armed_at {
            write!(f, " · допуск DRDY на тике {tick}")?;
        }
        if let Some(ticks) = self.sample_ticks {
            write!(f, " · тики сэмплов {}–{}", ticks.start(), ticks.end())?;
        }
        write!(f, " · принято сэмплов {}", self.sample_count)
    }
}

fn count_samples_in_ordered_range(samples: &[Sample], ticks: &RangeInclusive<u64>) -> usize {
    let from = samples.partition_point(|sample| sample.tick < *ticks.start());
    samples[from..].partition_point(|sample| sample.tick <= *ticks.end())
}

fn periods<'a>(capture: &'a RecordingCapture, samples: &[Sample]) -> Vec<Period<'a>> {
    // Номер эпохи связывает запись о допуске DRDY и настройки пакета.
    // Допуск может предшествовать первому сэмплу или не иметь ни одного сэмпла.
    let mut armed = BTreeMap::new();
    for &event in &capture.events {
        if let CaptureEvent::Transition {
            tick,
            state:
                CaptureState::Armed {
                    epoch,
                    sample_rate,
                    pga,
                },
        } = event
        {
            armed.insert(
                epoch.0,
                Period {
                    epoch: Some(epoch),
                    sample_rate,
                    pga,
                    armed_at: Some(tick),
                    sample_ticks: None,
                    sample_count: 0,
                },
            );
        }
    }
    let sorted = samples.is_sorted_by_key(|sample| sample.tick);
    let mut periods: Vec<_> = capture
        .periods
        .iter()
        .map(|period| {
            let start = period.epoch.and_then(|epoch| armed.remove(&epoch.0));
            let sample_count = if sorted {
                count_samples_in_ordered_range(samples, &period.ticks)
            } else {
                samples
                    .iter()
                    .filter(|sample| period.ticks.contains(&sample.tick))
                    .count()
            };
            Period {
                epoch: period.epoch,
                sample_rate: period.sample_rate,
                pga: period.pga,
                armed_at: start.and_then(|entry| entry.armed_at),
                sample_ticks: Some(&period.ticks),
                sample_count,
            }
        })
        .collect();
    periods.extend(armed.into_values());
    periods.sort_by_key(|period| {
        period
            .armed_at
            .or_else(|| period.sample_ticks.map(|ticks| *ticks.start()))
    });
    periods
}

/// Границы выгрузки журнала внутри записи. Пустой диапазон у правого
/// края позволяет отметить всю запись одним интервалом предупреждения.
pub fn journal_bounds(capture: &RecordingCapture, ticks: &Range<u64>) -> Range<u64> {
    capture
        .journal_coverage
        .as_ref()
        .map(|coverage| ticks.start.max(coverage.start)..ticks.end.min(coverage.end))
        .filter(|bounds| !bounds.is_empty())
        .unwrap_or(ticks.end..ticks.end)
}

fn confirmed_journal(capture: &RecordingCapture, ticks: &Range<u64>) -> Vec<Range<u64>> {
    let bounds = journal_bounds(capture, ticks);
    if bounds.is_empty() {
        return Vec::new();
    }
    // Паузы и потери сэмплов сами по себе не нарушают покрытие журнала.
    let mut cuts = journal_cuts(capture, bounds.end);
    cuts.retain(|cut| matches!(cut.issue, CaptureIssue::JournalGap(_)));
    journal_spans(&cuts, bounds)
}

pub const LOSS_BOUNDARY_NOTE: &str =
    "В скобках указаны счётчики интервалов, пересекающих границы записи. Их вклад неизвестен.";

pub struct LossCount {
    reason:              &'static str,
    total:               u128,
    /// Счётчик за весь интервал, долю внутри записи восстановить нельзя.
    pub crossing_bounds: u128,
}

impl fmt::Display for LossCount {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} · {}", self.reason, self.total)?;
        if self.crossing_bounds != 0 {
            write!(f, " ({})", self.crossing_bounds)?;
        }
        Ok(())
    }
}

fn count_losses(events: &[CaptureEvent], ticks: &Range<u64>) -> [LossCount; 5] {
    let mut counts = [
        "Очередь сэмплов",
        "Очередь меток оборота",
        "Ошибки RDATA",
        "Отсчёты без тика",
        "Таймауты DRDY",
    ]
    .map(|reason| {
        LossCount {
            reason,
            total: 0,
            crossing_bounds: 0,
        }
    });
    for &event in events {
        let (first, last, losses) = match event {
            CaptureEvent::Loss(loss) => {
                let mut counts = CaptureLosses::default();
                counts.record(loss.kind, loss.count);
                (loss.first_tick, loss.last_tick, counts)
            }
            CaptureEvent::JournalGap(gap) => (gap.first_tick, gap.last_tick, gap.losses),
            CaptureEvent::Transition { .. } => continue,
        };
        if last < ticks.start || first >= ticks.end {
            continue;
        }
        let values = [
            losses.sample_queue,
            losses.keyphasor_queue,
            losses.sample_spi,
            losses.sample_untimed,
            losses.drdy_timeouts,
        ];
        let within_bounds = ticks.contains(&first) && ticks.contains(&last);
        for (count, value) in counts.iter_mut().zip(values) {
            if within_bounds {
                count.total += u128::from(value);
            } else {
                count.crossing_bounds += u128::from(value);
            }
        }
    }
    counts
}
