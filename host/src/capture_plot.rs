use std::collections::HashSet;
use std::ops::{
    Range,
    RangeInclusive,
};

use vibro_protocol::{
    CaptureState,
    Sample,
};
use vibro_receiver::capture_summary::{
    clip_capture_ticks,
    journal_bounds,
    unconfirmed_journal_edges,
};
use vibro_receiver::order_tracking::Channel;
use vibro_receiver::recording_file::SYSTIMER_HZ;
use vibro_receiver::run_estimate::capture::{
    CaptureIssue,
    capture_cuts,
    epoch_settings_conflicts,
    frame_gap_resumes,
    journal_spans,
    period_spans,
    sample_chunks_with_gaps,
    samples_in_ticks,
};
use vibro_types::SampleRateHz;

use crate::ViewData;

pub(crate) mod summary;
#[cfg(test)]
mod tests;

pub(crate) struct CaptureMark {
    pub from:       f64,
    pub to:         f64,
    pub label:      String,
    pub is_warning: bool,
}

impl CaptureMark {
    pub(crate) fn assigned_run_interval(
        ticks: RangeInclusive<u64>,
        recording: &RangeInclusive<u64>,
    ) -> Option<Self> {
        let (from, to) = ticks.into_inner();
        // Обе отметки должны соответствовать тикам в открытой записи.
        if !recording.contains(&from) || !recording.contains(&to) {
            return None;
        }
        let start = *recording.start();
        Some(Self {
            from:       seconds(from, start),
            to:         seconds(to, start),
            label:      format!("Максимальный интервал пуска · тики соседних сэмплов {from}–{to}"),
            is_warning: false,
        })
    }

    fn disconnect(recording: &RangeInclusive<u64>) -> Self {
        let last_sample_tick = *recording.end();
        let t = seconds(last_sample_tick, *recording.start());
        Self {
            from:       t,
            to:         t,
            label:      CaptureIssue::Disconnected { last_sample_tick }.to_string(),
            is_warning: true,
        }
    }

    fn unconfirmed_journal_edge(ticks: Range<u64>, recording: &RangeInclusive<u64>) -> Self {
        let times = capture_mark_times(&ticks, recording).expect("край журнала входит в запись");
        Self {
            from:       times.start,
            to:         times.end,
            label:      format!(
                "Покрытие журнала не подтверждено · тики [{}, {})",
                ticks.start, ticks.end
            ),
            is_warning: true,
        }
    }
}

pub(crate) struct PlotSpan<'a> {
    pub samples: &'a [Sample],
    pub pga: u8,
    // Сэмплы с нарушенной целостностью видны на осциллограмме.
    // Расчёт оборотов и фазы использует только непрерывные участки с согласованными настройками.
    pub has_continuous_capture: bool,
}

impl PlotSpan<'_> {
    pub fn keyphasor_ticks<'a>(&self, ticks: &'a [u64]) -> &'a [u64] {
        let first = self.samples[0].tick;
        let last = self.samples.last().unwrap().tick;
        let from = ticks.partition_point(|&tick| tick < first);
        let to = ticks.partition_point(|&tick| tick <= last);
        &ticks[from..to]
    }

    pub fn wave(&self, start_tick: u64, channel: Channel, sign: f64) -> Vec<(f64, f64)> {
        if self.pga == 0 {
            return Vec::new();
        }
        self.samples
            .iter()
            .map(|sample| {
                let value = match channel {
                    Channel::Ch0 => sample.ch0,
                    Channel::Ch1 => sample.ch1,
                };
                (
                    seconds(sample.tick, start_tick),
                    sign * value.as_f64() / f64::from(self.pga),
                )
            })
            .collect()
    }
}

#[derive(Default)]
pub(crate) struct CapturePlot<'a> {
    pub spans: Vec<PlotSpan<'a>>,
    pub marks: Vec<CaptureMark>,
}

impl<'a> CapturePlot<'a> {
    pub fn new(view: &'a ViewData, saved_recording: bool) -> Self {
        let mut plot = Self::default();
        if view.samples.is_empty() || !view.samples.is_sorted_by(|a, b| a.tick < b.tick) {
            return plot;
        }
        let start = view.start_tick();
        let end = view.end_tick();
        let Some(capture) = &view.capture else {
            plot.add_period(
                &view.samples,
                start,
                view.sample_rate,
                view.pga,
                &[start..end.saturating_add(1)],
                &HashSet::new(),
            );
            return plot;
        };

        let recording_ticks = start..=end;
        let bounds = start..end.saturating_add(1);
        let cuts = capture_cuts(capture, bounds.end);
        // В живом потоке подтверждение журнала приходит следом за данными.
        // Для сохранённой записи границы уже окончательны.
        let analysis_bounds = if saved_recording {
            let confirmed = journal_bounds(capture, &bounds);
            for ticks in unconfirmed_journal_edges(&bounds, &confirmed) {
                plot.marks
                    .push(CaptureMark::unconfirmed_journal_edge(ticks, &recording_ticks));
            }
            confirmed
        } else {
            bounds
        };
        let spans = journal_spans(&cuts, analysis_bounds);
        let frame_resumes = frame_gap_resumes(capture);
        for cut in cuts {
            let ticks = match &cut.issue {
                CaptureIssue::FrameGap(gap) => gap.before_tick..gap.after_tick,
                _ => cut.ticks,
            };
            let Some(times) = capture_mark_times(&ticks, &recording_ticks) else {
                continue;
            };
            let is_warning = !matches!(
                cut.issue,
                CaptureIssue::Transition {
                    state: CaptureState::Armed { .. },
                    ..
                }
            );
            plot.marks.push(CaptureMark {
                from: times.start,
                to: times.end,
                label: cut.issue.to_string(),
                is_warning,
            });
        }
        let conflicts = epoch_settings_conflicts(capture);
        for (period, ticks) in period_spans(&capture.periods) {
            let samples = samples_in_ticks(&view.samples, &ticks);
            if *period.ticks.start() > start && *period.ticks.start() <= end {
                let t = seconds(*period.ticks.start(), start);
                plot.marks.push(CaptureMark {
                    from:       t,
                    to:         t,
                    label:      format!("Новый период · PGA ×{} · {} Гц", period.pga, period.sample_rate),
                    is_warning: false,
                });
            }
            let conflict = period.epoch.and_then(|epoch| conflicts.get(&epoch.0));
            if let (Some(issue), Some(first), Some(last)) = (conflict, samples.first(), samples.last()) {
                plot.marks.push(CaptureMark {
                    from:       seconds(first.tick, start),
                    to:         seconds(last.tick, start),
                    label:      format!("{issue} · тики сэмплов {}–{}", first.tick, last.tick),
                    is_warning: true,
                });
            }
            // Осциллограмма видна и за пределами покрытия журнала. Её там
            // тоже нужно разрезать, а пропуск кадров уже отмечен на шкале.
            plot.add_period(
                samples,
                start,
                period.sample_rate,
                period.pga,
                if conflict.is_some() { &[] } else { &spans },
                &frame_resumes,
            );
        }
        if capture.ended_by_disconnect {
            plot.marks.push(CaptureMark::disconnect(&recording_ticks));
        }
        plot
    }

    fn add_period(
        &mut self,
        samples: &'a [Sample],
        start_tick: u64,
        rate: SampleRateHz,
        pga: u8,
        spans: &[Range<u64>],
        frame_resumes: &HashSet<u64>,
    ) {
        for (gap, chunk) in sample_chunks_with_gaps(samples, rate, frame_resumes) {
            let first = chunk[0].tick;
            let last = chunk.last().unwrap().tick;
            if let Some(ticks) = gap {
                let (previous_tick, next_tick) = ticks.into_inner();
                self.marks.push(CaptureMark {
                    from:       seconds(previous_tick, start_tick),
                    to:         seconds(next_tick, start_tick),
                    label:      CaptureIssue::SampleGap {
                        previous_tick,
                        next_tick,
                    }
                    .to_string(),
                    is_warning: true,
                });
            }
            let first_span = spans.partition_point(|span| span.end <= first);
            let mut remaining = chunk;
            for span in spans[first_span..].iter().take_while(|span| span.start <= last) {
                let from = remaining.partition_point(|sample| sample.tick < span.start);
                let (uncertain, rest) = remaining.split_at(from);
                self.add_span(uncertain, pga, false);
                let to = rest.partition_point(|sample| sample.tick < span.end);
                let (continuous, rest) = rest.split_at(to);
                self.add_span(continuous, pga, true);
                remaining = rest;
            }
            self.add_span(remaining, pga, false);
        }
    }

    fn add_span(&mut self, samples: &'a [Sample], pga: u8, has_continuous_capture: bool) {
        if !samples.is_empty() {
            self.spans.push(PlotSpan {
                samples,
                pga,
                has_continuous_capture,
            });
        }
    }
}

fn capture_mark_times(cut: &Range<u64>, recording: &RangeInclusive<u64>) -> Option<Range<f64>> {
    let ticks = clip_capture_ticks(cut, recording)?;
    let start = *recording.start();
    Some(seconds(ticks.start, start)..seconds(ticks.end, start))
}

fn seconds(tick: u64, start: u64) -> f64 {
    (tick - start) as f64 / SYSTIMER_HZ
}
