use std::collections::HashSet;
use std::ops::{
    Range,
    RangeInclusive,
};

use vibro_protocol::{
    CaptureState,
    Sample,
};
use vibro_receiver::order_tracking::Channel;
use vibro_receiver::recording_file::{
    RecordingCapture,
    SYSTIMER_HZ,
};
use vibro_receiver::run_estimate::capture::{
    CaptureIssue,
    capture_cuts,
    journal_spans,
    period_spans,
    sample_chunks,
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

pub(crate) struct PlotSpan<'a> {
    pub samples: &'a [Sample],
    pub pga: u8,
    // В интервале потерь или неполного покрытия могут быть принятые сэмплы.
    // Они видны на осциллограмме и исключены из расчёта фазы и оборотов.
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
            for ticks in [bounds.start..confirmed.start, confirmed.end..bounds.end] {
                if !ticks.is_empty() {
                    plot.marks.push(CaptureMark {
                        from:       seconds(ticks.start, start),
                        to:         seconds(ticks.end.min(end), start),
                        label:      format!(
                            "Покрытие журнала не подтверждено · тики [{}, {})",
                            ticks.start, ticks.end
                        ),
                        is_warning: true,
                    });
                }
            }
            confirmed
        } else {
            bounds
        };
        let spans = journal_spans(&cuts, analysis_bounds);
        let mut frame_resumes = HashSet::new();
        for cut in cuts {
            let ticks = match &cut.issue {
                CaptureIssue::FrameGap(gap) => {
                    frame_resumes.insert(gap.after_tick);
                    gap.before_tick..gap.after_tick
                }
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
        for (period, ticks) in period_spans(&capture.periods) {
            let samples = samples_in(&view.samples, &ticks);
            if *period.ticks.start() > start && *period.ticks.start() <= end {
                let t = seconds(*period.ticks.start(), start);
                plot.marks.push(CaptureMark {
                    from:       t,
                    to:         t,
                    label:      format!("Новый период · PGA ×{} · {} Гц", period.pga, period.sample_rate),
                    is_warning: false,
                });
            }
            // Осциллограмма видна и за пределами покрытия журнала. Её там
            // тоже нужно разрезать, а пропуск кадров уже отмечен на шкале.
            for chunk in samples.chunk_by(|_, next| !frame_resumes.contains(&next.tick)) {
                plot.add_period(chunk, start, period.sample_rate, period.pga, &spans);
            }
        }
        if capture.ended_by_disconnect {
            let t = seconds(end, start);
            plot.marks.push(CaptureMark {
                from:       t,
                to:         t,
                label:      CaptureIssue::Disconnected {
                    last_sample_tick: end,
                }
                .to_string(),
                is_warning: true,
            });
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
    ) {
        let mut previous_tick = None;
        for chunk in sample_chunks(samples, rate) {
            let first = chunk[0].tick;
            let last = chunk.last().unwrap().tick;
            if let Some(previous_tick) = previous_tick {
                self.marks.push(CaptureMark {
                    from:       seconds(previous_tick, start_tick),
                    to:         seconds(first, start_tick),
                    label:      CaptureIssue::SampleGap {
                        previous_tick,
                        next_tick: first,
                    }
                    .to_string(),
                    is_warning: true,
                });
            }
            previous_tick = Some(last);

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

// У перехода может быть пустой диапазон. В этом случае на шкалу
// и в хронологию попадает сам тик перехода, в том числе первый тик записи.
fn capture_mark_times(cut: &Range<u64>, recording: &RangeInclusive<u64>) -> Option<Range<f64>> {
    let (start, end) = (*recording.start(), *recording.end());
    (cut.start <= end && (cut.start >= start || cut.end > start))
        .then(|| seconds(cut.start.max(start), start)..seconds(cut.end.min(end), start))
}

/// Границы выгрузки журнала внутри записи. Пустой диапазон у правого
/// края позволяет отметить всю запись одним интервалом предупреждения.
fn journal_bounds(capture: &RecordingCapture, ticks: &Range<u64>) -> Range<u64> {
    capture
        .journal_coverage
        .as_ref()
        .map(|coverage| ticks.start.max(coverage.start)..ticks.end.min(coverage.end))
        .filter(|bounds| !bounds.is_empty())
        .unwrap_or(ticks.end..ticks.end)
}

fn samples_in<'a>(samples: &'a [Sample], ticks: &Range<u64>) -> &'a [Sample] {
    let start = samples.partition_point(|sample| sample.tick < ticks.start);
    let end = samples.partition_point(|sample| sample.tick < ticks.end);
    &samples[start..end]
}

fn seconds(tick: u64, start: u64) -> f64 {
    (tick - start) as f64 / SYSTIMER_HZ
}
