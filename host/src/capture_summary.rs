//! Сводка целостности по всей записи для панели и CLI.
use std::borrow::Cow;
use std::cmp::{
    Ordering,
    Reverse,
};
use std::collections::{
    BTreeMap,
    HashMap,
};
use std::fmt;
use std::ops::{
    AddAssign,
    Range,
    RangeInclusive,
};

use vibro_protocol::{
    CaptureEpoch,
    CaptureEvent,
    CaptureLosses,
    CapturePause,
    CaptureState,
    Sample,
};
use vibro_types::{
    Hertz,
    SampleCount,
    SampleRateHz,
};

use crate::order_tracking::{
    Channel,
    is_ads1256_saturated,
};
use crate::recording_file::{
    ReceivedFrameGap,
    RecordingCapture,
    SYSTIMER_HZ,
    Selection,
    keyphasor_ticks,
};
use crate::run_estimate::capture::{
    CaptureIssue,
    UnknownPauseEnd,
    VerifiedCaptureRange,
    capture_pause_label,
    check_sample_order,
    epoch_settings_conflicts,
    frame_gap_resumes,
    journal_cuts,
    journal_spans,
    keyphasor_ticks_in_range,
    period_spans,
    sample_chunks_with_gaps,
    sample_rate_from_intervals,
    sample_rate_from_ticks,
    samples_in_ticks,
    verified_capture_ranges_with_settings,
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

    pub fn unconfirmed_journal_edges(&self) -> impl Iterator<Item = Range<u64>> {
        let confirmed = journal_bounds(self.capture, &self.recording_ticks);
        unconfirmed_journal_edges(&self.recording_ticks, &confirmed)
    }

    pub fn periods(&self) -> Vec<Period<'a>> {
        periods(self.capture, self.samples)
    }

    fn sorted_keyphasor_ticks<'t>(&self, ticks: &'t [u64]) -> Cow<'t, [u64]> {
        let mut ticks = keyphasor_ticks(self.samples, ticks);
        if !ticks.is_sorted() {
            ticks.to_mut().sort_unstable();
        }
        ticks
    }

    pub fn epoch_keyphasor_stats(&self, ticks: &[u64]) -> EpochKeyphasorStats {
        let ticks = self.sorted_keyphasor_ticks(ticks);
        let marks_in = |span: Range<u64>| {
            let from = ticks.partition_point(|tick| *tick < span.start);
            let rest = &ticks[from..];
            &rest[..rest.partition_point(|tick| *tick < span.end)]
        };
        // Нормализованные диапазоны не пересекаются и включают тики
        // первого и последнего принятых сэмплов непрерывной эпохи.
        let within: HashMap<_, _> = period_spans(&self.capture.periods)
            .map(|(period, span)| {
                let span = span.start.max(self.recording_ticks.start)..span.end.min(self.recording_ticks.end);
                let marks = marks_in(span);
                let longest_interval = marks
                    .array_windows::<2>()
                    .max_by_key(|[from, to]| to - from)
                    .map(|&[from, to]| KeyphasorInterval { ticks: from..=to });
                (
                    std::ptr::from_ref(&period.ticks),
                    PeriodKeyphasorStats {
                        count: marks.len(),
                        longest_interval,
                    },
                )
            })
            .collect();
        let between = marks_in(self.recording_ticks.clone()).len()
            - within.values().map(|stats| stats.count).sum::<usize>();
        EpochKeyphasorStats { within, between }
    }

    pub fn periods_with_interval_stats(
        &self,
    ) -> Result<Vec<(Period<'a>, Option<SampleIntervalStats>)>, CaptureIssue> {
        check_sample_order(self.samples)?;
        // Связываем нормализованный диапазон с исходной строкой, также при
        // пересекающихся границах и в старых записях без номера эпохи.
        let stats: HashMap<_, _> = period_spans(&self.capture.periods)
            .filter_map(|(period, ticks)| {
                let samples = samples_in_ticks(self.samples, &ticks);
                let stats = SampleIntervalStats::measure(samples.iter().map(|sample| sample.tick))?;
                Some((std::ptr::from_ref(&period.ticks), stats))
            })
            .collect();
        Ok(self
            .periods()
            .into_iter()
            .map(|period| {
                let intervals = period
                    .sample_ticks
                    .and_then(|ticks| stats.get(&std::ptr::from_ref(ticks)).copied());
                (period, intervals)
            })
            .collect())
    }

    /// У пустой записи нет границ, в которых можно считать потери.
    pub fn losses(&self) -> Option<[LossCount; 5]> {
        let (first, last) = (self.samples.first()?, self.samples.last()?);
        Some(count_losses(&self.capture.events, first.tick, last.tick))
    }

    /// Счётчики событий журнала в пересечении выделения с тиками записи.
    /// Для пересекающих край событий сохраняется полный счётчик исходного интервала.
    pub fn selected_losses(&self, ticks: &RangeInclusive<u64>) -> Option<[LossCount; 5]> {
        if ticks.is_empty() {
            return None;
        }
        self.selected_losses_in(i128::from(*ticks.start()), i128::from(*ticks.end()))
    }

    pub fn selected_losses_from_selection(&self, origin: u64, window: &Selection) -> Option<[LossCount; 5]> {
        if !window.t_from.is_finite() || !window.t_to.is_finite() || window.t_from > window.t_to {
            return None;
        }
        self.selected_losses_in(
            absolute_selection_tick(origin, window.t_from, f64::ceil),
            absolute_selection_tick(origin, window.t_to, f64::floor),
        )
    }

    fn selected_losses_in(&self, from: i128, to: i128) -> Option<[LossCount; 5]> {
        if self.capture.journal_coverage.is_none() && self.capture.events.is_empty() {
            return None;
        }
        let first = i128::from(self.samples.first()?.tick);
        let last = i128::from(self.samples.last()?.tick);
        if from > last || to < first {
            return Some(empty_loss_counts());
        }
        Some(count_losses(
            &self.capture.events,
            from.max(first) as u64,
            to.min(last) as u64,
        ))
    }

    pub fn omitted_journal_transitions_label(&self) -> String {
        let (Some(first), Some(last)) = (self.samples.first(), self.samples.last()) else {
            return UNKNOWN_OMITTED_JOURNAL_TRANSITIONS.into();
        };
        let (total, crossing_bounds) =
            count_omitted_journal_transitions(&self.capture.events, first.tick, last.tick);
        format!(
            "Пропущено переходов журнала · учтено в записи {total} · полные счётчики диапазонов через края записи {crossing_bounds}"
        )
    }

    pub fn selected_omitted_journal_transitions_label(&self, ticks: &RangeInclusive<u64>) -> Option<String> {
        if ticks.is_empty() {
            return None;
        }
        self.selected_omitted_journal_transitions_in(i128::from(*ticks.start()), i128::from(*ticks.end()))
    }

    pub fn selected_omitted_journal_transitions_from_selection(
        &self,
        origin: u64,
        window: &Selection,
    ) -> Option<String> {
        if !window.t_from.is_finite() || !window.t_to.is_finite() || window.t_from > window.t_to {
            return None;
        }
        self.selected_omitted_journal_transitions_in(
            absolute_selection_tick(origin, window.t_from, f64::ceil),
            absolute_selection_tick(origin, window.t_to, f64::floor),
        )
    }

    fn selected_omitted_journal_transitions_in(&self, from: i128, to: i128) -> Option<String> {
        if self.capture.journal_coverage.is_none() && self.capture.events.is_empty() {
            return None;
        }
        let first = i128::from(self.samples.first()?.tick);
        let last = i128::from(self.samples.last()?.tick);
        let (total, crossing_bounds) = if from > last || to < first {
            (0, 0)
        } else {
            count_omitted_journal_transitions(
                &self.capture.events,
                from.max(first) as u64,
                to.min(last) as u64,
            )
        };
        Some(format!(
            "Пропущено переходов журнала в выделении · учтено {total} · полные счётчики диапазонов через края {crossing_bounds}"
        ))
    }

    pub fn losses_by_epoch(&self) -> Option<EpochLosses> {
        if self.samples.is_empty() {
            return None;
        }
        let spans: Vec<_> = period_spans(&self.capture.periods).collect();
        let mut within = HashMap::new();
        let mut outside = empty_loss_counts();
        for (event, losses) in
            loss_events(&self.capture.events).filter(|(span, _)| overlaps_event(&self.recording_ticks, span))
        {
            let in_recording = contains_event(&self.recording_ticks, &event);
            // Диапазоны сэмплов упорядочены и непересекаются. Свёрнутый счётчик
            // принадлежит эпохе, только если обе границы попадают в один диапазон.
            let i = spans.partition_point(|(_, span)| span.end <= *event.start());
            let counts = match spans.get(i) {
                Some((period, span)) if in_recording && contains_event(span, &event) => {
                    within
                        .entry(std::ptr::from_ref(&period.ticks))
                        .or_insert_with(empty_loss_counts)
                }
                _ => &mut outside,
            };
            add_losses(counts, losses, in_recording);
        }
        Some(EpochLosses { within, outside })
    }

    pub fn journal_timeline(&self) -> Vec<JournalEntry> {
        let (Some(first), Some(last)) = (self.samples.first(), self.samples.last()) else {
            return Vec::new();
        };
        let bounds = first.tick..=last.tick;
        journal_cuts(self.capture, self.recording_ticks.end)
            .into_iter()
            .filter_map(|cut| {
                let ticks = clip_capture_ticks(&cut.ticks, &bounds)?;
                Some(JournalEntry {
                    clipped: ticks != cut.ticks,
                    ticks,
                    issue: cut.issue,
                    recording_start: first.tick,
                    pause_end_unknown: cut.pause_end_unknown,
                })
            })
            .collect()
    }

    /// Границы заданы в тиках относительно `origin` и могут быть дробными.
    pub fn selected_pauses(&self, origin: u64, window: Range<f64>) -> Option<SelectedPauses> {
        const TITLE: &str = "Паузы захвата в выделении";
        if self.samples.is_empty()
            || (self.capture.journal_coverage.is_none() && self.capture.events.is_empty())
        {
            return None;
        }
        let timeline = self.journal_timeline();
        let mut longest: Option<SelectedPause> = None;
        let totals = JournalEntry::pause_totals_by(&timeline, |ticks, reason, unknown_end| {
            let end = relative_tick(origin, ticks.end);
            let from = relative_tick(origin, ticks.start).max(window.start);
            let to = end.min(window.end);
            let span = from..to;
            if !unknown_end
                && from < to
                && longest
                    .as_ref()
                    .is_none_or(|previous| compare_selected_spans(&span, &previous.ticks).is_gt())
            {
                longest = Some(SelectedPause {
                    origin,
                    ticks: span,
                    reason,
                });
            }
            // Известная пауза даёт длительность только при положительном
            // пересечении. Точка внутри паузы с неизвестным концом тоже
            // попадает в счётчик, правая граница паузы исключена.
            (from < to || (unknown_end && from == to && from < end)).then_some(to - from)
        });
        let totals = if totals.is_empty() {
            vec![format!("{TITLE} · нет пересечений с паузами журнала")]
        } else {
            totals
                .into_iter()
                .map(|total| {
                    format!(
                        "{TITLE} · {}",
                        total.details(tick_duration_label(total.known_duration))
                    )
                })
                .collect()
        };
        Some(SelectedPauses { totals, longest })
    }

    pub fn selected_pauses_from_selection(&self, origin: u64, window: &Selection) -> Option<SelectedPauses> {
        self.selected_pauses(
            origin,
            selection_tick_offset(window.t_from)..selection_tick_offset(window.t_to),
        )
    }

    pub fn frame_gaps(&self) -> Option<FrameGaps<'a>> {
        let gaps = self.capture.frame_gaps.as_deref()?;
        let spans: Vec<_> = period_spans(&self.capture.periods).collect();
        let epoch_at = |tick| {
            let i = spans.partition_point(|(_, span)| span.end <= tick);
            let (period, span) = spans.get(i)?;
            (span.contains(&tick) && self.recording_ticks.contains(&tick))
                .then_some(period.epoch)
                .flatten()
        };
        let mut within = BTreeMap::new();
        let mut outside = 0;
        let mut total = 0;
        for gap in gaps {
            let missing = u128::from(gap.missing_frames);
            total += missing;
            // Номер эпохи берём по обоим соседним принятым сэмплам.
            // Пропуск на стыке нельзя отнести к одной из двух эпох.
            if gap.before_tick < gap.after_tick
                && let Some(epoch) = epoch_at(gap.before_tick)
                && epoch_at(gap.after_tick) == Some(epoch)
            {
                *within.entry(epoch.0).or_insert(0) += missing;
            } else {
                outside += missing;
            }
        }
        Some(FrameGaps {
            gaps,
            total,
            within,
            outside,
        })
    }

    pub fn selected_frame_gaps(&self, ticks: &RangeInclusive<u64>) -> Option<SelectedFrameGaps> {
        if ticks.is_empty() {
            return None;
        }
        let bounds = i128::from(*ticks.start())..=i128::from(*ticks.end());
        self.selected_frame_gaps_in(&bounds, &bounds)
    }

    pub fn selected_frame_gaps_from_selection(
        &self,
        origin: u64,
        window: &Selection,
    ) -> Option<SelectedFrameGaps> {
        if !window.t_from.is_finite() || !window.t_to.is_finite() || window.t_from > window.t_to {
            return None;
        }
        let from = |round| absolute_selection_tick(origin, window.t_from, round);
        let to = |round| absolute_selection_tick(origin, window.t_to, round);
        // Округление внутрь проверяет попадание сэмплов, наружу —
        // пересечение открытого интервала пропуска даже в окне между тиками.
        self.selected_frame_gaps_in(
            &(from(f64::ceil)..=to(f64::floor)),
            &(from(f64::floor)..=to(f64::ceil)),
        )
    }

    fn selected_frame_gaps_in(
        &self,
        sample_ticks: &RangeInclusive<i128>,
        overlap_ticks: &RangeInclusive<i128>,
    ) -> Option<SelectedFrameGaps> {
        let gaps = self.capture.frame_gaps.as_deref()?;
        let mut counts = SelectedFrameGaps::default();
        for gap in gaps {
            let before = i128::from(gap.before_tick);
            let after = i128::from(gap.after_tick);
            if before >= after {
                continue;
            }
            let missing = u128::from(gap.missing_frames);
            if sample_ticks.contains(&before) && sample_ticks.contains(&after) {
                counts.total += missing;
            } else if before < *overlap_ticks.end() && after > *overlap_ticks.start() {
                counts.crossing_bounds += missing;
            }
        }
        Some(counts)
    }

    pub fn sample_gaps(&self) -> Result<Vec<SampleGapRow>, CaptureIssue> {
        check_sample_order(self.samples)?;
        let frame_resumes = frame_gap_resumes(self.capture);
        let mut rows = Vec::new();
        for (period, ticks) in period_spans(&self.capture.periods) {
            let samples = samples_in_ticks(self.samples, &ticks);
            for (gap, _) in sample_chunks_with_gaps(samples, period.sample_rate, &frame_resumes) {
                if let Some(ticks) = gap {
                    let start = self.recording_ticks.start;
                    rows.push(SampleGapRow {
                        times: (*ticks.start() - start) as f64 / SYSTIMER_HZ
                            ..(*ticks.end() - start) as f64 / SYSTIMER_HZ,
                        ticks,
                    });
                }
            }
        }
        Ok(rows)
    }

    pub fn verified_ranges(&self, ticks: &[u64]) -> Result<VerifiedRanges, CaptureIssue> {
        let ranges = verified_capture_ranges_with_settings(self.samples, self.capture)?;
        let ticks = self.sorted_keyphasor_ticks(ticks);
        let duration_ticks: u64 = ranges
            .iter()
            .map(|range| range.ticks.end() - range.ticks.start())
            .sum();
        let recording_duration_ticks = recording_duration_ticks(self.samples);
        let inside = ranges.iter().map(|range| range.sample_count).sum();
        let rows = ranges
            .into_iter()
            .map(|range| {
                VerifiedRangeRow {
                    window: Selection {
                        t_from: (*range.ticks.start() - self.recording_ticks.start) as f64 / SYSTIMER_HZ,
                        t_to:   (*range.ticks.end() - self.recording_ticks.start) as f64 / SYSTIMER_HZ,
                    },
                    keyphasor_count: keyphasor_ticks_in_range(&ticks, &range.ticks).len(),
                    range,
                }
            })
            .collect();
        Ok(VerifiedRanges {
            rows,
            duration_ticks,
            recording_duration_ticks,
            inside,
            outside: self.samples.len() - inside,
        })
    }
}

fn recording_duration_ticks(samples: &[Sample]) -> u64 {
    let ticks = sample_duration_range(samples);
    ticks.end.saturating_sub(ticks.start)
}

fn sample_duration_range(samples: &[Sample]) -> Range<u64> {
    match (samples.first(), samples.last()) {
        (Some(first), Some(last)) => first.tick..last.tick,
        _ => 0..0,
    }
}

// Вычитаем начало до перевода в f64, чтобы не терять точность у больших тиков.
fn relative_tick(origin: u64, tick: u64) -> f64 {
    (i128::from(tick) - i128::from(origin)) as f64
}

fn format_tick(origin: u64, offset: f64) -> String {
    // Складываем целые части без f64, чтобы сохранить дробь на графике и точные тики CLI.
    let whole = offset.floor();
    let thousandths = ((offset - whole) * 1000.0).round() as i128;
    let tick = (i128::from(origin) + whole as i128) * 1000 + thousandths;
    let (whole, fraction) = (tick / 1000, tick % 1000);
    if fraction == 0 {
        whole.to_string()
    } else {
        format!("{whole}.{fraction:03}")
    }
}

fn tick_duration_label(ticks: f64) -> String {
    format!("{} тиков ({:.9} с)", format_tick(0, ticks), ticks / SYSTIMER_HZ)
}

fn selected_tick_span_label(origin: u64, span: &Range<f64>) -> String {
    format!(
        "тики {}–{} · {}",
        format_tick(origin, span.start),
        format_tick(origin, span.end),
        tick_duration_label(span.end - span.start),
    )
}

fn compare_selected_spans(a: &Range<f64>, b: &Range<f64>) -> Ordering {
    (a.end - a.start)
        .total_cmp(&(b.end - b.start))
        .then_with(|| b.start.total_cmp(&a.start))
}

fn confirmed_journal_duration(origin: u64, window: Range<f64>, confirmed_journal: &[Range<u64>]) -> f64 {
    let offset = |tick| relative_tick(origin, tick);
    let start = confirmed_journal.partition_point(|span| offset(span.end) <= window.start);
    confirmed_journal[start..]
        .iter()
        .take_while(|span| offset(span.start) < window.end)
        .map(|span| offset(span.end).min(window.end) - offset(span.start).max(window.start))
        .fold(0.0, |total, duration| total + duration)
}

/// Границы окна заданы в тиках относительно `origin` и могут быть дробными на графике.
pub fn selected_journal_coverage_label(
    origin: u64,
    window: Range<f64>,
    confirmed_journal: &[Range<u64>],
) -> String {
    const TITLE: &str = "Подтверждённое покрытие журнала в выделении";
    let duration = window.end - window.start;
    if !duration.is_finite() || duration <= 0.0 {
        return format!("{TITLE} · 0.000000000 с · доля окна неопределённа");
    }
    let covered = confirmed_journal_duration(origin, window, confirmed_journal);
    let seconds = covered / SYSTIMER_HZ;
    let percent = 100.0 * covered / duration;
    format!("{TITLE} · {seconds:.9} с · {percent:.2} % окна")
}

fn selection_tick_offset(seconds: f64) -> f64 {
    let offset = seconds * SYSTIMER_HZ;
    let nearest = offset.round();
    // Сохраняем точный тик, если положение графика получено из него.
    if nearest / SYSTIMER_HZ == seconds {
        nearest
    } else {
        offset
    }
}

fn absolute_selection_tick(origin: u64, seconds: f64, round: fn(f64) -> f64) -> i128 {
    let tick = round(selection_tick_offset(seconds));
    i128::from(origin).saturating_add(tick as i128)
}

pub struct SelectedJournalSamples<'a> {
    samples:           &'a [Sample],
    ticks:             Option<RangeInclusive<u64>>,
    confirmed_journal: &'a [Range<u64>],
    sorted:            bool,
}

impl<'a> SelectedJournalSamples<'a> {
    pub fn new(
        samples: &'a [Sample],
        ticks: RangeInclusive<u64>,
        confirmed_journal: &'a [Range<u64>],
    ) -> Self {
        Self {
            samples,
            ticks: Some(ticks),
            confirmed_journal,
            sorted: samples.is_sorted_by_key(|sample| sample.tick),
        }
    }

    pub fn from_selection(
        samples: &'a [Sample],
        origin: u64,
        window: &Selection,
        confirmed_journal: &'a [Range<u64>],
    ) -> Self {
        let from = absolute_selection_tick(origin, window.t_from, f64::ceil).max(0);
        let to = absolute_selection_tick(origin, window.t_to, f64::floor).min(i128::from(u64::MAX));
        Self {
            samples,
            ticks: (window.t_from.is_finite() && window.t_to.is_finite() && from <= to)
                .then(|| from as u64..=to as u64),
            confirmed_journal,
            sorted: samples.is_sorted_by_key(|sample| sample.tick),
        }
    }

    fn counts(&self, ticks: &RangeInclusive<u64>) -> (usize, usize) {
        self.count_ticks(self.samples, ticks, self.sorted, |sample| sample.tick)
    }

    fn count_ticks<T>(
        &self,
        values: &[T],
        ticks: &RangeInclusive<u64>,
        sorted: bool,
        tick: impl Fn(&T) -> u64,
    ) -> (usize, usize) {
        if ticks.is_empty() {
            return (0, 0);
        }
        let first = *ticks.start();
        let last = *ticks.end();
        let confirmed =
            &self.confirmed_journal[self.confirmed_journal.partition_point(|span| span.end <= first)..];
        let (total, inside) = if sorted {
            // Выделение включает оба края. У диапазонов журнала правый край исключён.
            let from = values.partition_point(|value| tick(value) < first);
            let to = values.partition_point(|value| tick(value) <= last);
            let selected = &values[from..to];
            let inside = confirmed
                .iter()
                .take_while(|span| span.start <= last)
                .map(|span| {
                    let from = selected.partition_point(|value| tick(value) < span.start);
                    let to = selected.partition_point(|value| tick(value) < span.end);
                    to - from
                })
                .sum();
            (selected.len(), inside)
        } else {
            let mut total = 0;
            let mut inside = 0;
            for tick in values.iter().map(tick).filter(|tick| ticks.contains(tick)) {
                total += 1;
                let next = confirmed.partition_point(|span| span.end <= tick);
                inside += usize::from(confirmed.get(next).is_some_and(|span| span.contains(&tick)));
            }
            (total, inside)
        };
        (inside, total - inside)
    }

    pub fn label(&self) -> String {
        let (inside, outside) = self.ticks.as_ref().map_or((0, 0), |ticks| self.counts(ticks));
        format!("Сэмплы в выделении · с подтверждённым журналом {inside} · вне покрытия {outside}")
    }

    pub fn keyphasor_label(&self, ticks: &[u64]) -> String {
        let (inside, outside) = self.ticks.as_ref().map_or((0, 0), |window| {
            let marks = keyphasor_ticks(self.samples, ticks);
            self.count_ticks(&marks, window, marks.is_sorted(), |&tick| tick)
        });
        format!("Метки оборота в выделении · с подтверждённым журналом {inside} · вне покрытия {outside}")
    }
}

/// Дополнение упорядоченных непересекающихся диапазонов `CaptureSummary::confirmed_journal`.
/// `position` переводит абсолютные тики в систему координат окна, сохраняя порядок.
fn unconfirmed_journal_ranges<T: Copy + PartialOrd>(
    ticks: Range<T>,
    confirmed_journal: &[Range<u64>],
    position: impl Fn(u64) -> T + Copy,
) -> impl Iterator<Item = Range<T>> {
    let (first, last) = (ticks.start, ticks.end);
    let from = confirmed_journal.partition_point(|span| position(span.end) <= first);
    let spans = &confirmed_journal[from..];
    let to = spans.partition_point(|span| position(span.start) < last);
    let confirmed_journal = &spans[..to];
    let starts = std::iter::once(first).chain(confirmed_journal.iter().map(move |span| position(span.end)));
    let ends = confirmed_journal
        .iter()
        .map(move |span| position(span.start))
        .chain([last]);
    // Если подтверждённый диапазон пересекает край окна, соответствующая дыра пуста.
    starts
        .zip(ends)
        .map(|(start, end)| start..end)
        .filter(|span| !span.is_empty())
}

/// В старой записи без журнала подтверждённых диапазонов нет.
pub fn unconfirmed_journal_duration_label(samples: &[Sample], confirmed_journal: &[Range<u64>]) -> String {
    let ticks = sample_duration_range(samples);
    let unconfirmed = IntervalTicks(
        unconfirmed_journal_ranges(ticks, confirmed_journal, std::convert::identity)
            .map(|span| span.end - span.start)
            .sum(),
    );
    format!("Время без подтверждённого покрытия журнала · {unconfirmed}")
}

pub fn longest_unconfirmed_journal_range_label(
    samples: &[Sample],
    confirmed_journal: &[Range<u64>],
) -> String {
    longest_unconfirmed_journal_label_in(sample_duration_range(samples), confirmed_journal, "")
}

const LONGEST_UNCONFIRMED_JOURNAL: &str = "Самый длинный интервал без подтверждённого покрытия журнала";

fn longest_unconfirmed_journal_label_in(
    ticks: Range<u64>,
    confirmed_journal: &[Range<u64>],
    scope: &str,
) -> String {
    match unconfirmed_journal_ranges(ticks, confirmed_journal, std::convert::identity)
        .max_by_key(|span| (span.end - span.start, Reverse(span.start)))
    {
        Some(span) => {
            format!(
                "{LONGEST_UNCONFIRMED_JOURNAL}{scope} · тики {}–{} · {}",
                span.start,
                span.end,
                IntervalTicks(span.end - span.start),
            )
        }
        None => format!("{LONGEST_UNCONFIRMED_JOURNAL}{scope} · {}", IntervalTicks(0)),
    }
}

pub struct SelectedJournalGapSummary {
    origin:  u64,
    longest: Option<Range<f64>>,
}

impl SelectedJournalGapSummary {
    /// Границы выделения заданы в тиках относительно `origin` и могут быть дробными.
    pub fn new(origin: u64, window: Range<f64>, confirmed_journal: &[Range<u64>]) -> Self {
        let duration = window.end - window.start;
        let longest = (duration.is_finite() && duration > 0.0)
            .then(|| {
                unconfirmed_journal_ranges(window, confirmed_journal, |tick| relative_tick(origin, tick))
                    .max_by(compare_selected_spans)
            })
            .flatten();
        Self { origin, longest }
    }

    pub fn times(&self) -> Option<Range<f64>> {
        let span = self.longest.as_ref()?;
        Some(span.start / SYSTIMER_HZ..span.end / SYSTIMER_HZ)
    }
}

impl std::fmt::Display for SelectedJournalGapSummary {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{LONGEST_UNCONFIRMED_JOURNAL} в выделении")?;
        let Some(span) = &self.longest else {
            return write!(f, " · {}", IntervalTicks(0));
        };
        write!(f, " · {}", selected_tick_span_label(self.origin, span))
    }
}

pub struct SelectedPauses {
    pub totals:  Vec<String>,
    pub longest: Option<SelectedPause>,
}

pub struct SelectedPause {
    origin: u64,
    ticks:  Range<f64>,
    reason: CapturePause,
}

const LONGEST_SELECTED_PAUSE: &str = "Самая длинная пауза с подтверждённым концом в выделении";
pub const NO_SELECTED_CONFIRMED_PAUSE: &str = "В выделении нет пауз с подтверждённым концом";

impl SelectedPause {
    pub fn times(&self) -> Range<f64> {
        self.ticks.start / SYSTIMER_HZ..self.ticks.end / SYSTIMER_HZ
    }
}

impl fmt::Display for SelectedPause {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "{LONGEST_SELECTED_PAUSE} · {}{} · {}",
            pause_stage(self.reason),
            capture_pause_label(self.reason),
            selected_tick_span_label(self.origin, &self.ticks),
        )
    }
}

pub const VERIFIED_DURATION: &str = "Длительность подтверждённых участков";
pub const UNKNOWN_VERIFIED_COUNTS: &str = "Число сэмплов в подтверждённых участках и вне их неизвестно";
pub const VERIFIED_RANGES_TITLE: &str = "Непрерывные подтверждённые участки";
pub const UNKNOWN_EPOCH_KEYPHASOR_COUNTS: &str = "Число меток оборота по эпохам и между ними неизвестно";

pub const NO_KEYPHASOR_INTERVAL: &str = "Пар соседних меток оборота в эпохе нет";

pub struct EpochKeyphasorStats {
    within:  HashMap<*const RangeInclusive<u64>, PeriodKeyphasorStats>,
    between: usize,
}

impl EpochKeyphasorStats {
    pub fn between_label(&self) -> String {
        format!("Принято меток оборота вне границ сэмплов эпох · {}", self.between)
    }
}

struct PeriodKeyphasorStats {
    count:            usize,
    longest_interval: Option<KeyphasorInterval>,
}

pub struct KeyphasorInterval {
    pub ticks: RangeInclusive<u64>,
}

impl KeyphasorInterval {
    pub fn duration_seconds(&self) -> f64 {
        (self.ticks.end() - self.ticks.start()) as f64 / SYSTIMER_HZ
    }
}

impl fmt::Display for KeyphasorInterval {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let (from, to) = (self.ticks.start(), self.ticks.end());
        write!(
            f,
            "Максимальный интервал между метками оборота · тики {from}–{to} · {}",
            IntervalTicks(to - from),
        )
    }
}

pub struct VerifiedRanges {
    pub rows: Vec<VerifiedRangeRow>,
    duration_ticks: u64,
    recording_duration_ticks: u64,
    inside: usize,
    outside: usize,
}

impl VerifiedRanges {
    pub fn duration_label(&self) -> String {
        verified_duration_label(self.duration_ticks, self.recording_duration_ticks, "записи")
    }

    pub fn sample_counts_label(&self) -> String {
        verified_sample_counts_label(self.inside, self.outside)
    }
}

fn verified_sample_counts_label(inside: usize, outside: usize) -> String {
    format!("Сэмплы в подтверждённых участках · {inside} · вне участков · {outside}")
}

fn verified_duration_label(duration_ticks: u64, total_ticks: u64, scope: &str) -> String {
    let fraction = if total_ticks == 0 {
        format!("доля времени {scope} неопределённа")
    } else {
        let percent = 100.0 * duration_ticks as f64 / total_ticks as f64;
        format!("{percent:.2} % времени {scope}")
    };
    format!(
        "{VERIFIED_DURATION} · {:.6} с · {fraction}",
        duration_ticks as f64 / SYSTIMER_HZ
    )
}

pub struct VerifiedRangeRow {
    pub window:          Selection,
    pub range:           VerifiedCaptureRange,
    pub keyphasor_count: usize,
}

impl VerifiedRangeRow {
    pub fn longest_label(&self) -> String {
        let (from, to) = (self.range.ticks.start(), self.range.ticks.end());
        format!(
            "Самый длинный подтверждённый участок · тики {from}–{to} · {}",
            IntervalTicks(to - from)
        )
    }

    pub fn start_label(&self) -> String {
        use std::fmt::Write as _;

        let mut label = String::from("Начало участка");
        for reason in &self.range.start_reasons {
            write!(label, " · {reason}").unwrap();
        }
        label
    }

    pub fn end_label(&self) -> String {
        format!("Конец участка · {}", self.range.end_reason)
    }
}

impl fmt::Display for VerifiedRangeRow {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let range = &self.range;
        write!(
            f,
            "{:.6}–{:.6} с · тики сэмплов {}–{} · PGA ×{} · номинал {} Гц · ",
            self.window.t_from,
            self.window.t_to,
            range.ticks.start(),
            range.ticks.end(),
            range.pga,
            range.sample_rate,
        )?;
        match range.actual_sample_rate() {
            Some(rate) => write!(f, "фактически {rate} Гц")?,
            None => f.write_str("фактическая частота неизвестна")?,
        }
        write!(f, " · меток оборота {}", self.keyphasor_count)
    }
}

pub struct FrameGaps<'a> {
    pub gaps:  &'a [ReceivedFrameGap],
    pub total: u128,
    within:    BTreeMap<u32, u128>,
    outside:   u128,
}

impl FrameGaps<'_> {
    pub fn epoch_labels(&self) -> impl Iterator<Item = String> {
        self.within
            .iter()
            .filter(|&(_, &count)| count != 0)
            .map(|(epoch, count)| format!("Пропуски кадров TCP · эпоха {epoch} · {count}"))
            .chain(
                (self.outside != 0)
                    .then(|| format!("Пропуски кадров TCP без привязки к эпохе · {}", self.outside)),
            )
    }
}

pub const UNKNOWN_FRAME_GAPS: &str = "Число пропущенных кадров данных неизвестно";
pub const UNKNOWN_SELECTED_FRAME_GAPS: &str = "Пропущено кадров TCP в выделении · неизвестно";
pub const SAMPLE_GAPS_TITLE: &str = "Разрывы между сэмплами";

#[derive(Default)]
pub struct SelectedFrameGaps {
    total:           u128,
    crossing_bounds: u128,
}

impl fmt::Display for SelectedFrameGaps {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "Пропущено кадров TCP в выделении · {} · через края (полные счётчики) {}",
            self.total, self.crossing_bounds
        )
    }
}

#[derive(Debug, Clone, Copy)]
struct IntervalTicks(u64);

impl fmt::Display for IntervalTicks {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} тиков ({:.9} с)", self.0, self.0 as f64 / SYSTIMER_HZ)
    }
}

#[derive(Debug, Clone, Copy)]
pub struct SampleIntervalStats {
    p99:       IntervalTicks,
    bounds:    [u64; 2],
    min_ticks: [u64; 2],
    max_ticks: [u64; 2],
    samples:   SampleCount,
}

impl SampleIntervalStats {
    /// В старой записи без журнала последовательность тиков может быть нарушена.
    pub(crate) fn measure(mut ticks: impl Iterator<Item = u64>) -> Option<Self> {
        let first = ticks.next()?;
        let mut last = ticks.next().filter(|&tick| tick > first)?;
        let mut min_ticks = [first, last];
        let mut max_ticks = min_ticks;
        let mut intervals = Vec::with_capacity(ticks.size_hint().0 + 1);
        intervals.push(last - first);
        for tick in ticks {
            let interval = tick.checked_sub(last).filter(|&delta| delta > 0)?;
            if interval < min_ticks[1] - min_ticks[0] {
                min_ticks = [last, tick];
            }
            if interval >= max_ticks[1] - max_ticks[0] {
                max_ticks = [last, tick];
            }
            intervals.push(interval);
            last = tick;
        }
        let samples = SampleCount(intervals.len() + 1);
        // Ранг p99 равен ceil(0,99·n). Выбираем элемент без полной сортировки.
        let index = intervals.len() - intervals.len() / 100 - 1;
        let (_, &mut p99, _) = intervals.select_nth_unstable(index);
        Some(Self {
            p99: IntervalTicks(p99),
            bounds: [first, last],
            min_ticks,
            max_ticks,
            samples,
        })
    }

    pub(crate) fn actual_sample_rate(&self) -> Hertz {
        let [first, last] = self.bounds;
        sample_rate_from_ticks(first, last, self.samples.0).expect("есть хотя бы один положительный интервал")
    }

    pub fn shortest_interval(&self) -> ShortestSampleInterval {
        let [from, to] = self.min_ticks;
        ShortestSampleInterval { ticks: from..=to }
    }

    pub fn longest_interval(&self) -> RangeInclusive<u64> {
        let [from, to] = self.max_ticks;
        from..=to
    }
}

impl fmt::Display for SampleIntervalStats {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let [from, to] = self.max_ticks;
        if f.alternate() {
            let [min_from, min_to] = self.min_ticks;
            return write!(
                f,
                "Интервалы · мин. {} · p99 {} · макс. {} тиков",
                min_to - min_from,
                self.p99.0,
                to - from
            );
        }
        write!(
            f,
            "интервалы между сэмплами · p99 {} · максимум {}",
            self.p99,
            IntervalTicks(to - from),
        )
    }
}

pub struct ShortestSampleInterval {
    pub ticks: RangeInclusive<u64>,
}

impl ShortestSampleInterval {
    pub fn duration_seconds(&self) -> f64 {
        (self.ticks.end() - self.ticks.start()) as f64 / SYSTIMER_HZ
    }
}

impl fmt::Display for ShortestSampleInterval {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let (from, to) = (self.ticks.start(), self.ticks.end());
        write!(
            f,
            "Минимальный интервал между сэмплами · тики {from}–{to} · {}",
            IntervalTicks(to - from),
        )
    }
}

pub struct SampleGapRow {
    pub ticks: RangeInclusive<u64>,
    pub times: Range<f64>,
}

impl fmt::Display for SampleGapRow {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let duration = (self.ticks.end() - self.ticks.start()) as f64 / SYSTIMER_HZ;
        write!(
            f,
            "тики соседних сэмплов {}–{} · {:.9}–{:.9} с от начала записи · длительность {duration:.9} с",
            self.ticks.start(),
            self.ticks.end(),
            self.times.start,
            self.times.end,
        )
    }
}

pub const JOURNAL_TIMELINE_TITLE: &str = "Хронология журнала захвата (секунды от начала записи)";
pub const UNKNOWN_SELECTED_PAUSE_TOTALS: &str = "Паузы захвата в выделении · журнал захвата отсутствует";

pub struct JournalEntry {
    ticks:             Range<u64>,
    issue:             CaptureIssue,
    recording_start:   u64,
    clipped:           bool,
    pause_end_unknown: Option<UnknownPauseEnd>,
}

impl JournalEntry {
    pub fn pause_totals(timeline: &[Self]) -> Vec<PauseTotal> {
        Self::pause_totals_by(timeline, |ticks, _, _| Some(ticks.end - ticks.start))
    }

    fn pause_totals_by<D: Default + AddAssign>(
        timeline: &[Self],
        mut duration_in_scope: impl FnMut(&Range<u64>, CapturePause, bool) -> Option<D>,
    ) -> Vec<PauseTotal<D>> {
        let mut totals: Vec<PauseTotal<D>> = Vec::new();
        for entry in timeline {
            let CaptureIssue::Transition {
                state: CaptureState::Paused(reason),
                ..
            } = entry.issue
            else {
                continue;
            };
            let unknown_end = entry.pause_end_unknown.is_some();
            let Some(duration) = duration_in_scope(&entry.ticks, reason, unknown_end) else {
                continue;
            };
            // Причин немного. Сохраняем порядок их первого появления в журнале.
            let index = totals
                .iter()
                .position(|row| row.reason == reason)
                .unwrap_or_else(|| {
                    let index = totals.len();
                    totals.push(PauseTotal {
                        reason,
                        known_duration: D::default(),
                        unknown_ends: 0,
                    });
                    index
                });
            let total = &mut totals[index];
            if unknown_end {
                total.unknown_ends += 1;
            } else {
                total.known_duration += duration;
            }
        }
        totals
    }

    pub fn times(&self) -> Range<f64> {
        let seconds = |tick| (tick - self.recording_start) as f64 / SYSTIMER_HZ;
        seconds(self.ticks.start)..seconds(self.ticks.end)
    }

    fn write_issue(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match &self.issue {
            issue @ CaptureIssue::Transition {
                state: CaptureState::Paused(reason),
                ..
            } => write!(f, "{}{issue}", pause_stage(*reason)),
            issue @ CaptureIssue::JournalGap(gap) => {
                write!(f, "{issue} · пропущено переходов {}", gap.omitted_transitions)
            }
            issue => write!(f, "{issue}"),
        }
    }
}

fn pause_stage(reason: CapturePause) -> &'static str {
    match reason {
        CapturePause::Recovering(_) => "Восстановление · ",
        CapturePause::Stopped(_) => "Остановка · ",
        _ => "",
    }
}

pub struct PauseTotal<D = u64> {
    reason:         CapturePause,
    known_duration: D,
    unknown_ends:   usize,
}

impl<D> PauseTotal<D> {
    fn details(&self, duration: impl fmt::Display) -> String {
        format!(
            "{}{} · известная длительность {} · с неизвестным концом {}",
            pause_stage(self.reason),
            capture_pause_label(self.reason),
            duration,
            self.unknown_ends,
        )
    }
}

impl fmt::Display for PauseTotal {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "Паузы захвата · {}",
            self.details(IntervalTicks(self.known_duration))
        )
    }
}

impl fmt::Display for JournalEntry {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let times = self.times();
        if let CaptureIssue::Transition {
            tick,
            state: CaptureState::Armed { epoch, .. },
        } = &self.issue
        {
            return write!(
                f,
                "{:.9} с · Допуск DRDY · эпоха {} · тик {tick}",
                times.start, epoch.0
            );
        }
        let (from, to) = (self.ticks.start, self.ticks.end);
        write!(f, "тики {from}–{to} · {:.9}–{:.9} с · ", times.start, times.end)?;
        self.write_issue(f)?;
        if let Some(unknown_end) = self.pause_end_unknown {
            let reason = match unknown_end {
                UnknownPauseEnd::OmittedTransitions => "пропущены переходы журнала",
                UnknownPauseEnd::UnconfirmedTail => "не подтверждён край журнала",
            };
            return write!(f, " · конец паузы неизвестен ({reason})");
        }
        let duration = to - from;
        let label = if self.clipped
            && matches!(
                self.issue,
                CaptureIssue::Transition {
                    state: CaptureState::Paused(_),
                    ..
                }
            ) {
            "длительность видимой части"
        } else {
            "длительность"
        };
        write!(
            f,
            " · {label} {duration} тиков ({:.9} с)",
            duration as f64 / SYSTIMER_HZ
        )
    }
}

/// Видимые границы события на шкале от первого до последнего сэмпла.
/// Пустой диапазон перехода отображается точкой, включая оба края записи.
pub fn clip_capture_ticks(cut: &Range<u64>, recording: &RangeInclusive<u64>) -> Option<Range<u64>> {
    let (start, end) = (*recording.start(), *recording.end());
    let from = cut.start.max(start);
    let to = cut.end.min(end);
    (from <= to && (cut.start >= start || cut.end > start)).then_some(from..to)
}

pub struct FirstSampleDelay {
    pub ticks: RangeInclusive<u64>,
}

impl FirstSampleDelay {
    fn duration(&self) -> IntervalTicks {
        IntervalTicks(self.ticks.end() - self.ticks.start())
    }
}

impl fmt::Display for FirstSampleDelay {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let (from, to) = (self.ticks.start(), self.ticks.end());
        write!(
            f,
            "Допуск DRDY → первый сэмпл · тики {from}–{to} · {}",
            self.duration()
        )
    }
}

pub struct Period<'a> {
    epoch:             Option<CaptureEpoch>,
    sample_rate:       SampleRateHz,
    pga:               u8,
    armed_at:          Option<u64>,
    sample_ticks:      Option<&'a RangeInclusive<u64>>,
    sample_span:       Option<Range<u64>>,
    sample_bounds:     Option<[u64; 2]>,
    sample_count:      usize,
    saturation:        [Saturation; 2],
    settings_conflict: Option<CaptureIssue>,
}

impl Period<'_> {
    fn verified_rows<'a>(&self, verified: &'a VerifiedRanges) -> &'a [VerifiedRangeRow] {
        // Участки уже разделены по тем же нормализованным границам, что и эпохи.
        let Some(span) = &self.sample_span else {
            return &[];
        };
        let before = |tick| {
            verified
                .rows
                .partition_point(|row| *row.range.ticks.start() < tick)
        };
        &verified.rows[before(span.start)..before(span.end)]
    }

    pub fn longest_verified_range<'a>(&self, verified: &'a VerifiedRanges) -> Option<&'a VerifiedRangeRow> {
        self.verified_rows(verified).iter().max_by_key(|row| {
            let (from, to) = (row.range.ticks.start(), row.range.ticks.end());
            (to - from, Reverse(*from))
        })
    }

    pub fn first_sample_delay(&self) -> Option<FirstSampleDelay> {
        let [first, _] = self.sample_bounds?;
        let armed = self.armed_at?;
        (armed <= first).then_some(FirstSampleDelay { ticks: armed..=first })
    }

    pub fn journal_coverage_label(&self, confirmed_journal: &[Range<u64>]) -> String {
        const TITLE: &str = "Подтверждённое покрытие журнала";
        let Some([first, last]) = self.sample_bounds.filter(|[first, last]| first < last) else {
            return format!("{TITLE} · доля времени эпохи неопределённа");
        };
        let duration = (last - first) as f64;
        let covered = confirmed_journal_duration(first, 0.0..duration, confirmed_journal);
        let percent = 100.0 * covered / duration;
        format!("{TITLE} · {percent:.2} % времени эпохи")
    }

    pub fn selected_journal_coverage_label(
        &self,
        origin: u64,
        window: &Range<f64>,
        confirmed_journal: &[Range<u64>],
    ) -> Option<String> {
        let [first, last] = self.sample_bounds?;
        if !window.start.is_finite() || !window.end.is_finite() {
            return None;
        }
        // Как в сводке всей эпохи, длительность ограничена её крайними сэмплами.
        let from = window.start.max(relative_tick(origin, first));
        let to = window.end.min(relative_tick(origin, last));
        if from >= to {
            return None;
        }
        let covered = confirmed_journal_duration(origin, from..to, confirmed_journal);
        let seconds = covered / SYSTIMER_HZ;
        let percent = 100.0 * covered / (to - from);
        let epoch = self.epoch_label();
        Some(format!(
            "Подтверждённое покрытие журнала в выделении по эпохе · {epoch} · тики {}–{} · {seconds:.9} с · {percent:.2} % части эпохи",
            format_tick(origin, from),
            format_tick(origin, to),
        ))
    }

    fn epoch_label(&self) -> String {
        self.epoch
            .map_or_else(|| "эпоха неизвестна".into(), |epoch| format!("эпоха {}", epoch.0))
    }

    pub fn selected_journal_sample_counts_label(
        &self,
        selected: &SelectedJournalSamples<'_>,
    ) -> Option<String> {
        let [first, last] = self.sample_bounds?;
        let window = selected.ticks.as_ref()?;
        let ticks = first.max(*window.start())..=last.min(*window.end());
        let (inside, outside) = selected.counts(&ticks);
        (inside + outside > 0).then(|| {
            format!(
                "Сэмплы в выделении по эпохе · {} · с подтверждённым журналом {inside} · вне покрытия {outside}",
                self.epoch_label()
            )
        })
    }

    pub fn longest_unconfirmed_journal_label(&self, confirmed_journal: &[Range<u64>]) -> String {
        let Some([first, last]) = self.sample_bounds else {
            return format!("{LONGEST_UNCONFIRMED_JOURNAL} в эпохе · нет принятых сэмплов");
        };
        longest_unconfirmed_journal_label_in(first..last, confirmed_journal, " в эпохе")
    }

    pub fn first_saturated_tick(&self, channel: Channel) -> Option<u64> {
        match channel {
            Channel::Ch0 => self.saturation[0].first_tick,
            Channel::Ch1 => self.saturation[1].first_tick,
        }
    }

    pub fn journal_losses<'a>(&self, losses: &'a EpochLosses) -> Option<&'a [LossCount; 5]> {
        self.sample_ticks
            .and_then(|ticks| losses.within.get(&std::ptr::from_ref(ticks)))
    }

    fn keyphasor_stats<'a>(&self, marks: &'a EpochKeyphasorStats) -> Option<&'a PeriodKeyphasorStats> {
        self.sample_ticks
            .and_then(|ticks| marks.within.get(&std::ptr::from_ref(ticks)))
    }

    pub fn longest_keyphasor_interval<'a>(
        &self,
        marks: &'a EpochKeyphasorStats,
    ) -> Option<&'a KeyphasorInterval> {
        self.keyphasor_stats(marks)?.longest_interval.as_ref()
    }

    pub fn label_with_keyphasor_count(&self, marks: &EpochKeyphasorStats) -> String {
        let count = self.keyphasor_stats(marks).map_or(0, |stats| stats.count);
        format!("{self} · принято меток оборота {count}")
    }

    pub fn label_with_interval_stats(
        &self,
        intervals: Option<SampleIntervalStats>,
        marks: &EpochKeyphasorStats,
        verified: Option<&VerifiedRanges>,
    ) -> String {
        use std::fmt::Write as _;

        let mut label = self.label_with_keyphasor_count(marks);
        if let Some(conflict) = &self.settings_conflict {
            write!(label, " · {conflict}").unwrap();
        }
        let (duration, counts, rate) = verified.map_or_else(
            || {
                (
                    format!("{VERIFIED_DURATION} неизвестна"),
                    UNKNOWN_VERIFIED_COUNTS.to_owned(),
                    None,
                )
            },
            |verified| {
                let rows = self.verified_rows(verified);
                let inside = rows.iter().map(|row| row.range.sample_count).sum::<usize>();
                let duration_ticks = rows
                    .iter()
                    .map(|row| row.range.ticks.end() - row.range.ticks.start())
                    .sum();
                let epoch_ticks = intervals.map_or(0, |stats| stats.bounds[1] - stats.bounds[0]);
                // В каждом участке на один интервал меньше, чем сэмплов.
                (
                    verified_duration_label(duration_ticks, epoch_ticks, "эпохи"),
                    verified_sample_counts_label(inside, self.sample_count - inside),
                    sample_rate_from_intervals(inside - rows.len(), duration_ticks),
                )
            },
        );
        let rate = rate.map_or_else(|| "неизвестна".to_owned(), |rate| format!("{rate} Гц"));
        write!(
            label,
            " · {duration} · {counts} · фактическая частота по подтверждённым участкам {rate}"
        )
        .unwrap();
        match intervals {
            Some(stats) => format!("{label} · {stats}"),
            None => format!("{label} · интервалы между сэмплами не измерены"),
        }
    }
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
        if let Some(delay) = self.first_sample_delay() {
            write!(f, " · до первого сэмпла {}", delay.duration())?;
        } else {
            f.write_str(" · интервал до первого сэмпла неизвестен")?;
        }
        let [ch0, ch1] = self.saturation.map(|channel| channel.count);
        write!(
            f,
            " · принято сэмплов {} · предельные коды ADS1256 · ch0 {ch0} · ch1 {ch1}",
            self.sample_count
        )
    }
}

#[derive(Clone, Copy, Default)]
struct Saturation {
    count:      usize,
    first_tick: Option<u64>,
}

fn period_sample_stats<'a>(
    samples: impl Iterator<Item = &'a Sample>,
) -> (Option<[u64; 2]>, usize, [Saturation; 2]) {
    let mut bounds = None;
    let mut count = 0;
    let mut channels = [Saturation::default(); 2];
    for sample in samples {
        let [first, last] = bounds.unwrap_or([sample.tick; 2]);
        bounds = Some([first.min(sample.tick), last.max(sample.tick)]);
        count += 1;
        for (channel, value) in channels.iter_mut().zip([sample.ch0, sample.ch1]) {
            if is_ads1256_saturated(value) {
                channel.count += 1;
                channel.first_tick = Some(
                    channel
                        .first_tick
                        .map_or(sample.tick, |tick| tick.min(sample.tick)),
                );
            }
        }
    }
    (bounds, count, channels)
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
                    sample_span: None,
                    sample_bounds: None,
                    sample_count: 0,
                    saturation: [Saturation::default(); 2],
                    settings_conflict: None,
                },
            );
        }
    }
    let sorted = samples.is_sorted_by_key(|sample| sample.tick);
    // Используем те же диапазоны, что для меток, интервалов и подтверждённых участков.
    // Пересечение границ в метаданных не ведёт к двойному подсчёту.
    let spans: HashMap<_, _> = period_spans(&capture.periods)
        .map(|(period, ticks)| {
            let stats = if sorted {
                period_sample_stats(samples_in_ticks(samples, &ticks).iter())
            } else {
                period_sample_stats(samples.iter().filter(|sample| ticks.contains(&sample.tick)))
            };
            (std::ptr::from_ref(&period.ticks), (ticks, stats))
        })
        .collect();
    let conflicts = epoch_settings_conflicts(capture);
    let mut periods: Vec<_> = capture
        .periods
        .iter()
        .map(|period| {
            let start = period.epoch.and_then(|epoch| armed.remove(&epoch.0));
            let span = spans.get(&std::ptr::from_ref(&period.ticks));
            let (sample_bounds, sample_count, saturation) = span.map(|(_, stats)| *stats).unwrap_or_default();
            Period {
                epoch: period.epoch,
                sample_rate: period.sample_rate,
                pga: period.pga,
                armed_at: start.and_then(|entry| entry.armed_at),
                sample_ticks: Some(&period.ticks),
                sample_span: span.map(|(ticks, _)| ticks.clone()),
                sample_bounds,
                sample_count,
                saturation,
                settings_conflict: period.epoch.and_then(|epoch| conflicts.get(&epoch.0).cloned()),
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

pub fn unconfirmed_journal_edges(
    recording: &Range<u64>,
    confirmed: &Range<u64>,
) -> impl Iterator<Item = Range<u64>> + use<> {
    [recording.start..confirmed.start, confirmed.end..recording.end]
        .into_iter()
        .filter(|edge| !edge.is_empty())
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
pub const SELECTED_LOSSES_TITLE: &str = "Потери, учтённые журналом в выделении";
pub const SELECTED_LOSS_BOUNDARY_NOTE: &str =
    "В скобках указаны полные счётчики интервалов через границы выделения. Их вклад в выделении неизвестен.";
pub const UNKNOWN_SELECTED_LOSSES: &str = "Число потерь в выделении неизвестно";
pub const UNKNOWN_OMITTED_JOURNAL_TRANSITIONS: &str = "Пропущено переходов журнала · число неизвестно";
pub const UNKNOWN_SELECTED_OMITTED_JOURNAL_TRANSITIONS: &str =
    "Пропущено переходов журнала в выделении · число неизвестно";

pub struct EpochLosses {
    within:      HashMap<*const RangeInclusive<u64>, [LossCount; 5]>,
    pub outside: [LossCount; 5],
}

pub struct LossCount {
    reason:              &'static str,
    total:               u128,
    /// Счётчик за весь интервал, долю внутри рассматриваемых границ восстановить нельзя.
    pub crossing_bounds: u128,
}

impl LossCount {
    pub fn is_reported(&self) -> bool {
        self.total != 0 || self.crossing_bounds != 0
    }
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

pub fn loss_details(losses: &[LossCount; 5]) -> Option<String> {
    let details = losses
        .iter()
        .filter(|loss| loss.is_reported())
        .map(ToString::to_string)
        .collect::<Vec<_>>()
        .join(", ");
    (!details.is_empty()).then_some(details)
}

fn empty_loss_counts() -> [LossCount; 5] {
    [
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
    })
}

fn loss_events(events: &[CaptureEvent]) -> impl Iterator<Item = (RangeInclusive<u64>, CaptureLosses)> {
    events.iter().filter_map(|event| {
        match *event {
            CaptureEvent::Loss(loss) => {
                let mut counts = CaptureLosses::default();
                counts.record(loss.kind, loss.count);
                Some((loss.first_tick..=loss.last_tick, counts))
            }
            CaptureEvent::JournalGap(gap) => Some((gap.first_tick..=gap.last_tick, gap.losses)),
            CaptureEvent::Transition { .. } => None,
        }
    })
}

fn overlaps_event(span: &Range<u64>, event: &RangeInclusive<u64>) -> bool {
    *event.end() >= span.start && *event.start() < span.end
}

fn contains_event(span: &Range<u64>, event: &RangeInclusive<u64>) -> bool {
    span.contains(event.start()) && span.contains(event.end())
}

fn add_losses(counts: &mut [LossCount; 5], losses: CaptureLosses, within_bounds: bool) {
    let values = [
        losses.sample_queue,
        losses.keyphasor_queue,
        losses.sample_spi,
        losses.sample_untimed,
        losses.drdy_timeouts,
    ];
    for (count, value) in counts.iter_mut().zip(values) {
        if within_bounds {
            count.total += u128::from(value);
        } else {
            count.crossing_bounds += u128::from(value);
        }
    }
}

/// Для дробных границ `from` округлён вверх, а `to` вниз.
/// Даже если внутри окна нет целых тиков, его может пересекать интервал потерь.
fn count_losses(events: &[CaptureEvent], from: u64, to: u64) -> [LossCount; 5] {
    let mut counts = empty_loss_counts();
    for (event, losses) in loss_events(events) {
        let (start, end) = event.into_inner();
        if end >= from && start <= to {
            add_losses(&mut counts, losses, start >= from && end <= to);
        }
    }
    counts
}

/// Те же включённые границы и округление дробных тиков, что и при подсчёте потерь.
fn count_omitted_journal_transitions(events: &[CaptureEvent], from: u64, to: u64) -> (u128, u128) {
    let mut total = 0;
    let mut crossing_bounds = 0;
    for event in events {
        if let CaptureEvent::JournalGap(gap) = event
            && gap.first_tick <= gap.last_tick
            && gap.last_tick >= from
            && gap.first_tick <= to
        {
            let count = u128::from(gap.omitted_transitions);
            if gap.first_tick >= from && gap.last_tick <= to {
                total += count;
            } else {
                // Точные тики переходов потеряны. Известна только сумма за весь диапазон.
                crossing_bounds += count;
            }
        }
    }
    (total, crossing_bounds)
}
