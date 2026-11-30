use std::fmt;
use std::io::{
    self,
    Write,
};
use std::ops::RangeInclusive;

use vibro_receiver::capture_summary::{
    CaptureSummary,
    JOURNAL_TIMELINE_TITLE,
    JournalEntry,
    LOSS_BOUNDARY_NOTE,
    LossCount,
    NO_KEYPHASOR_INTERVAL,
    NO_SELECTED_CONFIRMED_PAUSE,
    SAMPLE_GAPS_TITLE,
    SELECTED_LOSS_BOUNDARY_NOTE,
    SELECTED_LOSSES_TITLE,
    SelectedJournalGapSummary,
    SelectedJournalSamples,
    UNKNOWN_EPOCH_KEYPHASOR_COUNTS,
    UNKNOWN_FRAME_GAPS,
    UNKNOWN_OMITTED_JOURNAL_TRANSITIONS,
    UNKNOWN_SELECTED_FRAME_GAPS,
    UNKNOWN_SELECTED_LOSSES,
    UNKNOWN_SELECTED_OMITTED_JOURNAL_TRANSITIONS,
    UNKNOWN_SELECTED_PAUSE_TOTALS,
    UNKNOWN_VERIFIED_COUNTS,
    VERIFIED_DURATION,
    VERIFIED_RANGES_TITLE,
    longest_unconfirmed_journal_range_label,
    loss_details,
    selected_journal_coverage_label,
    unconfirmed_journal_duration_label,
};
use vibro_receiver::recording_file::{
    Recording,
    SYSTIMER_HZ,
};
use vibro_receiver::run_estimate::capture::CaptureIssue;

pub(super) fn write_summary(
    out: &mut impl Write,
    rec: &Recording,
    window: Option<RangeInclusive<u64>>,
) -> io::Result<()> {
    writeln!(out, "  Принято сэмплов · {}", rec.samples.len())?;
    let summary = rec
        .capture
        .as_ref()
        .map(|capture| (capture, CaptureSummary::new(capture, &rec.samples)));
    let selected_ticks = window
        .as_ref()
        .map(|window| (*window.start(), 0.0..(window.end() - window.start()) as f64));
    let confirmed = summary
        .as_ref()
        .map_or(&[][..], |(_, summary)| summary.confirmed_journal.as_slice());
    let selected_samples = window
        .as_ref()
        .map(|ticks| SelectedJournalSamples::new(&rec.samples, ticks.clone(), confirmed));
    if let Some((origin, ticks)) = &selected_ticks {
        let label = selected_journal_coverage_label(*origin, ticks.clone(), confirmed);
        writeln!(out, "  {label}")?;
        let longest = SelectedJournalGapSummary::new(*origin, ticks.clone(), confirmed);
        writeln!(out, "  {longest}")?;
    }
    if let Some(samples) = &selected_samples {
        writeln!(out, "  {}", samples.label())?;
        writeln!(out, "  {}", samples.keyphasor_label(&rec.kp_ticks))?;
    }
    if let Some((origin, ticks)) = &selected_ticks {
        if let Some(pauses) = summary
            .as_ref()
            .and_then(|(_, summary)| summary.selected_pauses(*origin, ticks.clone()))
        {
            for row in pauses.totals {
                writeln!(out, "  {row}")?;
            }
            match pauses.longest {
                Some(pause) => writeln!(out, "  {pause}")?,
                None => writeln!(out, "  {NO_SELECTED_CONFIRMED_PAUSE}")?,
            }
        } else {
            writeln!(out, "  {UNKNOWN_SELECTED_PAUSE_TOTALS}")?;
        }
    }
    if let Some(window) = &window {
        let transitions = summary
            .as_ref()
            .and_then(|(_, summary)| summary.selected_omitted_journal_transitions_label(window));
        writeln!(
            out,
            "  {}",
            transitions
                .as_deref()
                .unwrap_or(UNKNOWN_SELECTED_OMITTED_JOURNAL_TRANSITIONS)
        )?;
        match summary
            .as_ref()
            .and_then(|(_, summary)| summary.selected_frame_gaps(window))
        {
            Some(frames) => writeln!(out, "  {frames}")?,
            None => writeln!(out, "  {UNKNOWN_SELECTED_FRAME_GAPS}")?,
        }
        match summary
            .as_ref()
            .and_then(|(_, summary)| summary.selected_losses(window))
        {
            Some(losses) => write_losses(out, &losses, SELECTED_LOSSES_TITLE, SELECTED_LOSS_BOUNDARY_NOTE)?,
            None => writeln!(out, "  {UNKNOWN_SELECTED_LOSSES}")?,
        }
    }
    let Some((capture, summary)) = &summary else {
        writeln!(
            out,
            "  Журнал захвата отсутствует · покрытие журнала неизвестно · число потерь неизвестно"
        )?;
        writeln!(out, "  {}", unconfirmed_journal_duration_label(&rec.samples, &[]))?;
        writeln!(
            out,
            "  {}",
            longest_unconfirmed_journal_range_label(&rec.samples, &[])
        )?;
        writeln!(out, "  {UNKNOWN_OMITTED_JOURNAL_TRANSITIONS}")?;
        writeln!(out, "  {UNKNOWN_FRAME_GAPS}")?;
        writeln!(out, "  {UNKNOWN_EPOCH_KEYPHASOR_COUNTS}")?;
        return write_unknown_ranges(out, "в записи нет журнала захвата");
    };
    writeln!(out, "  {}", summary.coverage_title())?;
    writeln!(
        out,
        "  {}",
        unconfirmed_journal_duration_label(&rec.samples, &summary.confirmed_journal)
    )?;
    writeln!(
        out,
        "  {}",
        longest_unconfirmed_journal_range_label(&rec.samples, &summary.confirmed_journal)
    )?;
    writeln!(out, "  {}", summary.omitted_journal_transitions_label())?;
    if !summary.confirmed_journal.is_empty() {
        writeln!(out, "  Подтверждённые тики журнала (верхняя граница исключена)")?;
        for span in &summary.confirmed_journal {
            writeln!(out, "    [{}, {})", span.start, span.end)?;
        }
    }
    let marks = summary.epoch_keyphasor_stats(&rec.kp_ticks);
    let epoch_losses = summary.losses_by_epoch();
    let verified = summary.verified_ranges(&rec.kp_ticks);
    let (periods, issue) = match summary.periods_with_interval_stats() {
        Ok(periods) => (periods, None),
        Err(issue) => {
            let periods = summary.periods().into_iter().map(|period| (period, None));
            (periods.collect(), Some(issue))
        }
    };
    for (period, intervals) in periods {
        let label = period.label_with_interval_stats(intervals, &marks, verified.as_ref().ok());
        if let Some(details) = epoch_losses
            .as_ref()
            .and_then(|losses| period.journal_losses(losses))
            .and_then(loss_details)
        {
            writeln!(out, "  {label} · потери по журналу · {details}")?;
        } else {
            writeln!(out, "  {label}")?;
        }
        writeln!(
            out,
            "    {}",
            period.journal_coverage_label(&summary.confirmed_journal)
        )?;
        if let Some((origin, ticks)) = &selected_ticks
            && let Some(label) =
                period.selected_journal_coverage_label(*origin, ticks, &summary.confirmed_journal)
        {
            writeln!(out, "    {label}")?;
        }
        if let Some(samples) = &selected_samples
            && let Some(label) = period.selected_journal_sample_counts_label(samples)
        {
            writeln!(out, "    {label}")?;
        }
        writeln!(
            out,
            "    {}",
            period.longest_unconfirmed_journal_label(&summary.confirmed_journal)
        )?;
        match period.longest_keyphasor_interval(&marks) {
            Some(interval) => writeln!(out, "    {interval}")?,
            None => writeln!(out, "    {NO_KEYPHASOR_INTERVAL}")?,
        }
        if let Some(intervals) = intervals {
            writeln!(out, "    {}", intervals.shortest_interval())?;
        }
        if let Ok(ranges) = &verified
            && let Some(range) = period.longest_verified_range(ranges)
        {
            writeln!(out, "    {}", range.longest_label())?;
        }
    }
    if let Some(issue) = issue {
        writeln!(out, "  Интервалы между сэмплами по эпохам неизвестны · {issue}")?;
    }
    writeln!(out, "  {}", marks.between_label())?;
    if let Some(losses) = summary.losses() {
        write_losses(
            out,
            &losses,
            "Потери, учтённые журналом в границах записи",
            LOSS_BOUNDARY_NOTE,
        )?;
    } else {
        writeln!(out, "  Число потерь неизвестно")?;
    }
    if let Some(details) = epoch_losses
        .as_ref()
        .and_then(|losses| loss_details(&losses.outside))
    {
        writeln!(out, "  Потери без привязки к эпохе · {details}")?;
    }
    if let Some(frames) = summary.frame_gaps() {
        writeln!(out, "  Пропущено кадров данных · {}", frames.total)?;
        for label in frames.epoch_labels() {
            writeln!(out, "    {label}")?;
        }
        for gap in frames.gaps {
            writeln!(out, "    {gap}")?;
        }
    } else {
        writeln!(out, "  {UNKNOWN_FRAME_GAPS}")?;
    }
    match summary.sample_gaps() {
        Ok(rows) => {
            writeln!(out, "  {SAMPLE_GAPS_TITLE} · {}", rows.len())?;
            for row in rows {
                writeln!(out, "    {row}")?;
            }
        }
        Err(issue) => writeln!(out, "  {SAMPLE_GAPS_TITLE} · неизвестны · {issue}")?,
    }
    match verified {
        Ok(ranges) => {
            writeln!(out, "  {}", ranges.duration_label())?;
            writeln!(out, "  {}", ranges.sample_counts_label())?;
            writeln!(out, "  {VERIFIED_RANGES_TITLE} · {}", ranges.rows.len())?;
            for row in ranges.rows {
                writeln!(out, "    {}", row.start_label())?;
                writeln!(out, "    {row} · сэмплов {}", row.range.sample_count)?;
                writeln!(out, "    {}", row.end_label())?;
            }
        }
        Err(issue) => write_unknown_ranges(out, issue)?,
    }
    if let (Some(first), Some(last)) = (rec.samples.first(), rec.samples.last()) {
        let seconds = |tick: u64| (i128::from(tick) - i128::from(first.tick)) as f64 / SYSTIMER_HZ;
        for edge in summary.unconfirmed_journal_edges() {
            writeln!(
                out,
                "  Покрытие журнала не подтверждено · тики [{}, {}) · {:.9}–{:.9} с от начала записи (верхняя граница исключена)",
                edge.start,
                edge.end,
                seconds(edge.start),
                seconds(edge.end),
            )?;
        }
        if capture.ended_by_disconnect {
            let issue = CaptureIssue::Disconnected {
                last_sample_tick: last.tick,
            };
            writeln!(out, "  {issue} ({:.9} с от начала записи)", seconds(last.tick))?;
        }
    } else if capture.ended_by_disconnect {
        writeln!(out, "  Запись прервана обрывом связи до первого сэмпла")?;
    }
    let timeline = summary.journal_timeline();
    for total in JournalEntry::pause_totals(&timeline) {
        writeln!(out, "  {total}")?;
    }
    writeln!(out, "  {JOURNAL_TIMELINE_TITLE}")?;
    if timeline.is_empty() {
        return writeln!(out, "    В границах записи нет событий журнала");
    }
    for entry in timeline {
        writeln!(out, "    {entry}")?;
    }
    Ok(())
}

fn write_losses(
    out: &mut impl Write,
    losses: &[LossCount],
    title: &str,
    boundary_note: &str,
) -> io::Result<()> {
    writeln!(out, "  {title}")?;
    if losses.iter().any(|loss| loss.crossing_bounds != 0) {
        writeln!(out, "  {boundary_note}")?;
    }
    for loss in losses {
        writeln!(out, "    {loss}")?;
    }
    Ok(())
}

fn write_unknown_ranges(out: &mut impl Write, reason: impl fmt::Display) -> io::Result<()> {
    writeln!(out, "  {VERIFIED_DURATION} неизвестна · {reason}")?;
    writeln!(out, "  {UNKNOWN_VERIFIED_COUNTS}")
}

#[cfg(test)]
#[path = "capture_tests.rs"]
mod tests;
