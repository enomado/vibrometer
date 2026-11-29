use std::fmt;
use std::io::{
    self,
    Write,
};

use vibro_protocol::CaptureState;
use vibro_receiver::capture_summary::{
    CaptureSummary,
    LOSS_BOUNDARY_NOTE,
    SAMPLE_GAPS_TITLE,
    UNKNOWN_FRAME_GAPS,
    UNKNOWN_VERIFIED_COUNTS,
    VERIFIED_DURATION,
    VERIFIED_RANGES_TITLE,
};
use vibro_receiver::recording_file::{
    Recording,
    SYSTIMER_HZ,
};
use vibro_receiver::run_estimate::capture::CaptureIssue;

pub(super) fn write_summary(out: &mut impl Write, rec: &Recording) -> io::Result<()> {
    writeln!(out, "  Принято сэмплов · {}", rec.samples.len())?;
    let Some(capture) = &rec.capture else {
        writeln!(
            out,
            "  Журнал захвата отсутствует · покрытие журнала неизвестно · число потерь неизвестно"
        )?;
        writeln!(out, "  {UNKNOWN_FRAME_GAPS}")?;
        return write_unknown_ranges(out, "в записи нет журнала захвата");
    };
    let summary = CaptureSummary::new(capture, &rec.samples);
    writeln!(out, "  {}", summary.coverage_title())?;
    if !summary.confirmed_journal.is_empty() {
        writeln!(out, "  Подтверждённые тики журнала (верхняя граница исключена)")?;
        for span in &summary.confirmed_journal {
            writeln!(out, "    [{}, {})", span.start, span.end)?;
        }
    }
    match summary.periods_with_interval_stats() {
        Ok(periods) => {
            for (period, intervals) in periods {
                match intervals {
                    Some(stats) => writeln!(out, "  {period} · {stats}")?,
                    None => writeln!(out, "  {period} · интервалы между сэмплами не измерены")?,
                }
            }
        }
        Err(issue) => {
            for period in summary.periods() {
                writeln!(out, "  {period}")?;
            }
            writeln!(out, "  Интервалы между сэмплами по эпохам неизвестны · {issue}")?;
        }
    }
    if let Some(losses) = summary.losses() {
        writeln!(out, "  Потери, учтённые журналом в границах записи")?;
        if losses.iter().any(|loss| loss.crossing_bounds != 0) {
            writeln!(out, "  {LOSS_BOUNDARY_NOTE}")?;
        }
        for loss in losses {
            writeln!(out, "    {loss}")?;
        }
    } else {
        writeln!(out, "  Число потерь неизвестно")?;
    }
    if let Some(frames) = summary.frame_gaps() {
        writeln!(out, "  Пропущено кадров данных · {}", frames.total)?;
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
    match summary.verified_ranges() {
        Ok(ranges) => {
            writeln!(out, "  {}", ranges.duration_label())?;
            writeln!(out, "  {}", ranges.sample_counts_label())?;
            writeln!(out, "  {VERIFIED_RANGES_TITLE} · {}", ranges.rows.len())?;
            for row in ranges.rows {
                writeln!(out, "    {row} · сэмплов {}", row.range.sample_count)?;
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
    writeln!(out, "  Хронология журнала захвата (секунды от начала записи)")?;
    if timeline.is_empty() {
        return writeln!(out, "    В границах записи нет событий журнала");
    }
    let first = rec.samples[0].tick;
    let seconds = |ticks: u64| ticks as f64 / SYSTIMER_HZ;
    for entry in timeline {
        let (from, to) = (entry.ticks.start, entry.ticks.end);
        let t_from = seconds(from - first);
        if matches!(
            entry.issue,
            CaptureIssue::Transition {
                state: CaptureState::Armed { .. },
                ..
            }
        ) {
            writeln!(out, "    {t_from:.9} с · {entry}")?;
        } else {
            let t_to = seconds(to - first);
            let duration = to - from;
            writeln!(
                out,
                "    тики {from}–{to} · {t_from:.9}–{t_to:.9} с · {entry} · длительность {duration} тиков ({:.9} с)",
                seconds(duration)
            )?;
        }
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
