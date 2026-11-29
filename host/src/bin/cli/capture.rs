use std::io::{
    self,
    Write,
};

use vibro_protocol::CaptureState;
use vibro_receiver::capture_summary::{
    CaptureSummary,
    LOSS_BOUNDARY_NOTE,
    UNKNOWN_FRAME_GAPS,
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
        return writeln!(out, "  {UNKNOWN_FRAME_GAPS}");
    };
    let summary = CaptureSummary::new(capture, &rec.samples);
    writeln!(out, "  {}", summary.coverage_title())?;
    if !summary.confirmed_journal.is_empty() {
        writeln!(out, "  Подтверждённые тики журнала (верхняя граница исключена)")?;
        for span in &summary.confirmed_journal {
            writeln!(out, "    [{}, {})", span.start, span.end)?;
        }
    }
    for period in summary.periods() {
        writeln!(out, "  {period}")?;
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

#[cfg(test)]
#[path = "capture_tests.rs"]
mod tests;
