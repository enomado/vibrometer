use std::io::{
    self,
    Write,
};

use vibro_receiver::capture_summary::{
    CaptureSummary,
    LOSS_BOUNDARY_NOTE,
};
use vibro_receiver::recording_file::Recording;

pub(super) fn write_summary(out: &mut impl Write, rec: &Recording) -> io::Result<()> {
    writeln!(out, "  Принято сэмплов · {}", rec.samples.len())?;
    let Some(capture) = &rec.capture else {
        return writeln!(
            out,
            "  Журнал захвата отсутствует · покрытие журнала неизвестно · число потерь неизвестно"
        );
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
    Ok(())
}

#[cfg(test)]
#[path = "capture_tests.rs"]
mod tests;
