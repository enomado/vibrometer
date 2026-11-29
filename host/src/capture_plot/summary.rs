use std::ops::{
    Range,
    RangeInclusive,
};

use eframe::egui;
use vibro_protocol::{
    CapturePause,
    CaptureState,
};
use vibro_receiver::capture_summary::{
    CaptureSummary,
    LOSS_BOUNDARY_NOTE,
    LossCount,
};
use vibro_receiver::recording_file::{
    ReceivedFrameGap,
    RecordingCapture,
    Selection,
};
use vibro_receiver::run_estimate::capture::{
    CaptureIssue,
    VerifiedCaptureRange,
    journal_cuts,
    verified_capture_ranges_with_settings,
};

use super::{
    capture_mark_times,
    seconds,
};
use crate::ViewData;

pub(crate) enum Action {
    SelectWindow(Selection),
    ShowJournalEvent(Range<f64>),
}

fn show_losses(ui: &mut egui::Ui, losses: &[LossCount]) {
    ui.label("Потери, учтённые журналом в границах записи");
    if losses.iter().any(|loss| loss.crossing_bounds != 0) {
        ui.label(LOSS_BOUNDARY_NOTE);
    }
    ui.horizontal_wrapped(|ui| {
        for loss in losses {
            ui.label(loss.to_string());
        }
    });
}

fn show_journal_timeline(
    ui: &mut egui::Ui,
    capture: &RecordingCapture,
    ticks: RangeInclusive<u64>,
) -> Option<Range<f64>> {
    egui::CollapsingHeader::new("Хронология журнала захвата")
        .show(ui, |ui| {
            let cuts: Vec<_> = journal_cuts(capture, ticks.end().saturating_add(1))
                .into_iter()
                .filter_map(|cut| capture_mark_times(&cut.ticks, &ticks).map(|times| (cut.issue, times)))
                .collect();
            if cuts.is_empty() {
                ui.label("В границах записи нет событий журнала");
                return None;
            }
            let row_height = ui.text_style_height(&egui::TextStyle::Body);
            egui::ScrollArea::both()
                .id_salt("capture_journal")
                .max_height(180.0)
                .show_rows(ui, row_height, cuts.len(), |ui, rows| {
                    ui.style_mut().wrap_mode = Some(egui::TextWrapMode::Extend);
                    let mut show = None;
                    for (issue, times) in &cuts[rows] {
                        let label = match issue {
                            CaptureIssue::Transition {
                                tick,
                                state: CaptureState::Armed { epoch, .. },
                            } => {
                                format!("Допуск DRDY · эпоха {} · тик {tick}", epoch.0)
                            }
                            CaptureIssue::Transition {
                                state: CaptureState::Paused(CapturePause::Recovering(_)),
                                ..
                            } => {
                                format!("Восстановление · {issue}")
                            }
                            CaptureIssue::Transition {
                                state: CaptureState::Paused(CapturePause::Stopped(_)),
                                ..
                            } => {
                                format!("Остановка · {issue}")
                            }
                            CaptureIssue::JournalGap(gap) => {
                                format!("{issue} · пропущено переходов {}", gap.omitted_transitions)
                            }
                            issue => issue.to_string(),
                        };
                        if ui
                            .link(label)
                            .on_hover_text("Показать событие на графике")
                            .clicked()
                        {
                            show = Some(times.clone());
                        }
                    }
                    show
                })
                .inner
        })
        .body_returned
        .flatten()
}

fn show_frame_gaps(ui: &mut egui::Ui, gaps: Option<&[ReceivedFrameGap]>) {
    let Some(gaps) = gaps else {
        ui.label("Число пропущенных кадров данных неизвестно");
        return;
    };
    if gaps.is_empty() {
        ui.label("Пропущено кадров данных · 0");
        return;
    }
    let total: u128 = gaps.iter().map(|gap| u128::from(gap.missing_frames)).sum();
    egui::CollapsingHeader::new(format!("Пропущено кадров данных · {total}"))
        .id_salt("receiver_frame_gaps")
        .show(ui, |ui| {
            let row_height = ui.text_style_height(&egui::TextStyle::Body);
            egui::ScrollArea::vertical()
                .id_salt("receiver_frame_gap_rows")
                .max_height(180.0)
                .show_rows(ui, row_height, gaps.len(), |ui, rows| {
                    for gap in &gaps[rows] {
                        ui.label(format!(
                            "Кадров {} · тики соседних сэмплов {}–{}",
                            gap.missing_frames, gap.before_tick, gap.after_tick
                        ));
                    }
                });
        });
}

fn show_verified_ranges(
    ui: &mut egui::Ui,
    ranges: &[VerifiedCaptureRange],
    start_tick: u64,
    current: Option<&Selection>,
) -> Option<Selection> {
    egui::CollapsingHeader::new(format!("Непрерывные подтверждённые участки · {}", ranges.len()))
        .id_salt("verified_capture_ranges")
        .show(ui, |ui| {
            let row_height = ui.spacing().interact_size.y;
            egui::ScrollArea::both()
                .id_salt("verified_capture_range_rows")
                .max_height(180.0)
                .show_rows(ui, row_height, ranges.len(), |ui, rows| {
                    let mut selection = None;
                    for range in &ranges[rows] {
                        let (first, last) = (*range.ticks.start(), *range.ticks.end());
                        let window = Selection {
                            t_from: seconds(first, start_tick),
                            t_to:   seconds(last, start_tick),
                        };
                        let actual = range.actual_sample_rate().map_or_else(
                            || "фактическая частота неизвестна".into(),
                            |rate| format!("фактически {rate} Гц"),
                        );
                        let label = format!(
                            "{:.6}–{:.6} с · тики сэмплов {first}–{last} · PGA ×{} · номинал {} Гц · {actual}",
                            window.t_from, window.t_to, range.pga, range.sample_rate,
                        );
                        let row = egui::Button::selectable(current == Some(&window), label)
                            .wrap_mode(egui::TextWrapMode::Extend);
                        if ui.add(row).on_hover_text("Выделить участок на графике").clicked()
                        {
                            selection = Some(window);
                        }
                    }
                    selection
                })
                .inner
        })
        .body_returned
        .flatten()
}

pub(crate) fn show(ui: &mut egui::Ui, view: &ViewData, current: Option<&Selection>) -> Option<Action> {
    const TITLE: &str = "Целостность всей записи";
    const DURATION: &str = "Длительность подтверждённых участков";
    const UNKNOWN_COUNTS: &str = "Число сэмплов в подтверждённых участках и вне их неизвестно";
    let Some(capture) = &view.capture else {
        ui.label(format!(
            "{TITLE} · покрытие журнала неизвестно · число потерь неизвестно · {DURATION} неизвестна"
        ));
        ui.label(UNKNOWN_COUNTS);
        return None;
    };

    let summary = CaptureSummary::new(capture, &view.samples);
    let coverage = summary.coverage_title();
    egui::CollapsingHeader::new(format!("{TITLE} · {coverage}"))
        .id_salt("recording_integrity")
        .show(ui, |ui| {
            let selection = match verified_capture_ranges_with_settings(&view.samples, capture) {
                Ok(ranges) => {
                    let duration_ticks = ranges
                        .iter()
                        .map(|range| range.ticks.end() - range.ticks.start())
                        .sum();
                    ui.label(format!("{DURATION} · {:.6} с", seconds(duration_ticks, 0)));
                    let inside: usize = ranges.iter().map(|range| range.sample_count).sum();
                    let outside = view.samples.len() - inside;
                    ui.label(format!(
                        "Сэмплы в подтверждённых участках · {inside} · вне участков · {outside}"
                    ));
                    if ranges.is_empty() {
                        None
                    } else {
                        show_verified_ranges(ui, &ranges, view.start_tick(), current)
                    }
                }
                Err(issue) => {
                    ui.colored_label(
                        ui.visuals().warn_fg_color,
                        format!("{DURATION} неизвестна · {issue}"),
                    );
                    ui.label(UNKNOWN_COUNTS);
                    None
                }
            };
            egui::ScrollArea::vertical().max_height(180.0).show(ui, |ui| {
                if !summary.confirmed_journal.is_empty() {
                    ui.label("Подтверждённые тики журнала (верхняя граница исключена)");
                    for span in &summary.confirmed_journal {
                        ui.monospace(format!("[{}, {})", span.start, span.end));
                    }
                }

                ui.label("Периоды захвата");
                for period in summary.periods() {
                    ui.label(period.to_string());
                }
                if let Some(losses) = summary.losses() {
                    ui.separator();
                    show_losses(ui, &losses);
                }
            });
            if !view.samples.is_empty() {
                show_frame_gaps(ui, capture.frame_gaps.as_deref());
                if let Some(times) = show_journal_timeline(ui, capture, view.start_tick()..=view.end_tick()) {
                    return Some(Action::ShowJournalEvent(times));
                }
            }
            selection.map(Action::SelectWindow)
        })
        .body_returned
        .flatten()
}
