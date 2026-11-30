use std::ops::{
    Range,
    RangeInclusive,
};

use eframe::egui;
use vibro_receiver::capture_summary::{
    CaptureSummary,
    FrameGaps,
    JOURNAL_TIMELINE_TITLE,
    JournalEntry,
    LOSS_BOUNDARY_NOTE,
    LossCount,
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
    VerifiedRangeRow,
    longest_unconfirmed_journal_range_label,
    loss_details,
    selected_journal_coverage_label,
    unconfirmed_journal_duration_label,
};
use vibro_receiver::order_tracking::Channel;
use vibro_receiver::recording_file::{
    SYSTIMER_HZ,
    Selection,
};

use super::{
    CaptureMark,
    capture_mark_times,
};
use crate::ViewData;

pub(crate) enum Action {
    SelectWindow(Selection),
    ShowCaptureEvent(Range<f64>),
    ShowCaptureInterval(CaptureMark),
}

fn show_losses(
    ui: &mut egui::Ui,
    losses: &[LossCount],
    title: impl Into<egui::WidgetText>,
    boundary_note: &str,
) {
    ui.label(title);
    if losses.iter().any(|loss| loss.crossing_bounds != 0) {
        ui.label(boundary_note);
    }
    ui.horizontal_wrapped(|ui| {
        for loss in losses {
            ui.label(loss.to_string());
        }
    });
}

fn show_journal_timeline(ui: &mut egui::Ui, timeline: &[JournalEntry]) -> Option<Range<f64>> {
    egui::CollapsingHeader::new(JOURNAL_TIMELINE_TITLE)
        .show(ui, |ui| {
            if timeline.is_empty() {
                ui.label("В границах записи нет событий журнала");
                return None;
            }
            let row_height = ui.text_style_height(&egui::TextStyle::Body);
            egui::ScrollArea::both()
                .id_salt("capture_journal")
                .max_height(180.0)
                .show_rows(ui, row_height, timeline.len(), |ui, rows| {
                    ui.style_mut().wrap_mode = Some(egui::TextWrapMode::Extend);
                    let mut show = None;
                    for entry in &timeline[rows] {
                        if ui
                            .link(entry.to_string())
                            .on_hover_text("Показать событие на графике")
                            .clicked()
                        {
                            show = Some(entry.times());
                        }
                    }
                    show
                })
                .inner
        })
        .body_returned
        .flatten()
}

fn show_sample_gaps(ui: &mut egui::Ui, summary: &CaptureSummary<'_>) -> Option<Range<f64>> {
    let rows = match summary.sample_gaps() {
        Ok(rows) => rows,
        Err(issue) => {
            ui.label(format!("{SAMPLE_GAPS_TITLE} · неизвестны · {issue}"));
            return None;
        }
    };
    let title = format!("{SAMPLE_GAPS_TITLE} · {}", rows.len());
    if rows.is_empty() {
        ui.label(title);
        return None;
    }
    egui::CollapsingHeader::new(title)
        .id_salt("capture_sample_gaps")
        .show(ui, |ui| {
            let row_height = ui.text_style_height(&egui::TextStyle::Body);
            egui::ScrollArea::both()
                .id_salt("capture_sample_gap_rows")
                .max_height(180.0)
                .show_rows(ui, row_height, rows.len(), |ui, visible| {
                    ui.style_mut().wrap_mode = Some(egui::TextWrapMode::Extend);
                    let mut show = None;
                    for row in &rows[visible] {
                        if ui
                            .link(row.to_string())
                            .on_hover_text("Показать разрыв на графике")
                            .clicked()
                        {
                            show = Some(row.times.clone());
                        }
                    }
                    show
                })
                .inner
        })
        .body_returned
        .flatten()
}

fn show_frame_gaps(
    ui: &mut egui::Ui,
    gaps: Option<FrameGaps<'_>>,
    recording_ticks: RangeInclusive<u64>,
) -> Option<Range<f64>> {
    let Some(frames) = gaps else {
        ui.label(UNKNOWN_FRAME_GAPS);
        return None;
    };
    let gaps = frames.gaps;
    if gaps.is_empty() {
        ui.label("Пропущено кадров данных · 0");
        return None;
    }
    let selected = egui::CollapsingHeader::new(format!("Пропущено кадров данных · {}", frames.total))
        .id_salt("receiver_frame_gaps")
        .show(ui, |ui| {
            let row_height = ui.text_style_height(&egui::TextStyle::Body);
            egui::ScrollArea::both()
                .id_salt("receiver_frame_gap_rows")
                .max_height(180.0)
                .show_rows(ui, row_height, gaps.len(), |ui, rows| {
                    ui.style_mut().wrap_mode = Some(egui::TextWrapMode::Extend);
                    let mut show = None;
                    for gap in &gaps[rows] {
                        if gap.before_tick < gap.after_tick
                            && let Some(times) =
                                capture_mark_times(&(gap.before_tick..gap.after_tick), &recording_ticks)
                        {
                            if ui
                                .link(gap.to_string())
                                .on_hover_text("Показать пропуск на графике")
                                .clicked()
                            {
                                show = Some(times);
                            }
                        } else {
                            ui.label(gap.to_string());
                        }
                    }
                    show
                })
                .inner
        })
        .body_returned
        .flatten();
    for label in frames.epoch_labels() {
        ui.label(label);
    }
    selected
}

fn show_verified_ranges(
    ui: &mut egui::Ui,
    rows: &[VerifiedRangeRow],
    current: Option<&Selection>,
) -> Option<Selection> {
    egui::CollapsingHeader::new(format!("{VERIFIED_RANGES_TITLE} · {}", rows.len()))
        .id_salt("verified_capture_ranges")
        .show(ui, |ui| {
            let row_height = ui.spacing().interact_size.y;
            egui::ScrollArea::both()
                .id_salt("verified_capture_range_rows")
                .max_height(252.0)
                .show_rows(ui, row_height, rows.len() * 3, |ui, visible| {
                    let mut selection = None;
                    for index in visible {
                        let entry = &rows[index / 3];
                        let label = match index % 3 {
                            0 => Some(entry.start_label()),
                            2 => Some(entry.end_label()),
                            _ => None,
                        };
                        if let Some(label) = label {
                            ui.add(egui::Label::new(label).wrap_mode(egui::TextWrapMode::Extend));
                            continue;
                        }
                        let row = egui::Button::selectable(current == Some(&entry.window), entry.to_string())
                            .wrap_mode(egui::TextWrapMode::Extend);
                        if ui.add(row).on_hover_text("Выделить участок на графике").clicked()
                        {
                            selection = Some(entry.window.clone());
                        }
                    }
                    selection
                })
                .inner
        })
        .body_returned
        .flatten()
}

fn show_selected_interval(
    ui: &mut egui::Ui,
    label: String,
    times: Option<Range<f64>>,
    tooltip: &str,
) -> Option<Action> {
    let Some(times) = times else {
        ui.label(label);
        return None;
    };
    ui.link(&label)
        .on_hover_text(tooltip)
        .clicked()
        .then_some(Action::ShowCaptureInterval(CaptureMark {
            from: times.start,
            to: times.end,
            label,
            is_warning: true,
        }))
}

pub(crate) fn show(ui: &mut egui::Ui, view: &ViewData, current: Option<&Selection>) -> Option<Action> {
    const TITLE: &str = "Целостность всей записи";
    let summary = view
        .capture
        .as_ref()
        .map(|capture| (capture, CaptureSummary::new(capture, &view.samples)));
    let selected_ticks = current.map(|window| window.t_from * SYSTIMER_HZ..window.t_to * SYSTIMER_HZ);
    let confirmed = summary
        .as_ref()
        .map_or(&[][..], |(_, summary)| summary.confirmed_journal.as_slice());
    let selected_samples = current.map(|window| {
        SelectedJournalSamples::from_selection(&view.samples, view.start_tick(), window, confirmed)
    });
    let selected_gap = selected_ticks.as_ref().and_then(|ticks| {
        ui.label(selected_journal_coverage_label(
            view.start_tick(),
            ticks.clone(),
            confirmed,
        ));
        let gap = SelectedJournalGapSummary::new(view.start_tick(), ticks.clone(), confirmed);
        show_selected_interval(
            ui,
            gap.to_string(),
            gap.times(),
            "Показать пробел журнала на графике",
        )
    });
    let mut selected_pause = None;
    if let Some(samples) = &selected_samples {
        ui.label(samples.label());
        ui.label(samples.keyphasor_label(&view.kp_ticks));
    }
    if let Some(window) = current {
        let transitions = summary.as_ref().and_then(|(_, summary)| {
            summary.selected_omitted_journal_transitions_from_selection(view.start_tick(), window)
        });
        ui.label(
            transitions
                .as_deref()
                .unwrap_or(UNKNOWN_SELECTED_OMITTED_JOURNAL_TRANSITIONS),
        );
        let frames = summary
            .as_ref()
            .and_then(|(_, summary)| summary.selected_frame_gaps_from_selection(view.start_tick(), window));
        if let Some(frames) = frames {
            ui.label(frames.to_string());
        } else {
            ui.label(UNKNOWN_SELECTED_FRAME_GAPS);
        }
        let losses = summary
            .as_ref()
            .and_then(|(_, summary)| summary.selected_losses_from_selection(view.start_tick(), window));
        if let Some(losses) = losses {
            show_losses(ui, &losses, SELECTED_LOSSES_TITLE, SELECTED_LOSS_BOUNDARY_NOTE);
        } else {
            ui.label(UNKNOWN_SELECTED_LOSSES);
        }
        if let Some(pauses) = summary
            .as_ref()
            .and_then(|(_, summary)| summary.selected_pauses_from_selection(view.start_tick(), window))
        {
            for row in pauses.totals {
                ui.label(row);
            }
            if let Some(pause) = pauses.longest {
                selected_pause = show_selected_interval(
                    ui,
                    pause.to_string(),
                    Some(pause.times()),
                    "Показать паузу на графике",
                );
            } else {
                ui.label(NO_SELECTED_CONFIRMED_PAUSE);
            }
        } else {
            ui.label(UNKNOWN_SELECTED_PAUSE_TOTALS);
        }
    }
    let selected_action = selected_gap.or(selected_pause);
    let Some((capture, summary)) = &summary else {
        ui.label(format!(
            "{TITLE} · покрытие журнала неизвестно · число потерь неизвестно · {VERIFIED_DURATION} неизвестна"
        ));
        ui.horizontal_wrapped(|ui| {
            ui.label(unconfirmed_journal_duration_label(&view.samples, &[]));
            ui.label(UNKNOWN_OMITTED_JOURNAL_TRANSITIONS);
        });
        ui.label(longest_unconfirmed_journal_range_label(&view.samples, &[]));
        ui.label(UNKNOWN_VERIFIED_COUNTS);
        ui.label(UNKNOWN_EPOCH_KEYPHASOR_COUNTS);
        return selected_action;
    };

    let coverage = summary.coverage_title();
    let recording_ticks = view.start_tick()..=view.end_tick();
    let recording_action = egui::CollapsingHeader::new(format!("{TITLE} · {coverage}"))
        .id_salt("recording_integrity")
        .show(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.label(unconfirmed_journal_duration_label(
                    &view.samples,
                    &summary.confirmed_journal,
                ));
                ui.label(summary.omitted_journal_transitions_label());
            });
            ui.label(longest_unconfirmed_journal_range_label(
                &view.samples,
                &summary.confirmed_journal,
            ));
            let mut boundary = None;
            if capture.ended_by_disconnect && !view.samples.is_empty() {
                let mark = CaptureMark::disconnect(&recording_ticks);
                if ui
                    .link(mark.label)
                    .on_hover_text("Показать обрыв записи на графике")
                    .clicked()
                {
                    boundary = Some(mark.from..mark.to);
                }
            }
            for ticks in summary.unconfirmed_journal_edges() {
                let mark = CaptureMark::unconfirmed_journal_edge(ticks, &recording_ticks);
                if ui
                    .link(mark.label)
                    .on_hover_text("Показать неподтверждённый край на графике")
                    .clicked()
                {
                    boundary = Some(mark.from..mark.to);
                }
            }
            let verified = summary.verified_ranges(&view.kp_ticks);
            let mut selection = match &verified {
                Ok(ranges) => {
                    ui.label(ranges.duration_label());
                    ui.label(ranges.sample_counts_label());
                    if ranges.rows.is_empty() {
                        None
                    } else {
                        show_verified_ranges(ui, &ranges.rows, current)
                    }
                }
                Err(issue) => {
                    ui.colored_label(
                        ui.visuals().warn_fg_color,
                        format!("{VERIFIED_DURATION} неизвестна · {issue}"),
                    );
                    ui.label(UNKNOWN_VERIFIED_COUNTS);
                    None
                }
            };
            let interval = egui::ScrollArea::both()
                .id_salt("capture_periods_and_losses")
                .max_height(220.0)
                .show(ui, |ui| {
                    ui.style_mut().wrap_mode = Some(egui::TextWrapMode::Extend);
                    let mut interval = None;
                    if !summary.confirmed_journal.is_empty() {
                        ui.label("Подтверждённые тики журнала (верхняя граница исключена)");
                        for span in &summary.confirmed_journal {
                            ui.monospace(format!("[{}, {})", span.start, span.end));
                        }
                    }

                    let marks = summary.epoch_keyphasor_stats(&view.kp_ticks);
                    let epoch_losses = summary.losses_by_epoch();
                    ui.label(format!("Периоды захвата · {}", marks.between_label()));
                    let (periods, issue) = match summary.periods_with_interval_stats() {
                        Ok(periods) => (periods, None),
                        Err(issue) => {
                            let periods = summary.periods().into_iter().map(|period| (period, None));
                            (periods.collect(), Some(issue))
                        }
                    };
                    let row_height = ui.text_style_height(&egui::TextStyle::Body);
                    let interval_mark = |ticks: RangeInclusive<u64>, label| {
                        let (from, to) = ticks.into_inner();
                        let times = capture_mark_times(&(from..to), &recording_ticks)
                            .expect("обе границы интервала входят в запись");
                        CaptureMark {
                            from: times.start,
                            to: times.end,
                            label,
                            is_warning: false,
                        }
                    };
                    for (period, intervals) in periods {
                        let label = period.label_with_interval_stats(intervals, &marks, verified.as_ref().ok());
                        let row_size = egui::vec2(ui.available_width(), row_height);
                        ui.allocate_ui_with_layout(
                            row_size,
                            egui::Layout::left_to_right(egui::Align::Center),
                            |ui| {
                                if let Some(gap) = period.longest_keyphasor_interval(&marks) {
                                    let link =
                                        format!("Макс. интервал меток · {:.9} с", gap.duration_seconds());
                                    let label = gap.to_string();
                                    if ui.link(link).on_hover_text(&label).clicked() {
                                        interval = Some(interval_mark(gap.ticks.clone(), label));
                                    }
                                }
                                if let Ok(ranges) = &verified
                                    && let Some(range) = period.longest_verified_range(ranges)
                                    && ui
                                        .link(format!(
                                            "Самый длинный участок · {:.6}–{:.6} с",
                                            range.window.t_from, range.window.t_to
                                        ))
                                        .on_hover_text(range.longest_label())
                                        .clicked()
                                {
                                    selection = Some(range.window.clone());
                                }
                                if let Some(intervals) = intervals {
                                    let shortest = intervals.shortest_interval();
                                    let link = format!(
                                        "Мин. интервал сэмплов · {:.9} с",
                                        shortest.duration_seconds()
                                    );
                                    let shortest_label = shortest.to_string();
                                    if ui.link(link).on_hover_text(&shortest_label).clicked() {
                                        interval = Some(interval_mark(shortest.ticks, shortest_label));
                                    }
                                    if ui
                                        .link(label)
                                        .on_hover_text("Показать максимальный интервал на графике")
                                        .clicked()
                                    {
                                        let ticks = intervals.longest_interval();
                                        let label = format!(
                                            "Максимальный интервал эпохи · тики соседних сэмплов {}–{}",
                                            ticks.start(),
                                            ticks.end(),
                                        );
                                        interval = Some(interval_mark(ticks, label));
                                    }
                                } else {
                                    ui.label(label);
                                }
                            },
                        );
                        ui.horizontal(|ui| {
                            ui.label(period.journal_coverage_label(&summary.confirmed_journal));
                            ui.label(period.longest_unconfirmed_journal_label(&summary.confirmed_journal));
                        });
                        if let Some(ticks) = &selected_ticks
                            && let Some(label) = period.selected_journal_coverage_label(
                                view.start_tick(),
                                ticks,
                                &summary.confirmed_journal,
                            )
                        {
                            ui.label(label);
                        }
                        if let Some(samples) = &selected_samples
                            && let Some(label) = period.selected_journal_sample_counts_label(samples)
                        {
                            ui.label(label);
                        }
                        if let Some(details) = epoch_losses
                            .as_ref()
                            .and_then(|losses| period.journal_losses(losses))
                            .and_then(loss_details)
                        {
                            ui.label(format!("Потери по журналу · {details}"));
                        }
                        let first_saturated =
                            [(Channel::Ch0, "ch0"), (Channel::Ch1, "ch1")].map(|(channel, name)| {
                                period
                                    .first_saturated_tick(channel)
                                    .filter(|tick| recording_ticks.contains(tick))
                                    .map(|tick| (name, tick))
                            });
                        let delay = period.first_sample_delay();
                        if delay.is_some() || first_saturated.iter().any(Option::is_some) {
                            ui.horizontal_wrapped(|ui| {
                                if let Some(delay) = delay {
                                    let label = delay.to_string();
                                    if ui
                                        .link(&label)
                                        .on_hover_text("Показать интервал на графике")
                                        .clicked()
                                    {
                                        let (armed, first) = delay.ticks.into_inner();
                                        // Допуск может предшествовать записи. На оси доступна
                                        // только часть до первого сэмпла в границах записи.
                                        let visible = armed.max(*recording_ticks.start())..=first;
                                        interval = Some(interval_mark(visible, label));
                                    }
                                }
                                for (name, tick) in first_saturated.into_iter().flatten() {
                                    let label =
                                        format!("{name} · первый предельный отсчёт ADS1256 · тик {tick}");
                                    if ui
                                        .link(&label)
                                        .on_hover_text("Показать отсчёт на графике")
                                        .clicked()
                                    {
                                        let time = super::seconds(tick, *recording_ticks.start());
                                        interval = Some(CaptureMark {
                                            from: time,
                                            to: time,
                                            label,
                                            is_warning: true,
                                        });
                                    }
                                }
                            });
                        }
                    }
                    if let Some(issue) = issue {
                        ui.colored_label(
                            ui.visuals().warn_fg_color,
                            format!("Интервалы между сэмплами по эпохам неизвестны · {issue}"),
                        );
                    }
                    if let Some(losses) = summary.losses() {
                        ui.separator();
                        const TOTAL: &str = "Потери, учтённые журналом в границах записи";
                        let title = match epoch_losses
                            .as_ref()
                            .and_then(|losses| loss_details(&losses.outside))
                        {
                            Some(details) => format!("{TOTAL}  │  Потери без привязки к эпохе · {details}"),
                            None => TOTAL.into(),
                        };
                        show_losses(ui, &losses, title, LOSS_BOUNDARY_NOTE);
                    }
                    interval
                })
                .inner;
            let event = if view.samples.is_empty() {
                None
            } else {
                let frame_gap = show_frame_gaps(ui, summary.frame_gaps(), recording_ticks);
                let timeline = summary.journal_timeline();
                for total in JournalEntry::pause_totals(&timeline) {
                    ui.label(total.to_string());
                }
                let journal_event = show_journal_timeline(ui, &timeline);
                let sample_gap = show_sample_gaps(ui, summary);
                boundary.or(frame_gap).or(journal_event).or(sample_gap)
            };
            interval
                .map(Action::ShowCaptureInterval)
                .or_else(|| event.map(Action::ShowCaptureEvent))
                .or_else(|| selection.map(Action::SelectWindow))
        })
        .body_returned
        .flatten();
    selected_action.or(recording_action)
}
