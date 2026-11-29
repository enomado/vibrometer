use std::collections::BTreeMap;
use std::ops::{
    Range,
    RangeInclusive,
};

use eframe::egui;
use vibro_protocol::{
    CaptureEpoch,
    CaptureEvent,
    CaptureLosses,
    CapturePause,
    CaptureState,
    Sample,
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
    journal_spans,
    verified_capture_ranges_with_settings,
};
use vibro_types::SampleRateHz;

use super::{
    capture_mark_times,
    journal_bounds,
    seconds,
};
use crate::ViewData;

pub(crate) enum Action {
    SelectWindow(Selection),
    ShowJournalEvent(Range<f64>),
}

struct Period<'a> {
    epoch:        Option<CaptureEpoch>,
    sample_rate:  SampleRateHz,
    pga:          u8,
    armed_at:     Option<u64>,
    sample_ticks: Option<&'a RangeInclusive<u64>>,
    sample_count: usize,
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

fn show_losses(ui: &mut egui::Ui, events: &[CaptureEvent], ticks: &Range<u64>) {
    let mut totals = [0_u128; 5];
    let mut crossing_bounds = [0_u128; 5];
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
        let counters = if ticks.contains(&first) && ticks.contains(&last) {
            &mut totals
        } else {
            // У счётчика за весь интервал нет разбивки по тикам сэмплов.
            &mut crossing_bounds
        };
        let counts = [
            losses.sample_queue,
            losses.keyphasor_queue,
            losses.sample_spi,
            losses.sample_untimed,
            losses.drdy_timeouts,
        ];
        for (total, count) in counters.iter_mut().zip(counts) {
            *total += u128::from(count);
        }
    }

    ui.label("Потери, учтённые журналом в границах записи");
    if crossing_bounds != [0; 5] {
        ui.label("В скобках указаны счётчики интервалов, пересекающих границы записи. Их вклад неизвестен.");
    }
    ui.horizontal_wrapped(|ui| {
        let reasons = [
            "Очередь сэмплов",
            "Очередь меток оборота",
            "Ошибки RDATA",
            "Отсчёты без тика",
            "Таймауты DRDY",
        ];
        for ((reason, total), crossing) in reasons.into_iter().zip(totals).zip(crossing_bounds) {
            let label = if crossing == 0 {
                format!("{reason} · {total}")
            } else {
                format!("{reason} · {total} ({crossing})")
            };
            ui.label(label);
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

    let ticks = view.start_tick()..view.end_tick().saturating_add(1);
    let confirmed = if view.samples.is_empty() {
        Vec::new()
    } else {
        confirmed_journal(capture, &ticks)
    };
    let coverage = match confirmed.as_slice() {
        [] => "нет подтверждённого покрытия журнала",
        [span] if *span == ticks => "полное покрытие журнала",
        _ => "неполное покрытие журнала",
    };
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
                        show_verified_ranges(ui, &ranges, ticks.start, current)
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
                if !confirmed.is_empty() {
                    ui.label("Подтверждённые тики журнала (верхняя граница исключена)");
                    for span in confirmed {
                        ui.monospace(format!("[{}, {})", span.start, span.end));
                    }
                }

                ui.label("Периоды захвата");
                for period in periods(capture, &view.samples) {
                    let epoch = period
                        .epoch
                        .map_or_else(|| "Эпоха неизвестна".into(), |epoch| format!("Эпоха {}", epoch.0));
                    let mut row = format!("{epoch} · PGA ×{} · {} Гц", period.pga, period.sample_rate);
                    if let Some(tick) = period.armed_at {
                        row.push_str(&format!(" · допуск DRDY на тике {tick}"));
                    }
                    if let Some(ticks) = period.sample_ticks {
                        row.push_str(&format!(" · тики сэмплов {}–{}", ticks.start(), ticks.end()));
                    }
                    row.push_str(&format!(" · принято сэмплов {}", period.sample_count));
                    ui.label(row);
                }
                if !view.samples.is_empty() {
                    ui.separator();
                    show_losses(ui, &capture.events, &ticks);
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
