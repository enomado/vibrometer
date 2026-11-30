use std::sync::{
    Arc,
    Mutex,
};

use eframe::{
    App as _,
    egui,
};
use vibro_protocol::{
    CaptureEpoch,
    CaptureEvent,
    CaptureFault,
    CaptureJournalGap,
    CaptureLoss,
    CaptureLossKind,
    CaptureLosses,
    CapturePause,
    CaptureState,
};
use vibro_receiver::recording_file::{
    self,
    ReceivedFrameGap,
    Recording,
    Selection,
    keyphasor_ticks,
    load_recording,
    write_parquet,
};

use super::*;
use crate::VibroApp;
use crate::recording::Shared;
use crate::strip::StripChart;

#[allow(dead_code)]
#[path = "../../tests/support/capture_rig.rs"]
mod capture_rig;

#[allow(dead_code)]
#[path = "../../tests/support/steady_rig.rs"]
mod steady_rig;

use capture_rig::{
    BASE,
    BOUNDARY,
    END,
    LONGEST_VERIFIED_BOUNDS,
    REV,
    assert_capture_pause_duration_rows,
    assert_capture_pause_end,
    assert_epoch_first_sample_delay_rows,
    assert_epoch_frame_gap_rows,
    assert_epoch_interval_rows,
    assert_epoch_saturation_rows,
    assert_epoch_verified_duration_rows,
    assert_epoch_verified_sample_count_rows,
    legacy_recording,
    recording_with_capture_pause_and_gap,
    recording_with_capture_pauses,
    recording_with_epoch_first_sample_delays,
    recording_with_epoch_frame_gaps,
    recording_with_epoch_interval_stats,
    recording_with_epoch_keyphasor_counts,
    recording_with_epoch_keyphasor_intervals,
    recording_with_epoch_longest_verified_range,
    recording_with_epoch_losses,
    recording_with_epoch_saturation_counts,
    recording_with_epoch_verified_duration,
    recording_with_epoch_verified_sample_counts,
    recording_with_gain_change,
    verified_capture_fraction_cases,
    verified_range_start_reason_cases,
    window_between,
};

const CH0_COLOR: egui::Color32 = egui::Color32::from_rgb(100, 200, 100);
const AMP_COLOR: egui::Color32 = egui::Color32::from_rgb(255, 150, 50);
const RPM_COLOR: egui::Color32 = egui::Color32::from_rgb(255, 200, 50);
const PLL_COLOR: egui::Color32 = egui::Color32::from_rgb(50, 255, 150);
const WARNING_COLOR: egui::Color32 = egui::Color32::from_rgb(244, 178, 94);
const SUMMARY_TITLE: &str = "Целостность всей записи";
const VERIFIED_RANGES_TITLE: &str = "Непрерывные подтверждённые участки";
const TIMELINE_TITLE: &str = "Хронология журнала захвата (секунды от начала записи)";

fn render(rec: Recording, use_spline: bool, sections: &[&str]) -> (VibroApp, egui::FullOutput) {
    render_with_chart(rec, use_spline, sections, |_| {})
}

fn render_with_chart(
    rec: Recording,
    use_spline: bool,
    sections: &[&str],
    configure: impl FnOnce(&mut StripChart),
) -> (VibroApp, egui::FullOutput) {
    let dir = tempfile::tempdir().unwrap();
    let mut shared = Shared::new();
    shared.recordings.push(rec);
    let mut app = VibroApp::from_shared(
        Arc::new(Mutex::new(shared)),
        Default::default(),
        Default::default(),
        dir.path().into(),
    );
    app.use_spline = use_spline;
    app.smooth_1x = 5;
    configure(&mut app.chart);
    let output = render_app(&mut app, sections);
    (app, output)
}

fn render_app(app: &mut VibroApp, clicks: &[&str]) -> egui::FullOutput {
    let ctx = egui::Context::default();
    ctx.all_styles_mut(|style| style.animation_time = 0.0);
    let mut frame = eframe::Frame::_new_kittest();
    let mut run_ui = |events| {
        let mut output = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(1400.0, 850.0),
                )),
                events,
                ..Default::default()
            },
            |ui| app.ui(ui, &mut frame),
        );
        output.textures_delta.clear();
        output
    };
    let mut output = run_ui(Vec::new());
    for &title in clicks {
        let pos = output
            .shapes
            .iter()
            .find_map(|clipped| {
                let egui::Shape::Text(shape) = &clipped.shape else { return None };
                let visible = shape.visual_bounding_rect().intersect(clipped.clip_rect);
                (visible.is_positive() && shape.galley.text().starts_with(title)).then(|| visible.center())
            })
            .unwrap_or_else(|| panic!("не виден заголовок {title}"));
        for pressed in [true, false] {
            output = run_ui(vec![
                egui::Event::PointerMoved(pos),
                egui::Event::PointerButton {
                    pos,
                    button: egui::PointerButton::Primary,
                    pressed,
                    modifiers: egui::Modifiers::NONE,
                },
            ]);
        }
    }
    run_ui(Vec::new())
}

fn text_shapes(output: &egui::FullOutput) -> impl Iterator<Item = &egui::epaint::TextShape> {
    output.shapes.iter().filter_map(|clipped| {
        match &clipped.shape {
            egui::Shape::Text(text) if clipped.clip_rect.intersects(text.visual_bounding_rect()) => {
                Some(text)
            }
            _ => None,
        }
    })
}

fn assert_shown(output: &egui::FullOutput, expected: &str) {
    let shown: Vec<_> = text_shapes(output).map(|shape| shape.galley.text()).collect();
    assert!(
        shown.contains(&expected),
        "ожидалось {expected:?}, показано {shown:?}"
    );
}

fn graph_lines(
    output: &egui::FullOutput,
    color: egui::Color32,
) -> impl Iterator<Item = (egui::Rect, [egui::Pos2; 2])> {
    output.shapes.iter().filter_map(move |shape| {
        match &shape.shape {
            egui::Shape::LineSegment { points, stroke } if stroke.color == color => {
                Some((shape.clip_rect, *points))
            }
            _ => None,
        }
    })
}

fn assert_disconnected_lines(output: &egui::FullOutput, color: egui::Color32, duration: f64, breaks: &[f64]) {
    let lines: Vec<_> = graph_lines(output, color).collect();
    let rect = lines.first().expect("видимая линия графика").0;
    for &t in breaks {
        let x = rect.left() + (t / duration) as f32 * rect.width();
        assert!(lines.iter().any(|(_, points)| points[1].x < x));
        assert!(lines.iter().any(|(_, points)| points[0].x > x));
        assert!(
            lines
                .iter()
                .all(|(_, points)| points[0].x >= x || points[1].x <= x),
            "линия {color:?} пересекает {t:.6} с"
        );
    }
}

fn parquet_round_trip(rec: &Recording) -> Recording {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join(&rec.filename);
    write_parquet(&path, rec);
    load_recording(&path, None)
}

#[test]
fn capture_plot_normalizes_each_period_and_breaks_at_loss() {
    let mut rec = recording_with_gain_change();
    let lost_sample = BOUNDARY + 6 * REV + 5 * 16_000;
    let lost_kp = BASE + 6 * REV;
    rec.samples.retain(|sample| sample.tick != lost_sample);
    rec.kp_ticks.retain(|&tick| tick != lost_kp);
    rec.capture
        .as_mut()
        .unwrap()
        .events
        .push(CaptureEvent::Loss(CaptureLoss {
            kind:       CaptureLossKind::KeyphasorQueue,
            first_tick: lost_kp,
            last_tick:  lost_kp,
            count:      1,
        }));
    let rec = parquet_round_trip(&rec);

    for use_spline in [false, true] {
        let (app, output) = render(rec.clone(), use_spline, &[]);
        assert_shown(&output, "Целостность всей записи · полное покрытие журнала");
        let view = app.view_data().unwrap();
        let plot = CapturePlot::new(&view, true);
        let ticks = keyphasor_ticks(&view.samples, &view.kp_ticks);
        let good: Vec<_> = plot
            .spans
            .iter()
            .filter(|span| span.has_continuous_capture)
            .collect();
        assert_eq!(good.iter().map(|span| span.pga).collect::<Vec<_>>(), [2, 2, 8, 8]);
        assert_eq!(
            plot.spans.iter().map(|span| span.samples.len()).sum::<usize>(),
            rec.samples.len()
        );
        assert!(
            plot.marks
                .iter()
                .any(|mark| mark.from == seconds(BOUNDARY, BASE) && mark.label.contains("PGA ×8 · 1000 Гц"))
        );
        assert!(
            plot.marks
                .iter()
                .any(|mark| mark.is_warning && mark.label.contains("очереди меток оборота"))
        );
        assert!(
            plot.marks
                .iter()
                .any(|mark| mark.is_warning && mark.label.contains("разрыв между сэмплами"))
        );

        for span in good {
            let pll = app.compute_phase_points(span.keyphasor_ticks(&ticks));
            let points = app.compute_order_points(span, &pll, BASE);
            assert!(points.len() >= 2, "нет полных оборотов для PGA {}", span.pga);
            let from = seconds(span.samples[0].tick, BASE);
            let to = seconds(span.samples.last().unwrap().tick, BASE);
            for p in &points {
                assert!(p.t_from >= from && p.t_to <= to);
                assert!(
                    (p.vv_ch0_1x.amplitude - 1200.0).abs() < 0.1,
                    "{} LSB",
                    p.vv_ch0_1x.amplitude
                );
            }
            let wave = span.wave(BASE, Channel::Ch0, 1.0);
            assert!(wave.iter().any(|&(_, y)| (y - 1200.0).abs() < 1.0));
        }

        let duration = seconds(view.end_tick(), BASE);
        let breaks = [lost_kp, BOUNDARY - 4000, lost_sample].map(|tick| seconds(tick, BASE));
        for color in [
            CH0_COLOR,
            AMP_COLOR,
            egui::Color32::from_rgb(150, 130, 255),
            egui::Color32::from_rgb(255, 100, 120),
            egui::Color32::from_rgb(120, 220, 255),
            RPM_COLOR,
            PLL_COLOR,
            egui::Color32::from_rgb(100, 180, 255),
        ] {
            assert_disconnected_lines(&output, color, duration, &breaks);
        }
        let markers = output
            .shapes
            .iter()
            .filter(
                |shape| matches!(shape.shape, egui::Shape::LineSegment { stroke, .. } if stroke.width == 5.0),
            )
            .count();
        assert_eq!(markers, 3);
    }
}

#[test]
fn capture_plot_marks_unconfirmed_edges_and_limits_rpm_and_iq() {
    let mut rec = recording_with_gain_change();
    let from = BASE + 3 * REV;
    let to = END - 3 * REV;
    rec.capture.as_mut().unwrap().journal_coverage = Some(from..to);
    // Метки совпадают с фронтами DRDY, включая границу подтверждённого окна.
    // Лишние фронты за границами изменили бы начальную оценку и сплайн,
    // если подать их вместе с подтверждёнными метками.
    rec.kp_ticks.extend([from - 8000, to + 16_000]);
    rec.kp_ticks.sort_unstable();
    let rec = parquet_round_trip(&rec);

    for use_spline in [false, true] {
        let (app, output) = render(rec.clone(), use_spline, &[]);
        assert_shown(&output, "Захват");
        let view = app.view_data().unwrap();
        let plot = CapturePlot::new(&view, true);
        let warnings: Vec<_> = plot.marks.iter().filter(|mark| mark.is_warning).collect();
        let duration = seconds(END, BASE);
        let from_sec = seconds(from, BASE);
        let to_sec = seconds(to, BASE);
        assert_eq!(
            warnings
                .iter()
                .map(|mark| (mark.from, mark.to))
                .collect::<Vec<_>>(),
            [(0.0, from_sec), (to_sec, duration)]
        );
        assert_eq!(
            warnings[0].label,
            format!("Покрытие журнала не подтверждено · тики [{BASE}, {from})")
        );
        assert_eq!(
            warnings[1].label,
            format!("Покрытие журнала не подтверждено · тики [{to}, {})", END + 1)
        );

        let [leading, first, second, trailing] = plot.spans.as_slice() else {
            panic!("ожидались два края журнала и два подтверждённых периода");
        };
        assert!(!leading.has_continuous_capture && !trailing.has_continuous_capture);
        assert_eq!(leading.samples[0].tick, BASE);
        assert_eq!(first.samples[0].tick, from);
        assert_eq!(second.samples.last().unwrap().tick, to - 16_000);
        assert_eq!(trailing.samples[0].tick, to);
        assert_eq!(trailing.samples.last().unwrap().tick, END);
        for span in [first, second] {
            assert!(span.has_continuous_capture);
            let ticks = span.keyphasor_ticks(&view.kp_ticks);
            assert!(ticks.len() >= 8 && ticks.iter().all(|tick| (from..to).contains(tick)));
            let pll = app.compute_phase_points(ticks);
            let points = app.compute_order_points(span, &pll, BASE);
            assert!(points.len() >= 6);
            for point in points {
                assert!(point.t_from >= from_sec && point.t_to < to_sec);
                assert!((point.rpm - 3000.0).abs() < 0.01);
                assert!((point.vv_ch0_1x.amplitude - 1200.0).abs() < 0.1);
                assert!((point.vv_ch0_1x.phase - 0.6).abs() < 0.001);
                assert!(point.vv_ch0_2x.amplitude < 0.1);
            }
        }

        let (rect, _) = graph_lines(&output, CH0_COLOR).next().expect("видимый CH0");
        let x = |t| rect.left() + (t / duration) as f32 * rect.width();
        let from_x = x(from_sec);
        let to_x = x(to_sec);
        let warning_lines: Vec<_> = graph_lines(&output, WARNING_COLOR)
            .map(|(_, points)| points)
            .collect();
        assert_eq!(warning_lines.len(), 2);
        for (points, (left, right)) in warning_lines.iter().zip([(x(0.0), from_x), (to_x, x(duration))]) {
            // Шкала «Захват» добавляет по 1,5 пикселя по бокам каждой полосы.
            assert!((points[0].x + 1.5 - left).abs() < 0.1);
            assert!((points[1].x - 1.5 - right).abs() < 0.1);
        }
        assert_disconnected_lines(&output, CH0_COLOR, duration, &[from_sec, to_sec]);
        for color in [
            RPM_COLOR,
            PLL_COLOR,
            AMP_COLOR,
            egui::Color32::from_rgb(150, 130, 255),
            egui::Color32::from_rgb(255, 100, 120),
            egui::Color32::from_rgb(120, 220, 255),
        ] {
            let lines: Vec<_> = graph_lines(&output, color).collect();
            assert!(!lines.is_empty(), "ожидалась линия {color:?}");
            assert!(
                lines
                    .iter()
                    .all(|(_, points)| points.iter().all(|p| (from_x - 0.1..to_x).contains(&p.x)))
            );
        }
    }
}

#[test]
fn capture_epoch_settings_conflict_plot() {
    let matching = steady_rig::recording_with_two_capture_epochs();
    let mut conflicting = matching.clone();
    let CaptureEvent::Transition {
        state: CaptureState::Armed { pga, sample_rate, .. },
        ..
    } = &mut conflicting.capture.as_mut().unwrap().events[0]
    else {
        panic!("ожидался допуск DRDY перед записью");
    };
    *pga = 4;
    *sample_rate = SampleRateHz(3750);
    let conflicting = parquet_round_trip(&conflicting);
    let matching = parquet_round_trip(&matching);

    let first_end = *conflicting.capture.as_ref().unwrap().periods[0].ticks.end();
    let first_end_sec = seconds(first_end, BASE);
    let second_start_sec = seconds(BOUNDARY, BASE);
    let duration = seconds(conflicting.samples.last().unwrap().tick, BASE);
    let label = format!(
        "расхождение настроек эпохи 1 · кадры с тика {BASE}, PGA ×1, 2000 Гц · допуск DRDY на тике {}, PGA ×4, 3750 Гц · тики сэмплов {BASE}–{first_end}",
        BASE - 8000
    );
    for use_spline in [false, true] {
        let (app, output) = render(conflicting.clone(), use_spline, &[]);
        assert_shown(&output, "Захват");
        let view = app.view_data().unwrap();
        let plot = CapturePlot::new(&view, true);
        let marks: Vec<_> = plot
            .marks
            .iter()
            .filter(|mark| mark.label.starts_with("расхождение настроек"))
            .collect();
        assert_eq!(marks.len(), 1);
        assert!(marks[0].is_warning);
        assert_eq!((marks[0].from, marks[0].to), (0.0, first_end_sec));
        assert_eq!(marks[0].label, label);

        let [first, second] = plot.spans.as_slice() else {
            panic!("ожидались две эпохи с осциллограммой");
        };
        assert_eq!(
            first.samples.len() + second.samples.len(),
            conflicting.samples.len()
        );
        assert!(!first.has_continuous_capture && second.has_continuous_capture);
        let pll = app.compute_phase_points(second.keyphasor_ticks(&view.kp_ticks));
        let points = app.compute_order_points(second, &pll, BASE);
        assert!(points.len() >= 5);
        for point in points {
            assert!((point.rpm - 1500.0).abs() < 0.01);
            assert!((point.vv_ch0_1x.amplitude - 700.0).abs() < 0.2);
            assert!((point.vv_ch0_1x.phase + 0.4).abs() < 0.001);
        }

        let (rect, _) = graph_lines(&output, CH0_COLOR).next().unwrap();
        let x = |t| rect.left() + (t / duration) as f32 * rect.width();
        assert!(graph_lines(&output, WARNING_COLOR).any(|(_, points)| {
            (points[0].x + 1.5 - x(0.0)).abs() < 0.1 && (points[1].x - 1.5 - x(first_end_sec)).abs() < 0.1
        }));
        assert_disconnected_lines(
            &output,
            CH0_COLOR,
            duration,
            &[first_end_sec.midpoint(second_start_sec)],
        );

        let (_, control) = render(matching.clone(), use_spline, &[]);
        assert!(graph_lines(&control, WARNING_COLOR).all(|(_, points)| points[0].x > x(0.0)));
        for color in [RPM_COLOR, PLL_COLOR, AMP_COLOR] {
            let mut lines = graph_lines(&output, color).peekable();
            assert!(lines.peek().is_some(), "ожидалась линия {color:?}");
            assert!(lines.all(|(_, points)| points[0].x >= x(second_start_sec) - 0.1));
            assert!(graph_lines(&control, color).any(|(_, points)| points[1].x < x(second_start_sec)));
        }
    }
}

#[test]
fn capture_plot_keeps_wave_when_journal_has_no_confirmed_ticks() {
    let mut rec = recording_with_gain_change();
    for coverage in [None, Some(BASE..BASE), Some(END + 1..END + REV)] {
        rec.capture.as_mut().unwrap().journal_coverage = coverage;
        let (app, output) = render(parquet_round_trip(&rec), false, &[SUMMARY_TITLE]);
        assert_shown(
            &output,
            "Целостность всей записи · нет подтверждённого покрытия журнала",
        );
        assert_shown(
            &output,
            "Сэмплы в подтверждённых участках · 0 · вне участков · 721",
        );
        let view = app.view_data().unwrap();
        let plot = CapturePlot::new(&view, true);
        let warnings: Vec<_> = plot.marks.iter().filter(|mark| mark.is_warning).collect();
        assert_eq!(warnings.len(), 1);
        assert_eq!((warnings[0].from, warnings[0].to), (0.0, seconds(END, BASE)));
        assert!(plot.spans.iter().all(|span| !span.has_continuous_capture));
        assert!(graph_lines(&output, CH0_COLOR).count() > 400);
        for color in [RPM_COLOR, PLL_COLOR, AMP_COLOR] {
            assert_eq!(graph_lines(&output, color).count(), 0);
        }

        let live = CapturePlot::new(&view, false);
        assert!(live.marks.iter().all(|mark| !mark.is_warning));
        assert!(live.spans.iter().all(|span| span.has_continuous_capture));
    }
}

#[test]
fn capture_epoch_verified_sample_counts_legacy_panel() {
    let rec = parquet_round_trip(&legacy_recording(&recording_with_gain_change()));
    assert!(rec.capture.is_none());
    let (app, output) = render(rec, false, &[]);
    assert!(!text_shapes(&output).any(|shape| shape.galley.text() == "Захват"));
    assert_shown(
        &output,
        "Целостность всей записи · покрытие журнала неизвестно · число потерь неизвестно · Длительность подтверждённых участков неизвестна",
    );
    assert_shown(
        &output,
        "Число сэмплов в подтверждённых участках и вне их неизвестно",
    );
    assert!(!text_shapes(&output).any(|shape| shape.galley.text().starts_with(VERIFIED_RANGES_TITLE)));
    let view = app.view_data().unwrap();
    let plot = CapturePlot::new(&view, true);
    assert!(plot.marks.is_empty());
    let [span] = plot.spans.as_slice() else {
        panic!("ожидался непрерывный участок")
    };
    assert_eq!(span.pga, 2);
    let pll = app.compute_phase_points(&view.kp_ticks);
    let points = app.compute_order_points(span, &pll, BASE);
    assert!(points.len() >= 2);
    assert!((points[0].vv_ch0_1x.amplitude - 1200.0).abs() < 0.1);
    assert!(graph_lines(&output, CH0_COLOR).count() > 400);
    assert!(graph_lines(&output, RPM_COLOR).count() >= 2);
    assert!(graph_lines(&output, PLL_COLOR).count() >= 2);
    assert!(graph_lines(&output, AMP_COLOR).count() >= 2);
}

#[test]
fn capture_plot_shows_frame_gaps_separately_from_adc_losses() {
    let mut rec = recording_with_gain_change();
    let after_tick = BASE + 8 * REV;
    let before_tick = after_tick - 8000;
    let lost_sample = BASE + 3 * REV + 8000;
    rec.samples.retain(|sample| sample.tick != lost_sample);
    let capture = rec.capture.as_mut().unwrap();
    capture.events.push(CaptureEvent::Loss(CaptureLoss {
        kind:       CaptureLossKind::SampleQueue,
        first_tick: lost_sample,
        last_tick:  lost_sample,
        count:      1,
    }));
    // Потеря кадров внутри эпохи может оставить обычный интервал DRDY.
    capture.frame_gaps = Some(vec![ReceivedFrameGap {
        missing_frames: 2,
        before_tick,
        after_tick,
    }]);
    let saved = parquet_round_trip(&rec);
    for use_spline in [false, true] {
        let (app, output) = render(
            saved.clone(),
            use_spline,
            &[SUMMARY_TITLE, "Пропущено кадров данных"],
        );
        assert_shown(&output, "Очередь сэмплов · 1");
        assert_shown(&output, "Пропущено кадров данных · 2");
        assert_shown(
            &output,
            &format!("Кадров 2 · тики соседних сэмплов {before_tick}–{after_tick}"),
        );

        let view = app.view_data().unwrap();
        let plot = CapturePlot::new(&view, true);
        let from = seconds(before_tick, BASE);
        let to = seconds(after_tick, BASE);
        assert!(plot.marks.iter().any(|mark| {
            mark.is_warning
                && (mark.from, mark.to) == (from, to)
                && mark.label
                    == format!("пропуск кадров данных (2), тики соседних сэмплов {before_tick}–{after_tick}")
        }));
        let left = plot
            .spans
            .iter()
            .find(|span| span.samples.last().unwrap().tick == before_tick)
            .unwrap();
        let right = plot
            .spans
            .iter()
            .find(|span| span.samples[0].tick == after_tick)
            .unwrap();
        for span in [left, right] {
            assert!(span.has_continuous_capture);
            assert_eq!(span.pga, 2);
            let pll = app.compute_phase_points(span.keyphasor_ticks(&view.kp_ticks));
            let points = app.compute_order_points(span, &pll, BASE);
            assert!(points.len() >= 2);
            for point in &points {
                assert!(point.t_to <= from || point.t_from >= to);
                assert!((point.rpm - 3000.0).abs() < 0.01);
                assert!((point.vv_ch0_1x.amplitude - 1200.0).abs() < 0.1);
                assert!((point.vv_ch0_1x.phase - 0.6).abs() < 0.001);
            }
        }
        let breaks = [seconds(lost_sample, BASE), (from + to) / 2.0];
        for color in [CH0_COLOR, RPM_COLOR, PLL_COLOR, AMP_COLOR] {
            assert_disconnected_lines(&output, color, seconds(END, BASE), &breaks);
        }
    }

    for (gaps, expected) in [
        (None, "Число пропущенных кадров данных неизвестно"),
        (Some(Vec::new()), "Пропущено кадров данных · 0"),
    ] {
        rec.capture.as_mut().unwrap().frame_gaps = gaps;
        let (_, output) = render(parquet_round_trip(&rec), false, &[SUMMARY_TITLE]);
        assert_shown(&output, expected);
        assert_shown(&output, "Очередь сэмплов · 1");
    }
}

#[test]
fn capture_plot_shows_all_epochs_and_confirmed_journal_with_selection() {
    let mut rec = recording_with_gain_change();
    rec.selection = Some(window_between(BOUNDARY + REV, END - REV));
    let first_missing = BASE + REV;
    let middle = first_missing + 16_000..=BOUNDARY - 8_000;
    rec.samples
        .retain(|sample| ![first_missing, first_missing + 8000].contains(&sample.tick));
    for sample in &mut rec.samples {
        if sample.tick >= BOUNDARY {
            sample.ch0.0 /= 2;
        }
        // Крайние отсчёты лежат за пределами полных оборотов. По счётчику
        // видно, что выделение захватило оба и исключило соседние участки.
        if [first_missing - 8_000, *middle.start()].contains(&sample.tick) {
            sample.ch0.0 = 8_388_607;
        }
        if [*middle.end(), BOUNDARY].contains(&sample.tick) {
            sample.ch0.0 = -8_388_608;
        }
    }
    let capture = rec.capture.as_mut().unwrap();
    capture.periods[1].epoch = Some(CaptureEpoch(3));
    capture.journal_coverage = Some(BASE + 1..END - 1);
    capture.frame_gaps = Some(vec![ReceivedFrameGap {
        missing_frames: 1,
        before_tick:    first_missing - 8000,
        after_tick:     first_missing + 16000,
    }]);
    let armed = |tick, epoch, sample_rate, pga| {
        CaptureEvent::Transition {
            tick,
            state: CaptureState::Armed {
                epoch: CaptureEpoch(epoch),
                sample_rate: SampleRateHz(sample_rate),
                pga,
            },
        }
    };
    capture.events = vec![
        armed(BASE - 5, 1, 2000, 2),
        CaptureEvent::Transition {
            tick:  BOUNDARY - 7000,
            state: CaptureState::Paused(CapturePause::Reconfiguration),
        },
        armed(BOUNDARY - 6000, 2, 500, 4),
        armed(BOUNDARY - 1000, 3, 1000, 8),
    ];

    let middle_label = format!(
        "0.021000–0.239500 с · тики сэмплов {}–{}",
        middle.start(),
        middle.end(),
    );
    let (app, output) = render(
        parquet_round_trip(&rec),
        false,
        &[SUMMARY_TITLE, VERIFIED_RANGES_TITLE, &middle_label],
    );
    assert_shown(&output, "Целостность всей записи · неполное покрытие журнала");
    assert_shown(
        &output,
        "Длительность подтверждённых участков · 0.476500 с · 99.27 % времени записи",
    );
    assert_shown(
        &output,
        "Сэмплы в подтверждённых участках · 717 · вне участков · 2",
    );
    assert_shown(&output, &format!("[{}, {})", BASE + 1, END - 1));
    let epochs: Vec<_> = text_shapes(&output)
        .map(|shape| shape.galley.text())
        .filter(|text| text.starts_with("Эпоха "))
        .collect();
    assert_eq!(
        epochs,
        [
            format!(
                "Эпоха 1 · PGA ×2 · 2000 Гц · допуск DRDY на тике {} · тики сэмплов {BASE}–{} · до первого сэмпла 5 тиков (0.000000313 с) · принято сэмплов 478 · предельные коды ADS1256 · ch0 3 · ch1 0 · принято меток оборота 12 · Длительность подтверждённых участков · 0.237500 с · 99.16 % времени эпохи · Сэмплы в подтверждённых участках · 477 · вне участков · 1 · фактическая частота по подтверждённым участкам 2000.000 Гц · интервалы между сэмплами · p99 8000 тиков (0.000500000 с) · максимум 24000 тиков (0.001500000 с)",
                BASE - 5,
                BOUNDARY - 8000
            ),
            format!(
                "Эпоха 2 · PGA ×4 · 500 Гц · допуск DRDY на тике {} · интервал до первого сэмпла неизвестен · принято сэмплов 0 · предельные коды ADS1256 · ch0 0 · ch1 0 · принято меток оборота 0 · Длительность подтверждённых участков · 0.000000 с · доля времени эпохи неопределённа · Сэмплы в подтверждённых участках · 0 · вне участков · 0 · фактическая частота по подтверждённым участкам неизвестна · интервалы между сэмплами не измерены",
                BOUNDARY - 6000
            ),
            format!(
                "Эпоха 3 · PGA ×8 · 1000 Гц · допуск DRDY на тике {} · тики сэмплов {BOUNDARY}–{END} · до первого сэмпла 1000 тиков (0.000062500 с) · принято сэмплов 241 · предельные коды ADS1256 · ch0 1 · ch1 0 · принято меток оборота 13 · Длительность подтверждённых участков · 0.239000 с · 99.58 % времени эпохи · Сэмплы в подтверждённых участках · 240 · вне участков · 1 · фактическая частота по подтверждённым участкам 1000.000 Гц · интервалы между сэмплами · p99 16000 тиков (0.001000000 с) · максимум 16000 тиков (0.001000000 с)",
                BOUNDARY - 1000
            ),
        ]
    );

    assert_shown(&output, "Непрерывные подтверждённые участки · 3");
    for (bounds, first, last, settings) in [
        (
            "0.000500–0.019500",
            BASE + 8000,
            first_missing - 8000,
            "PGA ×2 · номинал 2000 Гц · фактически 2000.000 Гц · меток оборота 0",
        ),
        (
            "0.021000–0.239500",
            first_missing + 16000,
            BOUNDARY - 8000,
            "PGA ×2 · номинал 2000 Гц · фактически 2000.000 Гц · меток оборота 10",
        ),
        (
            "0.240000–0.479000",
            BOUNDARY,
            END - 16000,
            "PGA ×8 · номинал 1000 Гц · фактически 1000.000 Гц · меток оборота 12",
        ),
    ] {
        assert_shown(
            &output,
            &format!("{bounds} с · тики сэмплов {first}–{last} · {settings}"),
        );
    }

    let expected = window_between(*middle.start(), *middle.end());
    assert_eq!(app.chart.visible_selection(), Some(&expected));
    let estimate = app.run_estimate.as_ref().unwrap();
    assert_eq!(estimate.window, expected);
    let (run, _) = estimate.result.as_ref().unwrap();
    assert!((run.vector.amplitude - 1200.0).abs() < 0.2, "{run}");
    assert!((run.vector.phase - 0.6).abs() < 0.001, "{run}");
    assert!((run.rpm.as_f64() - 3000.0).abs() < 0.01, "{run}");
    assert_eq!(run.saturated_samples.0, 2);
    assert_shown(
        &output,
        &format!(
            "Целостность подтверждена · тики окна {}–{} · принято сэмплов 438 · из них в оценке 1× 320 · PGA 2 · номинальная частота АЦП 2000 Гц (настройки периода захвата) · фактическая частота сэмплов 2000.000 Гц",
            middle.start(),
            middle.end()
        ),
    );
}

#[test]
fn capture_plot_verified_ranges_show_actual_sample_rate() {
    let mut rec = recording_with_gain_change();
    let second = BASE + 64_000;
    let singleton = BASE + 176_000;
    let first_step = 8_016;
    let second_step = 15_968;
    rec.samples.truncate(10);
    let ticks = (0..4)
        .map(|i| BASE + i * first_step)
        .chain((0..5).map(|i| second + i * second_step))
        .chain([singleton]);
    for (sample, tick) in rec.samples.iter_mut().zip(ticks) {
        sample.tick = tick;
    }
    rec.kp_ticks.clear();
    let capture = rec.capture.as_mut().unwrap();
    capture.periods[0].ticks = BASE..=BASE + 3 * first_step;
    capture.periods[1].ticks = second..=singleton;
    capture.journal_coverage = Some(BASE..singleton + 1);
    capture.events = capture
        .periods
        .iter()
        .map(|period| {
            CaptureEvent::Transition {
                tick:  *period.ticks.start(),
                state: CaptureState::Armed {
                    epoch:       period.epoch.unwrap(),
                    sample_rate: period.sample_rate,
                    pga:         period.pga,
                },
            }
        })
        .collect();

    let (_, output) = render(
        parquet_round_trip(&rec),
        false,
        &[SUMMARY_TITLE, VERIFIED_RANGES_TITLE],
    );
    assert_shown(&output, "Непрерывные подтверждённые участки · 3");
    for (bounds, first, last, settings) in [
        (
            "0.000000–0.001503",
            BASE,
            BASE + 3 * first_step,
            "PGA ×2 · номинал 2000 Гц · фактически 1996.008 Гц · меток оборота 0",
        ),
        (
            "0.004000–0.007992",
            second,
            second + 4 * second_step,
            "PGA ×8 · номинал 1000 Гц · фактически 1002.004 Гц · меток оборота 0",
        ),
        (
            "0.011000–0.011000",
            singleton,
            singleton,
            "PGA ×8 · номинал 1000 Гц · фактическая частота неизвестна · меток оборота 0",
        ),
    ] {
        assert_shown(
            &output,
            &format!("{bounds} с · тики сэмплов {first}–{last} · {settings}"),
        );
    }
}

#[test]
fn capture_plot_shows_loss_counts_and_holes_in_journal_coverage() {
    let mut rec = recording_with_gain_change();
    let capture = rec.capture.as_mut().unwrap();
    capture.journal_coverage = Some(BASE - 100..END + 100);
    let gap_from = BASE + 3 * REV;
    let gap_to = BASE + 4 * REV;
    capture.events = vec![
        CaptureEvent::Loss(CaptureLoss {
            kind:       CaptureLossKind::SampleQueue,
            first_tick: BASE + REV,
            last_tick:  BASE + REV,
            count:      2,
        }),
        CaptureEvent::JournalGap(CaptureJournalGap {
            first_tick:          gap_from,
            last_tick:           gap_to,
            omitted_transitions: 2,
            losses:              CaptureLosses {
                sample_queue:    3,
                keyphasor_queue: 4,
                sample_spi:      5,
                sample_untimed:  6,
                drdy_timeouts:   7,
            },
        }),
        CaptureEvent::JournalGap(CaptureJournalGap {
            first_tick:          END - 99,
            last_tick:           END + 1,
            omitted_transitions: 1,
            losses:              CaptureLosses {
                sample_queue: 8,
                ..Default::default()
            },
        }),
    ];
    let (_, output) = render(parquet_round_trip(&rec), false, &[SUMMARY_TITLE]);
    for expected in [
        "Целостность всей записи · неполное покрытие журнала",
        &format!("[{BASE}, {gap_from})"),
        &format!("[{}, {})", gap_to + 1, END - 99),
        "Очередь сэмплов · 5 (8)",
        "Очередь меток оборота · 4",
        "Ошибки RDATA · 5",
        "Отсчёты без тика · 6",
        "Таймауты DRDY · 7",
    ] {
        assert_shown(&output, expected);
    }
}

#[test]
fn capture_plot_shows_recovery_timeline_in_tick_order() {
    let mut rec = recording_with_gain_change();
    let failed = BOUNDARY - REV;
    let recovering = failed + 1;
    let after_reset = BOUNDARY - 160_000;
    let reconfiguring = after_reset + 3_000;
    let gap_from = BOUNDARY - 80_000;
    let gap_to = BOUNDARY - 40_000;
    let after_gap = BOUNDARY - 8_000;
    rec.samples
        .retain(|sample| !(failed..BOUNDARY).contains(&sample.tick));
    let capture = rec.capture.as_mut().unwrap();
    capture.periods[0].ticks = BASE..=failed - 8_000;
    capture.periods[1].epoch = Some(CaptureEpoch(4));
    let armed = |tick, epoch, sample_rate, pga| {
        CaptureEvent::Transition {
            tick,
            state: CaptureState::Armed {
                epoch: CaptureEpoch(epoch),
                sample_rate: SampleRateHz(sample_rate),
                pga,
            },
        }
    };
    capture.events = vec![
        armed(after_gap, 4, 1000, 8),
        CaptureEvent::Loss(CaptureLoss {
            kind:       CaptureLossKind::SampleSpi,
            first_tick: failed,
            last_tick:  failed,
            count:      1,
        }),
        CaptureEvent::Transition {
            tick:  reconfiguring,
            state: CaptureState::Paused(CapturePause::Reconfiguration),
        },
        CaptureEvent::JournalGap(CaptureJournalGap {
            first_tick:          gap_from,
            last_tick:           gap_to,
            omitted_transitions: 2,
            losses:              CaptureLosses::default(),
        }),
        CaptureEvent::Transition {
            tick:  recovering,
            state: CaptureState::Paused(CapturePause::Recovering(CaptureFault::Spi)),
        },
        armed(after_reset, 2, 2000, 2),
    ];

    let (app, output) = render(parquet_round_trip(&rec), false, &[SUMMARY_TITLE, TIMELINE_TITLE]);
    assert_shown(&output, "Захват");
    assert_shown(
        &output,
        &format!(
            "Эпоха 2 · PGA ×2 · 2000 Гц · допуск DRDY на тике {after_reset} · интервал до первого сэмпла неизвестен · принято сэмплов 0 · предельные коды ADS1256 · ch0 0 · ch1 0 · принято меток оборота 0 · Длительность подтверждённых участков · 0.000000 с · доля времени эпохи неопределённа · Сэмплы в подтверждённых участках · 0 · вне участков · 0 · фактическая частота по подтверждённым участкам неизвестна · интервалы между сэмплами не измерены"
        ),
    );
    let view = app.view_data().unwrap();
    let plot = CapturePlot::new(&view, true);
    let rendered: Vec<_> = text_shapes(&output).map(|shape| shape.galley.text()).collect();
    let mut after = 0;
    for (from, to, warning, mark, label) in [
        (
            failed,
            failed + 1,
            true,
            format!("ошибки чтения RDATA (1) на тиках {failed}–{failed}"),
            None,
        ),
        (
            recovering,
            after_reset,
            true,
            format!("пауза захвата (ошибка SPI), тик {recovering}"),
            Some(format!(
                "Восстановление · пауза захвата (ошибка SPI), тик {recovering}"
            )),
        ),
        (
            after_reset,
            after_reset,
            false,
            format!("начало эпохи захвата, тик {after_reset}"),
            Some(format!("Допуск DRDY · эпоха 2 · тик {after_reset}")),
        ),
        (
            reconfiguring,
            gap_to + 1,
            true,
            format!("пауза захвата (смена настроек), тик {reconfiguring}"),
            None,
        ),
        (
            gap_from,
            gap_to + 1,
            true,
            format!("пропуск журнала на тиках {gap_from}–{gap_to}"),
            Some(format!(
                "пропуск журнала на тиках {gap_from}–{gap_to} · пропущено переходов 2"
            )),
        ),
        (
            after_gap,
            after_gap,
            false,
            format!("начало эпохи захвата, тик {after_gap}"),
            Some(format!("Допуск DRDY · эпоха 4 · тик {after_gap}")),
        ),
    ] {
        assert!(
            plot.marks.iter().any(|entry| {
                entry.from == seconds(from, BASE)
                    && entry.to == seconds(to, BASE)
                    && entry.is_warning == warning
                    && entry.label == mark
            }),
            "{mark}"
        );
        let label = label.as_deref().unwrap_or(&mark);
        after += rendered[after..]
            .iter()
            .position(|&text| text.contains(label))
            .unwrap_or_else(|| panic!("ожидался {label:?}, показано {rendered:?}"))
            + 1;
    }
}

#[test]
fn capture_plot_navigates_from_journal_without_changing_run_window() {
    let mut rec = recording_with_gain_change();
    let selection = window_between(BASE + 2 * REV, BASE + 4 * REV);
    rec.selection = Some(selection.clone());
    let pause = BOUNDARY - 7 * REV;
    rec.samples
        .retain(|sample| !(pause..BOUNDARY).contains(&sample.tick));
    let capture = rec.capture.as_mut().unwrap();
    capture.periods[0].ticks = BASE..=pause - 8_000;
    let gap_from = BASE - REV;
    let gap_to = BASE + REV;
    capture.events = vec![
        CaptureEvent::JournalGap(CaptureJournalGap {
            first_tick:          gap_from,
            last_tick:           gap_to,
            omitted_transitions: 1,
            losses:              CaptureLosses::default(),
        }),
        CaptureEvent::Transition {
            tick:  pause,
            state: CaptureState::Paused(CapturePause::Reconfiguration),
        },
        CaptureEvent::Transition {
            tick:  BOUNDARY,
            state: CaptureState::Armed {
                epoch:       CaptureEpoch(2),
                sample_rate: SampleRateHz(1000),
                pga:         8,
            },
        },
    ];
    let rec = parquet_round_trip(&rec);
    let window = window_between(BOUNDARY + 2 * REV, BOUNDARY + 8 * REV);
    for (label, from, to, expected_fraction) in [
        (
            format!(
                "тики {pause}–{BOUNDARY} · 0.100000000–0.240000000 с · пауза захвата (смена настроек), тик {pause} · длительность 2240000 тиков (0.140000000 с)"
            ),
            pause,
            BOUNDARY,
            1.0 / 1.2,
        ),
        (
            format!(
                "тики {BASE}–{} · 0.000000000–{duration:.9} с · пропуск журнала на тиках {gap_from}–{gap_to} · пропущено переходов 1 · длительность 320001 тиков ({duration:.9} с)",
                gap_to + 1,
                duration = seconds(gap_to + 1, BASE)
            ),
            BASE,
            gap_to + 1,
            1.0 / 6.0,
        ),
    ] {
        let (app, output) = render_with_chart(
            rec.clone(),
            false,
            &[SUMMARY_TITLE, TIMELINE_TITLE, &label],
            |chart| {
                chart.open_run(
                    crate::strip::RunPreview {
                        window:  window.clone(),
                        channel: Channel::Ch1,
                    },
                    seconds(END, BASE),
                );
            },
        );
        assert_eq!(app.chart.selection.as_ref(), Some(&selection));
        assert_eq!(app.chart.visible_selection(), Some(&window));
        let estimate = app.run_estimate.as_ref().unwrap();
        assert_eq!(estimate.channel, Channel::Ch1);
        assert_eq!(estimate.window, window);
        assert!(estimate.result.is_ok());
        let center = seconds(from, BASE).midpoint(seconds(to, BASE));
        assert_eq!(app.chart.locked_cursor_t, Some(center));
        let (rect, points) = graph_lines(&output, WARNING_COLOR)
            .min_by(|(_, a), (_, b)| a[0].x.total_cmp(&b[0].x))
            .unwrap_or_else(|| panic!("не видна отметка события {label:?}"));
        let width = (points[1].x - points[0].x - 3.0) / rect.width();
        assert!((width - expected_fraction).abs() < 0.01, "{label} · {width}");
    }
}

#[test]
fn capture_pause_duration_panel() {
    let rec = parquet_round_trip(&recording_with_capture_pauses());
    let (_, output) = render(rec, false, &[SUMMARY_TITLE, TIMELINE_TITLE]);
    let timeline = text_shapes(&output)
        .map(|shape| shape.galley.text())
        .filter(|line| {
            (line.starts_with("тики ") && line.contains("· пауза захвата")) || line.contains("· Допуск DRDY")
        });
    assert_capture_pause_duration_rows(timeline);
}

#[test]
fn capture_pause_unknown_end_panel() {
    for omitted in [0, 1] {
        let rec = parquet_round_trip(&recording_with_capture_pause_and_gap(omitted));
        let (_, output) = render(rec, false, &[SUMMARY_TITLE, TIMELINE_TITLE]);
        assert_capture_pause_end(text_shapes(&output).map(|shape| shape.galley.text()), omitted);
    }
}

#[test]
fn capture_pause_totals_panel() {
    for (rec, expected) in capture_rig::capture_pause_totals_cases() {
        let (_, output) = render(parquet_round_trip(&rec), false, &[SUMMARY_TITLE]);
        let rows: Vec<_> = text_shapes(&output)
            .map(|shape| shape.galley.text())
            .filter(|row| row.starts_with("Паузы захвата · "))
            .collect();
        assert_eq!(rows, expected);
    }
}

#[test]
fn capture_unconfirmed_journal_duration_panel() {
    for (rec, expected) in capture_rig::capture_unconfirmed_journal_duration_cases() {
        let (_, output) = render(parquet_round_trip(&rec), false, &[SUMMARY_TITLE]);
        let rows: Vec<_> = text_shapes(&output)
            .filter_map(|shape| {
                shape
                    .galley
                    .text()
                    .strip_prefix("Время без подтверждённого покрытия журнала · ")
            })
            .collect();
        assert_eq!(rows, [expected]);
    }
}

#[test]
fn capture_longest_unconfirmed_journal_range_panel() {
    for (rec, expected) in capture_rig::capture_longest_unconfirmed_journal_range_cases() {
        let (_, output) = render(parquet_round_trip(&rec), false, &[SUMMARY_TITLE]);
        assert_shown(
            &output,
            &format!("Самый длинный интервал без подтверждённого покрытия журнала · {expected}"),
        );
    }
}

#[test]
fn capture_omitted_journal_transitions_panel() {
    for (rec, expected) in capture_rig::capture_omitted_journal_transitions_cases() {
        let (_, output) = render(parquet_round_trip(&rec), false, &[SUMMARY_TITLE]);
        assert_shown(&output, &format!("Пропущено переходов журнала · {expected}"));
    }
}

#[test]
fn capture_plot_epoch_interval_stats_matches_cli_rows() {
    let rec = parquet_round_trip(&recording_with_epoch_interval_stats());
    let (_, output) = render(rec, false, &[SUMMARY_TITLE]);
    assert_epoch_interval_rows(text_shapes(&output).map(|shape| shape.galley.text()));
}

#[test]
fn capture_epoch_keyphasor_counts_panel() {
    let rec = recording_with_epoch_keyphasor_counts();
    let (_, output) = render(parquet_round_trip(&rec), false, &[SUMMARY_TITLE]);
    let epochs: Vec<_> = text_shapes(&output)
        .map(|shape| shape.galley.text())
        .filter(|row| row.starts_with("Эпоха "))
        .collect();
    assert_eq!(epochs.len(), 2);
    for (i, row) in epochs.iter().enumerate() {
        assert!(row.starts_with(&format!("Эпоха {} ·", i + 1)), "{row}");
        assert!(row.contains("· принято меток оборота 2 ·"), "{row}");
    }
    assert_shown(&output, "Периоды захвата · Принято меток оборота вне границ сэмплов эпох · 2");

    let (_, output) = render(parquet_round_trip(&legacy_recording(&rec)), false, &[]);
    assert_shown(&output, "Число меток оборота по эпохам и между ними неизвестно");
    assert!(text_shapes(&output).all(|shape| !shape.galley.text().starts_with("Эпоха ")));
}

#[test]
fn capture_epoch_frame_gaps_panel() {
    let rec = parquet_round_trip(&recording_with_epoch_frame_gaps());
    let (_, output) = render(rec, false, &[SUMMARY_TITLE]);
    assert_epoch_frame_gap_rows(text_shapes(&output).map(|shape| shape.galley.text()));
}

#[test]
fn capture_epoch_journal_coverage_panel() {
    let rec = parquet_round_trip(&capture_rig::recording_with_epoch_journal_coverage());
    let (_, output) = render(rec, false, &[SUMMARY_TITLE]);
    capture_rig::assert_epoch_journal_coverage_rows(text_shapes(&output).map(|shape| shape.galley.text()));
}

#[test]
fn capture_selected_journal_coverage_panel() {
    let (mut rec, windows) = capture_rig::selected_journal_coverage_fixture();
    for (from, to, expected) in windows {
        let window = window_between(from, to);
        rec.selection = Some(window.clone());
        let (app, output) = render(parquet_round_trip(&rec), false, &[]);
        let measured = app.run_estimate.as_ref().unwrap();
        assert!(measured.result.is_err());
        assert_eq!(app.chart.visible_selection(), Some(&window));
        assert_shown(
            &output,
            &format!("Подтверждённое покрытие журнала в выделении · {expected}"),
        );
    }
}

#[test]
fn capture_selected_longest_unconfirmed_journal_range_panel() {
    let (mut rec, windows) = capture_rig::selected_longest_unconfirmed_journal_fixture();
    let prefix = "Самый длинный интервал без подтверждённого покрытия журнала в выделении";
    for (from, to, expected) in windows {
        let window = window_between(from, to);
        rec.selection = Some(window.clone());
        let (app, output) = render(parquet_round_trip(&rec), false, &[]);
        assert!(app.run_estimate.as_ref().unwrap().result.is_err());
        assert_eq!(app.chart.visible_selection(), Some(&window));
        assert_shown(&output, &format!("{prefix} · {expected}"));
    }
    let mut window = window_between(BASE + 40_000, BASE + 96_000);
    window.t_from += 0.5 / SYSTIMER_HZ;
    rec.selection = Some(window);
    let (_, output) = render(parquet_round_trip(&rec), false, &[]);
    assert_shown(
        &output,
        &format!(
            "{prefix} · тики {}.500–{} · 23999.500 тиков (0.001499969 с)",
            BASE + 40_000,
            BASE + 64_000,
        ),
    );
}

#[test]
fn capture_selected_longest_unconfirmed_journal_link() {
    let (mut rec, windows) = capture_rig::selected_longest_unconfirmed_journal_fixture();
    let selection = window_between(BASE + REV, BASE + 4 * REV);
    rec.selection = Some(selection.clone());
    let duration = seconds(rec.samples.last().unwrap().tick, BASE);
    let rec = parquet_round_trip(&rec);
    let prefix = "Самый длинный интервал без подтверждённого покрытия журнала в выделении";
    let fractional_start = (40_000.5_f64) / SYSTIMER_HZ;
    let cases = [
        (1, None, Some(80_000..100_000)),
        (0, Some(fractional_start), Some(40_000..64_000)),
        (3, None, None),
    ];
    for (index, fractional, bounds) in cases {
        let (from, to, _) = &windows[index];
        let mut window = window_between(*from, *to);
        if let Some(start) = fractional {
            window.t_from = start;
        }
        let (app, output) = render_with_chart(rec.clone(), false, &[prefix], |chart| {
            chart.open_run(
                crate::strip::RunPreview {
                    window:  window.clone(),
                    channel: Channel::Ch1,
                },
                duration,
            );
        });
        if let Some(bounds) = bounds {
            let from = fractional.unwrap_or(seconds(BASE + bounds.start, BASE));
            let to = seconds(BASE + bounds.end, BASE);
            let marker = app.chart.capture_focus.as_ref().unwrap();
            assert!((marker.from - from).abs() < 1e-12);
            assert!((marker.to - to).abs() < 1e-12);
            assert!((app.chart.locked_cursor_t.unwrap() - from.midpoint(to)).abs() < 1e-12);
            assert_shown(&output, &marker.label);
            assert_shown(&output, "Захват");
            assert!(graph_lines(&output, WARNING_COLOR).any(|(_, [left, right])| right.x - left.x > 3.1));
        } else {
            assert!(app.chart.capture_focus.is_none());
            assert!(app.chart.locked_cursor_t.is_none());
            assert_shown(&output, &format!("{prefix} · {}", windows[index].2));
        }
        assert_eq!(app.chart.selection.as_ref(), Some(&selection));
        assert_eq!(app.chart.visible_selection(), Some(&window));
        let estimate = app.run_estimate.as_ref().unwrap();
        assert_eq!(estimate.window, window);
        assert_eq!(estimate.channel, Channel::Ch1);
    }
}

#[test]
fn capture_selected_epoch_journal_coverage_panel() {
    let (rec, _, _) = capture_rig::selected_epoch_journal_coverage_fixture();
    let rec = parquet_round_trip(&rec);
    let window = rec.selection.clone().unwrap();
    let (app, output) = render(rec, false, &[SUMMARY_TITLE]);
    assert_eq!(app.chart.visible_selection(), Some(&window));
    capture_rig::assert_selected_epoch_journal_coverage_rows(
        text_shapes(&output).map(|shape| shape.galley.text()),
    );
}

#[test]
fn capture_selected_epoch_journal_sample_counts_panel() {
    for (mut rec, from, to, expected) in capture_rig::selected_epoch_journal_sample_count_cases() {
        let window = window_between(from, to);
        rec.selection = Some(window.clone());
        let sections = if rec.capture.is_some() {
            &[SUMMARY_TITLE][..]
        } else {
            &[]
        };
        let (app, output) = render(parquet_round_trip(&rec), false, sections);
        let rows: Vec<_> = text_shapes(&output)
            .map(|shape| shape.galley.text())
            .filter(|row| row.starts_with("Сэмплы в выделении"))
            .collect();
        assert_eq!(rows, expected);
        assert_eq!(app.chart.visible_selection(), Some(&window));
    }
}

#[test]
fn capture_selected_journal_keyphasor_counts_panel() {
    let prefix = "Метки оборота в выделении · с подтверждённым журналом ";
    for (mut rec, from, to, expected) in capture_rig::selected_journal_keyphasor_count_cases() {
        let window = window_between(from, to);
        rec.selection = Some(window.clone());
        let (app, output) = render(parquet_round_trip(&rec), false, &[]);
        let rows = text_shapes(&output).filter_map(|shape| shape.galley.text().strip_prefix(prefix));
        assert_eq!(rows.collect::<Vec<_>>(), [expected]);
        assert_eq!(app.chart.visible_selection(), Some(&window));
    }
}

#[test]
fn capture_selected_journal_loss_counts_panel() {
    for (mut rec, from, to, expected) in capture_rig::selected_journal_loss_count_cases() {
        rec.selection = Some(window_between(from, to));
        let (_, output) = render(parquet_round_trip(&rec), false, &[]);
        capture_rig::assert_selected_journal_loss_rows(
            text_shapes(&output).map(|shape| shape.galley.text()),
            expected,
        );
        if from == to {
            // Окно между тиками исключает одиночное событие на исходной границе.
            let offset = (from - BASE) as f64;
            rec.selection = Some(Selection {
                t_from: (offset + 0.25) / SYSTIMER_HZ,
                t_to:   (offset + 0.75) / SYSTIMER_HZ,
            });
            let (_, output) = render(parquet_round_trip(&rec), false, &[]);
            let mut expected = expected.to_vec();
            expected[2] = "Очередь сэмплов · 0";
            capture_rig::assert_selected_journal_loss_rows(
                text_shapes(&output).map(|shape| shape.galley.text()),
                &expected,
            );
        }
    }
}

#[test]
fn capture_selected_frame_gaps_panel() {
    for (mut rec, from, to, expected) in capture_rig::selected_frame_gap_cases() {
        rec.selection = Some(window_between(from, to));
        let (_, output) = render(parquet_round_trip(&rec), false, &[]);
        capture_rig::assert_selected_frame_gap_row(
            text_shapes(&output).map(|shape| shape.galley.text()),
            expected,
        );
        if from == BOUNDARY && to == BOUNDARY {
            // Доли тика сразу за сэмплом уже лежат внутри следующего разрыва.
            let offset = (from - BASE) as f64;
            rec.selection = Some(Selection {
                t_from: (offset + 0.25) / SYSTIMER_HZ,
                t_to:   (offset + 0.75) / SYSTIMER_HZ,
            });
            let (_, output) = render(parquet_round_trip(&rec), false, &[]);
            capture_rig::assert_selected_frame_gap_row(
                text_shapes(&output).map(|shape| shape.galley.text()),
                "0 · через края (полные счётчики) 3",
            );
        }
    }
}

#[test]
fn capture_selected_omitted_journal_transitions_panel() {
    for (mut rec, from, to, expected) in capture_rig::selected_omitted_journal_transitions_cases() {
        rec.selection = Some(window_between(from.max(BASE), to));
        let (_, output) = render(parquet_round_trip(&rec), false, &[]);
        capture_rig::assert_selected_omitted_journal_transitions_row(
            text_shapes(&output).map(|shape| shape.galley.text()),
            expected,
        );
        if from == BOUNDARY + 2000 && from == to {
            // Между целыми тиками выделение всё ещё пересекает свёрнутый диапазон.
            let offset = (from - BASE) as f64;
            rec.selection = Some(Selection {
                t_from: (offset + 0.25) / SYSTIMER_HZ,
                t_to:   (offset + 0.75) / SYSTIMER_HZ,
            });
            let (_, output) = render(parquet_round_trip(&rec), false, &[]);
            capture_rig::assert_selected_omitted_journal_transitions_row(
                text_shapes(&output).map(|shape| shape.galley.text()),
                expected,
            );
        }
    }
}

#[test]
fn capture_selected_pause_totals_panel() {
    for (mut rec, from, to, expected) in capture_rig::selected_pause_totals_cases() {
        rec.selection = Some(window_between(from, to));
        let (_, output) = render(parquet_round_trip(&rec), false, &[]);
        capture_rig::assert_selected_pause_total_rows(
            text_shapes(&output).map(|shape| shape.galley.text()),
            expected,
        );
    }

    let mut rec = recording_with_capture_pauses();
    let pause = (BOUNDARY - 32_000 - BASE) as f64;
    rec.selection = Some(Selection {
        t_from: (pause + 0.25) / SYSTIMER_HZ,
        t_to:   (pause + 0.75) / SYSTIMER_HZ,
    });
    let (_, output) = render(parquet_round_trip(&rec), false, &[]);
    capture_rig::assert_selected_pause_total_rows(
        text_shapes(&output).map(|shape| shape.galley.text()),
        &["смена настроек · известная длительность 0.500 тиков (0.000000031 с) · с неизвестным концом 0"],
    );
}

#[test]
fn capture_selected_longest_confirmed_pause_panel() {
    let (mut rec, cases) = capture_rig::selected_longest_confirmed_pause_fixture();
    let saved = window_between(BASE, BASE + 4 * REV);
    rec.selection = Some(saved.clone());
    let rec = parquet_round_trip(&rec);
    let duration = seconds(END, BASE);
    for case in cases {
        let window = window_between(case.from, case.to);
        let clicks = case.pause.is_some().then_some(case.label.as_str());
        let (app, output) = render_with_chart(rec.clone(), false, clicks.as_slice(), |chart| {
            chart.open_run(
                crate::strip::RunPreview {
                    window:  window.clone(),
                    channel: Channel::Ch1,
                },
                duration,
            );
        });
        assert_shown(&output, &case.label);
        assert_eq!(app.chart.selection.as_ref(), Some(&saved));
        assert_eq!(app.chart.visible_selection(), Some(&window));
        if let Some(ticks) = case.pause {
            let from = seconds(ticks.start, BASE);
            let to = seconds(ticks.end, BASE);
            let mark = app.chart.capture_focus.as_ref().unwrap();
            assert_eq!(mark.label, case.label);
            assert!((mark.from - from).abs() < 1e-12);
            assert!((mark.to - to).abs() < 1e-12);
            assert!((app.chart.locked_cursor_t.unwrap() - from.midpoint(to)).abs() < 1e-12);
            assert_shown(&output, "Захват");
        } else {
            assert!(app.chart.capture_focus.is_none());
            assert!(app.chart.locked_cursor_t.is_none());
        }
    }
}

#[test]
fn capture_epoch_longest_unconfirmed_journal_range_panel() {
    let rec = parquet_round_trip(&capture_rig::recording_with_epoch_journal_gaps());
    let (_, output) = render(rec, false, &[SUMMARY_TITLE]);
    capture_rig::assert_epoch_longest_unconfirmed_journal_rows(
        text_shapes(&output).map(|shape| shape.galley.text()),
    );
}

#[test]
fn capture_epoch_verified_duration_panel() {
    let rec = parquet_round_trip(&recording_with_epoch_verified_duration());
    let (_, output) = render(rec, false, &[SUMMARY_TITLE]);
    assert_epoch_verified_duration_rows(text_shapes(&output).map(|shape| shape.galley.text()));
}

#[test]
fn capture_epoch_verified_sample_rate_panel() {
    for (rec, clipped) in [
        (recording_with_epoch_interval_stats(), false),
        (recording_with_epoch_verified_sample_counts(), true),
    ] {
        let (_, output) = render(parquet_round_trip(&rec), false, &[SUMMARY_TITLE]);
        capture_rig::assert_epoch_verified_sample_rate_rows(
            text_shapes(&output).map(|shape| shape.galley.text()),
            clipped,
        );
    }
}

#[test]
fn capture_epoch_settings_conflict_summary_panel() {
    for conflict in [true, false] {
        let rec = capture_rig::recording_for_epoch_settings_conflict_summary(conflict);
        let (_, output) = render(parquet_round_trip(&rec), false, &[SUMMARY_TITLE]);
        capture_rig::assert_epoch_settings_conflict_rows(
            text_shapes(&output).map(|shape| shape.galley.text()),
            conflict,
        );
    }
}

#[test]
fn capture_epoch_verified_sample_counts_panel() {
    let rec = parquet_round_trip(&recording_with_epoch_verified_sample_counts());
    let (_, output) = render(rec, false, &[SUMMARY_TITLE]);
    assert_epoch_verified_sample_count_rows(text_shapes(&output).map(|shape| shape.galley.text()));
}

#[test]
fn capture_epoch_longest_verified_range_panel() {
    let rec = parquet_round_trip(&recording_with_epoch_longest_verified_range());
    for (from, to, _) in LONGEST_VERIFIED_BOUNDS {
        let expected = window_between(from, to);
        let label = format!(
            "Самый длинный участок · {:.6}–{:.6} с",
            expected.t_from, expected.t_to
        );
        let (app, output) = render(rec.clone(), false, &[SUMMARY_TITLE, &label]);
        assert_eq!(app.chart.visible_selection(), Some(&expected));
        assert_eq!(app.run_estimate.as_ref().unwrap().window, expected);
        let selection_border = egui::Color32::from_rgba_premultiplied(35, 65, 128, 50);
        let duration = seconds(END, BASE);
        for time in [expected.t_from, expected.t_to] {
            assert!(graph_lines(&output, selection_border).any(|(rect, [top, bottom])| {
                let x = rect.left() + (time / duration) as f32 * rect.width();
                (top.x - x).abs() < 1.0 && top.x == bottom.x
            }));
        }
    }
}

#[test]
fn capture_epoch_first_sample_delay_panel() {
    let rec = parquet_round_trip(&recording_with_epoch_first_sample_delays());
    let (_, output) = render(rec, false, &[SUMMARY_TITLE]);
    assert_epoch_first_sample_delay_rows(text_shapes(&output).map(|shape| shape.galley.text()));
}

#[test]
fn capture_epoch_first_sample_delay_navigation() {
    let mut rec = recording_with_epoch_first_sample_delays();
    let selection = window_between(BASE + 8_100, BOUNDARY);
    rec.selection = Some(selection.clone());

    let mut delayed = rec.clone();
    let admission = delayed
        .capture
        .as_mut()
        .unwrap()
        .events
        .iter_mut()
        .find_map(|event| {
            match event {
                CaptureEvent::Transition {
                    tick,
                    state:
                        CaptureState::Armed {
                            epoch: CaptureEpoch(2),
                            ..
                        },
                } => Some(tick),
                _ => None,
            }
        })
        .unwrap();
    *admission -= 8_000;
    for (rec, from, to, duration) in [
        (&delayed, BOUNDARY - 8_000, BOUNDARY, "8000 тиков (0.000500000 с)"),
        (&rec, BOUNDARY, BOUNDARY, "0 тиков (0.000000000 с)"),
        (&rec, BASE - 8_000, BASE, "8000 тиков (0.000500000 с)"),
    ] {
        let label = format!("Допуск DRDY → первый сэмпл · тики {from}–{to} · {duration}");
        let (app, output) = render(parquet_round_trip(rec), false, &[SUMMARY_TITLE, &label]);
        let (start, end) = (seconds(from.max(BASE), BASE), seconds(to, BASE));
        let marker = app.chart.capture_focus.as_ref().unwrap();
        assert_eq!((marker.from, marker.to), (start, end));
        assert_eq!(marker.label, label);
        assert_eq!(app.chart.locked_cursor_t, Some(start.midpoint(end)));
        assert_eq!(app.chart.visible_selection(), Some(&selection));
        let rows: Vec<_> = text_shapes(&output).map(|shape| shape.galley.text()).collect();
        assert_eq!(
            rows.iter()
                .filter(|row| row.starts_with("Допуск DRDY → первый сэмпл"))
                .count(),
            2,
            "{rows:?}"
        );
        assert!(
            rows.iter().any(|row| {
                row.starts_with("Эпоха 3 ·") && row.contains("интервал до первого сэмпла неизвестен")
            }),
            "{rows:?}"
        );
        assert!(
            graph_lines(&output, egui::Color32::from_rgb(105, 170, 235))
                .next()
                .is_some()
        );
    }
}

#[test]
fn capture_epoch_losses_panel() {
    let rec = parquet_round_trip(&recording_with_epoch_losses());
    let (_, output) = render(rec, false, &[SUMMARY_TITLE]);
    let epochs_and_losses: Vec<_> = text_shapes(&output)
        .map(|shape| shape.galley.text())
        .filter(|row| {
            row.starts_with("Эпоха ")
                || row.starts_with("Потери")
                || row.starts_with("Очередь ")
                || row.starts_with("Ошибки RDATA")
                || row.starts_with("Отсчёты без тика")
                || row.starts_with("Таймауты DRDY")
        })
        .collect();
    assert_eq!(epochs_and_losses.len(), 10, "{epochs_and_losses:?}");
    assert!(epochs_and_losses[0].starts_with("Эпоха 1 ·"));
    assert_eq!(epochs_and_losses[1], "Потери по журналу · Очередь сэмплов · 2");
    assert!(epochs_and_losses[2].starts_with("Эпоха 2 ·"));
    assert_eq!(epochs_and_losses[3], "Потери по журналу · Очередь сэмплов · 5");
    assert_eq!(
        epochs_and_losses[4..],
        [
            "Потери, учтённые журналом в границах записи  │  Потери без привязки к эпохе · Очередь сэмплов · 7, Ошибки RDATA · 3",
            "Очередь сэмплов · 14",
            "Очередь меток оборота · 0",
            "Ошибки RDATA · 3",
            "Отсчёты без тика · 0",
            "Таймауты DRDY · 0",
        ]
    );
}

#[test]
fn capture_plot_jumps_to_keyphasor_interval() {
    let mut rec = recording_with_epoch_keyphasor_intervals();
    let selection = window_between(BOUNDARY, BOUNDARY + 6 * REV);
    rec.selection = Some(selection.clone());
    let window = window_between(BOUNDARY + REV, BOUNDARY + 7 * REV);
    let rec = parquet_round_trip(&rec);
    for (from, to, ticks, duration) in [
        (BASE + REV, BASE + 3 * REV, 640_000, "0.040000000 с"),
        (END - 4 * REV, END - REV, 960_000, "0.060000000 с"),
    ] {
        let link = format!("Макс. интервал меток · {duration}");
        let (app, output) = render_with_chart(rec.clone(), false, &[SUMMARY_TITLE, &link], |chart| {
            chart.open_run(
                crate::strip::RunPreview {
                    window:  window.clone(),
                    channel: Channel::Ch1,
                },
                seconds(END, BASE),
            );
        });
        let (start, end) = (seconds(from, BASE), seconds(to, BASE));
        assert_eq!(app.chart.locked_cursor_t, Some(start.midpoint(end)));
        let marker = app.chart.capture_focus.as_ref().unwrap();
        assert_eq!((marker.from, marker.to), (start, end));
        assert_eq!(
            marker.label,
            format!(
                "Максимальный интервал между метками оборота · тики {from}–{to} · {ticks} тиков ({duration})"
            )
        );
        assert!(
            graph_lines(&output, egui::Color32::from_rgb(105, 170, 235))
                .any(|(_, [left, right])| right.x - left.x > 3.1)
        );
        assert_eq!(app.chart.selection.as_ref(), Some(&selection));
        assert_eq!(app.chart.visible_selection(), Some(&window));
        let estimate = app.run_estimate.as_ref().unwrap();
        assert_eq!(estimate.channel, Channel::Ch1);
        assert_eq!(estimate.window, window);
        assert!(estimate.result.is_ok());
    }
}

#[test]
fn shortest_sample_interval_navigation() {
    let mut rec = capture_rig::recording_with_shortest_sample_intervals();
    let selection = window_between(BOUNDARY, BOUNDARY + 6 * REV);
    rec.selection = Some(selection.clone());
    let window = window_between(BOUNDARY + REV, BOUNDARY + 7 * REV);
    let rec = parquet_round_trip(&rec);
    for (from, to, ticks, duration) in [
        (BASE + REV, BASE + REV + 4_000, 4_000, "0.000250000 с"),
        (BOUNDARY, BOUNDARY + 12_000, 12_000, "0.000750000 с"),
    ] {
        let link = format!("Мин. интервал сэмплов · {duration}");
        let (app, output) = render_with_chart(rec.clone(), false, &[SUMMARY_TITLE, &link], |chart| {
            chart.open_run(
                crate::strip::RunPreview {
                    window:  window.clone(),
                    channel: Channel::Ch1,
                },
                seconds(END, BASE),
            );
        });
        let (start, end) = (seconds(from, BASE), seconds(to, BASE));
        assert_eq!(app.chart.locked_cursor_t, Some(start.midpoint(end)));
        let marker = app.chart.capture_focus.as_ref().unwrap();
        assert_eq!((marker.from, marker.to), (start, end));
        assert_eq!(
            marker.label,
            format!("Минимальный интервал между сэмплами · тики {from}–{to} · {ticks} тиков ({duration})")
        );
        assert!(
            graph_lines(&output, egui::Color32::from_rgb(105, 170, 235))
                .any(|(_, [left, right])| right.x - left.x > 3.1)
        );
        assert_eq!(
            text_shapes(&output)
                .filter(|shape| shape.galley.text().starts_with("Мин. интервал сэмплов"))
                .count(),
            2,
        );
        assert_eq!(app.chart.selection.as_ref(), Some(&selection));
        assert_eq!(app.chart.visible_selection(), Some(&window));
        let estimate = app.run_estimate.as_ref().unwrap();
        assert_eq!(estimate.channel, Channel::Ch1);
        assert_eq!(estimate.window, window);
        assert!(estimate.result.is_ok());
    }
}

#[test]
fn run_revolution_sample_count_extrema_links() {
    let mut rec = steady_rig::recording_with_revolution_sample_count_range();
    // Переносим первый сэмпл оборота 8 в оборот 7 и удаляем ещё один из оборота 8.
    // Вместе с оборотами 3 и 5 из исходной записи это даёт два совпадения для каждого экстремума.
    let mark = rec.kp_ticks[8];
    let sample = rec.samples.partition_point(|sample| sample.tick < mark);
    assert_eq!(rec.samples[sample].tick, mark);
    rec.samples[sample].tick -= 1;
    rec.samples.remove(sample + 1);
    let rec = parquet_round_trip(&rec);
    let window = rec.selection.clone().unwrap();
    assert_eq!(
        steady_rig::complete_revolution_sample_counts(&rec),
        [40, 41, 39, 38, 40, 41, 38, 40],
    );
    let origin = rec.samples[0].tick;
    let duration = seconds(rec.samples.last().unwrap().tick, origin);
    let channel = Channel::Ch1;
    for (link, index) in [("минимум 38", 5), ("максимум 41", 3)] {
        let (app, output) = render_with_chart(
            rec.clone(),
            false,
            &["Обороты в оценке 1× · CH1 · 8", link],
            |chart| {
                chart.open_run(
                    crate::strip::RunPreview {
                        window: window.clone(),
                        channel,
                    },
                    duration,
                );
            },
        );
        let from = seconds(rec.kp_ticks[index], origin);
        let to = seconds(rec.kp_ticks[index + 1], origin);
        let estimate = app.run_estimate.as_ref().unwrap();
        assert_eq!(
            estimate.focused_run_range,
            Some(Selection {
                t_from: from,
                t_to:   to,
            }),
        );
        assert_eq!(app.chart.locked_cursor_t, Some(from.midpoint(to)));
        assert_eq!(
            graph_lines(&output, egui::Color32::from_rgb(106, 220, 181)).count(),
            2
        );
        assert_eq!(app.chart.selection.as_ref(), Some(&window));
        assert_eq!(app.chart.visible_selection(), Some(&window));
        assert_eq!(estimate.window, window);
        assert_eq!(estimate.channel, channel);
    }
}

#[test]
fn run_revolution_sample_count_step_opens_earlier_pair() {
    let rec = parquet_round_trip(&steady_rig::recording_with_revolution_sample_count_range());
    let window = rec.selection.clone().unwrap();
    let origin = rec.samples[0].tick;
    let duration = seconds(rec.samples.last().unwrap().tick, origin);
    let channel = Channel::Ch1;
    let link = "Наибольшее изменение числа сэмплов IQ между соседними оборотами · -2 · 0.060000–0.100000 с";
    let (app, output) = render_with_chart(
        rec,
        false,
        &["Обороты в оценке 1× · CH1 · 8", link],
        |chart| {
            chart.open_run(
                crate::strip::RunPreview {
                    window: window.clone(),
                    channel,
                },
                duration,
            );
        },
    );
    let bounds = Selection {
        t_from: 0.060,
        t_to:   0.100,
    };
    let estimate = app.run_estimate.as_ref().unwrap();
    assert_eq!(estimate.focused_run_range.as_ref(), Some(&bounds));
    assert_eq!(
        app.chart.locked_cursor_t,
        Some(bounds.t_from.midpoint(bounds.t_to))
    );
    assert_eq!(
        graph_lines(&output, egui::Color32::from_rgb(106, 220, 181)).count(),
        2
    );
    assert_eq!(app.chart.selection.as_ref(), Some(&window));
    assert_eq!(app.chart.visible_selection(), Some(&window));
    assert_eq!(estimate.window, window);
    assert_eq!(estimate.channel, channel);
}

#[test]
fn run_rpm_extrema_navigation() {
    let mut rec = legacy_recording(&recording_with_gain_change());
    // Шаг меток растёт на 400 тиков за оборот. Границы окна режут два оборота.
    for (index, tick) in rec.kp_ticks.iter_mut().enumerate() {
        let index = index as u64;
        *tick += 200 * index * index.saturating_sub(1);
    }
    let selection = window_between(BASE + REV, BASE + 10 * REV);
    rec.selection = Some(selection.clone());
    let window = window_between(BASE + 5 * REV / 2, BASE + 19 * REV / 2);
    let rec = parquet_round_trip(&rec);
    let duration = seconds(rec.samples.last().unwrap().tick, BASE);
    let (run, _, revolutions) = crate::measure_recording_with_revolutions(
        &rec,
        Some(&window),
        crate::RunLimits::default(),
        Channel::Ch1,
    )
    .unwrap();
    assert_eq!(run.revolutions, 6);
    assert_eq!(revolutions.len(), run.revolutions);
    assert!(revolutions.first().unwrap().bounds.t_from > window.t_from);
    assert!(revolutions.last().unwrap().bounds.t_to < window.t_to);

    let mut by_speed: Vec<_> = revolutions.iter().collect();
    by_speed.sort_by(|a, b| a.rpm.as_f64().total_cmp(&b.rpm.as_f64()));
    let slowest = by_speed.first().unwrap();
    let fastest = by_speed.last().unwrap();
    assert_eq!(slowest.rpm, run.rpm_min);
    assert_eq!(fastest.rpm, run.rpm_max);
    assert_ne!(slowest.bounds, fastest.bounds);

    for (label, revolution) in [("Минимум", slowest), ("Максимум", fastest)] {
        let link = format!("{label} · {:.3} об/мин", revolution.rpm.as_f64());
        let (app, output) = render_with_chart(
            rec.clone(),
            false,
            &["Обороты в оценке 1×", &link],
            |chart| {
                chart.open_run(
                    crate::strip::RunPreview {
                        window:  window.clone(),
                        channel: Channel::Ch1,
                    },
                    duration,
                );
            },
        );
        assert_shown(&output, &revolution.to_string());
        assert_eq!(app.chart.selection.as_ref(), Some(&selection));
        assert_eq!(app.chart.visible_selection(), Some(&window));
        let estimate = app.run_estimate.as_ref().unwrap();
        assert_eq!(estimate.window, window);
        assert_eq!(estimate.channel, Channel::Ch1);
        assert_eq!(estimate.focused_run_range.as_ref(), Some(&revolution.bounds));
        assert_eq!(
            app.chart.locked_cursor_t,
            Some(revolution.bounds.t_from.midpoint(revolution.bounds.t_to))
        );
        let markers: Vec<_> = graph_lines(&output, egui::Color32::from_rgb(106, 220, 181)).collect();
        assert_eq!(markers.len(), 2);
        assert!(
            markers
                .iter()
                .all(|(rect, [top, _])| rect.x_range().contains(top.x))
        );
    }
}

#[test]
fn run_rpm_out_of_band_counts_panel() {
    let rec = parquet_round_trip(&steady_rig::recording_with_rpm_out_of_band_counts());
    let window = rec.selection.clone().unwrap();
    let duration = seconds(rec.samples.last().unwrap().tick, rec.samples[0].tick);
    let (app, output) = render_with_chart(rec, false, &["Обороты в оценке 1×"], |chart| {
        chart.open_run(
            crate::strip::RunPreview {
                window,
                channel: Channel::Ch0,
            },
            duration,
        );
    });
    let (run, _) = app.run_estimate.as_ref().unwrap().result.as_ref().unwrap();
    assert_eq!(run.revolutions, 52);
    let counts: Vec<_> = text_shapes(&output)
        .map(|shape| shape.galley.text())
        .filter(|row| row.starts_with("Полные обороты вне допуска"))
        .collect();
    assert_eq!(
        counts,
        ["Полные обороты вне допуска ±1 % от средней скорости окна · ниже 5 · выше 3"]
    );
}

#[test]
fn run_longest_rpm_out_of_band_sequence_on_chart() {
    let rec = parquet_round_trip(&steady_rig::recording_with_rpm_out_of_band_sequences());
    let window = rec.selection.clone().unwrap();
    let duration = seconds(rec.samples.last().unwrap().tick, rec.samples[0].tick);
    let (mut app, _) = render(rec, false, &[]);
    let channel = Channel::Ch0;
    for (side, count, from, to) in [("ниже", 8, 0.561606, 0.724387), ("выше", 7, 2.327438, 2.465150)]
    {
        app.chart.open_run(
            crate::strip::RunPreview {
                window: window.clone(),
                channel,
            },
            duration,
        );
        let label =
            format!("Самый длинный участок {side} допуска скорости · оборотов {count} · {from:.6}–{to:.6} с");
        let output = render_app(&mut app, &["Обороты в оценке 1× · CH0 · 151", &label]);
        assert_shown(&output, &label);
        let estimate = app.run_estimate.as_ref().unwrap();
        let bounds = estimate.focused_run_range.as_ref().unwrap();
        assert!((bounds.t_from - from).abs() < 0.0000005);
        assert!((bounds.t_to - to).abs() < 0.0000005);
        assert_eq!(
            app.chart.locked_cursor_t,
            Some(bounds.t_from.midpoint(bounds.t_to))
        );
        assert_eq!(
            graph_lines(&output, egui::Color32::from_rgb(106, 220, 181)).count(),
            2
        );
        assert_eq!(app.chart.visible_selection(), Some(&window));
        assert_eq!(estimate.window, window);
        assert_eq!(estimate.channel, channel);
    }
}

#[test]
fn run_half_window_speed_panel() {
    for odd in [false, true] {
        let rec = parquet_round_trip(&steady_rig::recording_with_half_window_speed(odd));
        let window = rec.selection.clone().unwrap();
        let duration = seconds(rec.samples.last().unwrap().tick, BASE);
        let (app, output) = render_with_chart(rec, false, &["Обороты в оценке 1×"], |chart| {
            chart.open_run(
                crate::strip::RunPreview {
                    window,
                    channel: Channel::Ch0,
                },
                duration,
            );
        });
        let estimate = app.run_estimate.as_ref().unwrap();
        let (_, revolutions) = estimate.result.as_ref().unwrap();
        let rpm: Vec<_> = revolutions
            .iter()
            .map(|revolution| revolution.rpm.as_f64())
            .collect();
        let mut rows = text_shapes(&output)
            .map(|shape| shape.galley.text())
            .filter(|row| row.starts_with("Сглаженная скорость по половинам окна"));
        steady_rig::assert_half_window_speed_row(
            rows.next().expect("сравнение скорости по половинам"),
            &rpm,
            odd,
        );
        assert_eq!(rows.next(), None);
    }
}

#[test]
fn run_half_window_iq_panel() {
    for odd in [false, true] {
        let rec = parquet_round_trip(&steady_rig::recording_with_half_window_iq(odd));
        let window = rec.selection.as_ref().unwrap();
        let duration = seconds(rec.samples.last().unwrap().tick, BASE);
        for (channel, constant) in [(Channel::Ch0, true), (Channel::Ch1, false)] {
            let (app, output) = render_with_chart(
                rec.clone(),
                false,
                &["Обороты в оценке 1×"],
                |chart| {
                    chart.open_run(
                        crate::strip::RunPreview {
                            window: window.clone(),
                            channel,
                        },
                        duration,
                    );
                },
            );
            let mut rows = text_shapes(&output)
                .map(|shape| shape.galley.text())
                .filter(|row| row.starts_with("Средние векторы 1× по половинам окна"));
            steady_rig::assert_half_window_iq_row(rows.next().expect("сравнение половин окна"), constant);
            assert_eq!(rows.next(), None);
            let estimate = app.run_estimate.as_ref().unwrap();
            let (run, _) = estimate.result.as_ref().unwrap();
            assert_eq!(run.revolutions, if odd { 9 } else { 8 });
            if odd && !constant {
                let mean = run.vector.to_complex();
                assert!((mean.re - 400.0 / 9.0).abs() < 0.25, "{mean}");
                assert!((mean.im - 2400.0 / 9.0).abs() < 0.25, "{mean}");
            }
        }
    }
}

#[test]
fn run_half_window_iq_spread_panel() {
    let rec = parquet_round_trip(&steady_rig::recording_with_half_window_iq_spread());
    let window = rec.selection.clone().unwrap();
    let duration = seconds(rec.samples.last().unwrap().tick, BASE);
    let (app, output) = render_with_chart(rec, false, &["Обороты в оценке 1×"], |chart| {
        chart.open_run(
            crate::strip::RunPreview {
                window,
                channel: Channel::Ch1,
            },
            duration,
        );
    });
    let (run, _) = app.run_estimate.as_ref().unwrap().result.as_ref().unwrap();
    assert_eq!(run.revolutions, 9);
    let mut rows = text_shapes(&output)
        .map(|shape| shape.galley.text())
        .filter(|row| row.starts_with("Разброс IQ 1× по половинам окна"));
    steady_rig::assert_half_window_iq_spread_row(rows.next().expect("разброс IQ по половинам"));
    assert_eq!(rows.next(), None);
}

#[test]
fn run_iq_window_edge_sensitivity_panel() {
    let rec = parquet_round_trip(&steady_rig::recording_with_iq_window_edges());
    let window = rec.selection.clone().unwrap();
    let duration = seconds(rec.samples.last().unwrap().tick, BASE);
    let (app, output) = render_with_chart(rec, false, &["Обороты в оценке 1×"], |chart| {
        chart.open_run(
            crate::strip::RunPreview {
                window,
                channel: Channel::Ch1,
            },
            duration,
        );
    });
    let (run, _) = app.run_estimate.as_ref().unwrap().result.as_ref().unwrap();
    assert_eq!(run.revolutions, 5);
    let rows = text_shapes(&output)
        .map(|shape| shape.galley.text())
        .filter(|row| row.starts_with(steady_rig::IQ_WINDOW_EDGE_PREFIX));
    steady_rig::assert_iq_window_edge_rows(rows, 5);
}

#[test]
fn run_revolution_amplitude_trend_panel() {
    for slope in [4000.0, -4000.0, 0.0] {
        let rec = parquet_round_trip(&steady_rig::recording_with_amplitude_trend(slope));
        let window = rec.selection.clone().unwrap();
        let duration = seconds(rec.samples.last().unwrap().tick, BASE);
        let (app, output) = render_with_chart(rec, false, &["Обороты в оценке 1×"], |chart| {
            chart.open_run(
                crate::strip::RunPreview {
                    window,
                    channel: Channel::Ch1,
                },
                duration,
            );
        });
        let (run, _) = app.run_estimate.as_ref().unwrap().result.as_ref().unwrap();
        assert_eq!(run.revolutions, 5);
        let rows = text_shapes(&output).map(|shape| shape.galley.text());
        steady_rig::assert_amplitude_trend_rows(rows, Some(slope));
    }
}

#[test]
fn run_revolution_phase_trend_panel() {
    for slope in [Some(500.0), Some(-500.0), Some(0.0), None] {
        let rec = parquet_round_trip(&steady_rig::recording_with_phase_trend(slope));
        let window = rec.selection.clone().unwrap();
        let duration = seconds(rec.samples.last().unwrap().tick, BASE);
        let (app, output) = render_with_chart(rec, false, &["Обороты в оценке 1×"], |chart| {
            chart.open_run(
                crate::strip::RunPreview {
                    window,
                    channel: Channel::Ch1,
                },
                duration,
            );
        });
        let (run, _) = app.run_estimate.as_ref().unwrap().result.as_ref().unwrap();
        assert_eq!(run.revolutions, 5);
        steady_rig::assert_phase_trend_rows(text_shapes(&output).map(|shape| shape.galley.text()), slope);
    }
}

#[test]
fn run_iq_mean_amplitude_ratio_panel() {
    let prefix = "Доля амплитуды 1× после комплексного усреднения · ";
    for (scales, channel, expected) in [
        ([3, -3], Channel::Ch0, "100.00 %"),
        ([3, -3], Channel::Ch1, "0.00 %"),
        ([3, -1], Channel::Ch1, "50.00 %"),
        (
            [0, 0],
            Channel::Ch1,
            "не определена (средняя амплитуда оборотов равна нулю)",
        ),
    ] {
        let rec = parquet_round_trip(&steady_rig::recording_with_iq_mean_amplitude_ratio(scales));
        let window = rec.selection.clone().unwrap();
        let duration = seconds(rec.samples.last().unwrap().tick, BASE);
        let (app, output) = render_with_chart(rec, false, &["Обороты в оценке 1×"], |chart| {
            chart.open_run(crate::strip::RunPreview { window, channel }, duration);
        });
        let (run, _) = app.run_estimate.as_ref().unwrap().result.as_ref().unwrap();
        assert_eq!(run.revolutions, 8);
        let mut ratios = text_shapes(&output).filter_map(|shape| shape.galley.text().strip_prefix(prefix));
        assert_eq!(ratios.next(), Some(expected));
        assert_eq!(ratios.next(), None);
    }
}

#[test]
fn revolution_iq_distance_navigation() {
    let rec = parquet_round_trip(&steady_rig::recording_with_revolution_iq_outlier());
    let selection = rec.selection.clone().unwrap();
    // Сместить неполные края, сохранив тот же набор оборотов, что и в CLI.
    let window = Selection {
        t_from: 0.026,
        t_to:   0.214,
    };
    let duration = (rec.samples.last().unwrap().tick - rec.samples[0].tick) as f64 / SYSTIMER_HZ;
    let bounds = Selection {
        t_from: 0.06,
        t_to:   0.08,
    };
    let link = format!(
        "Макс. расстояние до среднего IQ · {}",
        steady_rig::OUTLIER_IQ_DISTANCE
    );
    let (app, output) = render_with_chart(
        rec,
        false,
        &["Обороты в оценке 1× · CH1 · 8", &link],
        |chart| {
            chart.open_run(
                crate::strip::RunPreview {
                    window:  window.clone(),
                    channel: Channel::Ch1,
                },
                duration,
            );
        },
    );
    assert_shown(&output, &link);
    assert_eq!(app.chart.selection.as_ref(), Some(&selection));
    assert_eq!(app.chart.visible_selection(), Some(&window));
    let estimate = app.run_estimate.as_ref().unwrap();
    assert_eq!(estimate.window, window);
    assert_eq!(estimate.channel, Channel::Ch1);
    assert_eq!(estimate.focused_run_range.as_ref(), Some(&bounds));
    assert_eq!(
        app.chart.locked_cursor_t,
        Some(bounds.t_from.midpoint(bounds.t_to))
    );
    assert_eq!(
        graph_lines(&output, egui::Color32::from_rgb(106, 220, 181)).count(),
        2
    );
}

#[test]
fn run_partial_window_edges_on_chart() {
    let mut rec = steady_rig::recording_with_partial_window_edges();
    for (window, expected) in steady_rig::PARTIAL_WINDOW_CASES {
        rec.selection = Some(window);
        let (_, output) = render(parquet_round_trip(&rec), false, &[]);
        assert_shown(&output, expected);
    }
}

#[test]
fn run_unsteady_speed_extrema_focus_complete_revolutions_on_chart() {
    use vibro_receiver::run_estimate::{
        RunLimits,
        measure_recording_with_revolutions,
    };

    let rec = parquet_round_trip(&steady_rig::recording_with_selected_acceleration());
    let window = rec.selection.clone().unwrap();
    let (_, _, revolutions) = measure_recording_with_revolutions(
        &rec,
        Some(&window),
        RunLimits::new(0.5, 5).unwrap(),
        Channel::Ch0,
    )
    .unwrap();
    let extrema = steady_rig::unsteady_speed_extrema_rows(
        revolutions.iter().map(|rev| (rev.rpm.as_f64(), &rev.bounds)),
    );
    let (mut app, _) = render(rec, false, &[]);
    for (label, bounds) in extrema {
        let output = render_app(&mut app, &[&label]);
        assert_shown(&output, &label);
        let estimate = app.run_estimate.as_ref().unwrap();
        assert_eq!(estimate.focused_run_range.as_ref(), Some(&bounds));
        assert_eq!(estimate.window, window);
        assert_eq!(estimate.channel, Channel::Ch0);
        assert_eq!(app.chart.visible_selection(), Some(&window));
        assert_eq!(app.chart.selection.as_ref(), Some(&window));
        assert_eq!(
            app.chart.locked_cursor_t,
            Some(bounds.t_from.midpoint(bounds.t_to))
        );
        assert_eq!(
            graph_lines(&output, egui::Color32::from_rgb(106, 220, 181)).count(),
            2
        );
    }
}

#[test]
fn run_saturated_revolution_count_panel() {
    let rec = parquet_round_trip(&steady_rig::recording_with_run_saturated_revolutions());
    let window = rec.selection.clone().unwrap();
    let duration = seconds(rec.samples.last().unwrap().tick, rec.samples[0].tick);
    for (channel, revolutions, samples) in [(Channel::Ch0, 1, 1), (Channel::Ch1, 2, 5)] {
        let (_, output) = render_with_chart(rec.clone(), false, &[], |chart| {
            chart.open_run(
                crate::strip::RunPreview {
                    window: window.clone(),
                    channel,
                },
                duration,
            );
        });
        assert_shown(
            &output,
            &format!("Полные обороты с насыщением ADS1256 · {revolutions} из 8"),
        );
        assert_shown(
            &output,
            &format!("Оценка 1× · Насыщение ADS1256 · число предельных отсчётов {samples}"),
        );
    }
}

#[test]
fn run_longest_saturated_revolution_sequence_on_chart() {
    let rec = parquet_round_trip(&steady_rig::recording_with_saturated_revolution_sequences());
    let window = rec.selection.clone().unwrap();
    let duration = seconds(rec.samples.last().unwrap().tick, rec.samples[0].tick);
    let (mut app, _) = render(rec, false, &[]);

    for (channel, header, revolutions, from, to) in [
        (Channel::Ch0, "Обороты в оценке 1× · CH0 · 8", 2, 0.10, 0.14),
        (Channel::Ch1, "Обороты в оценке 1× · CH1 · 8", 3, 0.14, 0.20),
    ] {
        app.chart.open_run(
            crate::strip::RunPreview {
                window: window.clone(),
                channel,
            },
            duration,
        );
        let label = format!(
            "Самая длинная последовательность с насыщением ADS1256 · оборотов {revolutions} · {from:.6}–{to:.6} с"
        );
        let output = render_app(&mut app, &[header, &label]);
        assert_shown(&output, &label);
        let estimate = app.run_estimate.as_ref().unwrap();
        assert_eq!(
            estimate.focused_run_range,
            Some(Selection {
                t_from: from,
                t_to:   to,
            })
        );
        assert_eq!(estimate.window, window);
        assert_eq!(estimate.channel, channel);
        assert_eq!(app.chart.selection.as_ref(), Some(&window));
        assert_eq!(app.chart.visible_selection(), Some(&window));
        assert_eq!(app.chart.locked_cursor_t, Some(from.midpoint(to)));
        assert_eq!(
            graph_lines(&output, egui::Color32::from_rgb(106, 220, 181)).count(),
            2
        );
    }
}

#[test]
fn run_adc_headroom_panel() {
    let rec = parquet_round_trip(&steady_rig::recording_with_adc_headroom());
    let window = rec.selection.clone().unwrap();
    let duration = seconds(rec.samples.last().unwrap().tick, rec.samples[0].tick);
    let (mut app, output) = render(rec, false, &["тик 4295279296"]);
    assert_shown(&output, "Запас ADS1256 · 8 LSB АЦП · код +8388599");
    assert_eq!(app.chart.locked_cursor_t, Some(window.t_from));
    assert_eq!(app.chart.selection.as_ref(), Some(&window));

    app.chart.open_run(
        crate::strip::RunPreview {
            window:  window.clone(),
            channel: Channel::Ch1,
        },
        duration,
    );
    let output = render_app(&mut app, &["тик 4298479296"]);
    assert_shown(&output, "Запас ADS1256 · 0 LSB АЦП · код -8388608");
    assert_shown(&output, "Полные обороты с насыщением ADS1256 · 0 из 9");
    assert_eq!(app.chart.locked_cursor_t, Some(window.t_to));
    assert_eq!(app.chart.selection.as_ref(), Some(&window));
    assert_eq!(app.chart.visible_selection(), Some(&window));
    let estimate = app.run_estimate.as_ref().unwrap();
    assert_eq!(estimate.channel, Channel::Ch1);
    assert_eq!(estimate.window, window);
}

#[test]
fn verified_capture_fraction_panel() {
    for (rec, expected) in verified_capture_fraction_cases() {
        let (_, output) = render(parquet_round_trip(&rec), false, &[SUMMARY_TITLE]);
        assert_shown(
            &output,
            &format!("Длительность подтверждённых участков · {expected}"),
        );
    }
}

#[test]
fn verified_range_start_reason_panel() {
    for (rec, expected) in verified_range_start_reason_cases() {
        let (_, output) = render(
            parquet_round_trip(&rec),
            false,
            &[SUMMARY_TITLE, VERIFIED_RANGES_TITLE],
        );
        let rows: Vec<_> = text_shapes(&output)
            .map(|shape| shape.galley.text())
            .filter(|row| row.starts_with("Начало участка · "))
            .collect();
        assert_eq!(rows, expected);
    }
}

#[test]
fn capture_verified_range_end_reason_panel() {
    for (rec, expected) in capture_rig::verified_range_end_reason_cases() {
        let (_, output) = render(
            parquet_round_trip(&rec),
            false,
            &[SUMMARY_TITLE, VERIFIED_RANGES_TITLE],
        );
        capture_rig::assert_verified_range_end_rows(
            text_shapes(&output).map(|shape| shape.galley.text()),
            &expected,
        );
    }
}

#[test]
fn verified_range_keyphasor_count_panel() {
    for rec in capture_rig::verified_range_keyphasor_count_cases() {
        let (_, output) = render(
            parquet_round_trip(&rec),
            false,
            &[SUMMARY_TITLE, VERIFIED_RANGES_TITLE],
        );
        capture_rig::assert_verified_range_keyphasor_counts(
            text_shapes(&output).map(|shape| shape.galley.text()),
        );
    }
}

#[test]
fn capture_epoch_saturation_counts_panel() {
    let rec = parquet_round_trip(&recording_with_epoch_saturation_counts());
    let (_, output) = render(rec, false, &[SUMMARY_TITLE]);
    assert_epoch_saturation_rows(text_shapes(&output).map(|shape| shape.galley.text()));
}

#[test]
fn capture_plot_jumps_to_saturation() {
    let mut rec = recording_with_epoch_saturation_counts();
    let boundary = rec.samples.partition_point(|sample| sample.tick < BOUNDARY);
    rec.samples[boundary].ch1.0 -= 1;
    let selection = window_between(BASE + 2 * REV, BASE + 8 * REV);
    rec.selection = Some(selection.clone());
    let window = window_between(BOUNDARY + REV, BOUNDARY + 7 * REV);
    let rec = parquet_round_trip(&rec);
    let targets = [
        ("ch0", BASE),
        ("ch1", BOUNDARY - 16_000),
        ("ch0", BOUNDARY),
        ("ch1", BOUNDARY + 16_000),
    ];
    let links =
        targets.map(|(channel, tick)| format!("{channel} · первый предельный отсчёт ADS1256 · тик {tick}"));
    let (_, output) = render(rec.clone(), false, &[SUMMARY_TITLE]);
    let visible_links = text_shapes(&output)
        .map(|shape| shape.galley.text())
        .filter(|text| text.contains(" · первый предельный отсчёт ADS1256 · "))
        .collect::<Vec<_>>();
    assert_eq!(visible_links, links);

    for ((_, tick), label) in targets.into_iter().zip(links) {
        let (app, output) = render_with_chart(rec.clone(), false, &[SUMMARY_TITLE, &label], |chart| {
            chart.open_run(
                crate::strip::RunPreview {
                    window:  window.clone(),
                    channel: Channel::Ch1,
                },
                seconds(END, BASE),
            );
        });
        let expected = seconds(tick, BASE);
        assert_eq!(app.chart.locked_cursor_t, Some(expected));
        let marker = app.chart.capture_focus.as_ref().unwrap();
        assert_eq!((marker.from, marker.to), (expected, expected));
        assert_eq!(marker.label, label);
        assert!(marker.is_warning);
        assert!(graph_lines(&output, WARNING_COLOR).next().is_some());
        assert_eq!(app.chart.selection.as_ref(), Some(&selection));
        assert_eq!(app.chart.visible_selection(), Some(&window));
        let estimate = app.run_estimate.as_ref().unwrap();
        assert_eq!(estimate.channel, Channel::Ch1);
        assert_eq!(estimate.window, window);
        assert!(estimate.result.is_ok());
    }
}

#[test]
fn longest_epoch_interval_navigation() {
    // Между эпохами интервал больше обоих максимумов внутри эпох.
    let rec = recording_with_epoch_interval_stats();
    for (epoch, from, to) in [
        (1, BASE + 8100, BASE + 88_100),
        (2, BOUNDARY + 15_990, BOUNDARY + 31_994),
    ] {
        let (app, output) = render(
            parquet_round_trip(&rec),
            false,
            &[SUMMARY_TITLE, &format!("Эпоха {epoch} · PGA")],
        );
        let (start, end) = (seconds(from, BASE), seconds(to, BASE));
        assert_eq!(app.chart.locked_cursor_t, Some(start.midpoint(end)));
        let marker = app.chart.capture_focus.as_ref().unwrap();
        assert_eq!((marker.from, marker.to), (start, end));
        assert!(marker.label.ends_with(&format!("{from}–{to}")));
        assert_shown(&output, "Захват");
        assert!(
            graph_lines(&output, egui::Color32::from_rgb(105, 170, 235))
                .any(|(_, [left, right])| right.x - left.x > 3.1)
        );
    }
}

#[test]
fn capture_plot_jumps_to_frame_gap() {
    let mut rec = recording_with_gain_change();
    let selection = window_between(BASE + 3 * REV, BASE + 8 * REV);
    rec.selection = Some(selection.clone());
    let from = BASE + 9 * REV;
    let to = from + 80_000;
    let gaps = [
        ReceivedFrameGap {
            missing_frames: 1,
            before_tick:    BASE + 2 * REV,
            after_tick:     BASE + 2 * REV + 8000,
        },
        ReceivedFrameGap {
            missing_frames: 3,
            before_tick:    from,
            after_tick:     to,
        },
    ];
    rec.samples
        .retain(|sample| sample.tick <= from || sample.tick >= to);
    let [first, second] = gaps.each_ref().map(ToString::to_string);
    rec.capture.as_mut().unwrap().frame_gaps = Some(gaps.into());
    let window = window_between(BOUNDARY + 2 * REV, BOUNDARY + 8 * REV);
    let (app, output) = render_with_chart(
        parquet_round_trip(&rec),
        false,
        &[SUMMARY_TITLE, "Пропущено кадров данных · 4", &second],
        |chart| {
            chart.open_run(
                crate::strip::RunPreview {
                    window:  window.clone(),
                    channel: Channel::Ch1,
                },
                seconds(END, BASE),
            );
        },
    );
    assert_shown(&output, &first);
    assert_shown(&output, &second);
    let (t_from, t_to) = (seconds(from, BASE), seconds(to, BASE));
    assert_eq!(app.chart.locked_cursor_t, Some(t_from.midpoint(t_to)));
    let mut markers = graph_lines(&output, WARNING_COLOR);
    let (rect, [left, right]) = markers.next().expect("показана отметка второго пропуска кадров");
    assert!(
        markers.next().is_none(),
        "первый пропуск кадров остался за границей вида"
    );
    let width = window.t_to - window.t_from;
    let half_marker = rect.width() * ((t_to - t_from) / width * 0.5) as f32 + 1.5;
    assert!((left.x - (rect.center().x - half_marker)).abs() < 1.0);
    assert!((right.x - (rect.center().x + half_marker)).abs() < 1.0);
    assert_eq!(app.chart.selection.as_ref(), Some(&selection));
    assert_eq!(app.chart.visible_selection(), Some(&window));
    let estimate = app.run_estimate.as_ref().unwrap();
    assert_eq!(estimate.channel, Channel::Ch1);
    assert_eq!(estimate.window, window);
    assert!(estimate.result.is_ok());
}

#[test]
fn capture_plot_jumps_to_unconfirmed_edge() {
    let mut rec = recording_with_gain_change();
    let from = BASE + 3 * REV;
    let to = END - 4 * REV;
    rec.capture.as_mut().unwrap().journal_coverage = Some(from..to);
    let selection = window_between(BASE + 4 * REV, BASE + 10 * REV);
    rec.selection = Some(selection.clone());
    let rec = parquet_round_trip(&rec);
    let window = window_between(BOUNDARY + REV, BOUNDARY + 7 * REV);
    let duration = seconds(END, BASE);
    let viewport = window.t_to - window.t_from;
    let prefix = "Покрытие журнала не подтверждено · тики";
    let labels = [
        format!("{prefix} [{BASE}, {from})"),
        format!("{prefix} [{to}, {})", END + 1),
    ];

    for (index, (t_from, t_to)) in [(0.0, seconds(from, BASE)), (seconds(to, BASE), duration)]
        .into_iter()
        .enumerate()
    {
        let (app, output) =
            render_with_chart(rec.clone(), false, &[SUMMARY_TITLE, &labels[index]], |chart| {
                chart.open_run(
                    crate::strip::RunPreview {
                        window:  window.clone(),
                        channel: Channel::Ch1,
                    },
                    duration,
                );
            });
        for label in &labels {
            assert_shown(&output, label);
        }
        assert_shown(&output, "Захват");
        assert_eq!(app.chart.locked_cursor_t, Some(t_from.midpoint(t_to)));
        let mut markers = graph_lines(&output, WARNING_COLOR);
        let (rect, [left, right]) = markers.next().expect("виден выбранный край журнала");
        assert!(markers.next().is_none());
        let view_start = if index == 0 { 0.0 } else { duration - viewport };
        let x = |t| rect.left() + rect.width() * ((t - view_start) / viewport) as f32;
        assert!((left.x - x(t_from) + 1.5).abs() < 1.0);
        assert!((right.x - x(t_to) - 1.5).abs() < 1.0);

        assert_eq!(app.chart.selection.as_ref(), Some(&selection));
        assert_eq!(app.chart.visible_selection(), Some(&window));
        let estimate = app.run_estimate.as_ref().unwrap();
        assert_eq!(estimate.channel, Channel::Ch1);
        assert_eq!(estimate.window, window);
        if let Err(error) = &estimate.result {
            panic!("оценка 1× недоступна: {error}");
        }
    }
}

#[test]
fn capture_plot_jumps_to_disconnect() {
    let mut rec = recording_with_gain_change();
    let selection = window_between(BASE + 2 * REV, BASE + 8 * REV);
    rec.selection = Some(selection.clone());
    let window = window_between(BOUNDARY + REV, BOUNDARY + 7 * REV);
    let duration = seconds(END, BASE);
    let label = format!("запись прервана обрывом связи, последний сэмпл на тике {END}");

    for disconnected in [false, true] {
        rec.capture.as_mut().unwrap().ended_by_disconnect = disconnected;
        let mut clicks = vec![SUMMARY_TITLE];
        if disconnected {
            clicks.push(&label);
        }
        let (app, output) = render_with_chart(parquet_round_trip(&rec), false, &clicks, |chart| {
            chart.open_run(
                crate::strip::RunPreview {
                    window:  window.clone(),
                    channel: Channel::Ch1,
                },
                duration,
            );
        });
        let mut marks = graph_lines(&output, WARNING_COLOR);
        if disconnected {
            assert_shown(&output, &label);
            assert_shown(&output, "Захват");
            assert_eq!(app.chart.locked_cursor_t, Some(duration));
            let (rect, [left, right]) = marks.next().expect("видна отметка обрыва");
            assert!((left.x.midpoint(right.x) - rect.right()).abs() < 1.0);
        } else {
            assert!(text_shapes(&output).all(|shape| !shape.galley.text().contains("обрывом связи")));
            assert_eq!(app.chart.locked_cursor_t, None);
        }
        assert!(marks.next().is_none());
        assert_eq!(app.chart.selection.as_ref(), Some(&selection));
        assert_eq!(app.chart.visible_selection(), Some(&window));
        let estimate = app.run_estimate.as_ref().unwrap();
        assert_eq!(estimate.channel, Channel::Ch1);
        assert_eq!(estimate.window, window);
        if let Err(error) = &estimate.result {
            panic!("оценка 1× недоступна: {error}");
        }
    }
}

#[test]
fn capture_plot_jumps_to_sample_gap_without_changing_run_window() {
    let mut rec = recording_with_gain_change();
    let selection = window_between(BASE + 2 * REV, BASE + 4 * REV);
    rec.selection = Some(selection.clone());
    let from = BASE + 6 * REV;
    let to = from + 80_000;
    rec.samples
        .retain(|sample| sample.tick <= from || sample.tick >= to);
    let window = window_between(BOUNDARY + 2 * REV, BOUNDARY + 8 * REV);
    let (app, output) = render_with_chart(
        parquet_round_trip(&rec),
        false,
        &[
            SUMMARY_TITLE,
            "Разрывы между сэмплами · 1",
            &format!("тики соседних сэмплов {from}–{to}"),
        ],
        |chart| {
            chart.open_run(
                crate::strip::RunPreview {
                    window:  window.clone(),
                    channel: Channel::Ch1,
                },
                seconds(END, BASE),
            );
        },
    );

    let view = app.view_data().unwrap();
    assert!(view.capture.as_ref().unwrap().events.is_empty());
    let plot = CapturePlot::new(&view, true);
    let (t_from, t_to) = (seconds(from, BASE), seconds(to, BASE));
    assert!(
        plot.marks
            .iter()
            .any(|mark| { mark.is_warning && mark.from == t_from && mark.to == t_to })
    );
    assert!(graph_lines(&output, WARNING_COLOR).next().is_some());
    assert_eq!(app.chart.locked_cursor_t, Some(t_from.midpoint(t_to)));
    assert_eq!(app.chart.selection.as_ref(), Some(&selection));
    assert_eq!(app.chart.visible_selection(), Some(&window));
    let estimate = app.run_estimate.as_ref().unwrap();
    assert_eq!(estimate.channel, Channel::Ch1);
    assert_eq!(estimate.window, window);
    assert!(estimate.result.is_ok());
}
