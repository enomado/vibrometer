use std::sync::{
    Arc,
    Mutex,
};

use eframe::{
    App as _,
    egui,
};
use vibro_protocol::{
    CaptureEvent,
    CaptureLoss,
    CaptureLossKind,
};
use vibro_receiver::recording_file::{
    self,
    Recording,
    keyphasor_ticks,
    load_recording,
    write_parquet,
};

use super::*;
use crate::VibroApp;
use crate::recording::Shared;

#[allow(dead_code)]
#[path = "../../tests/support/capture_rig.rs"]
mod capture_rig;

use capture_rig::{
    BASE,
    BOUNDARY,
    REV,
    legacy_recording,
    recording_with_gain_change,
};

const CH0_COLOR: egui::Color32 = egui::Color32::from_rgb(100, 200, 100);
const AMP_COLOR: egui::Color32 = egui::Color32::from_rgb(255, 150, 50);

fn render(rec: Recording, use_spline: bool) -> (VibroApp, egui::FullOutput) {
    let mut shared = Shared::new();
    shared.recordings.push(rec);
    let mut app = VibroApp::from_shared(
        Arc::new(Mutex::new(shared)),
        Default::default(),
        Default::default(),
        crate::recording::recordings_dir(),
    );
    app.use_spline = use_spline;
    app.smooth_1x = 5;
    let ctx = egui::Context::default();
    let mut frame = eframe::Frame::_new_kittest();
    let mut output = ctx.run_ui(
        egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::vec2(1400.0, 850.0),
            )),
            ..Default::default()
        },
        |ui| app.ui(ui, &mut frame),
    );
    output.textures_delta.clear();
    (app, output)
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
        let (app, output) = render(rec.clone(), use_spline);
        let view = app.view_data().unwrap();
        let plot = CapturePlot::new(&view);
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
                .any(|mark| mark.is_loss && mark.label.contains("очереди меток оборота"))
        );
        assert!(
            plot.marks
                .iter()
                .any(|mark| mark.is_loss && mark.label.contains("разрыв между сэмплами"))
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
            egui::Color32::from_rgb(255, 200, 50),
            egui::Color32::from_rgb(50, 255, 150),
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
fn capture_plot_draws_legacy_parquet_at_recorded_pga() {
    let rec = parquet_round_trip(&legacy_recording(&recording_with_gain_change()));
    assert!(rec.capture.is_none());
    let (app, output) = render(rec, false);
    let view = app.view_data().unwrap();
    let plot = CapturePlot::new(&view);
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
    assert!(graph_lines(&output, AMP_COLOR).count() >= 2);
}
