use std::f64::consts::TAU;

use vibro_protocol::{
    CaptureEpoch,
    CaptureEvent,
    CaptureLoss,
    CaptureLossKind,
    CapturePause,
    CaptureState,
    Sample,
};
use vibro_types::{
    AdcCount,
    SampleRateHz,
};

use super::recording_file::{
    ReceivedPeriod,
    Recording,
    RecordingCapture,
    SYSTIMER_HZ,
    Selection,
};

pub(super) const BASE: u64 = 1 << 32;
pub(super) const REV: u64 = 320_000;
pub(super) const BOUNDARY: u64 = BASE + 12 * REV;
pub(super) const END: u64 = BASE + 24 * REV;

pub(super) fn recording_with_gain_change() -> Recording {
    let periods = vec![
        ReceivedPeriod {
            epoch:       Some(CaptureEpoch(1)),
            sample_rate: SampleRateHz(2000),
            pga:         2,
            ticks:       BASE..=BOUNDARY - 8000,
        },
        ReceivedPeriod {
            epoch:       Some(CaptureEpoch(2)),
            sample_rate: SampleRateHz(1000),
            pga:         8,
            ticks:       BOUNDARY..=END,
        },
    ];
    let samples = periods
        .iter()
        .flat_map(|period| {
            let step = (SYSTIMER_HZ / period.sample_rate.as_f64()) as usize;
            period.ticks.clone().step_by(step).map(move |tick| {
                let angle = TAU * ((tick - BASE) % REV) as f64 / REV as f64;
                let signal = f64::from(period.pga) * 1200.0 * (angle - 0.6).cos();
                Sample {
                    tick,
                    flags: 0,
                    ch0: AdcCount(signal.round() as i32),
                    ch1: AdcCount((signal / 2.0).round() as i32),
                }
            })
        })
        .collect();
    Recording {
        samples,
        kp_ticks: (BASE..=END).step_by(REV as usize).collect(),
        pga: periods[0].pga,
        sample_rate: periods[0].sample_rate,
        capture: Some(RecordingCapture {
            periods,
            events: Vec::new(),
            frame_gaps: None,
            journal_coverage: Some(BASE..END + 1),
            ended_by_disconnect: false,
        }),
        filename: "gain-change.parquet".into(),
        selection: None,
    }
}

pub(super) fn window_between(from: u64, to: u64) -> Selection {
    Selection {
        t_from: (from - BASE) as f64 / SYSTIMER_HZ,
        t_to:   (to - BASE) as f64 / SYSTIMER_HZ,
    }
}

#[allow(dead_code)] // Сценарий предупреждения в панели и CLI балансировки.
pub(super) fn recording_with_saturated_plateau() -> Recording {
    let mut rec = recording_with_gain_change();
    rec.filename = "032.parquet".into();
    let first = rec.samples.partition_point(|sample| sample.tick < BOUNDARY + REV);
    rec.samples[first].ch1 = AdcCount(8_388_607);
    rec.samples[first + 1].ch1 = AdcCount(-8_388_608);
    rec
}

pub(super) fn recording_with_gain_change_and_lost_mark() -> Recording {
    let mut rec = recording_with_gain_change();
    let lost_tick = BOUNDARY - REV;
    rec.kp_ticks.retain(|&tick| tick != lost_tick);
    rec.capture.as_mut().unwrap().events = vec![
        CaptureEvent::Loss(CaptureLoss {
            kind:       CaptureLossKind::KeyphasorQueue,
            first_tick: lost_tick,
            last_tick:  lost_tick,
            count:      1,
        }),
        CaptureEvent::Transition {
            tick:  BOUNDARY - 1,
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
    rec
}

pub(super) fn legacy_recording(rec: &Recording) -> Recording {
    let mut rec = rec.clone();
    rec.capture = None;
    rec.samples.retain(|sample| sample.tick < BOUNDARY);
    rec.kp_ticks.retain(|tick| *tick < BOUNDARY);
    rec
}
