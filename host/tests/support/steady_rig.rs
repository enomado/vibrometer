use std::f64::consts::TAU;

use vibro_protocol::{
    CaptureEpoch,
    CaptureEvent,
    CaptureLoss,
    CaptureLossKind,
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

const BASE: u64 = 1 << 32;
const FAST_REV: u64 = 320_000;
const SLOW_REV: u64 = 640_000;
const FAST_END: u64 = BASE + 11 * FAST_REV;
const SLOW_START: u64 = BASE + 12 * FAST_REV;
const END: u64 = SLOW_START + 7 * SLOW_REV;
const SAMPLE_STEP: usize = 8000;

pub(super) fn recording_with_two_plateaus() -> Recording {
    two_plateaus(FAST_END, SLOW_START, END)
}

pub(super) fn recording_with_continuous_plateaus() -> Recording {
    let transition = BASE + 125 * FAST_REV;
    // На коротком плато должно хватить оборотов после перестройки PLL.
    two_plateaus(transition, transition, transition + 80 * SLOW_REV)
}

fn two_plateaus(fast_end: u64, slow_start: u64, end: u64) -> Recording {
    let last_fast_sample = if fast_end == slow_start {
        fast_end - SAMPLE_STEP as u64
    } else {
        fast_end
    };
    let plateaus = [
        (BASE..=last_fast_sample, FAST_REV, 1200.0, 0.6),
        (slow_start..=end, SLOW_REV, 700.0, -0.4),
    ];
    let samples = plateaus
        .iter()
        .flat_map(|(span, rev, amplitude, phase)| {
            let start = *span.start();
            span.clone().step_by(SAMPLE_STEP).map(move |tick| {
                let angle = TAU * ((tick - start) % rev) as f64 / *rev as f64;
                let signal = amplitude * (angle - phase).cos();
                Sample {
                    tick,
                    flags: 0,
                    ch0: AdcCount(signal.round() as i32),
                    ch1: AdcCount(0),
                }
            })
        })
        .collect();
    let kp_ticks = plateaus
        .iter()
        .flat_map(|(span, rev, _, _)| span.clone().step_by(*rev as usize))
        .collect();
    let sample_rate = SampleRateHz(2000);
    let events = if fast_end < slow_start {
        let first_lost = fast_end + SAMPLE_STEP as u64;
        let last_lost = slow_start - SAMPLE_STEP as u64;
        vec![CaptureEvent::Loss(CaptureLoss {
            kind:       CaptureLossKind::SampleSpi,
            first_tick: first_lost,
            last_tick:  last_lost,
            count:      (last_lost - first_lost) / SAMPLE_STEP as u64 + 1,
        })]
    } else {
        Vec::new()
    };
    Recording {
        samples,
        kp_ticks,
        pga: 1,
        sample_rate,
        capture: Some(RecordingCapture {
            periods: vec![ReceivedPeriod {
                epoch: Some(CaptureEpoch(1)),
                sample_rate,
                pga: 1,
                ticks: BASE..=end,
            }],
            events,
            frame_gaps: None,
            journal_coverage: Some(BASE..end + 1),
            ended_by_disconnect: false,
        }),
        filename: "two-plateaus.parquet".into(),
        selection: None,
    }
}

pub(super) fn plateau_windows() -> [Selection; 2] {
    // Первая метка каждого непрерывного участка отводится на инициализацию PLL.
    let seconds = |tick| (tick - BASE) as f64 / SYSTIMER_HZ;
    [(BASE + FAST_REV, FAST_END), (SLOW_START + SLOW_REV, END)].map(|(from, to)| {
        Selection {
            t_from: seconds(from),
            t_to:   seconds(to),
        }
    })
}
