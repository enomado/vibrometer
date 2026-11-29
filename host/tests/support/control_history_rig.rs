use std::path::Path;

use vibro_receiver::balancing::session::RunRef;
use vibro_receiver::recording_file::{
    Selection,
    write_parquet,
};
use vibro_types::SampleRateHz;

use super::rig::recording;
use super::two_plane_rig::iq_perturbation;

pub(super) fn write_adjacent_control(
    dir: &Path,
    number: u32,
    signal: [[f64; 2]; 2],
    half_speed: bool,
) -> RunRef {
    let name = format!("{number:03}.parquet");
    let mut rec = recording(16, &name, 5, |psi| {
        signal.map(|[amplitude, scatter]| amplitude * psi.cos() + iq_perturbation(psi, scatter))
    });
    let rate_factor = if half_speed { 2 } else { 1 };
    for sample in &mut rec.samples {
        sample.tick *= rate_factor;
    }
    for tick in &mut rec.kp_ticks {
        *tick *= rate_factor;
    }
    rec.sample_rate = SampleRateHz((2000 / rate_factor) as u16);
    let window = Selection {
        t_from: 0.30 * rate_factor as f64,
        t_to:   0.56 * rate_factor as f64,
    };
    write_parquet(&dir.join(name), &rec);
    RunRef::capture(&rec, Some(&window)).unwrap()
}

pub(super) fn adjacent_control_interval(amplitude: f64, perturbation: f64) -> [f64; 2] {
    // Два возмущённых оборота из 12 дают выборочное СКО A·√(2/11).
    let spread = perturbation * (2.0_f64 / 11.0).sqrt();
    [amplitude - spread, amplitude + spread]
}
