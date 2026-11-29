use std::path::Path;

use vibro_receiver::balancing::session::{
    Acquisition,
    Entry,
    OnePlaneSession,
    RunRef,
    RunRefs,
    TwoPlaneSession,
};
use vibro_receiver::order_tracking::Channel;
use vibro_receiver::recording_file::{
    Selection,
    write_parquet,
};
use vibro_types::SampleRateHz;

use super::rig::recording;
use super::session_rig;
use super::two_plane_rig::iq_perturbation;

pub(super) fn write_adjacent_control(
    dir: &Path,
    number: u32,
    signal: [[f64; 2]; 2],
    half_speed: bool,
) -> RunRef {
    write_control(
        dir,
        number,
        signal.map(|[amplitude, scatter]| [amplitude, 0.0, scatter]),
        half_speed,
    )
}

fn write_control(dir: &Path, number: u32, signal: [[f64; 3]; 2], half_speed: bool) -> RunRef {
    let name = format!("{number:03}.parquet");
    let mut rec = recording(16, &name, 5, |psi| {
        signal.map(|[amplitude, phase_deg, scatter]| {
            amplitude * (psi - phase_deg.to_radians()).cos() + iq_perturbation(psi, scatter)
        })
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

// В модели `recording` метка на один сэмпл (из 40 на оборот) раньше ψ = 0.
const MARKER_OFFSET_DEG: f64 = 360.0 / 40.0;

pub(super) fn write_phase_history(dir: &Path) -> OnePlaneSession {
    let mut session = session_rig::write_fixture(dir);
    // Два возмущённых оборота из 12 дают радиус 125·√(2/11) LSB.
    // При амплитуде 250 полуширина около 12,3°, при 20 диск содержит нуль.
    session.history.entries = [
        (25, 250.0, 355.0, false),
        (23, 250.0, 5.0, false),
        (24, 250.0, 60.0, false),
        (21, 20.0, 80.0, false),
        (22, 250.0, 90.0, true),
    ]
    .map(|(number, amplitude, phase, half_speed)| {
        Entry {
            runs:      write_control(
                dir,
                number,
                [[50.0, 0.0, 0.0], [amplitude, phase - MARKER_OFFSET_DEG, 125.0]],
                half_speed,
            ),
            installed: [Vec::new()],
        }
    })
    .into();
    session_rig::write_session(dir, &session);
    session
}

pub(super) const PHASE_ROWS: [&str; 3] = [
    "Сравнение фаз 1× · пуск 1 → 2 · интервалы перекрываются · 355.0° ± 12.3° → 5.0° ± 12.3°",
    "Сравнение фаз 1× · пуск 2 → 3 · сдвиг различим · 5.0° ± 12.3° → 60.0° ± 12.3°",
    "Сравнение фаз 1× · пуск 3 → 4 · сдвиг фазы не определён · 60.0° ± 12.3° → фаза не определена",
];

pub(super) fn write_two_plane_phase_history(dir: &Path, acquisition: Acquisition) -> TwoPlaneSession {
    let mut session = super::two_plane_rig::session_fixture(dir, acquisition);
    session.history.entries = [(44, [5.0, 355.0]), (40, [60.0, 5.0]), (42, [110.0, 60.0])]
        .map(|(number, phases)| {
            let [first, second] = phases.map(|phase| [250.0, phase - MARKER_OFFSET_DEG, 125.0]);
            let runs = match acquisition {
                Acquisition::Together => {
                    RunRefs {
                        first:  write_control(dir, number, [first, second], false),
                        second: None,
                    }
                }
                Acquisition::MoveSensor(channel) => {
                    let signal = |support| {
                        match channel {
                            Channel::Ch0 => [support, [50.0, 0.0, 0.0]],
                            Channel::Ch1 => [[50.0, 0.0, 0.0], support],
                        }
                    };
                    RunRefs {
                        first:  write_control(dir, number, signal(first), false),
                        second: Some(write_control(dir, number + 1, signal(second), number == 42)),
                    }
                }
            };
            Entry {
                runs,
                installed: [vec![], vec![]],
            }
        })
        .into();
    session
}

pub(super) const TWO_PLANE_PHASE_ROWS: [[&str; 2]; 2] = [
    [
        "Сравнение фаз 1× · пуск 1 → 2 · опора 1 · сдвиг различим · 5.0° ± 12.3° → 60.0° ± 12.3°",
        "Сравнение фаз 1× · пуск 1 → 2 · опора 2 · интервалы перекрываются · 355.0° ± 12.3° → 5.0° ± 12.3°",
    ],
    [
        "Сравнение фаз 1× · пуск 2 → 3 · опора 1 · сдвиг различим · 60.0° ± 12.3° → 110.0° ± 12.3°",
        "Сравнение фаз 1× · пуск 2 → 3 · опора 2 · сдвиг различим · 5.0° ± 12.3° → 60.0° ± 12.3°",
    ],
];

pub(super) fn adjacent_control_interval(amplitude: f64, perturbation: f64) -> [f64; 2] {
    // Два возмущённых оборота из 12 дают выборочное СКО A·√(2/11).
    let spread = perturbation * (2.0_f64 / 11.0).sqrt();
    [amplitude - spread, amplitude + spread]
}
