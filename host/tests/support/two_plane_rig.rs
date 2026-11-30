use std::f64::consts::TAU;
use std::path::Path;

use vibro_protocol::CaptureEpoch;
use vibro_receiver::balancing::session::{
    Acquisition,
    ControlIndex,
    Entry,
    Load,
    RunRef,
    RunRefs,
    SavedHistory,
    TwoPlaneSession,
    TwoPlaneSetup,
};
use vibro_receiver::order_tracking::Channel;
use vibro_receiver::recording_file::{
    ReceivedPeriod,
    Recording,
    RecordingCapture,
    Selection,
    load_recording,
    write_parquet,
};
use vibro_types::{
    AngleDeg,
    MassGrams,
};

use super::rig::{
    Mass,
    Rig,
    recording,
};

pub(super) const UNBALANCE: [Mass; 2] = [
    Mass {
        grams:     4.0,
        angle_deg: 200.0,
    },
    Mass {
        grams:     2.5,
        angle_deg: 315.0,
    },
];
pub(super) const TRIALS: [Mass; 2] = [
    Mass {
        grams:     3.0,
        angle_deg: 60.0,
    },
    Mass {
        grams:     3.5,
        angle_deg: 110.0,
    },
];
pub(super) const INSTALLED: [Mass; 2] = [
    Mass {
        grams:     3.5,
        angle_deg: 20.0,
    },
    Mass {
        grams:     2.0,
        angle_deg: 135.0,
    },
];

pub(super) fn session_fixture(dir: &Path, acquisition: Acquisition) -> TwoPlaneSession {
    let rig = TwoPlaneRig::new();
    let write_run = |number, loads, scatter| {
        let moved = matches!(acquisition, Acquisition::MoveSensor(_));
        let mut refs = rig.run(loads, moved, number, scatter).into_iter().map(|mut rec| {
            let run = RunRef::capture(&rec, rec.selection.as_ref()).unwrap();
            if matches!(acquisition, Acquisition::MoveSensor(Channel::Ch1)) {
                for sample in &mut rec.samples {
                    std::mem::swap(&mut sample.ch0, &mut sample.ch1);
                }
            }
            // Текущее выделение слишком короткое для оценки 1×. Сеанс хранит исходное окно.
            rec.selection = Some(Selection {
                t_from: 0.02,
                t_to:   0.04,
            });
            write_parquet(&dir.join(&rec.filename), &rec);
            run
        });
        RunRefs {
            first:  refs.next().unwrap(),
            second: refs.next(),
        }
    };
    let load = |mass: Mass| {
        Load {
            mass_g:    MassGrams::new(mass.grams),
            angle_deg: AngleDeg::new(mass.angle_deg),
        }
    };
    let setup = TwoPlaneSetup {
        acquisition,
        calibration: [
            write_run(30, [None, None], [24.0, 36.0]),
            write_run(32, [Some(TRIALS[0]), None], [36.0, 48.0]),
            write_run(34, [None, Some(TRIALS[1])], [42.0, 60.0]),
        ],
        control: None,
        trials: TRIALS.map(load),
    };
    let calibration = setup.calibrate(None, |run| run.recording_parquet(dir)).unwrap();
    TwoPlaneSession {
        setup,
        influence: calibration.balance.influence.components(),
        history: SavedHistory {
            entries:  vec![
                Entry {
                    runs:      write_run(36, [None, Some(INSTALLED[1])], [12.0, 240.0]),
                    installed: [vec![], vec![load(INSTALLED[1])]],
                },
                Entry {
                    runs:      write_run(38, INSTALLED.map(Some), [12.0, 240.0]),
                    installed: INSTALLED.map(|mass| vec![load(mass)]),
                },
            ],
            selected: Some(ControlIndex(0)),
        },
    }
}

pub(super) fn sample_count_session(dir: &Path) -> TwoPlaneSession {
    let mut session = session_fixture(dir, Acquisition::MoveSensor(Channel::Ch0));
    session.history = SavedHistory::default();
    let [initial, trial, _] = &session.setup.calibration;
    let path = dir.join(&initial.first.filename);
    let mut first = load_recording(&path, None);
    // 521 отсчёт при шаге 0,5 мс в окне 0,300–0,560 с.
    // Убираем отсчёт на неполном обороте слева, в 0,3005 с.
    first.samples.remove(601);
    write_parquet(&path, &first);

    let path = dir.join(&initial.second.as_ref().unwrap().filename);
    let mut second = load_recording(&path, None);
    let from = second.samples[0].tick;
    let to = second.samples.last().unwrap().tick;
    second.capture = Some(RecordingCapture {
        periods:             vec![ReceivedPeriod {
            epoch:       Some(CaptureEpoch(1)),
            sample_rate: second.sample_rate,
            pga:         second.pga,
            ticks:       from..=to,
        }],
        events:              Vec::new(),
        frame_gaps:          Some(Vec::new()),
        journal_coverage:    Some(from..to + 1),
        ended_by_disconnect: false,
    });
    write_parquet(&path, &second);

    let path = dir.join(&trial.second.as_ref().unwrap().filename);
    let mut legacy = load_recording(&path, None);
    legacy.ticks_reconstructed = true;
    write_parquet(&path, &legacy);

    let calibration = session
        .setup
        .calibrate(None, |run| run.recording_parquet(dir))
        .unwrap();
    session.influence = calibration.balance.influence.components();
    session
}

/// Отклонения ±A на двух оборотах внутри тестового окна сохраняют средний 1×.
/// Нуль синуса у метки уменьшает влияние интерполяции соседних сэмплов.
pub(super) fn iq_perturbation(psi: f64, amplitude: f64) -> f64 {
    let delta = match psi.div_euclid(TAU) as i64 {
        19 => amplitude,
        20 => -amplitude,
        _ => 0.0,
    };
    delta * psi.sin()
}

/// Отдельные коэффициент и фаза для пути от каждой плоскости к каждой опоре.
pub(super) struct TwoPlaneRig([[Rig; 2]; 2]);

impl TwoPlaneRig {
    pub(super) fn new() -> Self {
        Self([
            [
                Rig {
                    gain:       150.0,
                    sensor_deg: 70.0,
                    lag_deg:    35.0,
                },
                Rig {
                    gain:       85.0,
                    sensor_deg: 70.0,
                    lag_deg:    132.0,
                },
            ],
            [
                Rig {
                    gain:       55.0,
                    sensor_deg: 250.0,
                    lag_deg:    65.0,
                },
                Rig {
                    gain:       130.0,
                    sensor_deg: 250.0,
                    lag_deg:    14.0,
                },
            ],
        ])
    }

    pub(super) fn nearly_singular() -> Self {
        let [first, _] = Self::new().0;
        Self([
            first,
            [
                first[0],
                Rig {
                    gain: first[1].gain * 1.01,
                    ..first[1]
                },
            ],
        ])
    }

    pub(super) fn run(
        &self,
        extra: [Option<Mass>; 2],
        moved_sensor: bool,
        number: u32,
        iq_scatter: [f64; 2],
    ) -> Vec<Recording> {
        let signal = |support: [Rig; 2], scatter: f64, psi: f64| {
            let mean: f64 = support
                .into_iter()
                .zip(UNBALANCE)
                .zip(extra)
                .map(|((rig, unbalance), load)| {
                    rig.displacement(&[unbalance], psi)
                        + load.map_or(0.0, |mass| rig.displacement(&[mass], psi))
                })
                .sum();
            mean + iq_perturbation(psi, scatter)
        };
        let [first, second] = self.0;
        let [scatter_first, scatter_second] = iq_scatter;
        let mut recordings = if moved_sensor {
            vec![
                recording(8, &format!("{number:03}.parquet"), 5, |psi| {
                    [signal(first, scatter_first, psi), 0.0]
                }),
                // Другое начало записи и другой PGA. Фазы по-прежнему связаны общей меткой.
                recording(4, &format!("{:03}.parquet", number + 1), 16, |psi| {
                    [signal(second, scatter_second, psi), 0.0]
                }),
            ]
        } else {
            vec![recording(8, &format!("{number:03}.parquet"), 5, |psi| {
                [
                    signal(first, scatter_first, psi),
                    signal(second, scatter_second, psi),
                ]
            })]
        };
        for (i, rec) in recordings.iter_mut().enumerate() {
            rec.selection = Some(Selection {
                t_from: [0.30, 0.34][i],
                t_to:   0.56,
            });
        }
        recordings
    }

    pub(super) fn write_runs(
        &self,
        dir: &Path,
        moved_sensor: bool,
        iq_scatter: [[f64; 2]; 4],
    ) -> Vec<Recording> {
        [
            [None, None],
            [Some(TRIALS[0]), None],
            [None, Some(TRIALS[1])],
            INSTALLED.map(Some),
        ]
        .into_iter()
        .zip([30, 32, 34, 36])
        .zip(iq_scatter)
        .flat_map(|((load, num), scatter)| self.run(load, moved_sensor, num, scatter))
        .inspect(|rec| write_parquet(&dir.join(&rec.filename), rec))
        .collect()
    }
}
