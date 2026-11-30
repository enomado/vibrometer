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
        mounting: Default::default(),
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

pub(super) fn assert_control_prediction_spread_contributions<'a>(
    rows: impl Iterator<Item = &'a str>,
    first_plane_loaded: bool,
) {
    let mut rows = rows.filter(|row| row.starts_with("Разброс прогноза 1× · "));
    // Сложение комплексных весов относительно пробных грузов из session_fixture.
    let first = if first_plane_loaded { 3.5 / 3.0 } else { 0.0 };
    let second = 2.0 / 3.5;
    let a = -40.0_f64.to_radians();
    let b = 25.0_f64.to_radians();
    let real = 1.0 - first * a.cos() - second * b.cos();
    let imag = first * a.sin() + second * b.sin();
    let initial = real.hypot(imag);
    for (i, (scatter, revs)) in [([24.0, 36.0, 42.0], 12.0), ([36.0, 48.0, 60.0], 10.0)]
        .into_iter()
        .enumerate()
    {
        let prefix = format!("Разброс прогноза 1× · опора {} · ", i + 1);
        let row = rows.next().expect("строка разброса прогноза для каждой опоры");
        let fields: Vec<_> = row.strip_prefix(&prefix).unwrap().split(" · ").collect();
        let [total, from_initial, from_first, from_second] = fields.as_slice() else {
            panic!("{row}");
        };
        let total = total.strip_suffix(" LSB при PGA 1").unwrap().parse::<f64>().unwrap();
        let contributions = [
            ("начальный пуск ", from_initial),
            ("пробный пуск 1 ", from_first),
            ("пробный пуск 2 ", from_second),
        ]
        .map(|(prefix, field)| field.strip_prefix(prefix).unwrap().parse::<f64>().unwrap());
        // Два возмущённых оборота ±A дают выборочное СКО A·√(2/(n−1)).
        let scale = (2.0_f64 / (revs - 1.0)).sqrt();
        let expected = std::array::from_fn::<_, 3, _>(|j| [initial, first, second][j] * scale * scatter[j]);
        for (actual, expected) in contributions.into_iter().zip(expected) {
            assert!((actual - expected).abs() < 0.025, "{actual} ≠ {expected} · {row}");
        }
        assert!((total - expected.into_iter().sum::<f64>()).abs() < 0.05, "{row}");
        assert!((total - contributions.into_iter().sum::<f64>()).abs() < 0.021, "{row}");
        if !first_plane_loaded {
            assert_eq!(contributions[1], 0.0, "{row}");
        }
    }
    assert_eq!(rows.next(), None);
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
pub(super) struct TwoPlaneRig {
    paths:     [[Rig; 2]; 2],
    unbalance: [Mass; 2],
    pga:       [u8; 2],
}

impl TwoPlaneRig {
    pub(super) fn new() -> Self {
        let paths = [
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
        ];
        Self {
            paths,
            unbalance: UNBALANCE,
            pga: [8, 4],
        }
    }

    pub(super) fn nearly_singular() -> Self {
        let mut rig = Self::new();
        let [first, second] = &mut rig.paths;
        *second = [
            first[0],
            Rig {
                gain: first[1].gain * 1.01,
                ..first[1]
            },
        ];
        rig
    }

    #[allow(dead_code)] // Используется тестом панели, но не CLI.
    pub(super) fn single_plane_comparison(phase_deg: f64) -> Self {
        Self {
            paths:     [[2.0, 1.0], [1.0, 2.0]].map(|row| {
                row.map(|gain| {
                    Rig {
                        gain,
                        sensor_deg: 0.0,
                        lag_deg: phase_deg,
                    }
                })
            }),
            unbalance: [4.0, 2.0].map(|grams| {
                Mass {
                    grams,
                    angle_deg: 0.0,
                }
            }),
            // При малом 1× больший PGA уменьшает погрешность квантования,
            // после нормировки остаются заданные 10 и 8 LSB при PGA 1.
            pga: [64, 32],
        }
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
                .zip(self.unbalance)
                .zip(extra)
                .map(|((rig, unbalance), load)| {
                    rig.displacement(&[unbalance], psi)
                        + load.map_or(0.0, |mass| rig.displacement(&[mass], psi))
                })
                .sum();
            mean + iq_perturbation(psi, scatter)
        };
        let [first, second] = self.paths;
        let [first_pga, second_pga] = self.pga;
        let [scatter_first, scatter_second] = iq_scatter;
        let mut recordings = if moved_sensor {
            vec![
                recording(first_pga, &format!("{number:03}.parquet"), 5, |psi| {
                    [signal(first, scatter_first, psi), 0.0]
                }),
                // Другое начало записи и другой PGA. Фазы по-прежнему связаны общей меткой.
                recording(second_pga, &format!("{:03}.parquet", number + 1), 16, |psi| {
                    [signal(second, scatter_second, psi), 0.0]
                }),
            ]
        } else {
            vec![recording(first_pga, &format!("{number:03}.parquet"), 5, |psi| {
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
