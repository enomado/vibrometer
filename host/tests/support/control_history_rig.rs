use std::path::Path;

use vibro_receiver::balancing::session::{
    Acquisition,
    ControlIndex,
    Entry,
    Load,
    OnePlaneSession,
    OnePlaneSetup,
    RunRef,
    RunRefs,
    SavedHistory,
    TwoPlaneSession,
    TwoPlaneSetup,
};
use vibro_receiver::order_tracking::Channel;
use vibro_receiver::recording_file::{
    Recording,
    Selection,
    write_parquet,
};
use vibro_types::{
    AngleDeg,
    MassGrams,
    SampleRateHz,
};

use super::rig::recording;
use super::session_rig;
use super::two_plane_rig::{
    INSTALLED,
    TwoPlaneRig,
    iq_perturbation,
};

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

pub(super) fn write_relative_control_reduction(
    dir: &Path,
    initial: [f64; 2],
    control: [f64; 2],
) -> OnePlaneSession {
    let write = |number, signal| write_adjacent_control(dir, number, [[50.0, 0.0], signal], false);
    let setup = OnePlaneSetup {
        initial:    write(10, initial),
        with_trial: write(11, [1200.0, 0.0]),
        control:    None,
        channel:    Channel::Ch1,
        trial:      Load {
            mass_g:    MassGrams::new(2.0),
            angle_deg: AngleDeg::new(0.0),
        },
    };
    let calibration = setup
        .calibrate(None, |run| run.measure_parquet(dir, setup.channel))
        .unwrap();
    let session = OnePlaneSession {
        setup,
        influence: calibration.balance.influence.components(),
        mounting: Default::default(),
        history: SavedHistory {
            entries:  vec![Entry {
                runs:      write(12, control),
                installed: [vec![]],
            }],
            selected: Some(ControlIndex(0)),
        },
    };
    session_rig::write_session(dir, &session);
    session
}

pub(super) fn write_two_plane_relative_control_reduction(
    dir: &Path,
    acquisition: Acquisition,
    second_initial: [f64; 2],
) -> TwoPlaneSession {
    let write = |number, [first, second]: [[f64; 2]; 2]| {
        let run = |number, signals| write_adjacent_control(dir, number, signals, false);
        match acquisition {
            Acquisition::Together => {
                RunRefs {
                    first:  run(number, [first, second]),
                    second: None,
                }
            }
            Acquisition::MoveSensor(channel) => {
                let signal = |support| {
                    match channel {
                        Channel::Ch0 => [support, [50.0, 0.0]],
                        Channel::Ch1 => [[50.0, 0.0], support],
                    }
                };
                RunRefs {
                    first:  run(number, signal(first)),
                    second: Some(run(number + 1, signal(second))),
                }
            }
        }
    };
    let first_initial = [600.0, 40.0];
    let trial = |[amplitude, scatter]: [f64; 2]| [amplitude + 600.0, scatter];
    // Каждый пробный груз меняет вектор только своей опоры.
    let setup = TwoPlaneSetup {
        acquisition,
        calibration: [
            write(10, [first_initial, second_initial]),
            write(12, [trial(first_initial), second_initial]),
            write(14, [first_initial, trial(second_initial)]),
        ],
        control: None,
        trials: [Load::parse("2", "0").unwrap(); 2],
    };
    let calibration = setup.calibrate(None, |run| run.recording_parquet(dir)).unwrap();
    TwoPlaneSession {
        setup,
        influence: calibration.balance.influence.components(),
        mounting: Default::default(),
        history: SavedHistory {
            entries:  vec![Entry {
                runs:      write(16, [[250.0, 60.0], [575.0, 100.0]]),
                installed: [vec![], vec![]],
            }],
            selected: Some(ControlIndex(0)),
        },
    }
}

fn write_control(dir: &Path, number: u32, signal: [[f64; 3]; 2], half_speed: bool) -> RunRef {
    let name = format!("{number:03}.parquet");
    let mut rec = recording(16, &name, 5, |psi| {
        signal.map(|[amplitude, phase_deg, scatter]| {
            amplitude * (psi - phase_deg.to_radians()).cos() + iq_perturbation(psi, scatter)
        })
    });
    rec.selection = Some(Selection {
        t_from: 0.30,
        t_to:   0.56,
    });
    if half_speed {
        halve_run_speed(&mut rec);
    }
    write_parquet(&dir.join(name), &rec);
    RunRef::capture(&rec, rec.selection.as_ref()).unwrap()
}

fn halve_run_speed(rec: &mut Recording) {
    for sample in &mut rec.samples {
        sample.tick *= 2;
    }
    for tick in &mut rec.kp_ticks {
        *tick *= 2;
    }
    rec.sample_rate = SampleRateHz(rec.sample_rate.0 / 2);
    let window = rec.selection.as_mut().unwrap();
    window.t_from *= 2.0;
    window.t_to *= 2.0;
}

// В модели `recording` метка на один сэмпл (из 40 на оборот) раньше ψ = 0.
const MARKER_OFFSET_DEG: f64 = 360.0 / 40.0;

pub(super) fn one_plane_iq_response_session(dir: &Path) -> OnePlaneSession {
    let write = |number, [i, q]: [f64; 2], half_speed| {
        let amplitude = i.hypot(q);
        let phase = q.atan2(i).to_degrees() - MARKER_OFFSET_DEG;
        write_control(
            dir,
            number,
            [[50.0, 0.0, 0.0], [amplitude, phase, 0.0]],
            half_speed,
        )
    };
    // V₀ = 420 + 130i, α = 120 + 160i на грамм. После поворота груза на 90°
    // в контрольных измерениях добавлен дисбаланс с откликом 3 + 4i.
    let at_zero = Load::parse("2", "0").unwrap();
    let at_ninety = Load::parse("2", "90").unwrap();
    let half_at_ninety = Load::parse("1", "90").unwrap();
    let setup = OnePlaneSetup {
        initial:    write(10, [420.0, 130.0], false),
        with_trial: write(11, [660.0, 450.0], false),
        control:    None,
        channel:    Channel::Ch1,
        trial:      at_zero,
    };
    let calibration = setup
        .calibrate(None, |run| run.measure_parquet(dir, setup.channel))
        .unwrap();
    OnePlaneSession {
        setup,
        influence: calibration.balance.influence.components(),
        mounting: Default::default(),
        history: SavedHistory {
            entries:  [
                (15, [660.0, 450.0], vec![at_zero], false),
                (13, [103.0, 374.0], vec![at_ninety], false),
                (12, [103.0, 374.0], vec![half_at_ninety; 2], false),
                (14, [103.0, 374.0], vec![at_ninety], true),
            ]
            .map(|(number, iq, loads, half_speed)| {
                Entry {
                    runs:      write(number, iq, half_speed),
                    installed: [loads],
                }
            })
            .into(),
            selected: Some(ControlIndex(0)),
        },
    }
}

pub(super) fn two_plane_iq_response_session(dir: &Path) -> TwoPlaneSession {
    let mut session = super::two_plane_rig::session_fixture(dir, Acquisition::MoveSensor(Channel::Ch0));
    let mut recordings = TwoPlaneRig::new().run([None, Some(INSTALLED[1])], true, 40, [12.0, 240.0]);
    halve_run_speed(&mut recordings[1]);
    let mut refs = recordings.iter().map(|rec| {
        write_parquet(&dir.join(&rec.filename), rec);
        RunRef::capture(rec, rec.selection.as_ref()).unwrap()
    });
    session.history.entries.push(Entry {
        runs:      RunRefs {
            first:  refs.next().unwrap(),
            second: refs.next(),
        },
        installed: session.history.entries[0].installed.clone(),
    });
    session
}

pub(super) const IQ_RESPONSE_PREFIX: &str = "Отклик 1× на замену грузов · ";

pub(super) fn assert_one_plane_adjacent_iq_response(report: &str, index: usize) -> Vec<&str> {
    let rows = iq_response_rows(report);
    match index {
        0 => assert!(rows.is_empty(), "{report}"),
        1 => {
            assert_eq!(rows.len(), 1, "{report}");
            assert_iq_response(rows[0], "пуск 1 → 2 · ", [-557.0, -76.0], [-560.0, -80.0], 5.0);
        }
        2 => {
            assert_eq!(rows.len(), 1, "{report}");
            assert_eq!(
                rows[0],
                format!(
                    "{IQ_RESPONSE_PREFIX}пуск 2 → 3 · Δ(I, Q) измерено (+0.00, +0.00) · прогноз (+0.00, +0.00) · |измерение − прогноз| 0.00 LSB при PGA 1"
                )
            );
        }
        3 => {
            assert!(rows.is_empty(), "{report}");
            assert!(report.contains("пуск 3 → 4 · пуски несопоставимы"), "{report}");
        }
        _ => unreachable!(),
    }
    rows
}

pub(super) fn assert_two_plane_adjacent_iq_response(report: &str, index: usize) -> Vec<&str> {
    let rows = iq_response_rows(report);
    assert_eq!(rows.len(), [0, 2, 1][index], "{report}");
    // Установлено 3,5 г при 20° в первой плоскости. Для её путей до опор
    // известны коэффициенты 150∠105° и 55∠315° LSB/г до сдвига метки записи.
    let expected = [(525.0, 125.0), (192.5, 335.0)].map(|(amplitude, phase)| {
        let phase = (phase + MARKER_OFFSET_DEG).to_radians();
        [
            amplitude * phase.cos(),
            amplitude * phase.sin(),
        ]
    });
    for (i, row) in rows.iter().enumerate() {
        let delta = if index == 1 {
            expected[i]
        } else {
            expected[i].map(|v| -v)
        };
        let label = format!("пуск {index} → {} · опора {} · ", index + 1, i + 1);
        assert_iq_response(row, &label, delta, delta, 0.0);
    }
    if index == 2 {
        assert!(
            report.contains("пуск 2 → 3 · опора 2 · пуски несопоставимы"),
            "{report}"
        );
    }
    rows
}

fn iq_response_rows(report: &str) -> Vec<&str> {
    report
        .lines()
        .filter(|row| row.starts_with(IQ_RESPONSE_PREFIX))
        .collect()
}

fn assert_iq_response(row: &str, label: &str, measured: [f64; 2], predicted: [f64; 2], difference: f64) {
    let (actual, rest) = row
        .strip_prefix(&format!("{IQ_RESPONSE_PREFIX}{label}Δ(I, Q) измерено "))
        .unwrap()
        .split_once(" · прогноз ")
        .unwrap();
    let (model, error) = rest.split_once(" · |измерение − прогноз| ").unwrap();
    let near = |value: &str, expected: f64| {
        let actual = value.parse::<f64>().unwrap();
        assert!((actual - expected).abs() < 0.15, "{actual} ≠ {expected} · {row}");
    };
    for (field, [i, q]) in [(actual, measured), (model, predicted)] {
        let (re, im) = field
            .strip_prefix('(')
            .unwrap()
            .strip_suffix(')')
            .unwrap()
            .split_once(", ")
            .unwrap();
        near(re, i);
        near(im, q);
    }
    near(error.strip_suffix(" LSB при PGA 1").unwrap(), difference);
}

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

pub(super) const IQ_DISTANCE_PREFIX: &str = "Изменение вектора 1× · ";
pub(super) const PREDICTION_SPREAD_PREFIX: &str = "Разброс прогноза 1× · ";

pub(super) fn write_one_plane_prediction_spread_history(dir: &Path) -> OnePlaneSession {
    let mut session = write_one_plane_prediction_history(dir);
    session.history.entries.truncate(2);
    session.history.entries[1].installed[0].clear();
    session_rig::write_session(dir, &session);
    session
}

pub(super) fn assert_one_plane_prediction_spread<'a>(
    rows: impl Iterator<Item = &'a str>,
    expected: [f64; 2],
) -> &'a str {
    let mut rows = rows.filter(|row| row.starts_with(PREDICTION_SPREAD_PREFIX));
    let row = rows.next().expect("строка разброса прогноза");
    assert!(rows.next().is_none());
    let mut fields = row.strip_prefix(PREDICTION_SPREAD_PREFIX).unwrap().split(" · ");
    let total = fields.next().unwrap().strip_suffix(" LSB при PGA 1").unwrap();
    let contributions = ["начальный пуск ", "пробный пуск "].map(|prefix| {
        fields
            .next()
            .unwrap()
            .strip_prefix(prefix)
            .unwrap()
            .parse::<f64>()
            .unwrap()
    });
    assert!(fields.next().is_none());
    for (actual, expected) in contributions.into_iter().zip(expected) {
        assert!((actual - expected).abs() < 0.1, "{actual} ≠ {expected} · {row}");
        if expected == 0.0 {
            assert_eq!(actual, 0.0, "{row}");
        }
    }
    let total = total.parse::<f64>().unwrap();
    assert!(
        (total - contributions.into_iter().sum::<f64>()).abs() < 0.015,
        "{row}"
    );
    row
}

// В окне 12 полных оборотов, из них два с отклонениями ±A.
pub(super) fn one_plane_history_spread_oracle() -> [[f64; 2]; 2] {
    let scale = (2.0_f64 / 11.0).sqrt();
    [[0.0, 100.0 * scale], [50.0 * scale, 0.0]]
}

pub(super) fn write_one_plane_prediction_history(dir: &Path) -> OnePlaneSession {
    let write = |number, [amplitude, phase, scatter]: [f64; 3]| {
        write_control(
            dir,
            number,
            [[50.0, 0.0, 0.0], [amplitude, phase - MARKER_OFFSET_DEG, scatter]],
            false,
        )
    };
    let load = |grams| {
        Load {
            mass_g:    MassGrams::new(grams),
            angle_deg: AngleDeg::new(0.0),
        }
    };
    let setup = OnePlaneSetup {
        initial:    write(10, [250.0, 175.0, 50.0]),
        with_trial: write(11, [250.0, 355.0, 100.0]),
        control:    None,
        channel:    Channel::Ch1,
        trial:      load(2.0),
    };
    let calibration = setup
        .calibrate(None, |run| run.measure_parquet(dir, setup.channel))
        .unwrap();
    let session = OnePlaneSession {
        setup,
        influence: calibration.balance.influence.components(),
        mounting: Default::default(),
        history: SavedHistory {
            // Полный пробный груз даёт прогноз с фазой 355°, половина гасит средний 1×.
            entries:  [
                (2.0, [250.0, 5.0, 80.0]),
                (2.0, [250.0, 17.0, 80.0]),
                (2.0, [20.0, 80.0, 80.0]),
                (1.0, [250.0, 5.0, 80.0]),
            ]
            .into_iter()
            .enumerate()
            .map(|(i, (grams, signal))| {
                Entry {
                    runs:      write(12 + i as u32, signal),
                    installed: [vec![load(grams)]],
                }
            })
            .collect(),
            selected: Some(ControlIndex(0)),
        },
    };
    session_rig::write_session(dir, &session);
    session
}

// При 12 оборотах и двух отклонениях ±A полуширина равна asin(A·√(2/11)/250).
pub(super) const ONE_PLANE_PREDICTION_PHASE_ROWS: [&str; 4] = [
    "Фазы остатка 1× · прогноз → измерение · интервалы перекрываются · 355.0° ± 9.8° → 5.0° ± 7.8°",
    "Фазы остатка 1× · прогноз → измерение · сдвиг различим · 355.0° ± 9.8° → 17.0° ± 7.8°",
    "Фазы остатка 1× · прогноз → измерение · сдвиг фазы не определён · 355.0° ± 9.8° → фаза не определена",
    "Фазы остатка 1× · прогноз → измерение · сдвиг фазы не определён · фаза не определена → 5.0° ± 7.8°",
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

pub(super) fn write_two_plane_prediction_history(dir: &Path, acquisition: Acquisition) -> TwoPlaneSession {
    let mut session = super::two_plane_rig::session_fixture(dir, acquisition);
    let [first, second] = [[45.0, 145.5, 12.0], [80.92, 215.0, 60.0]]
        .map(|[amplitude, phase, scatter]| [amplitude, phase - MARKER_OFFSET_DEG, scatter]);
    // Оба груза влияют на обе опоры. Сохраняем их из второго контрольного пуска стенда.
    let mut entry = session.history.entries.pop().unwrap();
    entry.runs = match acquisition {
        Acquisition::Together => {
            RunRefs {
                first:  write_control(dir, 40, [first, second], false),
                second: None,
            }
        }
        Acquisition::MoveSensor(Channel::Ch1) => {
            RunRefs {
                first:  write_control(dir, 40, [[50.0, 0.0, 0.0], first], false),
                second: Some(write_control(dir, 41, [[50.0, 0.0, 0.0], second], false)),
            }
        }
        Acquisition::MoveSensor(Channel::Ch0) => {
            RunRefs {
                first:  write_control(dir, 40, [first, [50.0, 0.0, 0.0]], false),
                second: Some(write_control(dir, 41, [second, [50.0, 0.0, 0.0]], false)),
            }
        }
    };
    session.history.entries = vec![entry];
    session
}

pub(super) fn assert_two_plane_prediction_phases(rows: &[&str], acquisition: Acquisition) {
    assert_eq!(rows.len(), 2, "{rows:?}");
    assert_eq!(
        rows[0],
        "Фазы остатка 1× · опора 1 · прогноз → измерение · сдвиг различим · 284.0° ± 50.7° → 145.5° ± 6.5°",
    );
    // Прогнозы геометрической модели: 45 LSB на 284° и 80,92 LSB на 210,2°.
    // Радиусы разброса калибровки по обеим опорам — 34,83 и 48,54 LSB при 12 оборотах.
    // У второй опоры при перестановке 10 оборотов, поэтому её радиус растёт в √(11/9) раз.
    let second_radius = match acquisition {
        Acquisition::Together => 48.54,
        Acquisition::MoveSensor(_) => 48.54 * (11.0_f64 / 9.0).sqrt(),
    };
    let second_width = (second_radius / 80.92).asin().to_degrees();
    let shown = rows[1]
        .strip_prefix("Фазы остатка 1× · опора 2 · прогноз → измерение · интервалы перекрываются · 210.2° ± ")
        .and_then(|row| row.strip_suffix("° → 215.0° ± 18.4°"))
        .unwrap_or_else(|| panic!("{}", rows[1]))
        .parse::<f64>()
        .unwrap();
    assert!((shown - second_width).abs() < 0.15, "полуширина {shown}, ожидается {second_width}");
}

pub(super) fn adjacent_control_interval(amplitude: f64, perturbation: f64) -> [f64; 2] {
    // Два возмущённых оборота из 12 дают выборочное СКО A·√(2/11).
    let spread = perturbation * (2.0_f64 / 11.0).sqrt();
    [amplitude - spread, amplitude + spread]
}
