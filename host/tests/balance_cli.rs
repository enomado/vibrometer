use std::path::Path;
use std::process::{
    Command,
    Output,
};

use capture_rig::{
    BASE,
    BOUNDARY,
    REV,
    legacy_recording,
    recording_with_gain_change,
    window_between,
};
use rig::{
    Mass,
    Rig,
    recording,
};
use two_plane_rig::{
    TwoPlaneRig,
    iq_perturbation,
};
use vibro_receiver::balancing::{
    measure_run,
    measure_run_pair,
};
use vibro_receiver::order_tracking::Channel;
use vibro_receiver::recording_file::{
    self,
    Recording,
    Selection,
    write_parquet,
};

#[path = "support/capture_rig.rs"]
mod capture_rig;
#[path = "support/balancing_rig.rs"]
mod rig;
#[path = "support/two_plane_rig.rs"]
mod two_plane_rig;

fn cli(dir: &Path, args: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_balance"))
        .args(args)
        .arg("--dir")
        .arg(dir)
        .output()
        .unwrap()
}

fn two_plane_cli(dir: &Path, runs: [&str; 3], extra: &[&str]) -> Output {
    let mut args = vec!["two-plane"];
    args.extend(runs);
    args.extend([
        "--trial1-mass",
        "3",
        "--trial1-angle",
        "60",
        "--trial2-mass",
        "3.5",
        "--trial2-angle",
        "110",
    ]);
    args.extend(extra);
    cli(dir, &args)
}

fn assert_success(output: Output) -> String {
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    String::from_utf8(output.stdout).unwrap()
}

fn corrections(text: &str, role: &str) -> [Mass; 2] {
    [1, 2].map(|plane| {
        let prefix = format!("{role} в плоскости {plane} · ");
        let correction = text
            .lines()
            .find_map(|line| line.strip_prefix(&prefix))
            .unwrap_or_else(|| panic!("нет {prefix:?} в {text}"));
        let (mass, angle) = correction.trim_end_matches('°').split_once(" г @ ").unwrap();
        Mass {
            grams:     mass.parse().unwrap(),
            angle_deg: angle.parse().unwrap(),
        }
    })
}

fn assert_trial_response(output: &str, role: &str, magnitude: f64, spread: f64, distinguishable: bool) {
    let prefix = format!("{role} · отклик 1× ");
    let mut lines = output.lines().filter_map(|line| line.strip_prefix(&prefix));
    let text = lines
        .next()
        .unwrap_or_else(|| panic!("нет {prefix:?} в {output}"));
    assert!(lines.next().is_none(), "повтор оценки {role}");
    let (shown_magnitude, rest) = text.split_once(" LSB · сумма радиусов IQ ").unwrap();
    let (shown_spread, verdict) = rest.split_once(" LSB (при PGA 1) · ").unwrap();
    assert!(
        (shown_magnitude.parse::<f64>().unwrap() - magnitude).abs() < 0.1,
        "{role} · {text}"
    );
    assert!(
        (shown_spread.parse::<f64>().unwrap() - spread).abs() < 0.3,
        "{role} · {text}"
    );
    let expected = if distinguishable {
        "различим"
    } else {
        "ВНИМАНИЕ: отклик неразличим на фоне разброса IQ"
    };
    assert_eq!(verdict, expected, "{role}");
}

#[test]
fn balance_cli_corrects_both_supports_from_either_acquisition() {
    let rig = TwoPlaneRig::new();
    for moved_sensor in [false, true] {
        let dir = tempfile::tempdir().unwrap();
        let recordings = rig.write_runs(dir.path(), moved_sensor, [[0.0; 2]; 4]);
        let (runs, control) = if moved_sensor {
            (["30,31", "32,33", "34,35"], "36,37")
        } else {
            (["30", "32", "34"], "36")
        };
        let stdout = assert_success(two_plane_cli(dir.path(), runs, &["--control", control]));
        assert!(stdout.contains("Обусловленность матрицы"));
        assert!(stdout.contains("Отклик груза 2"));
        assert!(stdout.contains("Остаток на опоре 1"));
        assert!(stdout.contains("Остаток на опоре 2"));
        assert_eq!(stdout.matches("Оценка погрешности по оборотам").count(), 4);
        if moved_sensor {
            assert!(stdout.contains("031 · опора 2 · окно 0.34–0.56 с"));
        }
        let correction = corrections(&stdout, "Корректирующий груз");
        for (estimated, (grams, angle)) in correction.into_iter().zip([(4.0, 20.0), (2.5, 135.0)]) {
            assert!((estimated.grams - grams).abs() < 0.02);
            assert!((estimated.angle_deg - angle).abs() < 0.5);
        }
        let corrected = rig.run(correction.map(Some), moved_sensor, 38, [0.0; 2]);
        let measured = |records: &[Recording]| {
            if moved_sensor {
                [0, 1].map(|i| {
                    let rec = &records[i];
                    measure_run(rec, rec.selection.as_ref().unwrap(), Channel::Ch0).unwrap()
                })
            } else {
                let rec = &records[0];
                measure_run_pair(rec, rec.selection.as_ref().unwrap()).unwrap()
            }
        };
        for (after, initial) in measured(&corrected).into_iter().zip(measured(&recordings)) {
            let residual = after.vector.amplitude / initial.vector.amplitude;
            assert!(residual < 0.05, "остаток {residual:.3}");
        }
        let trim = corrections(&stdout, "Докоррекция");
        for (estimated, angle) in trim.into_iter().zip([20.0, 135.0]) {
            assert!((estimated.grams - 0.5).abs() < 0.02);
            assert!((estimated.angle_deg - angle).abs() < 0.5);
        }
    }
}

#[test]
fn balance_cli_distinguishes_poor_condition_and_singular_matrix() {
    let dir = tempfile::tempdir().unwrap();
    let rig = TwoPlaneRig::nearly_singular();
    rig.write_runs(dir.path(), false, [[0.0; 2]; 4]);
    let ill = two_plane_cli(dir.path(), ["30", "32", "34"], &[]);
    assert!(String::from_utf8_lossy(&ill.stderr).contains("Матрица коэффициентов влияния плохо обусловлена"));
    assert!(assert_success(ill).contains("Корректирующий груз в плоскости 2"));

    // Записи одноканальной прошивки содержат нулевой ch1.
    rig.write_runs(dir.path(), true, [[0.0; 2]; 4]);
    let singular = two_plane_cli(dir.path(), ["30", "32", "34"], &[]);
    assert!(!singular.status.success());
    assert!(String::from_utf8_lossy(&singular.stderr).contains("матрица коэффициентов влияния вырождена"));
    let stdout = String::from_utf8(singular.stdout).unwrap();
    assert!(!stdout.contains("Корректирующий груз"));
    for (plane, response) in [(1, 450.0), (2, 297.5)] {
        assert_trial_response(
            &stdout,
            &format!("Пробный пуск {plane} · опора 1"),
            response,
            0.0,
            true,
        );
        assert_trial_response(
            &stdout,
            &format!("Пробный пуск {plane} · опора 2"),
            0.0,
            0.0,
            false,
        );
    }
}

#[test]
fn balance_cli_reports_trial_response_for_each_support() {
    let rig = TwoPlaneRig::new();
    let scatter = [[40.0, 30.0], [15.0, 420.0], [760.0, 20.0], [0.0, 0.0]];
    for moved_sensor in [false, true] {
        let dir = tempfile::tempdir().unwrap();
        rig.write_runs(dir.path(), moved_sensor, scatter);
        let runs = if moved_sensor {
            ["30,31", "32,33", "34,35"]
        } else {
            ["30", "32", "34"]
        };
        let stdout = assert_success(two_plane_cli(dir.path(), runs, &[]));
        let (diagnostics, _) = stdout.split_once("Обусловленность матрицы").unwrap();
        // СКО двух противоположных отклонений на 12 оборотах, на второй опоре
        // при перестановке датчика в её выделение входят 10 оборотов.
        let first = (2.0_f64 / 11.0).sqrt();
        let second = if moved_sensor {
            (2.0_f64 / 9.0).sqrt()
        } else {
            first
        };
        for (role, response, spread, distinguishable) in [
            ("Пробный пуск 1 · опора 1", 450.0, 55.0 * first, true),
            ("Пробный пуск 1 · опора 2", 165.0, 450.0 * second, false),
            ("Пробный пуск 2 · опора 1", 297.5, 800.0 * first, false),
            ("Пробный пуск 2 · опора 2", 455.0, 50.0 * second, true),
        ] {
            assert_trial_response(diagnostics, role, response, spread, distinguishable);
        }
    }
}

#[test]
fn balance_cli_keeps_legacy_one_plane_arguments() {
    let dir = tempfile::tempdir().unwrap();
    let rig = Rig {
        gain:       150.0,
        sensor_deg: 70.0,
        lag_deg:    35.0,
    };
    let unbalance = Mass {
        grams:     4.0,
        angle_deg: 200.0,
    };
    let trial = Mass {
        grams:     3.0,
        angle_deg: 60.0,
    };
    for (name, masses) in [
        ("010.parquet", vec![unbalance]),
        ("011.parquet", vec![unbalance, trial]),
    ] {
        let rec = rig.recording(&masses, 8, name);
        write_parquet(&dir.path().join(name), &rec);
    }
    let stdout = assert_success(cli(
        dir.path(),
        &["10", "11", "--trial-mass", "3", "--trial-angle", "60"],
    ));
    assert!(stdout.contains("4.00 г @ 20.0"));
    assert!(stdout.contains("Оценка погрешности по оборотам"));
}

#[test]
fn balance_cli_compares_one_plane_trial_response_with_iq_spread() {
    let dir = tempfile::tempdir().unwrap();
    let window = Selection {
        t_from: 0.30,
        t_to:   0.56,
    };
    for (number, response, scatter) in [(10, 0.0, 140.0), (11, 100.0, 25.0), (12, 100.0, 140.0)] {
        let name = format!("{number:03}.parquet");
        let mut rec = recording(8, &name, 5, |psi| {
            [
                800.0 * psi.cos() + response * psi.sin() + iq_perturbation(psi, scatter),
                0.0,
            ]
        });
        rec.selection = Some(window.clone());
        write_parquet(&dir.path().join(name), &rec);
    }
    for (number, trial_scatter, distinguishable) in [("11", 25.0, true), ("12", 140.0, false)] {
        let stdout = assert_success(cli(
            dir.path(),
            &["10", number, "--trial-mass", "3", "--trial-angle", "60"],
        ));
        let (diagnostics, _) = stdout.split_once("Корректирующий груз").unwrap();
        assert_trial_response(
            diagnostics,
            "Пробный пуск · опора 1",
            100.0,
            (140.0 + trial_scatter) * (2.0_f64 / 11.0).sqrt(),
            distinguishable,
        );
    }
}

#[test]
fn cli_reports_capture_integrity_for_checked_window() {
    let dir = tempfile::tempdir().unwrap();
    let mut rec = recording_with_gain_change();
    let start = BASE + REV;
    let last_before_change = BOUNDARY - 8000;
    rec.selection = Some(window_between(start, last_before_change));
    write_parquet(&dir.path().join("010.parquet"), &rec);

    let mut legacy = legacy_recording(&rec);
    for sample in &mut legacy.samples {
        sample.ch0.0 *= 2;
    }
    write_parquet(&dir.path().join("011.parquet"), &legacy);

    // Первый сэмпл следующего периода за пределами всех полных оборотов окна.
    rec.selection = Some(window_between(start, BOUNDARY));
    write_parquet(&dir.path().join("012.parquet"), &rec);

    let balance = |initial: &str| {
        cli(
            dir.path(),
            &[initial, "11", "--trial-mass", "3", "--trial-angle", "60"],
        )
    };
    let verified_ticks = format!("тики окна {start}–{last_before_change}");
    let refused_ticks = format!("тики окна {start}–{BOUNDARY}");
    let valid = assert_success(balance("10"));
    assert!(valid.contains(&format!("Целостность подтверждена · {verified_ticks}")));
    assert!(valid.contains("Целостность неизвестна"));
    assert!(valid.contains("Корректирующий груз"));

    let refused = balance("12");
    assert!(!refused.status.success());
    assert!(!String::from_utf8_lossy(&refused.stdout).contains("Корректирующий груз"));
    let stderr = String::from_utf8(refused.stderr).unwrap();
    assert!(stderr.contains("запись 012"));

    let phase = assert_success(
        Command::new(env!("CARGO_BIN_EXE_analyze_phase"))
            .arg("--dir")
            .arg(dir.path())
            .output()
            .unwrap(),
    );
    let row = |number: &str| {
        phase
            .lines()
            .find(|line| line.trim_start().starts_with(number))
            .unwrap()
    };
    assert!(row("10").contains(&format!("Целостность подтверждена · {verified_ticks}")));
    assert!(row("11").contains("Целостность неизвестна"));
    assert!(row("11").contains(&verified_ticks));
    assert!(!row("12").contains("полные обороты"));

    for message in [stderr.as_str(), row("12")] {
        assert!(message.contains("Окно отклонено проверкой целостности"));
        assert!(message.contains(&refused_ticks));
        assert!(message.contains(&format!("первый сэмпл нового периода на тике {BOUNDARY}")));
        assert!(message.contains("не позднее 0.239500 с или начните с 0.240000 с"));
    }
}
