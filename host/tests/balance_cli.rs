use std::f64::consts::FRAC_PI_2;
use std::fs;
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
    recording_with_run_sample_rate,
    recording_with_saturated_plateau,
    window_between,
};
use control_history_rig::{
    IQ_DISTANCE_PREFIX,
    ONE_PLANE_PREDICTION_PHASE_ROWS,
    PHASE_ROWS,
    TWO_PLANE_PHASE_ROWS,
    adjacent_control_interval,
    assert_one_plane_adjacent_iq_response,
    assert_one_plane_prediction_spread,
    assert_two_plane_adjacent_iq_response,
    assert_two_plane_prediction_phases,
    one_plane_history_spread_oracle,
    one_plane_iq_response_session,
    two_plane_iq_response_session,
    write_adjacent_control,
    write_one_plane_prediction_history,
    write_one_plane_prediction_spread_history,
    write_phase_history,
    write_two_plane_phase_history,
    write_two_plane_prediction_history,
    write_two_plane_relative_control_reduction,
};
use rig::{
    Mass,
    Rig,
    recording,
};
use two_plane_rig::{
    INSTALLED,
    TwoPlaneRig,
    iq_perturbation,
};
use vibro_analysis::math::complex::VibroVector;
use vibro_receiver::balancing::session::{
    Acquisition,
    ControlIndex,
    Entry,
    Load,
    Mode,
    OnePlaneSession,
    OnePlaneSetup,
    RunRef,
    RunRefs,
    SessionFile,
    SessionName,
    TwoPlaneSession,
};
use vibro_receiver::balancing::uncertainty::AdjacentControlComparison;
use vibro_receiver::balancing::{
    measure_run,
    measure_run_pair,
    report,
};
use vibro_receiver::order_tracking::Channel;
use vibro_receiver::recording_file::{
    self,
    Recording,
    Selection,
    write_parquet,
};
use vibro_receiver::run_estimate::capture::{
    CaptureIntegrity,
    CaptureSettings,
};
use vibro_receiver::run_estimate::{
    RunLimits,
    measure_recording_with_revolutions,
};
use vibro_types::SampleRateHz;

#[path = "support/capture_rig.rs"]
mod capture_rig;
#[path = "support/control_history_rig.rs"]
mod control_history_rig;
#[path = "support/balancing_rig.rs"]
mod rig;
#[path = "support/one_plane_session_rig.rs"]
mod session_rig;
#[path = "support/steady_rig.rs"]
mod steady_rig;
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

fn one_plane_cli(dir: &Path, trial: &str, extra: &[&str]) -> Output {
    let mut args = vec!["10", trial, "--trial-mass", "3", "--trial-angle", "60"];
    args.extend(extra);
    cli(dir, &args)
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

fn assert_operator_report(dir: &Path, command: &str, name: &str, mode: Mode) -> String {
    let file = SessionFile::Named(SessionName::parse(name).unwrap());
    let json = dir.join(file.filename(mode));
    let before = fs::read(&json).unwrap();
    let output = cli(dir, &[command, name, "--operator-report"]);
    assert!(
        output.stderr.is_empty(),
        "{:?}",
        String::from_utf8_lossy(&output.stderr)
    );
    let stdout = assert_success(output);
    assert_eq!(stdout, report::replay(dir, &file, mode).unwrap());
    assert_eq!(fs::read(&json).unwrap(), before);
    assert!(!json.with_extension("txt").exists());
    stdout
}

#[test]
fn replay_operator_report_one_plane() {
    let temp = tempfile::tempdir().unwrap();
    let dir = temp.path();
    let mut session = session_rig::write_fixture(dir);
    session.history.selected = Some(ControlIndex(1));
    session_rig::write_session(dir, &session);
    let stdout = assert_operator_report(dir, "replay-one-plane", session_rig::NAME, Mode::OnePlane);
    assert!(stdout.contains("Контрольный пуск · 013.parquet · 0.360–0.580 с · ch1"));
    assert!(stdout.contains("Сравнение фаз 1× · пуск 1 → 2"));
    let (details, history) = stdout.split_once(report::CONTROL_HISTORY_TITLE).unwrap();
    assert!(!details.contains("012.parquet"));
    assert!(history.contains("012.parquet · 0.340–0.560 с · ch1"));

    // В прежнем формате контрольный пуск хранится в setup, а грузы неизвестны.
    session.setup.control = Some(session.history.entries.remove(0).runs);
    session.history = Default::default();
    session_rig::write_session(dir, &session);
    let stdout = assert_operator_report(dir, "replay-one-plane", session_rig::NAME, Mode::OnePlane);
    assert!(stdout.contains("Контрольный пуск · 012.parquet"));
    assert!(stdout.contains("Установлено · нет сведений о грузах"));
    assert!(!stdout.contains("Сравнение 1×"));
    assert!(!stdout.contains(report::CONTROL_HISTORY_TITLE));
}

#[test]
fn relative_control_reduction_operator_report() {
    let temp = tempfile::tempdir().unwrap();
    let dir = temp.path();
    // Два возмущённых оборота из 12 дают радиус, равный амплитуде
    // возмущения, умноженной на √(2/11).
    for (initial, control, expected, verdict) in [
        (
            [600.0, 40.0],
            [250.0, 60.0],
            Some([52.73, 63.63]),
            "снижение различимо",
        ),
        (
            [600.0, 140.0],
            [575.0, 100.0],
            Some([-14.31, 19.30]),
            "интервалы перекрываются",
        ),
        ([25.0, 100.0], [250.0, 60.0], None, "рост различим"),
    ] {
        control_history_rig::write_relative_control_reduction(dir, initial, control);
        let stdout = assert_operator_report(dir, "replay-one-plane", session_rig::NAME, Mode::OnePlane);
        assert!(stdout.contains(&format!("Изменение 1× · {verdict}")), "{stdout}");
        let mut rows = stdout
            .lines()
            .filter_map(|row| row.strip_prefix("Относительное снижение 1× · "));
        let range = rows.next().unwrap_or_else(|| panic!("{stdout}"));
        assert!(rows.next().is_none(), "{stdout}");
        assert_relative_reduction_range(range, expected);
    }
}

fn assert_relative_reduction_range(range: &str, expected: Option<[f64; 2]>) {
    if let Some(expected) = expected {
        let (lower, upper) = range.strip_suffix(" %").unwrap().split_once('–').unwrap();
        for (shown, expected) in [lower, upper].into_iter().zip(expected) {
            assert!((shown.parse::<f64>().unwrap() - expected).abs() < 0.1, "{range}");
        }
    } else {
        assert_eq!(
            range,
            "диапазон не определён (нижняя граница начальной амплитуды равна нулю)"
        );
    }
}

#[test]
fn two_plane_relative_control_reduction_operator_report() {
    for acquisition in [Acquisition::Together, Acquisition::MoveSensor(Channel::Ch1)] {
        let temp = tempfile::tempdir().unwrap();
        let dir = temp.path();
        for (second_initial, second_expected) in
            [([600.0, 140.0], Some([-14.31, 19.30])), ([25.0, 100.0], None)]
        {
            let session = write_two_plane_relative_control_reduction(dir, acquisition, second_initial);
            write_two_plane_session(dir, &session);
            let stdout =
                assert_operator_report(dir, "replay-two-plane", TWO_PLANE_SESSION_NAME, Mode::TwoPlanes);

            let mut rows = stdout
                .lines()
                .filter_map(|row| row.strip_prefix("Относительное снижение 1× · "));
            for (support, expected) in [(1, Some([52.73, 63.63])), (2, second_expected)] {
                let range = rows
                    .next()
                    .and_then(|row| row.strip_prefix(&format!("опора {support} · ")))
                    .unwrap_or_else(|| panic!("отсутствует диапазон опоры {support}\n{stdout}"));
                assert_relative_reduction_range(range, expected);
            }
            assert_eq!(rows.next(), None, "{stdout}");
        }
    }
}

#[test]
fn balance_run_actual_sample_rate_in_operator_report() {
    let temp = tempfile::tempdir().unwrap();
    let dir = temp.path();
    let (mut trial, late) = recording_with_run_sample_rate();
    trial.filename = "011.parquet".into();
    trial.selection = Some(window_between(BASE + REV, BOUNDARY - 8000));
    let mut initial = legacy_recording(&trial);
    initial.filename = "010.parquet".into();
    initial.ticks_reconstructed = true;
    for sample in &mut initial.samples {
        sample.ch0.0 /= 2;
    }
    let setup = OnePlaneSetup {
        initial:    RunRef::capture(&initial, initial.selection.as_ref()).unwrap(),
        with_trial: RunRef::capture(&trial, Some(&late)).unwrap(),
        control:    None,
        channel:    Channel::Ch0,
        trial:      Load::parse("3", "60").unwrap(),
    };
    for rec in [initial, trial] {
        write_parquet(&dir.join(&rec.filename), &rec);
    }
    let calibration = setup
        .calibrate(None, |run| run.measure_parquet(dir, setup.channel))
        .unwrap();
    assert_eq!(
        calibration.with_trial.capture_integrity,
        CaptureIntegrity::Verified
    );
    assert_eq!(
        calibration.with_trial.capture_settings,
        CaptureSettings {
            pga:         8,
            sample_rate: SampleRateHz(1000),
        }
    );
    assert!((calibration.with_trial.vector.amplitude - 1200.0).abs() < 0.1);
    assert_eq!(calibration.initial.capture_integrity, CaptureIntegrity::Unknown);
    assert_eq!(
        calibration.initial.capture_settings,
        CaptureSettings {
            pga:         2,
            sample_rate: SampleRateHz(2000),
        }
    );
    let session = OnePlaneSession {
        setup,
        influence: calibration.balance.influence.components(),
        history: Default::default(),
        mounting: Default::default(),
    };
    session_rig::write_session(dir, &session);

    let report = assert_operator_report(dir, "replay-one-plane", session_rig::NAME, Mode::OnePlane);
    for (role, run, summary) in [
        (
            "Начальный пуск",
            &session.setup.initial,
            "PGA 2 · номинальная частота АЦП 2000 Гц (параметры записи без журнала захвата) · шкала времени восстановлена по номиналу",
        ),
        (
            "Пробный пуск",
            &session.setup.with_trial,
            // 202 интервала за 3 236 000 тиков при 16 МГц.
            "PGA 8 · номинальная частота АЦП 1000 Гц (настройки периода захвата) · фактическая частота сэмплов 998.764 Гц",
        ),
    ] {
        let source = format!("{role} · {}", run.source_label(session.setup.channel));
        let mut lines = report.lines();
        assert!(lines.any(|line| line == source), "{report}");
        let capture = lines.next().unwrap().split(" · интервалы между сэмплами").next().unwrap();
        assert!(capture.ends_with(summary), "{report}");
    }
}

#[test]
fn balance_run_sample_count_in_operator_report() {
    let temp = tempfile::tempdir().unwrap();
    let dir = temp.path();
    let session = two_plane_rig::sample_count_session(dir);
    write_two_plane_session(dir, &session);
    let report = assert_operator_report(dir, "replay-two-plane", TWO_PLANE_SESSION_NAME, Mode::TwoPlanes);
    let [initial, trial, _] = &session.setup.calibration;
    for (role, run, count, edges) in [
        ("Начальный · опора 1", &initial.first, 520, [2.25, 17.75]),
        (
            "Начальный · опора 2",
            initial.second.as_ref().unwrap(),
            441,
            [7.75, 12.25],
        ),
        (
            "Пробный 1 · опора 2",
            trial.second.as_ref().unwrap(),
            441,
            [7.75, 12.25],
        ),
    ] {
        let heading = format!("{role} · {}", run.source_label(Channel::Ch0));
        let mut rows = report.lines().skip_while(|row| *row != heading).skip(1);
        let capture = rows.next().expect(&heading);
        assert!(
            capture.contains(&format!("· принято сэмплов {count} ·")),
            "{capture}"
        );
        if role.starts_with("Пробный") {
            assert!(
                capture.ends_with("шкала времени восстановлена по номиналу"),
                "{capture}"
            );
        }
        let [leading, trailing] = edges;
        assert_eq!(
            rows.nth(2).unwrap().trim(),
            format!("Вне оценки 1× · в начале {leading:.6} мс · в конце {trailing:.6} мс"),
            "{heading}"
        );
    }
}

#[test]
fn balance_run_sample_intervals_report_two_supports() {
    let temp = tempfile::tempdir().unwrap();
    let dir = temp.path();
    let acquisition = Acquisition::MoveSensor(Channel::Ch0);
    let mut session = two_plane_rig::session_fixture(dir, acquisition);
    let [initial, trial, _] = &session.setup.calibration;
    let [(first, _), (second, _)] = initial.sources(acquisition);
    for (run, jitter, edge_shift) in [(first, 1000, 4000), (second, 2000, 6000)] {
        let path = dir.join(&run.filename);
        let mut rec = recording_file::try_load_recording(&path, None).unwrap();
        // Номинальный шаг 8000 тиков. Нечётные отсчёты задают p99,
        // а сдвиг на правом неполном обороте (0,559 с) задаёт максимум окна.
        for sample in rec.samples.iter_mut().skip(1).step_by(2) {
            sample.tick += jitter;
        }
        rec.samples[1118].tick += edge_shift;
        // Самый длинный интервал файла остаётся за назначенным окном.
        rec.samples[100].tick += 7000;
        write_parquet(&path, &rec);
    }
    let legacy = trial.second.as_ref().unwrap();
    let path = dir.join(&legacy.filename);
    let mut rec = recording_file::try_load_recording(&path, None).unwrap();
    rec.ticks_reconstructed = true;
    write_parquet(&path, &rec);
    assert!(
        recording_file::try_load_recording(&path, None)
            .unwrap()
            .ticks_reconstructed
    );

    // Коэффициенты сеанса должны соответствовать Parquet с изменёнными тиками.
    let calibration = session.setup.calibrate(None, |run| run.recording_parquet(dir)).unwrap();
    session.influence = calibration.balance.influence.components();
    write_two_plane_session(dir, &session);
    let name = TWO_PLANE_SESSION_NAME;
    let operator = assert_operator_report(dir, "replay-two-plane", name, Mode::TwoPlanes);
    let replay = assert_success(cli(dir, &["replay-two-plane", name, "--history"]));
    for runs in session
        .setup
        .calibration
        .iter()
        .chain([&session.history.entries[0].runs])
    {
        for (run, _) in runs.sources(acquisition) {
            select_saved_window(dir, run);
        }
    }
    let direct = assert_success(two_plane_cli(
        dir,
        ["30,31", "32,33", "34,35"],
        &["--control", "36,37"],
    ));
    for (report_role, cli_role, support, run, expected) in [
        (
            "Начальный",
            "Начальный пуск",
            1,
            first,
            "интервалы между сэмплами · p99 9000 тиков (0.000562500 с) · максимум 11000 тиков (0.000687500 с)",
        ),
        (
            "Начальный",
            "Начальный пуск",
            2,
            second,
            "интервалы между сэмплами · p99 10000 тиков (0.000625000 с) · максимум 12000 тиков (0.000750000 с)",
        ),
        (
            "Пробный 1",
            "Пробный пуск 1",
            2,
            legacy,
            "шкала времени восстановлена по номиналу",
        ),
    ] {
        let source = run.source_label(Channel::Ch0);
        let heading = format!("{report_role} · опора {support} · {source}");
        let mut lines = operator.lines().skip_while(|line| *line != heading);
        assert_eq!(lines.next(), Some(heading.as_str()), "{operator}");
        let report_row = lines.next().unwrap();
        let replay_prefix = format!("{cli_role} · опора {support} · {source} · ");
        let replay_row = replay
            .lines()
            .find(|line| line.starts_with(&replay_prefix))
            .expect(&replay);
        let number = run.filename.strip_suffix(".parquet").unwrap();
        let direct_prefix = format!("{number} · опора {support} · окно");
        let direct_row = direct
            .lines()
            .find(|line| line.starts_with(&direct_prefix))
            .expect(&direct);
        for row in [report_row, replay_row, direct_row] {
            assert!(row.contains(expected), "ожидалось {expected}\n{row}");
            assert_eq!(
                row.matches("p99").count(),
                usize::from(expected.contains("p99")),
                "{row}"
            );
        }
    }
}

#[test]
fn replay_operator_report_two_planes() {
    for acquisition in [Acquisition::Together, Acquisition::MoveSensor(Channel::Ch1)] {
        let temp = tempfile::tempdir().unwrap();
        let dir = temp.path();
        let mut session = two_plane_session_fixture(dir, acquisition);
        session.history.selected = Some(ControlIndex(1));
        write_two_plane_session(dir, &session);
        let stdout = assert_operator_report(dir, "replay-two-plane", TWO_PLANE_SESSION_NAME, Mode::TwoPlanes);
        for (index, (run, channel)) in session.history.entries[1]
            .runs
            .sources(acquisition)
            .into_iter()
            .enumerate()
        {
            let source = run.source_label(channel);
            assert!(stdout.contains(&format!("Контрольный пуск · опора {} · {source}", index + 1)));
        }
        assert_eq!(stdout.matches("Докоррекция в плоскости").count(), 2);
        assert_eq!(stdout.matches("Сравнение фаз 1× · пуск 1 → 2").count(), 2);
    }
}

#[test]
fn one_plane_prediction_spread_contributions_operator_report() {
    let temp = tempfile::tempdir().unwrap();
    let dir = temp.path();
    let mut session = write_one_plane_prediction_spread_history(dir);
    for (index, expected) in one_plane_history_spread_oracle().into_iter().enumerate() {
        session.history.selected = Some(ControlIndex(index));
        session_rig::write_session(dir, &session);
        let stdout = assert_operator_report(dir, "replay-one-plane", session_rig::NAME, Mode::OnePlane);
        let row = assert_one_plane_prediction_spread(stdout.lines(), expected);
        let replay = assert_success(cli(dir, &["replay-one-plane", session_rig::NAME]));
        assert!(replay.lines().any(|line| line == row), "{replay}");
    }
}

#[test]
fn control_prediction_spread_contributions_operator_report() {
    let dir = tempfile::tempdir().unwrap();
    let dir = dir.path();
    let mut session = two_plane_rig::session_fixture(dir, Acquisition::MoveSensor(Channel::Ch1));
    for index in [0, 1] {
        session.history.selected = Some(ControlIndex(index));
        write_two_plane_session(dir, &session);
        let stdout = assert_operator_report(dir, "replay-two-plane", TWO_PLANE_SESSION_NAME, Mode::TwoPlanes);
        two_plane_rig::assert_control_prediction_spread_contributions(stdout.lines(), index == 1);
    }
}

fn assert_residual_comparison_spread_sources<'a>(
    output: &'a str,
    support: &str,
    [measured, predicted]: [f64; 2],
) -> &'a str {
    let prefix = format!("Слагаемые порога расхождения 1× · {support}контрольный пуск ");
    let mut sources = output.lines().filter(|line| line.starts_with(&prefix));
    let row = sources.next().unwrap_or_else(|| panic!("{output}"));
    assert!(sources.next().is_none(), "{output}");
    let (measured_text, predicted_text) = row
        .strip_prefix(&prefix)
        .unwrap()
        .split_once(" · прогноз ")
        .unwrap();
    let parse = |text: &str| {
        text.strip_suffix(" LSB при PGA 1")
            .unwrap()
            .parse::<f64>()
            .unwrap()
    };
    let actual = [parse(measured_text), parse(predicted_text)];
    for (value, expected) in actual.into_iter().zip([measured, predicted]) {
        assert!((value - expected).abs() < 0.1, "{value} ≠ {expected} · {row}");
    }

    let prefix = format!("Расхождение 1× · {support}");
    let comparison = output.lines().find(|line| line.starts_with(&prefix)).unwrap();
    let (_, threshold) = comparison
        .split_once(" · разброс по оборотам ")
        .or_else(|| comparison.split_once(" · разброс IQ "))
        .unwrap();
    let (threshold, _) = threshold.split_once(" LSB при PGA 1 · ").unwrap();
    let threshold = threshold.parse::<f64>().unwrap();
    assert!(
        (threshold - actual.into_iter().sum::<f64>()).abs() < 0.015,
        "{output}"
    );
    row
}

#[test]
fn residual_comparison_spread_sources_one_plane_cli() {
    let temp = tempfile::tempdir().unwrap();
    let dir = temp.path();
    let mut session = write_one_plane_prediction_spread_history(dir);
    // Два отклонения ±80 LSB на 12 контрольных оборотах.
    let measured = 80.0 * (2.0_f64 / 11.0).sqrt();
    for (index, terms) in one_plane_history_spread_oracle().into_iter().enumerate() {
        session.history.selected = Some(ControlIndex(index));
        session_rig::write_session(dir, &session);
        let report = assert_operator_report(dir, "replay-one-plane", session_rig::NAME, Mode::OnePlane);
        let standard = assert_success(cli(dir, &["replay-one-plane", session_rig::NAME]));
        let expected = [measured, terms.into_iter().sum()];
        assert_eq!(
            assert_residual_comparison_spread_sources(&report, "", expected),
            assert_residual_comparison_spread_sources(&standard, "", expected),
        );
    }
}

#[test]
fn residual_comparison_spread_sources_two_planes_cli() {
    let temp = tempfile::tempdir().unwrap();
    let dir = temp.path();
    let session = write_two_plane_prediction_history(dir, Acquisition::Together);
    write_two_plane_session(dir, &session);
    let report = assert_operator_report(dir, "replay-two-plane", TWO_PLANE_SESSION_NAME, Mode::TwoPlanes);
    let standard = assert_success(cli(dir, &["replay-two-plane", TWO_PLANE_SESSION_NAME]));
    let scale = (2.0_f64 / 11.0).sqrt();
    // Радиусы прогноза из геометрии установленных грузов и разбросов калибровочных пусков.
    for (support, expected) in [
        ("опора 1 · ", [12.0 * scale, 34.83]),
        ("опора 2 · ", [60.0 * scale, 48.54]),
    ] {
        assert_eq!(
            assert_residual_comparison_spread_sources(&report, support, expected),
            assert_residual_comparison_spread_sources(&standard, support, expected),
        );
    }
}

#[test]
fn replay_operator_report_conflicts_with_history() {
    let temp = tempfile::tempdir().unwrap();
    for command in ["replay-one-plane", "replay-two-plane"] {
        let output = cli(
            temp.path(),
            &[command, "Ротор А", "--history", "--operator-report"],
        );
        assert_eq!(output.status.code(), Some(2));
        assert!(output.stdout.is_empty());
        assert!(String::from_utf8_lossy(&output.stderr).contains("--operator-report"));
    }
}

#[test]
fn balance_overlapping_run_windows_one_plane() {
    use std::f64::consts::TAU;

    let temp = tempfile::tempdir().unwrap();
    let dir = temp.path();
    let mut rec = recording(2, "010.parquet", 5, |phase| {
        let amplitude = if phase < 13.0 * TAU { 400.0 } else { 850.0 };
        [amplitude * phase.cos(), 0.0]
    });
    let run = |t_from, t_to| RunRef::capture(&rec, Some(&Selection { t_from, t_to })).unwrap();
    let mut setup = OnePlaneSetup {
        initial: run(0.04, 0.26),
        with_trial: run(0.20, 0.44),
        control: Some(run(0.40, 0.58)),
        channel: Channel::Ch0,
        trial: Load::parse("3", "60").unwrap(),
    };
    let adjacent = run(0.26, 0.40);
    rec.selection = Some(setup.initial.window.clone());
    write_parquet(&dir.join(&rec.filename), &rec);
    let replay = |setup: &OnePlaneSetup, extra| {
        let calibration = setup
            .calibrate(None, |run| run.measure_parquet(dir, setup.channel))
            .unwrap();
        session_rig::write_session(
            dir,
            &OnePlaneSession {
                setup:     setup.clone(),
                influence: calibration.balance.influence.components(),
                history:   Default::default(),
                mounting:  Default::default(),
            },
        );
        let mut args = vec!["replay-one-plane", session_rig::NAME];
        args.extend(extra);
        cli(dir, &args)
    };
    let assert_overlaps = |output: &str| {
        let rows: Vec<_> = output.lines().filter(|line| line.contains("Пересечение окон пусков")).collect();
        assert_eq!(rows.len(), 2, "{output}");
        assert!(rows[0].contains("Начальный") && rows[0].contains("Пробный"));
        assert!(rows[0].ends_with("0.200000–0.260000 с"));
        assert!(rows[1].contains("Пробный") && rows[1].contains("Контрольный"));
        assert!(rows[1].ends_with("0.400000–0.440000 с"));
        assert!(rows.iter().all(|row| row.contains("010.parquet") && row.contains("ch0")));
    };
    let output = replay(&setup, &[] as &[&str]);
    assert_overlaps(&String::from_utf8(output.stderr.clone()).unwrap());
    assert!(assert_success(output).contains("Докоррекция"));
    let report = assert_success(replay(&setup, &["--operator-report"]));
    assert_overlaps(&report);

    setup.with_trial = adjacent;
    let output = replay(&setup, &[] as &[&str]);
    assert!(output.stderr.is_empty(), "{:?}", output.stderr);
    assert!(assert_success(output).contains("Докоррекция"));

    rec.selection = Some(setup.with_trial.window.clone());
    write_parquet(&dir.join("011.parquet"), &rec);
    let output = one_plane_cli(dir, "11", &["--control", "10"]);
    let stderr = String::from_utf8(output.stderr.clone()).unwrap();
    assert!(stderr.contains("Пересечение окон пусков") && stderr.contains("Контрольный"), "{stderr}");
    assert!(assert_success(output).contains("Докоррекция"));
}

#[test]
fn balance_overlapping_run_windows_two_support_channels() {
    let temp = tempfile::tempdir().unwrap();
    let dir = temp.path();
    let mut session = two_plane_session_fixture(dir, Acquisition::Together);
    let replay = || cli(dir, &["replay-two-plane", TWO_PLANE_SESSION_NAME]);
    let output = replay();
    assert!(!String::from_utf8_lossy(&output.stderr).contains("Пересечение окон пусков"));
    let stdout = assert_success(output);
    assert!(stdout.contains(&session.setup.calibration[0].first.source_label(Channel::Ch0)));
    assert!(stdout.contains(&session.setup.calibration[0].first.source_label(Channel::Ch1)));

    let mut overlap = session.setup.calibration[0].clone();
    overlap.first.window.t_from += 0.02;
    session.history.entries[0].runs = overlap;
    session.history.selected = Some(ControlIndex(0));
    write_two_plane_session(dir, &session);
    let output = replay();
    let stderr = String::from_utf8(output.stderr.clone()).unwrap();
    let rows: Vec<_> = stderr.lines().filter(|line| line.contains("Пересечение окон пусков")).collect();
    assert_eq!(rows.len(), 2, "{stderr}");
    assert!(rows[0].contains("ch0") && rows[1].contains("ch1"), "{stderr}");
    assert!(assert_success(output).contains("Докоррекция"));
}

const RUN_INTERVALS_PREFIX: &str = "Интервалы 1× по диску IQ · ";

fn select_saved_window(dir: &Path, run: &RunRef) {
    let path = dir.join(&run.filename);
    let mut recording = recording_file::try_load_recording(&path, None).unwrap();
    recording.selection = Some(run.window.clone());
    write_parquet(&path, &recording);
}

fn analyze_run_iq_intervals(dir: &Path, number: &str, channel: &str) -> String {
    let output = assert_success(
        Command::new(env!("CARGO_BIN_EXE_analyze_phase"))
            .args([number, "--channel", channel, "--dir"])
            .arg(dir)
            .output()
            .unwrap(),
    );
    let (_, intervals) = output.split_once(RUN_INTERVALS_PREFIX).expect(&output);
    intervals.split_once(" · полные обороты").expect(&output).0.into()
}

fn assert_run_iq_intervals(output: &str, source: &str, expected: &str) {
    let row = output
        .lines()
        .find(|line| line.starts_with(source) && line.contains(RUN_INTERVALS_PREFIX))
        .expect(output);
    assert_eq!(row.split_once(RUN_INTERVALS_PREFIX).unwrap().1, expected, "{row}");
}

#[test]
fn balance_run_evaluated_fraction_report_replay_and_direct() {
    let temp = tempfile::tempdir().unwrap();
    let dir = temp.path();
    let session = session_rig::write_partial_window_fixture(dir);
    let replay = assert_success(cli(dir, &["replay-one-plane", session_rig::NAME]));
    let history = assert_success(cli(dir, &["replay-one-plane", session_rig::NAME, "--history"]));
    let runs = [
        ("Начальный пуск", &session.setup.initial, "010 · окно"),
        ("Пробный пуск", &session.setup.with_trial, "011 · окно"),
        (
            "Контрольный пуск 2",
            &session.history.entries[1].runs,
            "013 · контрольный пуск",
        ),
    ];
    for (_, run, _) in runs {
        select_saved_window(dir, run);
    }
    let direct = assert_success(one_plane_cli(dir, "11", &["--channel", "ch1", "--control", "13"]));
    for (((role, run, direct_label), edges), evaluated) in runs
        .into_iter()
        .zip(session_rig::PARTIAL_WINDOW_REPORT_EDGES)
        .zip(session_rig::EVALUATED_WINDOW_REPORTS)
    {
        let saved_label = format!("{role} · {} · ", run.source_label(session.setup.channel));
        for (output, label) in [
            (&replay, saved_label.as_str()),
            (&history, &saved_label),
            (&direct, direct_label),
        ] {
            let row = output.lines().find(|row| row.starts_with(label)).expect(output);
            assert!(row.contains(&format!("{evaluated} · {edges}")), "{row}");
        }
    }
    for (output, count) in [(&replay, 3), (&history, 4), (&direct, 3)] {
        assert_eq!(output.matches("Вне оценки 1×").count(), count, "{output}");
        assert_eq!(output.matches("В оценке 1×").count(), count, "{output}");
    }
    assert!(!replay.contains("012.parquet"), "{replay}");
}

#[test]
fn balance_run_evaluated_fraction_report_two_supports() {
    let temp = tempfile::tempdir().unwrap();
    let dir = temp.path();
    let acquisition = Acquisition::MoveSensor(Channel::Ch0);
    let session = two_plane_rig::session_fixture(dir, acquisition);
    let name = "Две опоры";
    let file = SessionFile::Named(SessionName::parse(name).unwrap());
    fs::write(
        dir.join(file.filename(Mode::TwoPlanes)),
        serde_json::to_vec(&session).unwrap(),
    )
    .unwrap();
    let operator = assert_operator_report(dir, "replay-two-plane", name, Mode::TwoPlanes);
    let replay = assert_success(cli(dir, &["replay-two-plane", name]));
    let [initial, trial1, trial2] = &session.setup.calibration;
    let runs = [
        ("Начальный", "Начальный пуск", initial),
        ("Пробный 1", "Пробный пуск 1", trial1),
        ("Пробный 2", "Пробный пуск 2", trial2),
        (
            "Контрольный пуск",
            "Контрольный пуск 1",
            &session.history.entries[0].runs,
        ),
    ];
    // Метки через 20 мс со сдвигами 2,25 и 7,75 мс дают 12 и 10 полных оборотов.
    let expected = [
        "В оценке 1× · 0.240000 с · 92.31 % окна",
        "В оценке 1× · 0.200000 с · 90.91 % окна",
    ];
    for (report_role, replay_role, runs) in runs {
        for (index, ((run, channel), evaluated)) in
            runs.sources(acquisition).into_iter().zip(expected).enumerate()
        {
            let support = index + 1;
            let source = run.source_label(channel);
            let heading = format!("{report_role} · опора {support} · {source}");
            let mut block = operator.lines().skip_while(|row| *row != heading);
            assert_eq!(block.next(), Some(heading.as_str()), "{operator}");
            assert!(
                block
                    .take_while(|row| row.starts_with("  "))
                    .any(|row| row.trim_start() == evaluated),
                "{heading} · ожидалось {evaluated}\n{operator}"
            );
            let prefix = format!("{replay_role} · опора {support} · {source} · ");
            let row = replay
                .lines()
                .find(|row| row.starts_with(&prefix))
                .expect(&replay);
            assert!(row.contains(evaluated), "ожидалось {evaluated}\n{row}");
        }
    }
    assert_eq!(operator.matches("В оценке 1×").count(), 8, "{operator}");
    assert_eq!(replay.matches("В оценке 1×").count(), 8, "{replay}");
}

#[test]
fn balance_run_saturated_revolution_count_cli() {
    let temp = tempfile::tempdir().unwrap();
    let dir = temp.path();
    let mut session = two_plane_rig::session_fixture(dir, Acquisition::Together);
    for runs in &session.setup.calibration {
        select_saved_window(dir, &runs.first);
    }
    let control = &mut session.history.entries[0].runs.first;
    let mut rec = steady_rig::recording_with_run_saturated_revolutions();
    rec.filename.clone_from(&control.filename);
    control.window = rec.selection.clone().unwrap();
    let control = control.clone();
    let name = "Насыщение по оборотам";
    let file = SessionFile::Named(SessionName::parse(name).unwrap());
    fs::write(
        dir.join(file.filename(Mode::TwoPlanes)),
        serde_json::to_vec(&session).unwrap(),
    )
    .unwrap();

    for expected_first in [1, 0] {
        if expected_first == 0 {
            // Переносим единственный предельный код ch0 из полного оборота в левый неполный.
            let edge_tick = rec.samples[0].tick + 480_000;
            let edge = rec.samples.binary_search_by_key(&edge_tick, |sample| sample.tick).unwrap();
            let full = rec
                .samples
                .iter()
                .position(|sample| sample.ch0.0 == -8_388_608)
                .unwrap();
            let edge_value = rec.samples[edge].ch0;
            rec.samples[edge].ch0 = rec.samples[full].ch0;
            rec.samples[full].ch0 = edge_value;
        }
        write_parquet(&dir.join(&rec.filename), &rec);
        let operator = assert_operator_report(dir, "replay-two-plane", name, Mode::TwoPlanes);
        let replay = assert_success(cli(dir, &["replay-two-plane", name]));
        let direct = assert_success(two_plane_cli(dir, ["30", "32", "34"], &["--control", "36"]));
        for (index, (channel, count, samples)) in [(Channel::Ch0, expected_first, 1), (Channel::Ch1, 2, 5)]
            .into_iter()
            .enumerate()
        {
            let support = index + 1;
            let source = control.source_label(channel);
            let expected = format!("Полные обороты с насыщением ADS1256 · {count} из 8");
            let heading = format!("Контрольный пуск · опора {support} · {source}");
            let mut block = operator.lines().skip_while(|row| *row != heading);
            assert_eq!(block.next(), Some(heading.as_str()), "{operator}");
            let info: Vec<_> = block.take_while(|row| row.starts_with("  ")).map(str::trim).collect();
            assert!(info.contains(&expected.as_str()), "{heading} · {info:?}");
            let warning = format!("Насыщение ADS1256 · число предельных отсчётов {samples}");
            assert!(info.contains(&warning.as_str()), "{heading} · {info:?}");
            let replay_label = format!("Контрольный пуск 1 · опора {support} · {source}");
            let direct_label = format!("036 · опора {support}/ch{index}");
            for (output, label) in [(&replay, replay_label), (&direct, direct_label)] {
                let row = output.lines().find(|row| row.starts_with(&label)).expect(output);
                assert!(row.contains(&expected), "{row}");
            }
        }
    }
}

#[test]
fn balance_run_iq_intervals_one_plane() {
    let dir = tempfile::tempdir().unwrap();
    let dir = dir.path();
    let session = session_rig::write_fixture(dir);
    let replay = assert_success(cli(dir, &["replay-one-plane", session_rig::NAME]));
    let history = assert_success(cli(dir, &["replay-one-plane", session_rig::NAME, "--history"]));
    let runs = [
        ("Начальный пуск", &session.setup.initial, "010 · окно"),
        ("Пробный пуск", &session.setup.with_trial, "011 · окно"),
        (
            "Контрольный пуск 1",
            &session.history.entries[0].runs,
            "012 · контрольный пуск",
        ),
        (
            "Контрольный пуск 2",
            &session.history.entries[1].runs,
            "013 · контрольный пуск",
        ),
    ];
    // Сначала повторяем сеанс с исходными выделениями Parquet, затем назначаем
    // закреплённые окна для прямого расчёта и независимого вызова analyze_phase.
    for (_, run, _) in runs {
        select_saved_window(dir, run);
    }
    let direct = assert_success(one_plane_cli(dir, "11", &["--channel", "ch1", "--control", "12"]));
    for (i, (role, run, direct_label)) in runs.into_iter().enumerate() {
        let number = run.filename.strip_suffix(".parquet").unwrap();
        let expected = analyze_run_iq_intervals(dir, number, "ch1");
        let saved_label = format!("{role} · {} · ", run.source_label(Channel::Ch1));
        assert_run_iq_intervals(&history, &saved_label, &expected);
        if i < 3 {
            assert_run_iq_intervals(&replay, &saved_label, &expected);
            assert_run_iq_intervals(&direct, direct_label, &expected);
        }
    }
    for (output, count) in [(&direct, 3), (&replay, 3), (&history, 4)] {
        assert_eq!(output.matches(RUN_INTERVALS_PREFIX).count(), count, "{output}");
    }
}

#[test]
fn balance_run_iq_intervals_two_plane() {
    for (acquisition, direct_runs, control, flags) in [
        (Acquisition::Together, ["30", "32", "34"], "38", &[][..]),
        (
            Acquisition::MoveSensor(Channel::Ch1),
            ["30,31", "32,33", "34,35"],
            "38,39",
            &["--channel", "ch1"][..],
        ),
    ] {
        let dir = tempfile::tempdir().unwrap();
        let dir = dir.path();
        let mut session = two_plane_session_fixture(dir, acquisition);
        session.history.selected = Some(ControlIndex(1));
        write_two_plane_session(dir, &session);
        let replay = assert_success(cli(dir, &["replay-two-plane", TWO_PLANE_SESSION_NAME]));
        let history = assert_success(cli(
            dir,
            &["replay-two-plane", TWO_PLANE_SESSION_NAME, "--history"],
        ));
        let [initial, trial1, trial2] = &session.setup.calibration;
        let runs = [
            ("Начальный пуск", initial),
            ("Пробный пуск 1", trial1),
            ("Пробный пуск 2", trial2),
            ("Контрольный пуск 1", &session.history.entries[0].runs),
            ("Контрольный пуск 2", &session.history.entries[1].runs),
        ];
        for (_, run) in runs {
            for source in run.refs() {
                select_saved_window(dir, source);
            }
        }
        let mut args = vec!["--control", control];
        args.extend(flags);
        let direct = assert_success(two_plane_cli(dir, direct_runs, &args));
        for (role, run) in runs {
            for (i, (source, channel)) in run.sources(acquisition).into_iter().enumerate() {
                let number = source.filename.strip_suffix(".parquet").unwrap();
                let channel_name = match channel {
                    Channel::Ch0 => "ch0",
                    Channel::Ch1 => "ch1",
                };
                let support = i + 1;
                let expected = analyze_run_iq_intervals(dir, number, channel_name);
                if role == "Контрольный пуск 2" {
                    assert_eq!(
                        expected.ends_with("фаза не определена"),
                        support == 2,
                        "{expected}"
                    );
                }
                let saved_label = format!("{role} · опора {support} · {} · ", source.source_label(channel));
                assert_run_iq_intervals(&history, &saved_label, &expected);
                if role != "Контрольный пуск 1" {
                    assert_run_iq_intervals(&replay, &saved_label, &expected);
                    let direct_label = match acquisition {
                        Acquisition::Together => format!("{number} · опора {support}/{channel_name} · окно"),
                        Acquisition::MoveSensor(_) => format!("{number} · опора {support} · окно"),
                    };
                    assert_run_iq_intervals(&direct, &direct_label, &expected);
                }
            }
        }
        for (output, count) in [(&direct, 8), (&replay, 8), (&history, 10)] {
            assert_eq!(output.matches(RUN_INTERVALS_PREFIX).count(), count, "{output}");
        }
    }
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

fn assert_corrections(output: &str, role: &str, expected: [(f64, f64); 2]) -> [Mass; 2] {
    let measured = corrections(output, role);
    for (mass, (grams, angle)) in measured.into_iter().zip(expected) {
        assert!((mass.grams - grams).abs() < 0.02);
        assert!((mass.angle_deg - angle).abs() < 0.5);
    }
    measured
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

fn assert_amplitude_comparison(output: &str, support: &str, verdict: &str, expected: [[f64; 2]; 2]) {
    let prefix = format!("Изменение 1× · {support}");
    let mut lines = output.lines().filter_map(|line| line.strip_prefix(&prefix));
    let line = lines
        .next()
        .unwrap_or_else(|| panic!("нет {prefix:?} в {output}"));
    assert!(lines.next().is_none(), "повтор оценки {support}");
    assert_amplitude_intervals(line, verdict, expected);
}

fn assert_amplitude_intervals(line: &str, verdict: &str, expected: [[f64; 2]; 2]) {
    let (shown_verdict, intervals) = line.split_once(" · ").unwrap();
    assert_eq!(shown_verdict, verdict, "{line}");
    let (initial, control) = intervals
        .strip_suffix(" LSB при PGA 1")
        .unwrap()
        .split_once(" → ")
        .unwrap();
    for (shown, bounds) in [initial, control].into_iter().zip(expected) {
        let (lo, hi) = shown.split_once('–').unwrap();
        for (bound, expected) in [lo, hi].into_iter().zip(bounds) {
            assert!((bound.parse::<f64>().unwrap() - expected).abs() < 0.2, "{line}");
        }
    }
}

fn adjacent_control_rows(output: &str) -> Vec<&str> {
    output
        .lines()
        .filter_map(|line| line.strip_prefix("Сравнение 1× · "))
        .collect()
}

fn assert_adjacent_control_amplitude(row: &str, pair: &str, verdict: &str, expected: [[f64; 2]; 2]) {
    let comparison = row
        .strip_prefix(pair)
        .unwrap_or_else(|| panic!("нет {pair:?} в {row}"));
    let (amplitudes, rpm) = comparison.rsplit_once(" · ").unwrap();
    assert_eq!(rpm, "обороты 3000.0 → 3000.0 об/мин (+0.00 %, в допуске ±1.0 %)");
    assert_amplitude_intervals(amplitudes, verdict, expected);
}

const ADJACENT_RPM_MISMATCH: &str =
    "пуски несопоставимы · обороты 3000.0 → 1500.0 об/мин (-50.00 %, превышен допуск ±1.0 %)";

fn assert_control_prediction(
    output: &str,
    support: &str,
    [amplitude, phase]: [f64; 2],
    [difference, spread]: [f64; 2],
    verdict: &str,
) {
    let row = |label| {
        let prefix = format!("{label} · {support}");
        let mut lines = output.lines().filter_map(|line| line.strip_prefix(&prefix));
        let row = lines
            .next()
            .unwrap_or_else(|| panic!("нет {prefix:?} в {output}"));
        assert!(lines.next().is_none(), "повтор {prefix:?}");
        row
    };
    let expected = row("Ожидаемый 1×");
    let (shown_amplitude, shown_phase) = expected.split_once(" LSB при PGA 1 · фаза ").unwrap();
    let comparison = row("Расхождение 1×");
    let (shown_difference, rest) = comparison.split_once(" LSB при PGA 1 · разброс IQ ").unwrap();
    let (shown_spread, shown_verdict) = rest.split_once(" LSB при PGA 1 · ").unwrap();
    for (shown, value, tolerance) in [
        (shown_amplitude, amplitude, 0.1),
        (shown_phase.trim_end_matches('°'), phase, 0.1),
        (shown_difference, difference, 0.1),
        (shown_spread, spread, 0.3),
    ] {
        assert!(
            (shown.parse::<f64>().unwrap() - value).abs() < tolerance,
            "{output}"
        );
    }
    assert_eq!(shown_verdict, verdict, "{output}");
}

#[test]
fn replay_one_plane_session_uses_saved_windows_and_selected_loads() {
    let dir = tempfile::tempdir().unwrap();
    let dir = dir.path();
    let mut session = session_rig::write_fixture(dir);
    let json_path = dir.join(session_rig::FILE);
    let original = fs::read(&json_path).unwrap();
    let replay = || cli(dir, &["replay-one-plane", session_rig::NAME]);
    let stdout = assert_success(replay());
    for text in [
        "Коэффициент влияния сверён",
        "Начальный пуск · 010.parquet · 0.300–0.560 с · ch1",
        "Пробный пуск · 011.parquet · 0.320–0.540 с · ch1",
        "Контрольный пуск 1 · 012.parquet · 0.340–0.560 с · ch1",
        "Корректирующий груз: 4.00 г @ 20.0",
        &format!("Докоррекция · {:.2} г @ 20.0°", session_rig::TRIM),
    ] {
        assert!(stdout.contains(text), "{stdout}");
    }
    assert!(!stdout.contains("013.parquet"), "{stdout}");
    assert_control_prediction(
        &stdout,
        "",
        [session_rig::EXPECTED_AMPLITUDE, session_rig::EXPECTED_PHASE],
        [12.0, 0.0],
        "выше разброса",
    );
    assert_eq!(fs::read(&json_path).unwrap(), original);

    session.history.selected = Some(ControlIndex(1));
    session_rig::write_session(dir, &session);
    let stdout = assert_success(replay());
    assert!(stdout.contains("Контрольный пуск 2 · 013.parquet · 0.360–0.580 с · ch1"));
    let expected = stdout
        .lines()
        .find_map(|line| line.strip_prefix("Ожидаемый 1× · "))
        .unwrap();
    let amplitude = expected
        .split_once(" LSB при PGA 1")
        .unwrap()
        .0
        .parse::<f64>()
        .unwrap();
    assert!((amplitude - 600.0).abs() < 0.1, "{stdout}");
    assert!(stdout.contains("Докоррекция · 4.00 г @ 20.0°"), "{stdout}");

    session.setup.control = Some(session.history.entries[0].runs.clone());
    session.history = Default::default();
    session_rig::write_session(dir, &session);
    let stdout = assert_success(replay());
    assert!(stdout.contains("Контрольный пуск · 012.parquet"));
    assert!(stdout.contains(&format!("Докоррекция · {:.2} г @ 20.0°", session_rig::TRIM)));
    assert!(!stdout.contains("Ожидаемый 1×"), "{stdout}");
}

#[test]
fn replay_one_plane_session_refuses_replaced_calibration() {
    let dir = tempfile::tempdir().unwrap();
    let dir = dir.path();
    session_rig::write_fixture(dir);
    session_rig::replace_trial(dir);
    let output = cli(dir, &["replay-one-plane", session_rig::NAME]);
    let error = String::from_utf8(output.stderr).unwrap();
    assert!(!output.status.success());
    assert!(output.stdout.is_empty());
    assert!(error.contains("коэффициент влияния расходится"), "{error}");
    assert!(error.contains("011.parquet · 0.320–0.540 с"), "{error}");
}

#[test]
fn replay_session_history_one_plane_uses_order_and_loads_of_each_run() {
    let dir = tempfile::tempdir().unwrap();
    let dir = dir.path();
    let mut session = session_rig::write_fixture_with_second_load(
        dir,
        Some(Mass {
            grams:     1.0,
            angle_deg: 20.0,
        }),
    );
    session.history.entries.swap(0, 1);
    session.history.selected = Some(ControlIndex(1));
    session_rig::write_session(dir, &session);

    let stdout = assert_success(cli(dir, &["replay-one-plane", session_rig::NAME, "--history"]));
    assert_eq!(
        stdout.matches("Коэффициент влияния сверён").count(),
        1,
        "{stdout}"
    );
    assert_eq!(stdout.matches("Корректирующий груз:").count(), 1, "{stdout}");
    let runs: Vec<_> = stdout.split("\nКонтрольный пуск ").skip(1).collect();
    assert_eq!(runs.len(), 2, "{stdout}");
    assert!(
        runs[0].starts_with("1 · 013.parquet · 0.360–0.580 с · ch1"),
        "{stdout}"
    );
    assert!(
        runs[1].starts_with("2 · 012.parquet · 0.340–0.560 с · ch1"),
        "{stdout}"
    );
    for (run, amplitude) in runs.iter().zip([462.0, session_rig::EXPECTED_AMPLITUDE + 12.0]) {
        let residual = run
            .lines()
            .find_map(|line| line.strip_prefix("Измеренный остаток 1× · "))
            .unwrap()
            .split_once(" LSB при PGA 1")
            .unwrap()
            .0
            .parse::<f64>()
            .unwrap();
        assert!((residual - amplitude).abs() < 0.1, "{run}");
    }
    assert_control_prediction(runs[0], "", [450.0, 314.0], [12.0, 0.0], "выше разброса");
    assert_control_prediction(
        runs[1],
        "",
        [session_rig::EXPECTED_AMPLITUDE, session_rig::EXPECTED_PHASE],
        [12.0, 0.0],
        "выше разброса",
    );
    assert!(runs[0].contains("Докоррекция · 3.08 г @ 20.0°"), "{stdout}");
    assert!(
        runs[1].contains(&format!("Докоррекция · {:.2} г @ 20.0°", session_rig::TRIM)),
        "{stdout}"
    );
}

#[test]
fn compare_adjacent_controls_cli_one_plane() {
    let temp = tempfile::tempdir().unwrap();
    let dir = temp.path();
    let mut session = session_rig::write_fixture(dir);
    session.history.entries = [
        (24, [600.0, 40.0], false),
        (23, [250.0, 60.0], false),
        (21, [215.0, 50.0], false),
        (22, [20.0, 0.0], true),
    ]
    .map(|(number, signal, half_speed)| {
        Entry {
            runs:      write_adjacent_control(dir, number, [[50.0, 0.0], signal], half_speed),
            installed: [vec![]],
        }
    })
    .into();
    session.history.selected = Some(ControlIndex(2));
    session_rig::write_session(dir, &session);

    let stdout = assert_success(cli(dir, &["replay-one-plane", session_rig::NAME, "--history"]));
    let reports: Vec<_> = stdout.split("\n\nКонтрольный пуск ").skip(1).collect();
    assert_eq!(reports.len(), 4, "{stdout}");
    for (index, (report, file)) in reports.iter().zip([24, 23, 21, 22]).enumerate() {
        assert!(
            report.starts_with(&format!("{} · {file:03}.parquet", index + 1)),
            "{report}"
        );
    }
    assert!(adjacent_control_rows(reports[0]).is_empty(), "{stdout}");
    let common = adjacent_control_interval(250.0, 60.0);
    for (index, verdict, intervals) in [
        (
            1,
            "снижение различимо",
            [adjacent_control_interval(600.0, 40.0), common],
        ),
        (
            2,
            "интервалы перекрываются",
            [common, adjacent_control_interval(215.0, 50.0)],
        ),
    ] {
        let rows = adjacent_control_rows(reports[index]);
        assert_eq!(rows.len(), 1, "{}", reports[index]);
        let pair = format!("пуск {index} → {} · ", index + 1);
        assert_adjacent_control_amplitude(rows[0], &pair, verdict, intervals);
    }
    assert_eq!(
        adjacent_control_rows(reports[3]),
        [format!("пуск 3 → 4 · {ADJACENT_RPM_MISMATCH}")]
    );
    assert!(reports[3].contains("Докоррекция"), "{}", reports[3]);

    let selected = assert_success(cli(dir, &["replay-one-plane", session_rig::NAME]));
    assert!(
        selected.contains("Контрольный пуск 3 · 021.parquet"),
        "{selected}"
    );
    assert!(adjacent_control_rows(&selected).is_empty(), "{selected}");
}

#[test]
fn compare_adjacent_control_phases_cli() {
    let dir = tempfile::tempdir().unwrap();
    write_phase_history(dir.path());

    let stdout = assert_success(cli(dir.path(), &["replay-one-plane", session_rig::NAME, "--history"]));
    let phases: Vec<_> = stdout.lines().filter(|line| line.starts_with("Сравнение фаз 1×")).collect();
    assert_eq!(phases, PHASE_ROWS);
    assert!(stdout.contains(&format!("Сравнение 1× · пуск 4 → 5 · {ADJACENT_RPM_MISMATCH}")));

    let selected = assert_success(cli(dir.path(), &["replay-one-plane", session_rig::NAME]));
    assert!(!selected.contains("Сравнение фаз 1×"), "{selected}");
}

#[test]
fn compare_control_prediction_phase_one_plane() {
    let temp = tempfile::tempdir().unwrap();
    let dir = temp.path();
    write_one_plane_prediction_history(dir);
    let history = assert_success(cli(dir, &["replay-one-plane", session_rig::NAME, "--history"]));
    let phases: Vec<_> = history
        .lines()
        .filter(|row| row.starts_with("Фазы остатка 1×"))
        .collect();
    assert_eq!(phases, ONE_PLANE_PREDICTION_PHASE_ROWS);

    let direct = |extra: &[&str]| {
        let mut args = vec![
            "10",
            "11",
            "--trial-mass",
            "2",
            "--trial-angle",
            "0",
            "--channel",
            "ch1",
        ];
        args.extend(extra);
        assert_success(cli(dir, &args))
    };
    for ((number, installed), row) in [("12", "2,0"), ("13", "2,0"), ("14", "2,0"), ("15", "1,0")]
        .into_iter()
        .zip(ONE_PLANE_PREDICTION_PHASE_ROWS)
    {
        let output = direct(&["--control", number, "--installed", installed]);
        let phases: Vec<_> = output
            .lines()
            .filter(|row| row.starts_with("Фазы остатка 1×"))
            .collect();
        assert_eq!(phases, [row]);
    }
    let without_prediction = direct(&["--control", "12"]);
    assert!(
        !without_prediction.contains("Фазы остатка 1×"),
        "{without_prediction}"
    );
}

#[test]
fn replay_session_history_one_plane_reports_missing_run_after_calibration() {
    let dir = tempfile::tempdir().unwrap();
    let dir = dir.path();
    session_rig::write_fixture(dir);
    fs::remove_file(dir.join("013.parquet")).unwrap();
    let replay = || cli(dir, &["replay-one-plane", session_rig::NAME, "--history"]);
    let output = replay();
    let error = String::from_utf8(output.stderr).unwrap();
    assert!(!output.status.success());
    assert!(error.contains("Контрольный пуск 2"), "{error}");
    assert!(error.contains("013.parquet недоступна"), "{error}");

    session_rig::replace_trial(dir);
    let output = replay();
    let error = String::from_utf8(output.stderr).unwrap();
    assert!(!output.status.success());
    assert!(output.stdout.is_empty());
    assert!(error.contains("коэффициент влияния расходится"), "{error}");
}

#[test]
fn replay_session_history_one_plane_skips_legacy_control_draft() {
    let dir = tempfile::tempdir().unwrap();
    let dir = dir.path();
    let mut session = session_rig::write_fixture(dir);
    session.setup.control = Some(session.history.entries[0].runs.clone());
    session.history = Default::default();
    session_rig::write_session(dir, &session);
    fs::remove_file(dir.join("012.parquet")).unwrap();

    let stdout = assert_success(cli(dir, &["replay-one-plane", session_rig::NAME, "--history"]));
    assert!(stdout.contains("Коэффициент влияния сверён"), "{stdout}");
    assert!(
        stdout.contains("В истории нет сохранённых контрольных пусков"),
        "{stdout}"
    );
    assert!(!stdout.contains("Докоррекция"), "{stdout}");
}

const TWO_PLANE_SESSION_NAME: &str = "Ротор Б";
const TWO_PLANE_SESSION_FILE: &str = "balance-2planes-session--Ротор Б.json";

fn write_two_plane_session(dir: &Path, session: &TwoPlaneSession) {
    fs::write(
        dir.join(TWO_PLANE_SESSION_FILE),
        serde_json::to_vec_pretty(session).unwrap(),
    )
    .unwrap();
}

fn two_plane_session_fixture(dir: &Path, acquisition: Acquisition) -> TwoPlaneSession {
    let session = two_plane_rig::session_fixture(dir, acquisition);
    write_two_plane_session(dir, &session);
    session
}

#[test]
fn run_rpm_range_cli_for_each_support_in_replayed_session() {
    let dir = tempfile::tempdir().unwrap();
    let dir = dir.path();
    let acquisition = Acquisition::MoveSensor(Channel::Ch0);
    let mut session = two_plane_rig::session_fixture(dir, acquisition);
    let control = &mut session.history.entries[0].runs;
    let mut rec = steady_rig::recording_with_rpm_range();
    control.first = RunRef::capture(&rec, rec.selection.as_ref()).unwrap();
    // Повтор сеанса берёт закреплённое окно, даже если выделение в записи изменилось.
    rec.selection = None;
    write_parquet(&dir.join(&rec.filename), &rec);
    write_two_plane_session(dir, &session);

    let output = assert_success(cli(dir, &["replay-two-plane", TWO_PLANE_SESSION_NAME]));
    let expected_ranges = session.history.entries[0]
        .runs
        .sources(acquisition)
        .map(|(source, channel)| {
            let rec = source.recording_parquet(dir).unwrap();
            let (_, _, revolutions) =
                measure_recording_with_revolutions(&rec, Some(&source.window), RunLimits::default(), channel)
                    .unwrap();
            let rpm = || revolutions.iter().map(|rev| rev.rpm.as_f64());
            let min = rpm().min_by(f64::total_cmp).unwrap();
            let max = rpm().max_by(f64::total_cmp).unwrap();
            format!("({min:.1}–{max:.1}) об/мин")
        });
    assert_ne!(expected_ranges[0], expected_ranges[1]);
    for (i, range) in expected_ranges.into_iter().enumerate() {
        let prefix = format!("Контрольный пуск 1 · опора {} · ", i + 1);
        let row = output.lines().find(|row| row.starts_with(&prefix)).unwrap();
        assert!(row.contains(&range), "ожидалось {range}, получено {row}");
    }
}

#[test]
fn replay_two_plane_session_uses_saved_acquisition_windows_and_selected_loads() {
    for (acquisition, support1, support2) in [
        (
            Acquisition::Together,
            "036.parquet · 0.300–0.560 с · ch0",
            "036.parquet · 0.300–0.560 с · ch1",
        ),
        (
            Acquisition::MoveSensor(Channel::Ch1),
            "036.parquet · 0.300–0.560 с · ch1",
            "037.parquet · 0.340–0.560 с · ch1",
        ),
    ] {
        let dir = tempfile::tempdir().unwrap();
        let dir = dir.path();
        let mut session = two_plane_session_fixture(dir, acquisition);
        let path = dir.join(TWO_PLANE_SESSION_FILE);
        let original = fs::read(&path).unwrap();
        let replay = || assert_success(cli(dir, &["replay-two-plane", TWO_PLANE_SESSION_NAME]));
        let stdout = replay();
        assert!(
            stdout.contains("Четыре коэффициента матрицы влияния сверены"),
            "{stdout}"
        );
        assert!(
            stdout.contains(&format!("Контрольный пуск 1 · опора 1 · {support1}")),
            "{stdout}"
        );
        assert!(
            stdout.contains(&format!("Контрольный пуск 1 · опора 2 · {support2}")),
            "{stdout}"
        );
        assert!(!stdout.contains("038.parquet"), "{stdout}");
        assert_corrections(&stdout, "Корректирующий груз", [(4.0, 20.0), (2.5, 135.0)]);
        assert_corrections(&stdout, "Докоррекция", [(4.0, 20.0), (0.5, 135.0)]);
        // При перестановке окно второй опоры содержит 10 оборотов вместо 12.
        let second_spread_factor = match acquisition {
            Acquisition::Together => 1.0,
            Acquisition::MoveSensor(_) => (11.0_f64 / 9.0).sqrt(),
        };
        assert_control_prediction(
            &stdout,
            "опора 1 · ",
            [564.41, 311.7],
            [0.0, 20.87],
            "в пределах разброса",
        );
        assert_control_prediction(
            &stdout,
            "опора 2 · ",
            [255.27, 177.2],
            [0.0, 125.23 * second_spread_factor],
            "в пределах разброса",
        );
        assert_eq!(fs::read(&path).unwrap(), original);

        session.history.selected = Some(ControlIndex(1));
        write_two_plane_session(dir, &session);
        let stdout = replay();
        assert!(
            stdout.contains("Контрольный пуск 2 · опора 1 · 038.parquet"),
            "{stdout}"
        );
        assert_corrections(&stdout, "Докоррекция", [(0.5, 20.0), (0.5, 135.0)]);
        assert_control_prediction(
            &stdout,
            "опора 1 · ",
            [45.00, 284.0],
            [0.0, 39.95],
            "в пределах разброса",
        );
        assert_control_prediction(
            &stdout,
            "опора 2 · ",
            [80.92, 210.2],
            [0.0, 150.88 * second_spread_factor],
            "в пределах разброса",
        );

        session.setup.control = Some(session.history.entries[0].runs.clone());
        session.history = Default::default();
        write_two_plane_session(dir, &session);
        let stdout = replay();
        assert!(
            stdout.contains("Контрольный пуск · опора 1 · 036.parquet"),
            "{stdout}"
        );
        assert_corrections(&stdout, "Докоррекция", [(4.0, 20.0), (0.5, 135.0)]);
        assert!(!stdout.contains("Ожидаемый 1×"), "{stdout}");
    }
}

#[test]
fn replay_two_plane_session_refuses_replaced_cross_response() {
    let dir = tempfile::tempdir().unwrap();
    let dir = dir.path();
    let session = two_plane_session_fixture(dir, Acquisition::Together);
    let [initial, trial1, _] = &session.setup.calibration;
    let initial = initial.first.recording_parquet(dir).unwrap();
    let mut trial = trial1.first.recording_parquet(dir).unwrap();
    // Меняем фазу отклика груза 1 только на опоре 2, сохраняя его амплитуду.
    for (measured, baseline) in trial.samples.iter_mut().zip(&initial.samples) {
        measured.ch1.0 = 2 * baseline.ch1.0 - measured.ch1.0;
    }
    write_parquet(&dir.join(&trial.filename), &trial);
    let output = cli(dir, &["replay-two-plane", TWO_PLANE_SESSION_NAME]);
    let error = String::from_utf8(output.stderr).unwrap();
    assert!(!output.status.success());
    assert!(output.stdout.is_empty());
    assert!(error.contains("коэффициент влияния расходится"), "{error}");
    assert!(error.contains("опора 2, плоскость 1"), "{error}");
    assert!(error.contains("032.parquet · 0.300–0.560 с · ch1"), "{error}");
}

#[test]
fn replay_session_history_two_plane_uses_each_run_in_both_acquisition_modes() {
    for acquisition in [Acquisition::Together, Acquisition::MoveSensor(Channel::Ch1)] {
        let dir = tempfile::tempdir().unwrap();
        let dir = dir.path();
        let mut session = two_plane_session_fixture(dir, acquisition);
        session.history.entries.swap(0, 1);
        session.history.selected = Some(ControlIndex(1));
        write_two_plane_session(dir, &session);

        let stdout = assert_success(cli(
            dir,
            &["replay-two-plane", TWO_PLANE_SESSION_NAME, "--history"],
        ));
        assert_eq!(
            stdout
                .matches("Четыре коэффициента матрицы влияния сверены")
                .count(),
            1,
            "{stdout}"
        );
        assert_eq!(stdout.matches("Обусловленность матрицы").count(), 1, "{stdout}");
        let reports: Vec<_> = stdout.split("\n\nКонтрольный пуск ").skip(1).collect();
        assert_eq!(reports.len(), 2, "{stdout}");
        let second_spread_factor = match acquisition {
            Acquisition::Together => 1.0,
            Acquisition::MoveSensor(_) => (11.0_f64 / 9.0).sqrt(),
        };
        for (i, (report, number, expected, spreads, trim)) in [
            (
                reports[0],
                38,
                [[45.00, 284.0], [80.92, 210.2]],
                [39.95, 150.88],
                [(0.5, 20.0), (0.5, 135.0)],
            ),
            (
                reports[1],
                36,
                [[564.41, 311.7], [255.27, 177.2]],
                [20.87, 125.23],
                [(4.0, 20.0), (0.5, 135.0)],
            ),
        ]
        .into_iter()
        .enumerate()
        {
            let run = i + 1;
            let sources = match acquisition {
                Acquisition::Together => [(number, "0.300–0.560 с · ch0"), (number, "0.300–0.560 с · ch1")],
                Acquisition::MoveSensor(_) => {
                    [
                        (number, "0.300–0.560 с · ch1"),
                        (number + 1, "0.340–0.560 с · ch1"),
                    ]
                }
            };
            for (i, ((source, window), prediction)) in sources.into_iter().zip(expected).enumerate() {
                let support = i + 1;
                let label = format!("{run} · опора {support} · {source:03}.parquet · {window} · 1× ");
                let residual = report
                    .lines()
                    .find_map(|line| line.trim_start_matches("Контрольный пуск ").strip_prefix(&label))
                    .unwrap_or_else(|| panic!("нет {label:?} в {report}"))
                    .split_once(" ± ")
                    .unwrap()
                    .0
                    .parse::<f64>()
                    .unwrap();
                assert!((residual - prediction[0]).abs() < 0.1, "{report}");
                let spread = spreads[i] * [1.0, second_spread_factor][i];
                assert_control_prediction(
                    report,
                    &format!("опора {support} · "),
                    prediction,
                    [0.0, spread],
                    "в пределах разброса",
                );
            }
            assert_corrections(report, "Докоррекция", trim);
        }
    }
}

#[test]
fn one_plane_control_load_change_operator_report() {
    let temp = tempfile::tempdir().unwrap();
    let dir = temp.path();
    session_rig::write_control_load_change_fixture(dir);
    let report = assert_operator_report(dir, "replay-one-plane", session_rig::NAME, Mode::OnePlane);
    session_rig::assert_control_load_changes(&report);
}

#[test]
fn control_history_installed_load_change() {
    let dir = tempfile::tempdir().unwrap();
    let dir = dir.path();
    let mut session = two_plane_rig::session_fixture(dir, Acquisition::Together);
    let load = |mass, angle| Load::parse(mass, angle).unwrap();
    // В плоскости 1 заменяем 3 г @ 0° на 4 г @ 90°, оставляя второй груз.
    // В плоскости 2 два сонаправленных груза заменяют один с тем же вектором.
    session.history.entries[0].installed = [vec![load("3", "0"), load("2", "60")], vec![load("2", "135")]];
    session.history.entries[1].installed = [
        vec![load("4", "90"), load("2", "60")],
        vec![load("0.5", "135"), load("1.5", "135")],
    ];
    write_two_plane_session(dir, &session);

    let stdout = assert_success(cli(
        dir,
        &["replay-two-plane", TWO_PLANE_SESSION_NAME, "--operator-report"],
    ));
    let (_, history) = stdout.split_once(report::CONTROL_HISTORY_TITLE).unwrap();
    let (first, second) = history.split_once("\nКонтрольный пуск 2").unwrap();
    assert!(first.contains("Контрольный пуск 1"), "{history}");
    assert!(!first.contains("Изменение грузов"), "{first}");
    let changes: Vec<_> = second
        .lines()
        .map(str::trim_start)
        .filter(|line| line.starts_with("Изменение грузов"))
        .collect();
    assert_eq!(
        changes,
        [
            "Изменение грузов в плоскости 1 · 5.00 г @ 126.9°",
            "Изменение грузов в плоскости 2 · 0.00 г",
        ]
    );
}

#[test]
fn compare_adjacent_controls_cli_two_plane() {
    for acquisition in [Acquisition::Together, Acquisition::MoveSensor(Channel::Ch1)] {
        let temp = tempfile::tempdir().unwrap();
        let dir = temp.path();
        let mut session = two_plane_session_fixture(dir, acquisition);
        session.history.entries = [
            (44, [600.0, 40.0], [250.0, 60.0]),
            (40, [250.0, 60.0], [215.0, 50.0]),
            (42, [120.0, 0.0], [80.0, 0.0]),
        ]
        .map(|(number, first, second)| {
            let runs = match acquisition {
                Acquisition::Together => {
                    RunRefs {
                        first:  write_adjacent_control(dir, number, [first, second], false),
                        second: None,
                    }
                }
                Acquisition::MoveSensor(_) => {
                    RunRefs {
                        first:  write_adjacent_control(dir, number, [[50.0, 0.0], first], false),
                        second: Some(write_adjacent_control(
                            dir,
                            number + 1,
                            [[50.0, 0.0], second],
                            number == 42,
                        )),
                    }
                }
            };
            Entry {
                runs,
                installed: [vec![], vec![]],
            }
        })
        .into();
        write_two_plane_session(dir, &session);

        let stdout = assert_success(cli(
            dir,
            &["replay-two-plane", TWO_PLANE_SESSION_NAME, "--history"],
        ));
        let reports: Vec<_> = stdout.split("\n\nКонтрольный пуск ").skip(1).collect();
        assert_eq!(reports.len(), 3, "{stdout}");
        assert!(adjacent_control_rows(reports[0]).is_empty(), "{stdout}");
        let first_pair = adjacent_control_rows(reports[1]);
        let second_pair = adjacent_control_rows(reports[2]);
        assert_eq!(first_pair.len(), 2, "{}", reports[1]);
        assert_eq!(second_pair.len(), 2, "{}", reports[2]);
        let common = adjacent_control_interval(250.0, 60.0);
        let overlapping = adjacent_control_interval(215.0, 50.0);
        assert_adjacent_control_amplitude(
            first_pair[0],
            "пуск 1 → 2 · опора 1 · ",
            "снижение различимо",
            [adjacent_control_interval(600.0, 40.0), common],
        );
        assert_adjacent_control_amplitude(
            first_pair[1],
            "пуск 1 → 2 · опора 2 · ",
            "интервалы перекрываются",
            [common, overlapping],
        );
        assert_adjacent_control_amplitude(
            second_pair[0],
            "пуск 2 → 3 · опора 1 · ",
            "снижение различимо",
            [common, [120.0; 2]],
        );
        let second_support = "пуск 2 → 3 · опора 2 · ";
        match acquisition {
            Acquisition::Together => {
                assert_adjacent_control_amplitude(
                    second_pair[1],
                    second_support,
                    "снижение различимо",
                    [overlapping, [80.0; 2]],
                )
            }
            Acquisition::MoveSensor(_) => {
                assert_eq!(second_pair[1], format!("{second_support}{ADJACENT_RPM_MISMATCH}"))
            }
        }
    }
}

#[test]
fn one_plane_adjacent_control_iq_response_operator_report() {
    let temp = tempfile::tempdir().unwrap();
    let dir = temp.path();
    let mut session = one_plane_iq_response_session(dir);
    for index in 0..session.history.entries.len() {
        session.history.selected = Some(ControlIndex(index));
        session_rig::write_session(dir, &session);
        let report = assert_operator_report(dir, "replay-one-plane", session_rig::NAME, Mode::OnePlane);
        assert_one_plane_adjacent_iq_response(&report, index);
    }
}

#[test]
fn two_plane_adjacent_control_iq_response_operator_report() {
    let temp = tempfile::tempdir().unwrap();
    let dir = temp.path();
    let mut session = two_plane_iq_response_session(dir);
    for index in 0..session.history.entries.len() {
        session.history.selected = Some(ControlIndex(index));
        write_two_plane_session(dir, &session);
        let report = assert_operator_report(dir, "replay-two-plane", TWO_PLANE_SESSION_NAME, Mode::TwoPlanes);
        assert_two_plane_adjacent_iq_response(&report, index);
    }
}

#[test]
fn adjacent_control_iq_distance_operator_report() {
    let temp = tempfile::tempdir().unwrap();
    let dir = temp.path();
    let mut session = write_two_plane_phase_history(dir, Acquisition::MoveSensor(Channel::Ch1));
    // Одинаковые амплитуды 250 LSB. Изменения фаз по опорам — 5° → 60° и −5° → 5°,
    // затем 60° → 110° на первой опоре и несопоставимые обороты на второй.
    let phase_steps: [&[f64]; 3] = [&[], &[55.0, 10.0], &[50.0]];
    for (index, steps) in phase_steps.into_iter().enumerate() {
        session.history.selected = Some(ControlIndex(index));
        write_two_plane_session(dir, &session);
        let stdout = assert_success(cli(
            dir,
            &["replay-two-plane", TWO_PLANE_SESSION_NAME, "--operator-report"],
        ));
        let rows: Vec<_> = stdout
            .lines()
            .filter_map(|line| line.strip_prefix(IQ_DISTANCE_PREFIX))
            .collect();
        assert_eq!(rows.len(), steps.len(), "{stdout}");
        for (support, (row, phase_step)) in rows.into_iter().zip(steps).enumerate() {
            let label = format!("пуск {index} → {} · опора {} · |Δ1×| ", index + 1, support + 1);
            let (distance, spread) = row
                .strip_prefix(&label)
                .unwrap()
                .split_once(" LSB при PGA 1 · сумма радиусов IQ ")
                .unwrap();
            let (spread, verdict) = spread.split_once(" LSB · ").unwrap();
            let expected_distance = 500.0 * (phase_step.to_radians() / 2.0).sin();
            let expected_spread = 250.0 * (2.0_f64 / 11.0).sqrt();
            assert!(
                (distance.parse::<f64>().unwrap() - expected_distance).abs() < 0.15,
                "{row}"
            );
            assert!(
                (spread.parse::<f64>().unwrap() - expected_spread).abs() < 0.15,
                "{row}"
            );
            assert_eq!(
                verdict,
                if support == 0 {
                    "изменение различимо"
                } else {
                    "в пределах разброса"
                },
                "{row}",
            );
        }
        if index == 2 {
            assert!(stdout.contains(&format!(
                "Сравнение 1× · пуск 2 → 3 · опора 2 · {ADJACENT_RPM_MISMATCH}",
            )));
        }
    }
}

#[test]
fn adjacent_control_iq_distance_tangent_disks() {
    let temp = tempfile::tempdir().unwrap();
    let dir = temp.path();
    let run = write_adjacent_control(dir, 40, [[500.0, 0.0]; 2], false);
    let mut before = run.measure_parquet(dir, Channel::Ch0).unwrap();
    before.vector = VibroVector::new(500.0, -FRAC_PI_2);
    before.iq_std = 600.0;
    let mut after = before;
    after.vector = VibroVector::new(500.0, FRAC_PI_2);
    // Центры на противоположных концах диаметра, касание при сумме радиусов 1000 LSB.
    for (radius, distinguishable) in [(399.0, true), (400.0, false), (401.0, false)] {
        after.iq_std = radius;
        for (before, after) in [(&before, &after), (&after, &before)] {
            let comparison = AdjacentControlComparison::between(before, after);
            let vector = &comparison.iq().unwrap().vector;
            assert_eq!(vector.magnitude, 1000.0);
            assert_eq!(vector.spread, 600.0 + radius);
            assert_eq!(vector.is_distinguishable(), distinguishable);
        }
    }
}

#[test]
fn compare_adjacent_control_phases_two_plane() {
    for acquisition in [Acquisition::Together, Acquisition::MoveSensor(Channel::Ch1)] {
        let temp = tempfile::tempdir().unwrap();
        let dir = temp.path();
        let mut session = write_two_plane_phase_history(dir, acquisition);
        session.history.selected = Some(ControlIndex(2));
        write_two_plane_session(dir, &session);

        let stdout = assert_success(cli(
            dir,
            &["replay-two-plane", TWO_PLANE_SESSION_NAME, "--history"],
        ));
        let reports: Vec<_> = stdout.split("\n\nКонтрольный пуск ").skip(1).collect();
        assert_eq!(reports.len(), 3, "{stdout}");
        let moved = matches!(acquisition, Acquisition::MoveSensor(_));
        let [first, second] = TWO_PLANE_PHASE_ROWS;
        for (report, expected) in reports
            .iter()
            .zip([&[][..], &first, &second[..2 - usize::from(moved)]])
        {
            let phases: Vec<_> = report
                .lines()
                .filter(|line| line.starts_with("Сравнение фаз 1×"))
                .collect();
            assert_eq!(phases, expected, "{report}");
        }
        let mismatch = format!("Сравнение 1× · пуск 2 → 3 · опора 2 · {ADJACENT_RPM_MISMATCH}");
        assert_eq!(
            reports[2].lines().any(|line| line == mismatch),
            moved,
            "{}",
            reports[2]
        );

        let selected = assert_success(cli(dir, &["replay-two-plane", TWO_PLANE_SESSION_NAME]));
        assert!(!selected.contains("Сравнение фаз 1×"), "{selected}");
    }
}

#[test]
fn compare_control_prediction_phase_two_plane() {
    for acquisition in [Acquisition::Together, Acquisition::MoveSensor(Channel::Ch1)] {
        let temp = tempfile::tempdir().unwrap();
        let dir = temp.path();
        let session = write_two_plane_prediction_history(dir, acquisition);
        write_two_plane_session(dir, &session);
        let output = assert_success(cli(dir, &["replay-two-plane", TWO_PLANE_SESSION_NAME]));
        let phases: Vec<_> = output
            .lines()
            .filter(|row| row.starts_with("Фазы остатка 1×"))
            .collect();
        assert_two_plane_prediction_phases(&phases, acquisition);
    }
}

#[test]
fn replay_session_history_two_plane_reports_missing_run_and_support() {
    for (acquisition, filename, supports) in [
        (Acquisition::Together, "038.parquet", "Опоры 1 и 2"),
        (Acquisition::MoveSensor(Channel::Ch1), "039.parquet", "Опора 2"),
    ] {
        let dir = tempfile::tempdir().unwrap();
        let dir = dir.path();
        two_plane_session_fixture(dir, acquisition);
        fs::remove_file(dir.join(filename)).unwrap();

        let output = cli(dir, &["replay-two-plane", TWO_PLANE_SESSION_NAME, "--history"]);
        let error = String::from_utf8(output.stderr).unwrap();
        assert!(!output.status.success());
        assert!(error.contains("Контрольный пуск 2"), "{error}");
        assert!(error.contains(supports), "{error}");
        assert!(error.contains(&format!("{filename} недоступна")), "{error}");
    }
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
        let correction = assert_corrections(&stdout, "Корректирующий груз", [(4.0, 20.0), (2.5, 135.0)]);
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
        assert_corrections(&stdout, "Докоррекция", [(0.5, 20.0), (0.5, 135.0)]);
    }
}

#[test]
fn balance_cli_warns_about_saturation_on_the_selected_support_and_plateau() {
    let dir = tempfile::tempdir().unwrap();
    let dir = dir.path();
    TwoPlaneRig::new().write_runs(dir, false, [[0.0; 2]; 4]);
    let mut trial = recording_with_saturated_plateau();
    let path = dir.join(&trial.filename);
    trial.selection = Some(window_between(BOUNDARY + REV, BOUNDARY + 12 * REV));
    write_parquet(&path, &trial);
    let run = || assert_success(two_plane_cli(dir, ["30", "32", "34"], &["--match-rpm"]));
    let stdout = run();
    let (diagnostics, _) = stdout.split_once("Корректирующий груз").unwrap();
    let warnings = diagnostics
        .lines()
        .filter(|line| line.contains("Насыщение ADS1256"))
        .collect::<Vec<_>>();
    assert_eq!(
        warnings,
        [
            "ВНИМАНИЕ · 032.parquet · опора 2 · окно 0.260–0.480 с · Насыщение ADS1256 · число предельных отсчётов 2"
        ],
        "{stdout}"
    );

    trial.selection = Some(window_between(BASE + REV, BOUNDARY - 8000));
    write_parquet(&path, &trial);
    let stdout = run();
    assert!(stdout.contains("032 · опора 2/ch1 · окно 0.02–0.24 с"));
    assert!(!stdout.contains("Насыщение ADS1256"), "{stdout}");
}

#[test]
fn balance_cli_matches_trial_and_control_windows_on_both_supports() {
    let rig = TwoPlaneRig::new();
    for moved_sensor in [false, true] {
        let dir = tempfile::tempdir().unwrap();
        let mut records = rig.write_runs(dir.path(), moved_sensor, [[0.0; 2]; 4]);
        let initial_records = if moved_sensor { 2 } else { 1 };
        for rec in &mut records[initial_records..] {
            rec.selection = None;
            write_parquet(&dir.path().join(&rec.filename), rec);
        }
        let (runs, control) = if moved_sensor {
            (["30,31", "32,33", "34,35"], "36,37")
        } else {
            (["30", "32", "34"], "36")
        };
        let stdout = assert_success(two_plane_cli(
            dir.path(),
            runs,
            &["--match-rpm", "--list-windows", "--control", control],
        ));
        assert_corrections(&stdout, "Корректирующий груз", [(4.0, 20.0), (2.5, 135.0)]);
        assert_corrections(&stdout, "Докоррекция", [(0.5, 20.0), (0.5, 135.0)]);
        assert_eq!(
            stdout.matches(" · использовано").count(),
            if moved_sensor { 6 } else { 3 }
        );
        for num in [32, 34, 36] {
            if moved_sensor {
                assert!(
                    stdout.contains(&format!("{num:03} · опора 1 · окно 0.02–0.58 с")),
                    "{stdout}"
                );
                let second = num + 1;
                assert!(
                    stdout.contains(&format!("{second:03} · опора 2 · окно 0.03–0.59 с")),
                    "{stdout}"
                );
            } else {
                for (support, channel) in [(1, "ch0"), (2, "ch1")] {
                    assert!(
                        stdout.contains(&format!(
                            "{num:03} · опора {support}/{channel} · окно 0.02–0.58 с"
                        )),
                        "{stdout}"
                    );
                }
            }
        }
    }
}

#[test]
fn balance_cli_names_second_support_recording_without_matching_rpm() {
    let dir = tempfile::tempdir().unwrap();
    let rig = TwoPlaneRig::new();
    let records = rig.write_runs(dir.path(), true, [[0.0; 2]; 4]);
    for mut rec in records.into_iter().filter(|rec| {
        matches!(
            rec.filename.as_str(),
            "031.parquet" | "032.parquet" | "033.parquet"
        )
    }) {
        if rec.filename != "032.parquet" {
            let base = rec.samples[0].tick;
            for tick in rec
                .samples
                .iter_mut()
                .map(|s| &mut s.tick)
                .chain(&mut rec.kp_ticks)
            {
                *tick = base + (*tick - base) * 2;
            }
            rec.sample_rate = SampleRateHz(1000);
        }
        // Начальный замер опоры 2 имеет другую скорость. Эталон для подбора
        // берётся с опоры 1, поэтому на ней пробный пуск 032 проходит.
        rec.selection = rec
            .selection
            .filter(|_| rec.filename == "031.parquet")
            .map(|window| {
                Selection {
                    t_from: window.t_from * 2.0,
                    t_to:   window.t_to * 2.0,
                }
            });
        write_parquet(&dir.path().join(&rec.filename), &rec);
    }
    let output = two_plane_cli(
        dir.path(),
        ["30,31", "32,33", "34,35"],
        &["--match-rpm", "--list-windows"],
    );
    assert!(!output.status.success());
    let stderr = String::from_utf8(output.stderr).unwrap();
    assert!(stderr.contains("запись 033.parquet"), "{stderr}");
    assert!(stderr.contains("±1.0 % от 3000.0 об/мин"), "{stderr}");
    assert!(
        stderr.contains("ближайшее стационарное плато 1500.0 об/мин (-50.00 %)"),
        "{stderr}"
    );
    let stdout = String::from_utf8(output.stdout).unwrap();
    assert!(stdout.contains("032 · опора 1"));
    assert!(!stdout.contains("Корректирующий груз"));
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
        assert!(!stdout.contains("Изменение 1×"));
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
fn balance_cli_compares_control_amplitudes_per_support() {
    let rig = TwoPlaneRig::new();
    let scatter = [[40.0, 60.0], [0.0; 2], [0.0; 2], [30.0, 1000.0]];
    for moved_sensor in [false, true] {
        let dir = tempfile::tempdir().unwrap();
        rig.write_runs(dir.path(), moved_sensor, scatter);
        let (runs, control) = if moved_sensor {
            (["30,31", "32,33", "34,35"], "36,37")
        } else {
            (["30", "32", "34"], "36")
        };
        let stdout = assert_success(two_plane_cli(dir.path(), runs, &["--control", control]));
        assert_eq!(stdout.matches("Изменение 1×").count(), 2, "{stdout}");

        // Средние амплитуды заданы суммой откликов отдельных грузов стенда.
        // Два возмущённых оборота из 12 (10 на второй опоре с перестановкой).
        let first = (2.0_f64 / 11.0).sqrt();
        let second = if moved_sensor {
            (2.0_f64 / 9.0).sqrt()
        } else {
            first
        };
        assert_amplitude_comparison(
            &stdout,
            "опора 1 · ",
            "снижение различимо",
            [
                [434.63 - 40.0 * first, 434.63 + 40.0 * first],
                [45.0 - 30.0 * first, 45.0 + 30.0 * first],
            ],
        );
        assert_amplitude_comparison(
            &stdout,
            "опора 2 · ",
            "интервалы перекрываются",
            [
                [465.52 - 60.0 * second, 465.52 + 60.0 * second],
                [0.0, 80.92 + 1000.0 * second],
            ],
        );
    }
}

#[test]
fn two_plane_control_prediction() {
    let rig = TwoPlaneRig::new();
    let scatter = [[24.0, 36.0], [36.0, 48.0], [42.0, 60.0], [12.0, 240.0]];
    let within = "в пределах разброса";
    for moved_sensor in [false, true] {
        let dir = tempfile::tempdir().unwrap();
        let dir = dir.path();
        rig.write_runs(dir, moved_sensor, scatter);
        for rec in rig.run([None, Some(INSTALLED[1])], moved_sensor, 38, scatter[3]) {
            write_parquet(&dir.join(&rec.filename), &rec);
        }
        let (runs, control, only_second) = if moved_sensor {
            (["30,31", "32,33", "34,35"], "36,37", "38,39")
        } else {
            (["30", "32", "34"], "36", "38")
        };
        let cli = |extra: &[&str]| assert_success(two_plane_cli(dir, runs, extra));
        let legacy = cli(&["--control", control]);
        assert!(!legacy.contains("Ожидаемый 1×"));
        assert!(!legacy.contains("Расхождение 1×"));

        // Оракул получен суммой центробежных откликов на обеих опорах.
        // СКО для отклонений ±A на двух оборотах из 12 равно A·sqrt(2/11).
        // При перестановке окно второй опоры содержит 10 оборотов.
        let second_spread_factor = if moved_sensor {
            (11.0_f64 / 9.0).sqrt()
        } else {
            1.0
        };
        let correct = cli(&[
            "--control",
            control,
            "--installed1",
            "1.5,20",
            "--installed1",
            "2,20",
            "--installed2",
            "2,-225",
        ]);
        assert_control_prediction(&correct, "опора 1 · ", [45.00, 284.0], [0.0, 39.95], within);
        assert_control_prediction(
            &correct,
            "опора 2 · ",
            [80.92, 210.2],
            [0.0, 150.88 * second_spread_factor],
            within,
        );

        // Лишний грамм в первой плоскости даёт 150 и 55 LSB расхождения.
        // Меньший разброс на первой опоре позволяет отличить расхождение только там.
        let wrong = cli(&[
            "--control",
            control,
            "--installed1",
            "4.5,20",
            "--installed2",
            "2,135",
        ]);
        assert_control_prediction(
            &wrong,
            "опора 1 · ",
            [113.30, 145.5],
            [150.0, 48.44],
            "выше разброса",
        );
        assert_control_prediction(
            &wrong,
            "опора 2 · ",
            [58.43, 253.0],
            [55.0, 162.75 * second_spread_factor],
            within,
        );
        let remaining_lines: Vec<_> = wrong
            .lines()
            .filter(|line| {
                ![
                    "Ожидаемый 1×",
                    "Расхождение 1×",
                    "Слагаемые порога расхождения 1×",
                    "Фазы остатка 1×",
                ]
                .iter()
                .any(|label| line.starts_with(label))
            })
            .collect();
        assert_eq!(remaining_lines, legacy.lines().collect::<Vec<_>>());

        let empty_first = cli(&["--control", only_second, "--installed2", "2,135"]);
        assert_control_prediction(&empty_first, "опора 1 · ", [564.41, 311.7], [0.0, 20.87], within);
        assert_control_prediction(
            &empty_first,
            "опора 2 · ",
            [255.27, 177.2],
            [0.0, 125.23 * second_spread_factor],
            within,
        );
    }
}

#[test]
fn two_plane_control_prediction_validates_installed_weights() {
    let dir = tempfile::tempdir().unwrap();
    let runs = ["30", "32", "34"];
    for flag in ["--installed1", "--installed2"] {
        let output = two_plane_cli(dir.path(), runs, &[flag, "2,20"]);
        assert!(!output.status.success());
        assert!(String::from_utf8_lossy(&output.stderr).contains("--control"));

        let output = two_plane_cli(dir.path(), runs, &["--control", "36", flag, "2"]);
        assert!(!output.status.success());
        assert!(String::from_utf8_lossy(&output.stderr).contains("МАССА,УГОЛ"));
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
    let stdout = assert_success(one_plane_cli(dir.path(), "11", &[]));
    assert!(stdout.contains("4.00 г @ 20.0"));
    assert_eq!(stdout.matches("Оценка погрешности по оборотам").count(), 1);
    assert!(!stdout.contains("Докоррекция"));
    assert!(!stdout.contains("Изменение 1×"));
}

#[test]
fn balance_cli_compares_one_plane_control_amplitudes() {
    let dir = tempfile::tempdir().unwrap();
    for (number, amplitude, quadrature, scatter, pga) in [
        (10, 800.0, 0.0, 140.0, 8),
        (11, 800.0, 300.0, 0.0, 8),
        (12, 25.0, 0.0, 100.0, 4),
        (13, 700.0, 0.0, 140.0, 4),
        (14, 1000.0, 0.0, 40.0, 4),
    ] {
        let name = format!("{number:03}.parquet");
        let mut rec = recording(pga, &name, 5, |psi| {
            [
                amplitude * psi.cos() + quadrature * psi.sin() + iq_perturbation(psi, scatter),
                0.0,
            ]
        });
        rec.selection = Some(Selection {
            t_from: 0.30,
            t_to:   0.56,
        });
        write_parquet(&dir.path().join(name), &rec);
    }
    let factor = (2.0_f64 / 11.0).sqrt();
    let initial = [800.0 - 140.0 * factor, 800.0 + 140.0 * factor];
    for (control, interval, verdict) in [
        ("12", [0.0, 25.0 + 100.0 * factor], "снижение различимо"),
        (
            "13",
            [700.0 - 140.0 * factor, 700.0 + 140.0 * factor],
            "интервалы перекрываются",
        ),
        (
            "14",
            [1000.0 - 40.0 * factor, 1000.0 + 40.0 * factor],
            "рост различим",
        ),
    ] {
        let stdout = assert_success(one_plane_cli(dir.path(), "11", &["--control", control]));
        assert_amplitude_comparison(&stdout, "", verdict, [initial, interval]);
    }
}

#[test]
fn balance_cli_reports_one_plane_residual_trim_and_uncertainty() {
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
    let installed = Mass {
        grams:     3.5,
        angle_deg: 20.0,
    };
    for (name, masses, scatter) in [
        ("010.parquet", &[unbalance][..], 24.0),
        ("011.parquet", &[unbalance, trial][..], 36.0),
        ("012.parquet", &[unbalance, installed][..], 60.0),
    ] {
        let mut rec = recording(8, name, 5, |psi| {
            [rig.displacement(masses, psi) + iq_perturbation(psi, scatter), 0.0]
        });
        rec.selection = Some(Selection {
            t_from: 0.30,
            t_to:   0.56,
        });
        write_parquet(&dir.path().join(name), &rec);
    }

    let stdout = assert_success(one_plane_cli(dir.path(), "11", &["--control", "12"]));
    assert!(
        stdout.contains("012 · контрольный пуск · окно 0.30–0.56 с"),
        "{stdout}"
    );
    assert!(
        stdout.contains("Измеренный остаток 1× · 75.00 LSB при PGA 1 · 12.50 %"),
        "{stdout}"
    );
    assert!(stdout.contains("Докоррекция · 0.50 г @ 20.0°"), "{stdout}");
    let (_, control) = stdout.split_once("Докоррекция").unwrap();
    let uncertainty = control
        .lines()
        .find_map(|line| line.strip_prefix("Оценка погрешности по оборотам · ±"))
        .unwrap();
    let (grams, degrees) = uncertainty.split_once(" г · ±").unwrap();
    // Два противоположных отклонения на 12 оборотах. Разброс калибровки
    // входит с весом 0,5/3, разброс контрольного пуска входит целиком.
    let radius = (60.0 + (24.0 + 36.0) * 0.5 / 3.0) * (2.0_f64 / 11.0).sqrt() / rig.gain;
    assert!((grams.parse::<f64>().unwrap() - radius).abs() < 0.006, "{stdout}");
    let degrees: f64 = degrees.trim_end_matches('°').parse().unwrap();
    assert!(
        (degrees - (radius / 0.5).asin().to_degrees()).abs() < 0.1,
        "{stdout}"
    );
}

#[test]
fn one_plane_control_prediction() {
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
    let first = Mass {
        grams:     2.0,
        angle_deg: -10.0,
    };
    let second = Mass {
        grams:     2.0,
        angle_deg: 50.0,
    };
    for (name, masses, scatter) in [
        ("010.parquet", &[unbalance][..], 24.0),
        ("011.parquet", &[unbalance, trial][..], 36.0),
        ("012.parquet", &[unbalance, first, second][..], 60.0),
    ] {
        let mut rec = recording(8, name, 5, |psi| {
            [rig.displacement(masses, psi) + iq_perturbation(psi, scatter), 0.0]
        });
        rec.selection = Some(Selection {
            t_from: 0.30,
            t_to:   0.56,
        });
        write_parquet(&dir.path().join(name), &rec);
    }

    let legacy = assert_success(one_plane_cli(dir.path(), "11", &["--control", "12"]));
    assert!(legacy.contains("Измеренный остаток 1×"));
    assert!(legacy.contains("Докоррекция · 0.54 г @ 20.0°"));
    // Два груза симметричны относительно 20°, поэтому оставляют 4 − 4·cos(30°) грамма на 200°.
    let residual = rig.gain * (4.0 - 4.0 * 30.0_f64.to_radians().cos());
    for (mass_arg, extra_grams, verdict) in [
        ("2,-10", 0.0, "в пределах разброса"),
        ("2.2,-10", 0.2, "в пределах разброса"),
        ("3,-10", 1.0, "выше разброса"),
    ] {
        let stdout = assert_success(one_plane_cli(
            dir.path(),
            "11",
            &["--control", "12", "--installed", mass_arg, "--installed", "2,50"],
        ));
        // В системе координат остатка лишний груз повёрнут на 150°.
        let extra = rig.gain * extra_grams;
        let (sin, cos) = 150.0_f64.to_radians().sin_cos();
        let x = residual + extra * cos;
        let y = extra * sin;
        // Нуль сигнала стенда отстаёт от метки на один из 40 сэмплов оборота.
        let residual_phase = unbalance.angle_deg + rig.sensor_deg + rig.lag_deg + 360.0 / 40.0;
        let expected_phase = (residual_phase + y.atan2(x).to_degrees()).rem_euclid(360.0);
        let (sin1, cos1) = (-70.0_f64).to_radians().sin_cos();
        let (sin2, cos2) = (-10.0_f64).to_radians().sin_cos();
        let re = ((2.0 + extra_grams) * cos1 + 2.0 * cos2) / trial.grams;
        let im = ((2.0 + extra_grams) * sin1 + 2.0 * sin2) / trial.grams;
        let scale = (2.0_f64 / 11.0).sqrt();
        let prediction = [24.0 * (1.0 - re).hypot(im), 36.0 * re.hypot(im)].map(|term| term * scale);
        let measured = 60.0 * scale;
        let predicted = prediction.into_iter().sum::<f64>();
        assert_control_prediction(
            &stdout,
            "",
            [x.hypot(y), expected_phase],
            [extra, measured + predicted],
            verdict,
        );
        assert_residual_comparison_spread_sources(&stdout, "", [measured, predicted]);
        assert_one_plane_prediction_spread(stdout.lines(), prediction);

        let previous_lines: Vec<_> = stdout
            .lines()
            .filter(|line| {
                ![
                    "Ожидаемый 1×",
                    "Расхождение 1×",
                    "Слагаемые порога расхождения 1×",
                    "Фазы остатка 1×",
                    control_history_rig::PREDICTION_SPREAD_PREFIX,
                ]
                .iter()
                .any(|label| line.starts_with(label))
            })
            .collect();
        assert_eq!(previous_lines, legacy.lines().collect::<Vec<_>>());
    }
}

#[test]
fn one_plane_control_prediction_validates_installed_weights() {
    let dir = tempfile::tempdir().unwrap();
    let output = one_plane_cli(dir.path(), "11", &["--installed", "2,-10"]);
    assert!(!output.status.success());
    assert!(String::from_utf8_lossy(&output.stderr).contains("--control"));

    for (arg, message) in [
        ("2", "МАССА,УГОЛ"),
        (
            "0,20",
            "масса установленного груза должна быть конечной и больше нуля",
        ),
        (
            "NaN,20",
            "масса установленного груза должна быть конечной и больше нуля",
        ),
        ("2,inf", "угол установленного груза должен быть конечным"),
    ] {
        let output = one_plane_cli(dir.path(), "11", &["--control", "12", "--installed", arg]);
        assert!(!output.status.success());
        let stderr = String::from_utf8_lossy(&output.stderr);
        assert!(stderr.contains(message), "{stderr}");
    }
}

#[test]
fn balance_cli_applies_window_rules_to_one_plane_control() {
    let dir = tempfile::tempdir().unwrap();
    let mut initial = steady_rig::recording_with_two_plateaus();
    let [_, slow] = steady_rig::plateau_windows();
    initial.selection = Some(slow);
    write_parquet(&dir.path().join("010.parquet"), &initial);

    let mut trial = steady_rig::recording_with_continuous_plateaus();
    let fast = Selection {
        t_from: 0.4,
        t_to:   1.2,
    };
    // Пробный пуск на других оборотах проверяет, что эталоном остаётся начальный.
    trial.selection = Some(fast.clone());
    write_parquet(&dir.path().join("011.parquet"), &trial);

    let mut control = steady_rig::recording_with_continuous_plateaus();
    let control_path = dir.path().join("012.parquet");
    write_parquet(&control_path, &control);
    let default = one_plane_cli(dir.path(), "11", &["--control", "12"]);
    assert!(!default.status.success());
    let stderr = String::from_utf8(default.stderr).unwrap();
    assert!(
        stderr.contains("запись 012.parquet") && stderr.contains("нестационарное окно"),
        "{stderr}"
    );

    let matched = || one_plane_cli(dir.path(), "11", &["--control", "12", "--match-rpm"]);
    let stdout = assert_success(matched());
    let run = stdout
        .lines()
        .find_map(|line| line.strip_prefix("012 · контрольный пуск · окно "))
        .unwrap();
    let (bounds, measured) = run.split_once(" с · ").unwrap();
    let (from, to) = bounds.split_once('–').unwrap();
    assert!(
        from.parse::<f64>().unwrap() >= 2.5 && to.parse::<f64>().unwrap() > 5.6,
        "{stdout}"
    );
    let (rpm_field, _) = measured.split_once(" об/мин").unwrap();
    let (_, rpm) = rpm_field.rsplit_once(" · ").unwrap();
    let (rpm, _) = rpm.split_once(" (").unwrap();
    assert!((rpm.parse::<f64>().unwrap() - 1500.0).abs() <= 15.0, "{stdout}");
    assert!(
        !stdout.contains("обороты контрольного пуска отличаются"),
        "{stdout}"
    );

    control.selection = Some(fast);
    write_parquet(&control_path, &control);
    let stdout = assert_success(matched());
    assert!(
        stdout.contains("012 · контрольный пуск · окно 0.40–1.20 с"),
        "{stdout}"
    );
    assert!(
        stdout.contains("обороты контрольного пуска отличаются от начальных на +100.0 %"),
        "{stdout}"
    );

    let control = recording(8, "012.parquet", 5, |psi| [100.0 * psi.cos(), 0.0]);
    write_parquet(&control_path, &control);
    let refused = matched();
    assert!(!refused.status.success());
    assert!(!String::from_utf8_lossy(&refused.stdout).contains("Докоррекция"));
    let stderr = String::from_utf8(refused.stderr).unwrap();
    assert!(
        stderr.contains("запись 012.parquet") && stderr.contains("±1.0 % от 1500.0 об/мин"),
        "{stderr}"
    );
}

#[test]
fn balance_cli_matches_shorter_trial_plateau_unless_selection_is_saved() {
    let dir = tempfile::tempdir().unwrap();
    let mut initial = steady_rig::recording_with_two_plateaus();
    let [_, slow_window] = steady_rig::plateau_windows();
    initial.selection = Some(slow_window);
    for sample in &mut initial.samples {
        sample.ch0.0 /= 2;
    }
    write_parquet(&dir.path().join("010.parquet"), &initial);

    let mut trial = steady_rig::recording_with_continuous_plateaus();
    write_parquet(&dir.path().join("011.parquet"), &trial);
    let default = one_plane_cli(dir.path(), "11", &[]);
    assert!(!default.status.success());
    assert!(String::from_utf8_lossy(&default.stderr).contains("нестационарное окно"));

    let stdout = assert_success(one_plane_cli(dir.path(), "11", &["--match-rpm"]));
    assert!(stdout.contains("010 · окно 0.28–0.52 с"), "{stdout}");
    let trial_line = stdout
        .lines()
        .find_map(|line| line.strip_prefix("011 · окно "))
        .unwrap();
    let (bounds, measured) = trial_line.split_once(" с · ").unwrap();
    let (from, to) = bounds.split_once('–').unwrap();
    assert!(
        from.parse::<f64>().unwrap() >= 2.5 && to.parse::<f64>().unwrap() > 5.6,
        "{stdout}"
    );
    let (rpm_field, _) = measured.split_once(" об/мин").unwrap();
    let (_, rpm) = rpm_field.rsplit_once(" · ").unwrap();
    let (rpm, _) = rpm.split_once(" (").unwrap();
    assert!((rpm.parse::<f64>().unwrap() - 1500.0).abs() <= 15.0, "{stdout}");
    assert!(!stdout.contains("обороты пусков различаются"), "{stdout}");

    // Сохранённое ручное окно имеет приоритет даже при несовпадении оборотов.
    trial.selection = Some(Selection {
        t_from: 0.4,
        t_to:   1.2,
    });
    write_parquet(&dir.path().join("011.parquet"), &trial);
    let stdout = assert_success(one_plane_cli(dir.path(), "11", &["--match-rpm"]));
    assert!(stdout.contains("011 · окно 0.40–1.20 с"), "{stdout}");
    assert!(
        stdout.contains("обороты пусков различаются на 100.0 %"),
        "{stdout}"
    );
}

#[test]
fn balance_cli_lists_matching_windows_and_marks_only_the_used_window() {
    let dir = tempfile::tempdir().unwrap();
    let dir = dir.path();
    let mut initial = steady_rig::recording_with_two_plateaus();
    let [fast, slow] = steady_rig::plateau_windows();
    initial.selection = Some(fast);
    for sample in &mut initial.samples {
        sample.ch0.0 /= 2;
        sample.ch1 = sample.ch0;
    }
    write_parquet(&dir.join("010.parquet"), &initial);
    let mut trial = steady_rig::recording_with_matching_plateaus();
    let trial_path = dir.join("011.parquet");
    write_parquet(&trial_path, &trial);

    let plain = assert_success(one_plane_cli(dir, "11", &["--match-rpm"]));
    let list = || assert_success(one_plane_cli(dir, "11", &["--match-rpm", "--list-windows"]));
    let stdout = list();
    let windows = stdout
        .lines()
        .filter(|line| line.contains(" · подходящее окно "))
        .collect::<Vec<_>>();
    assert_eq!(
        windows,
        [
            "011 · подходящее окно 0.020–0.220 с · от начальных оборотов +0.00 % · использовано",
            "011 · подходящее окно 0.560–0.680 с · от начальных оборотов +0.00 %",
        ],
        "{stdout}"
    );
    let measures = stdout
        .lines()
        .filter(|line| line.starts_with("  ch0 · 1× "))
        .collect::<Vec<_>>();
    assert_eq!(measures.len(), 2, "{stdout}");
    for line in &measures {
        assert!(line.contains("3000.0 (3000.0–3000.0) об/мин"), "{line}");
    }
    let (_, spread) = measures[1].split_once(" · разброс IQ ").unwrap();
    let (spread, count) = spread.split_once(" LSB при PGA 1 · ").unwrap();
    let spread: f64 = spread.parse().unwrap();
    assert_eq!(count, "Полные обороты с насыщением ADS1256 · 0 из 6");
    assert!((spread - 300.0 * (6.0_f64 / 5.0).sqrt()).abs() < 0.5, "{stdout}");
    assert!(plain.contains("011 · окно 0.02–0.22 с"), "{plain}");
    let without_list = stdout
        .lines()
        .filter(|line| !windows.contains(line) && !measures.contains(line))
        .collect::<Vec<_>>();
    assert_eq!(without_list, plain.lines().collect::<Vec<_>>());
    assert!(!stdout.contains("Насыщение ADS1256"), "{stdout}");

    let stdout = assert_success(one_plane_cli(
        dir,
        "11",
        &["--match-rpm", "--list-windows", "--channel", "ch1"],
    ));
    let windows = stdout
        .lines()
        .filter(|line| line.contains(" · подходящее окно "))
        .collect::<Vec<_>>();
    assert_eq!(
        windows,
        [
            "011 · подходящее окно 0.020–0.220 с · от начальных оборотов +0.00 % · использовано",
            "011 · подходящее окно 0.560–0.680 с · от начальных оборотов +0.00 %",
        ],
        "{stdout}"
    );
    let (before_short, from_short) = stdout.split_once(windows[1]).unwrap();
    assert!(!before_short.contains("Насыщение ADS1256"), "{stdout}");
    let mut lines = from_short.lines().skip(1);
    let measurement = lines.next().unwrap();
    assert!(measurement.starts_with("  ch1 · 1× "), "{stdout}");
    assert!(
        measurement.ends_with(" · Насыщение ADS1256 · число предельных отсчётов 2"),
        "{stdout}"
    );
    assert!(lines.all(|line| !line.contains("Насыщение ADS1256")), "{stdout}");
    assert!(stdout.contains("011 · окно 0.02–0.22 с"), "{stdout}");

    trial.selection = Some(slow);
    write_parquet(&trial_path, &trial);
    let stdout = list();
    assert!(stdout.contains("011 · окно 0.28–0.52 с"), "{stdout}");
    assert!(!stdout.contains("подходящее окно"), "{stdout}");
}

#[test]
fn rpm_match_saturated_revolution_count_cli() {
    let dir = tempfile::tempdir().unwrap();
    let dir = dir.path();
    let mut initial = steady_rig::recording_with_two_plateaus();
    initial.selection = Some(steady_rig::plateau_windows()[0].clone());
    write_parquet(&dir.join("010.parquet"), &initial);
    let trial = steady_rig::recording_with_rpm_match_saturated_revolutions();
    write_parquet(&dir.join("011.parquet"), &trial);

    for (channel, long, short) in [
        (
            "ch0",
            "1 из 10 · Насыщение ADS1256 · число предельных отсчётов 1",
            "0 из 6",
        ),
        (
            "ch1",
            "2 из 10 · Насыщение ADS1256 · число предельных отсчётов 2",
            "0 из 6 · Насыщение ADS1256 · число предельных отсчётов 1",
        ),
    ] {
        let stdout = assert_success(one_plane_cli(
            dir,
            "11",
            &["--match-rpm", "--list-windows", "--channel", channel],
        ));
        let prefix = format!("  {channel} · ");
        let counts: Vec<_> = stdout
            .lines()
            .filter(|line| line.starts_with(&prefix))
            .filter_map(|line| line.split_once(" · Полные обороты с насыщением ADS1256 · "))
            .map(|(_, count)| count)
            .collect();
        assert_eq!(counts, [long, short], "{stdout}");
        let marked: Vec<_> = stdout
            .lines()
            .filter(|line| line.ends_with(" · использовано"))
            .collect();
        let expected = if channel == "ch0" {
            "0.560–0.680"
        } else {
            "0.020–0.220"
        };
        assert_eq!(
            marked,
            [format!(
                "011 · подходящее окно {expected} с · от начальных оборотов +0.00 % · использовано"
            )],
            "{stdout}"
        );
    }
}

#[test]
fn prefer_unsaturated_rpm_match_for_cli_trial_and_control() {
    let dir = tempfile::tempdir().unwrap();
    let dir = dir.path();
    let mut initial = steady_rig::recording_with_two_plateaus();
    initial.selection = Some(steady_rig::plateau_windows()[0].clone());
    for sample in &mut initial.samples {
        sample.ch0.0 /= 2;
        sample.ch1 = sample.ch0;
    }
    write_parquet(&dir.join("010.parquet"), &initial);
    let mut trial = steady_rig::recording_with_saturated_long_rpm_match();
    write_parquet(&dir.join("011.parquet"), &trial);
    write_parquet(&dir.join("012.parquet"), &trial);

    let run = |channel, list| {
        let mut args = vec!["--channel", channel, "--control", "12", "--match-rpm"];
        if list {
            args.push("--list-windows");
        }
        assert_success(one_plane_cli(dir, "11", &args))
    };
    for (channel, plain_bounds, listed_bounds) in [
        ("ch0", "0.02–0.22", "0.020–0.220"),
        ("ch1", "0.56–0.68", "0.560–0.680"),
    ] {
        for list in [false, true] {
            let stdout = run(channel, list);
            assert!(stdout.contains(&format!("011 · окно {plain_bounds} с")), "{stdout}");
            assert!(
                stdout.contains(&format!("012 · контрольный пуск · окно {plain_bounds} с")),
                "{stdout}"
            );
            assert!(!stdout.contains("ВНИМАНИЕ · 011.parquet · опора 1 · окно"), "{stdout}");
            assert!(!stdout.contains("ВНИМАНИЕ · 012.parquet · опора 1 · окно"), "{stdout}");
            if list {
                let marked = stdout
                    .lines()
                    .filter(|line| line.ends_with(" · использовано"))
                    .collect::<Vec<_>>();
                assert_eq!(
                    marked,
                    ["011", "012"].map(|run| {
                        format!(
                            "{run} · подходящее окно {listed_bounds} с · от начальных оборотов +0.00 % · использовано"
                        )
                    }),
                    "{stdout}"
                );
            }
        }
    }

    trial.samples.last_mut().unwrap().ch1.0 = -8_388_608;
    write_parquet(&dir.join("011.parquet"), &trial);
    let stdout = run("ch1", false);
    assert!(stdout.contains("011 · окно 0.02–0.22 с"), "{stdout}");
    assert!(
        stdout.contains("ВНИМАНИЕ · 011.parquet · опора 1 · окно 0.020–0.220 с · Насыщение ADS1256"),
        "{stdout}"
    );
    assert!(stdout.contains("012 · контрольный пуск · окно 0.56–0.68 с"), "{stdout}");
}

#[test]
fn matched_windows_cli_show_range_warning() {
    let dir = tempfile::tempdir().unwrap();
    let mut initial = steady_rig::recording_with_two_plateaus();
    initial.selection = Some(steady_rig::plateau_windows()[0].clone());
    write_parquet(&dir.path().join("010.parquet"), &initial);

    // На коротком плато 3015,1 об/мин, длинное пересекает нижнюю границу 2970 об/мин.
    let trial = steady_rig::recording_with_speed_excursion_and_short_plateau_at(318_400);
    write_parquet(&dir.path().join("011.parquet"), &trial);

    let stdout = assert_success(one_plane_cli(
        dir.path(),
        "11",
        &["--match-rpm", "--list-windows"],
    ));
    let windows = stdout
        .lines()
        .filter(|line| line.starts_with("011 · подходящее окно "))
        .collect::<Vec<_>>();
    let [excursion, steady] = windows.as_slice() else {
        panic!("ожидались два окна: {stdout}");
    };
    let (_, change) = excursion.split_once(" · от начальных оборотов ").unwrap();
    let (change, warning) = change.split_once(" % · ").unwrap();
    let change = change.parse::<f64>().unwrap();
    assert!((-1.0..0.0).contains(&change), "{excursion}");
    let range = warning
        .strip_prefix("часть оборотов вне допуска ±1.0 % от 3000.0 об/мин · диапазон ")
        .unwrap();
    let (min, _) = range.split_once('–').unwrap();
    assert!(min.parse::<f64>().unwrap() < 2970.0, "{excursion}");
    assert!(
        steady.ends_with(" · от начальных оборотов +0.50 % · использовано"),
        "{steady}"
    );
    assert_eq!(stdout.matches(" · использовано").count(), 1, "{stdout}");
}

#[test]
fn balance_cli_names_trial_recording_without_matching_rpm() {
    let dir = tempfile::tempdir().unwrap();
    let mut initial = steady_rig::recording_with_two_plateaus();
    let [_, slow_window] = steady_rig::plateau_windows();
    initial.selection = Some(slow_window);
    write_parquet(&dir.path().join("010.parquet"), &initial);
    let trial = recording(8, "011.parquet", 5, |psi| [800.0 * psi.cos(), 0.0]);
    write_parquet(&dir.path().join("011.parquet"), &trial);

    let output = one_plane_cli(dir.path(), "11", &["--match-rpm"]);
    assert!(!output.status.success());
    let stderr = String::from_utf8(output.stderr).unwrap();
    assert!(stderr.contains("запись 011.parquet"), "{stderr}");
    assert!(stderr.contains("нет стационарного участка"), "{stderr}");
    assert!(stderr.contains("±1.0 % от 1500.0 об/мин"), "{stderr}");
    assert!(
        stderr.contains("ближайшее стационарное плато 3000.0 об/мин (+100.00 %)"),
        "{stderr}"
    );
    let stdout = String::from_utf8(output.stdout).unwrap();
    assert!(!stdout.contains("Корректирующий груз"));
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
