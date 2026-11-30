//! Балансировка по записям виброметра. Углы грузов отсчитываются
//! от метки оборота против вращения.

use std::collections::HashSet;
use std::fmt;
use std::path::{
    Path,
    PathBuf,
};
use std::str::FromStr;

use anyhow::Context as _;
use clap::{
    Args,
    Parser,
    Subcommand,
};
use vibro_analysis::balance::influence::{
    InfluenceCoefficient,
    InfluenceMatrix,
    TrialWeight,
};
use vibro_receiver::balancing::report::CALIBRATION_LABELS;
use vibro_receiver::balancing::session::{
    Acquisition,
    ControlIndex,
    Mode,
    OnePlaneCalibration,
    OnePlaneSession,
    RunRef,
    RunRefs,
    SavedHistory,
    SessionFile,
    SessionName,
    TwoPlaneCalibration,
    TwoPlaneSession,
    check_distinct,
    installed_weights,
    overlapping_run_windows,
};
use vibro_receiver::balancing::uncertainty::{
    AdjacentControlComparison,
    AmplitudeComparison,
    IqVectorDifference,
    ResidualComparison,
    RunIqIntervals,
};
use vibro_receiver::balancing::{
    MAX_BALANCE_RPM_CHANGE,
    ResidualPrediction,
    TwoPlaneBalance,
    TwoPlaneControl,
    TwoPlaneMeasurements,
    balance_1plane,
    relative_rpm_change,
    report,
    whole_recording,
};
use vibro_receiver::order_tracking::Channel;
use vibro_receiver::recording_file::{
    Selection,
    try_load_recording,
};
use vibro_receiver::run_estimate::{
    RunLimits,
    RunMeasurement,
    SteadyWindow,
    find_steady_windows,
    measure_recording,
};
use vibro_types::{
    AngleDeg,
    Rpm,
};

#[path = "cli/channel.rs"]
mod channel;
use channel::ChannelArg;

#[derive(Parser)]
#[command(
    name = "balance",
    about = "Балансировка по записям. Углы грузов — от метки против вращения.",
    long_about = "Балансировка по записям. Углы грузов — от метки против вращения. Для записей, заданных по номеру, вектор 1× считается по выделению из Parquet, без выделения используется вся запись. При повторе сеанса используются закреплённые в нём окна.",
    subcommand_negates_reqs = true,
    args_conflicts_with_subcommands = true
)]
struct Cli {
    /// Директория с записями.
    #[arg(long, global = true, default_value = "recordings")]
    dir: PathBuf,

    #[command(flatten)]
    one_plane: OnePlaneArgs,

    #[command(subcommand)]
    command: Option<Command>,
}

#[derive(Args)]
struct OnePlaneArgs {
    /// Номер записи начального пуска (например, 12 → 012.parquet).
    #[arg(required = true)]
    initial: Option<u32>,

    /// Номер записи пуска с пробным грузом.
    #[arg(required = true)]
    with_trial: Option<u32>,

    /// Номер записи контрольного пуска с установленной коррекцией.
    #[arg(long)]
    control: Option<u32>,

    /// Масса в граммах и угол в градусах груза в контрольном пуске.
    /// Для нескольких грузов повторите параметр. Радиус установки тот же, что у пробного груза.
    #[arg(long, value_name = "МАССА,УГОЛ", value_parser = installed_weight, requires = "control")]
    installed: Vec<TrialWeight>,

    /// Масса пробного груза, г.
    #[arg(long, required = true)]
    trial_mass: Option<f64>,

    /// Угол пробного груза от метки против вращения, градусы.
    #[arg(long, required = true, allow_negative_numbers = true)]
    trial_angle: Option<f64>,

    /// Канал АЦП.
    #[arg(long, value_enum, default_value_t = ChannelArg::Ch0)]
    channel: ChannelArg,

    /// Без сохранённых выделений подобрать окна пробного и контрольного пусков по начальным оборотам.
    #[arg(long)]
    match_rpm: bool,

    /// Показать варианты автоподбора по оборотам и отметить использованное окно.
    #[arg(long, requires = "match_rpm")]
    list_windows: bool,
}

#[derive(Subcommand)]
enum Command {
    /// Две плоскости по трём пускам. Для каждого пуска укажите N (опоры на ch0/ch1)
    /// или N,M (записи опор 1 и 2 одним каналом при неизменном грузе и метке).
    TwoPlane(TwoPlaneArgs),
    /// Повторить расчёт по закреплённым окнам и выбранному контрольному пуску сохранённого сеанса.
    ReplayOnePlane(ReplayArgs),
    /// Повторить двухплоскостной расчёт по закреплённым окнам и выбранному контрольному пуску.
    ReplayTwoPlane(ReplayArgs),
}

#[derive(Args)]
struct ReplayArgs {
    /// Имя сеанса из панели балансировки.
    #[arg(value_name = "ИМЯ")]
    name:            String,
    /// Показать сохранённые контрольные пуски и сравнить соседние по каждой опоре.
    #[arg(long)]
    history:         bool,
    /// Вывести копируемый отчёт панели по выбору контрольного пуска из JSON.
    #[arg(long, conflicts_with = "history")]
    operator_report: bool,
}

#[derive(Args)]
struct TwoPlaneArgs {
    /// Начальный пуск без пробных грузов.
    initial:      RunNumbers,
    /// Пуск с пробным грузом в плоскости 1.
    trial1:       RunNumbers,
    /// Пуск с пробным грузом в плоскости 2 после снятия первого груза.
    trial2:       RunNumbers,
    /// Контрольный пуск с установленной коррекцией.
    #[arg(long)]
    control:      Option<RunNumbers>,
    /// Масса в граммах и угол в градусах установленного груза в плоскости 1.
    /// Для нескольких грузов повторите параметр. Радиус установки тот же, что у пробного груза.
    #[arg(long, value_name = "МАССА,УГОЛ", value_parser = installed_weight, requires = "control")]
    installed1:   Vec<TrialWeight>,
    /// Масса в граммах и угол в градусах установленного груза в плоскости 2.
    /// Для нескольких грузов повторите параметр. Радиус установки тот же, что у пробного груза.
    #[arg(long, value_name = "МАССА,УГОЛ", value_parser = installed_weight, requires = "control")]
    installed2:   Vec<TrialWeight>,
    /// Масса пробного груза в плоскости 1, г.
    #[arg(long)]
    trial1_mass:  f64,
    /// Угол пробного груза в плоскости 1, градусы.
    #[arg(long, allow_negative_numbers = true)]
    trial1_angle: f64,
    /// Масса пробного груза в плоскости 2, г.
    #[arg(long)]
    trial2_mass:  f64,
    /// Угол пробного груза в плоскости 2, градусы.
    #[arg(long, allow_negative_numbers = true)]
    trial2_angle: f64,
    /// Канал при перестановке датчика, по умолчанию ch0.
    #[arg(long, value_enum)]
    channel:      Option<ChannelArg>,
    /// Без сохранённых выделений подобрать окна пробных и контрольного пусков по начальным оборотам опоры 1.
    #[arg(long)]
    match_rpm:    bool,
    /// Показать варианты автоподбора по оборотам и отметить использованное окно.
    #[arg(long, requires = "match_rpm")]
    list_windows: bool,
}

#[derive(Clone, Copy)]
enum RunNumbers {
    Together(u32),
    Separate([u32; 2]),
}

impl FromStr for RunNumbers {
    type Err = std::num::ParseIntError;

    fn from_str(arg: &str) -> Result<Self, Self::Err> {
        match arg.split_once(',') {
            Some((first, second)) => Ok(Self::Separate([first.parse()?, second.parse()?])),
            None => Ok(Self::Together(arg.parse()?)),
        }
    }
}

impl RunNumbers {
    fn as_slice(&self) -> &[u32] {
        match self {
            Self::Together(number) => std::slice::from_ref(number),
            Self::Separate(numbers) => numbers,
        }
    }

    fn measure(
        self,
        dir: &Path,
        channel: Channel,
        rpm_match: Option<RpmMatch>,
    ) -> anyhow::Result<[RunMeasurement; 2]> {
        match self {
            Self::Together(num) => {
                let (runs, source) = read_run(dir, num, [Channel::Ch0, Channel::Ch1], rpm_match)?;
                print_run(num, " · опора 1/ch0", 1, &source.window, runs[0]);
                print_run(num, " · опора 2/ch1", 2, &source.window, runs[1]);
                Ok(runs)
            }
            Self::Separate([first, second]) => {
                let (first, _) = measure(dir, first, channel, rpm_match, " · опора 1", 1)?;
                let (second, _) = measure(dir, second, channel, rpm_match, " · опора 2", 2)?;
                Ok([first, second])
            }
        }
    }
}

#[derive(Clone, Copy)]
struct RpmMatch {
    reference:    Rpm,
    list_windows: bool,
}

fn read_run<const N: usize>(
    dir: &Path,
    num: u32,
    channels: [Channel; N],
    rpm_match: Option<RpmMatch>,
) -> anyhow::Result<([RunMeasurement; N], RunRef)> {
    let path = dir.join(format!("{num:03}.parquet"));
    let rec = try_load_recording(&path, None)?;
    anyhow::ensure!(!rec.samples.is_empty(), "в {} нет сэмплов", path.display());
    let limits = RunLimits::default();
    let measured = if let (None, Some(search)) = (&rec.selection, rpm_match) {
        let limits = limits.with_reference_rpm(search.reference);
        find_steady_windows(&rec, limits).map(|windows| {
            let used = SteadyWindow::best_rpm_match(&windows, search.reference, &channels)
                .expect("поиск вернул хотя бы одно окно");
            if search.list_windows {
                print_matched_windows(num, &windows, used, &channels, search.reference);
            }
            (
                channels.map(|channel| *used.measurement(channel)),
                used.bounds.clone(),
            )
        })
    } else {
        let window = rec.selection.clone().unwrap_or_else(|| whole_recording(&rec));
        measure_recording(&rec, Some(&window), limits, channels).map(|(runs, _)| (runs, window))
    };
    let (runs, window) = measured.with_context(|| format!("запись {num:03}.parquet"))?;
    if let (None, Some(search), Some(run)) = (&rec.selection, rpm_match, runs.first())
        && let Some(warning) = run.rpm_range_warning(search.reference)
    {
        println!(
            "ВНИМАНИЕ · {num:03} · окно {:.3}–{:.3} с · {warning}",
            window.t_from, window.t_to
        );
    }
    let source = RunRef {
        filename: rec.filename,
        window,
    };
    Ok((runs, source))
}

fn print_matched_windows(
    num: u32,
    windows: &[SteadyWindow],
    used: &SteadyWindow,
    channels: &[Channel],
    reference: Rpm,
) {
    for window in windows {
        // Обороты общие для обоих каналов окна.
        let speed = window.measurement(Channel::Ch0);
        let change = relative_rpm_change(reference, speed.rpm) * 100.0;
        let mark = if std::ptr::eq(window, used) {
            " · использовано"
        } else {
            ""
        };
        print!(
            "{num:03} · подходящее окно {:.3}–{:.3} с · от начальных оборотов {change:+.2} %{mark}",
            window.bounds.t_from, window.bounds.t_to
        );
        if let Some(warning) = speed.rpm_range_warning(reference) {
            print!(" · {warning}");
        }
        println!();
        for &channel in channels {
            let label = match channel {
                Channel::Ch0 => "ch0",
                Channel::Ch1 => "ch1",
            };
            let run = window.measurement(channel);
            print!(
                "  {label} · {run} · разброс IQ {:.2} LSB при PGA 1 · {}",
                run.iq_std,
                run.saturated_revolutions_report()
            );
            if let Some(warning) = run.saturation_warning() {
                print!(" · {warning}");
            }
            println!();
        }
    }
}

fn measure(
    dir: &Path,
    num: u32,
    channel: Channel,
    rpm_match: Option<RpmMatch>,
    label_suffix: &str,
    support: u8,
) -> anyhow::Result<(RunMeasurement, RunRef)> {
    let ([run], source) = read_run(dir, num, [channel], rpm_match)?;
    print_run(num, label_suffix, support, &source.window, run);
    Ok((run, source))
}

fn print_run_overlaps<'a>(assignments: impl IntoIterator<Item = (&'a str, &'a RunRef, Channel)>) {
    for warning in overlapping_run_windows(assignments) {
        eprintln!("ВНИМАНИЕ · {warning}");
    }
}

fn print_run(num: u32, label_suffix: &str, support: u8, window: &Selection, run: RunMeasurement) {
    let label = format_args!("{num:03}{label_suffix}");
    let intervals = RunIqIntervals::from_measurement(&run);
    println!(
        "{label} · окно {:.2}–{:.2} с · {run} · {} · {} · {} · {} · {intervals}",
        window.t_from,
        window.t_to,
        run.capture_report_with_intervals(),
        run.evaluated_window_report(),
        run.partial_edges,
        run.saturated_revolutions_report(),
    );
    print_run_warnings(
        label,
        format_args!("{num:03}.parquet"),
        usize::from(support),
        window,
        run,
    );
}

fn print_run_warnings(
    label: fmt::Arguments<'_>,
    filename: fmt::Arguments<'_>,
    support: usize,
    window: &Selection,
    run: RunMeasurement,
) {
    if let Some(warning) = run.iq_warning() {
        println!("{label} · {warning}");
    }
    if let Some(warning) = run.saturation_warning() {
        println!(
            "ВНИМАНИЕ · {filename} · опора {support} · окно {:.3}–{:.3} с · {warning}",
            window.t_from, window.t_to
        );
    }
}

fn print_trial_response(label: fmt::Arguments<'_>, initial: &RunMeasurement, trial: &RunMeasurement) {
    let response = IqVectorDifference::between(initial, trial);
    let verdict = if response.is_distinguishable() {
        "различим"
    } else {
        "ВНИМАНИЕ: отклик неразличим на фоне разброса IQ"
    };
    println!(
        "{label} · отклик 1× {:.2} LSB · сумма радиусов IQ {:.2} LSB (при PGA 1) · {verdict}",
        response.magnitude, response.spread,
    );
}

fn main() -> anyhow::Result<()> {
    let cli = Cli::parse();
    match cli.command {
        Some(Command::TwoPlane(args)) => two_plane(&cli.dir, args),
        Some(Command::ReplayOnePlane(args)) => replay(&cli.dir, args, Mode::OnePlane),
        Some(Command::ReplayTwoPlane(args)) => replay(&cli.dir, args, Mode::TwoPlanes),
        None => one_plane(&cli.dir, cli.one_plane),
    }
}

fn replay(dir: &Path, args: ReplayArgs, mode: Mode) -> anyhow::Result<()> {
    let file = SessionFile::Named(SessionName::parse(&args.name)?);
    if args.operator_report {
        print!("{}", report::replay(dir, &file, mode)?);
        return Ok(());
    }
    match mode {
        Mode::OnePlane => replay_one_plane(dir, &args.name, file, args.history),
        Mode::TwoPlanes => replay_two_plane(dir, &args.name, file, args.history),
    }
}

fn trial_weight(mass: f64, angle: f64) -> anyhow::Result<TrialWeight> {
    weight(mass, angle, "пробного груза")
}

fn installed_weight(arg: &str) -> anyhow::Result<TrialWeight> {
    let (mass, angle) = arg
        .split_once(',')
        .context("ожидается груз в формате МАССА,УГОЛ")?;
    weight(
        mass.parse()
            .context("масса установленного груза должна быть числом")?,
        angle
            .parse()
            .context("угол установленного груза должен быть числом")?,
        "установленного груза",
    )
}

fn weight(mass: f64, angle: f64, role: &str) -> anyhow::Result<TrialWeight> {
    anyhow::ensure!(
        mass.is_finite() && mass > 0.0,
        "масса {role} должна быть конечной и больше нуля"
    );
    anyhow::ensure!(angle.is_finite(), "угол {role} должен быть конечным");
    Ok(TrialWeight::new(mass, AngleDeg::new(angle).to_radians()))
}

fn print_control_prediction(
    support: fmt::Arguments<'_>,
    prediction: ResidualPrediction,
    measured: &RunMeasurement,
) {
    let expected = prediction.vector;
    let phase = if expected.amplitude > 1e-10 {
        format!("фаза {:.1}°", expected.phase_deg().rem_euclid(360.0))
    } else {
        "фаза неопределённа".into()
    };
    println!(
        "Ожидаемый 1× · {support}{:.2} LSB при PGA 1 · {phase}",
        expected.amplitude
    );
    let comparison = ResidualComparison::between(measured, prediction);
    println!(
        "Расхождение 1× · {support}{:.2} LSB при PGA 1 · разброс IQ {:.2} LSB при PGA 1 · {}",
        comparison.difference,
        comparison.spread,
        comparison.verdict(),
    );
    println!("{}", comparison.spread_sources_report(support));
    println!(
        "Фазы остатка 1× · {support}прогноз → измерение · {}",
        comparison.phase,
    );
}

fn one_plane(dir: &Path, args: OnePlaneArgs) -> anyhow::Result<()> {
    let initial = args.initial.expect("начальный пуск обязателен");
    let with_trial = args.with_trial.expect("пробный пуск обязателен");
    let trial = trial_weight(
        args.trial_mass.expect("масса обязательна"),
        args.trial_angle.expect("угол обязателен"),
    )?;
    let channel = args.channel.into();
    let (initial, initial_source) = measure(dir, initial, channel, None, "", 1)?;
    let rpm_match = args.match_rpm.then_some(RpmMatch {
        reference:    initial.rpm,
        list_windows: args.list_windows,
    });
    let (with_trial, trial_source) = measure(dir, with_trial, channel, rpm_match, "", 1)?;
    print_trial_response(format_args!("Пробный пуск · опора 1"), &initial, &with_trial);
    let control = args
        .control
        .map(|num| measure(dir, num, channel, rpm_match, " · контрольный пуск", 1))
        .transpose()?;
    let assignments = [("Начальный", &initial_source), ("Пробный", &trial_source)]
        .into_iter()
        .chain(control.as_ref().map(|(_, source)| ("Контрольный", source)));
    print_run_overlaps(assignments.map(|(role, run)| (role, run, channel)));
    let result = balance_1plane(&initial, &with_trial, trial)?;
    let installed = (!args.installed.is_empty()).then_some(args.installed.as_slice());
    let calibration = OnePlaneCalibration {
        initial,
        with_trial,
        trial,
        balance: result,
    };
    print_one_plane_calibration(&calibration);
    if let Some((control, _)) = control {
        print_one_plane_control(&calibration, &control, installed)?;
    }
    Ok(())
}

fn replay_controls<'a, R, L>(
    history: &'a SavedHistory<R, L>,
    legacy: Option<&'a R>,
    show_history: bool,
) -> anyhow::Result<impl Iterator<Item = (String, &'a R, Option<&'a L>)>> {
    let selected = if show_history {
        None
    } else {
        history.selected_entry()?
    };
    let legacy = legacy.filter(|_| !show_history && selected.is_none());
    let all_entries = show_history.then(|| history.indexed_entries());
    let saved = all_entries
        .into_iter()
        .flatten()
        .chain(selected)
        .map(|(index, entry)| {
            let label = format!("Контрольный пуск {}", index.0 + 1);
            (label, &entry.runs, Some(&entry.installed))
        });
    Ok(saved.chain(legacy.map(|run| (String::from("Контрольный пуск"), run, None))))
}

fn replay_one_plane(dir: &Path, name: &str, file: SessionFile, show_history: bool) -> anyhow::Result<()> {
    let OnePlaneSession {
        setup,
        influence,
        history,
        ..
    } = file.read(dir, Mode::OnePlane)?;
    check_distinct(setup.runs().chain(history.runs()))?;
    let controls = replay_controls(&history, setup.control.as_ref(), show_history)?;
    let influence = InfluenceCoefficient::from_components(influence)?;
    let measure = |run: &RunRef| run.measure_parquet(dir, setup.channel);
    let calibration = setup.calibrate(Some(influence), measure)?;

    let controls = controls
        .map(|(label, run, loads)| {
            let installed = loads
                .map(|[loads]| installed_weights(loads))
                .transpose()
                .context("Установленный груз")
                .with_context(|| label.clone())?;
            let measurement = measure(run).with_context(|| label.clone())?;
            Ok((label, run, measurement, installed))
        })
        .collect::<anyhow::Result<Vec<_>>>()?;

    let assignments = [("Начальный", &setup.initial), ("Пробный", &setup.with_trial)]
        .into_iter()
        .chain(controls.iter().map(|(role, run, _, _)| (role.as_str(), *run)));
    print_run_overlaps(assignments.map(|(role, run)| (role, run, setup.channel)));

    println!("Одноплоскостной сеанс · {name}");
    println!("Коэффициент влияния сверён по закреплённым окнам");
    print_saved_one_plane_run(
        "Начальный пуск",
        &setup.initial,
        setup.channel,
        &calibration.initial,
    );
    print_saved_one_plane_run(
        "Пробный пуск",
        &setup.with_trial,
        setup.channel,
        &calibration.with_trial,
    );
    print_trial_response(
        format_args!("Пробный пуск · опора 1"),
        &calibration.initial,
        &calibration.with_trial,
    );
    if !show_history && let Some((label, run, measurement, _)) = controls.first() {
        print_saved_one_plane_run(label, run, setup.channel, measurement);
    }
    print_one_plane_calibration(&calibration);
    if show_history && controls.is_empty() {
        println!("В истории нет сохранённых контрольных пусков");
    }
    for (index, (label, run, measurement, installed)) in controls.iter().enumerate() {
        if show_history {
            println!();
            print_saved_one_plane_run(label, run, setup.channel, measurement);
            if index > 0 {
                let (_, _, before, _) = &controls[index - 1];
                print_adjacent_control_comparisons(
                    ControlIndex(index),
                    std::array::from_ref(before),
                    std::array::from_ref(measurement),
                );
            }
        }
        print_one_plane_control(&calibration, measurement, installed.as_deref())
            .with_context(|| label.clone())?;
    }
    Ok(())
}

fn print_saved_one_plane_run(role: &str, source: &RunRef, channel: Channel, run: &RunMeasurement) {
    let intervals = RunIqIntervals::from_measurement(run);
    println!(
        "{role} · {} · {run} · {} · {} · {} · {} · {intervals}",
        source.source_label(channel),
        run.capture_report_with_intervals(),
        run.evaluated_window_report(),
        run.partial_edges,
        run.saturated_revolutions_report(),
    );
}

fn print_adjacent_control_comparisons<const N: usize>(
    index: ControlIndex,
    previous: &[RunMeasurement; N],
    current: &[RunMeasurement; N],
) {
    let pair = format!("пуск {} → {}", index.0, index.0 + 1);
    for (support, (before, after)) in previous.iter().zip(current).enumerate() {
        let support = if N > 1 {
            format!("опора {} · ", support + 1)
        } else {
            String::new()
        };
        let comparison = AdjacentControlComparison::between(before, after);
        let rpm = comparison.rpm_report();
        if let Some(iq) = comparison.iq() {
            println!("Сравнение 1× · {pair} · {support}{} · {rpm}", iq.amplitude);
            println!("Сравнение фаз 1× · {pair} · {support}{}", iq.phase);
        } else {
            println!("Сравнение 1× · {pair} · {support}пуски несопоставимы · {rpm}");
        }
    }
}

fn print_one_plane_calibration(calibration: &OnePlaneCalibration) {
    let result = &calibration.balance;
    println!(
        "Отклик на пробный груз: {:.0} % начальной вибрации — {}",
        result.trial_ratio * 100.0,
        result.trial_quality
    );
    if result.rpm_change.abs() > MAX_BALANCE_RPM_CHANGE {
        println!(
            "ВНИМАНИЕ: обороты пусков различаются на {:.1} %, коэффициент влияния неточен",
            result.rpm_change * 100.0
        );
    }
    println!(
        "Корректирующий груз: {} (пробный груз снять, угол от метки против вращения)",
        result.correction
    );
    println!("{}", result.uncertainty);
}

fn print_one_plane_control(
    calibration: &OnePlaneCalibration,
    control: &RunMeasurement,
    installed: Option<&[TrialWeight]>,
) -> anyhow::Result<()> {
    let OnePlaneCalibration {
        initial,
        with_trial,
        trial,
        balance,
    } = calibration;
    let change = relative_rpm_change(initial.rpm, control.rpm);
    if change.abs() > MAX_BALANCE_RPM_CHANGE {
        println!(
            "ВНИМАНИЕ: обороты контрольного пуска отличаются от начальных на {:+.1} %, докоррекция неточна",
            change * 100.0
        );
    }
    let amplitude = control.vector.amplitude;
    let initial_amplitude = initial.vector.amplitude;
    let ratio = if initial_amplitude > 1e-10 {
        format!(
            "{:.2} % начальной амплитуды",
            100.0 * amplitude / initial_amplitude
        )
    } else {
        "начальная амплитуда ≈ 0".into()
    };
    println!("Измеренный остаток 1× · {amplitude:.2} LSB при PGA 1 · {ratio}");
    if let Some(installed) = installed {
        let expected = balance
            .predict_control(initial, with_trial, *trial, installed)
            .context("Прогноз контрольного пуска")?;
        print_control_prediction(format_args!(""), expected.residual, control);
        println!("{}", report::one_plane_prediction_spread_line(expected));
    }
    let comparison = AmplitudeComparison::between(initial, control);
    println!("Изменение 1× · {comparison}");
    let (trim, uncertainty) = balance.trim(initial, with_trial, control, *trial)?;
    println!("Докоррекция · {trim}° (добавить к установленному грузу, угол от метки против вращения)");
    println!("{uncertainty}");
    Ok(())
}

fn two_plane(dir: &Path, args: TwoPlaneArgs) -> anyhow::Result<()> {
    let runs = [args.initial, args.trial1, args.trial2]
        .into_iter()
        .chain(args.control);
    let mut numbers = HashSet::new();
    for run in runs {
        anyhow::ensure!(
            run.as_slice().len() == args.initial.as_slice().len(),
            "укажите для всех пусков либо по одной записи с ch0/ch1, либо по паре записей опор"
        );
        for &number in run.as_slice() {
            anyhow::ensure!(
                numbers.insert(number),
                "запись {number:03} назначена несколько раз"
            );
        }
    }
    anyhow::ensure!(
        args.channel.is_none() || matches!(args.initial, RunNumbers::Separate(_)),
        "--channel применяется только для пар записей с перестановкой датчика"
    );
    let weights = [
        trial_weight(args.trial1_mass, args.trial1_angle)?,
        trial_weight(args.trial2_mass, args.trial2_angle)?,
    ];
    let channel = args.channel.unwrap_or(ChannelArg::Ch0).into();
    let initial = args.initial.measure(dir, channel, None)?;
    let rpm_match = args.match_rpm.then_some(RpmMatch {
        reference:    initial[0].rpm,
        list_windows: args.list_windows,
    });
    let trials = [
        args.trial1.measure(dir, channel, rpm_match)?,
        args.trial2.measure(dir, channel, rpm_match)?,
    ];
    print_two_plane_trial_responses(&initial, &trials);
    let runs = TwoPlaneMeasurements {
        initial,
        trials,
        control: args
            .control
            .map(|run| run.measure(dir, channel, rpm_match))
            .transpose()?,
    };
    if let Some(warning) = runs.rpm_warning() {
        eprintln!("ВНИМАНИЕ. {warning}");
    }
    let balance = runs.balance(weights, None)?;
    let installed = [args.installed1.as_slice(), args.installed2.as_slice()];
    let installed = (!installed.iter().all(|loads| loads.is_empty())).then_some(installed);
    print_two_plane_calibration(&balance);
    if let Some(control) = &balance.control {
        print_two_plane_control(&runs, weights, balance.influence, control, installed)?;
    }
    Ok(())
}

fn replay_two_plane(dir: &Path, name: &str, file: SessionFile, show_history: bool) -> anyhow::Result<()> {
    let TwoPlaneSession {
        setup,
        influence,
        history,
        ..
    } = file.read(dir, Mode::TwoPlanes)?;
    check_distinct(setup.references().chain(history.runs().flat_map(RunRefs::refs)))?;
    let controls = replay_controls(&history, setup.control.as_ref(), show_history)?;
    let influence = InfluenceMatrix::from_components(influence)?;
    let recording = |run: &RunRef| run.recording_parquet(dir);
    let TwoPlaneCalibration {
        mut measurements,
        weights,
        balance,
    } = setup.calibrate(Some(influence), recording)?;

    let controls = controls
        .map(|(label, run, loads)| {
            let installed = loads
                .map(|[first, second]| -> anyhow::Result<_> {
                    Ok([
                        installed_weights(first).context("Установленный груз в плоскости 1")?,
                        installed_weights(second).context("Установленный груз в плоскости 2")?,
                    ])
                })
                .transpose()
                .with_context(|| label.clone())?;
            let values = run
                .measure(setup.acquisition, recording)
                .with_context(|| label.clone())?;
            let control = measurements
                .trim(values, weights, influence)
                .with_context(|| label.clone())?;
            Ok((label, run, control, installed))
        })
        .collect::<anyhow::Result<Vec<_>>>()?;

    let assignments = CALIBRATION_LABELS
        .into_iter()
        .zip(&setup.calibration)
        .chain(controls.iter().map(|(role, run, _, _)| (role.as_str(), *run)));
    print_run_overlaps(assignments.flat_map(|(role, run)| run.assignments(role, setup.acquisition)));

    println!("Двухплоскостной сеанс · {name}");
    println!("Четыре коэффициента матрицы влияния сверены по закреплённым окнам");
    let [initial, trial1, trial2] = &setup.calibration;
    for (label, run, values) in [
        ("Начальный пуск", initial, measurements.initial),
        ("Пробный пуск 1", trial1, measurements.trials[0]),
        ("Пробный пуск 2", trial2, measurements.trials[1]),
    ] {
        print_saved_two_plane_run(label, run, setup.acquisition, values);
    }
    print_two_plane_trial_responses(&measurements.initial, &measurements.trials);
    if !show_history && let Some((label, run, control, _)) = controls.first() {
        print_saved_two_plane_run(label, run, setup.acquisition, control.runs);
        measurements.control = Some(control.runs);
    }
    if let Some(warning) = measurements.rpm_warning() {
        eprintln!("ВНИМАНИЕ. {warning}");
    }
    print_two_plane_calibration(&balance);
    if show_history && controls.is_empty() {
        println!("В истории нет сохранённых контрольных пусков");
    }
    for (index, (label, run, control, installed)) in controls.iter().enumerate() {
        if show_history {
            println!();
            print_saved_two_plane_run(label, run, setup.acquisition, control.runs);
            if index > 0 {
                let (_, _, before, _) = &controls[index - 1];
                print_adjacent_control_comparisons(ControlIndex(index), &before.runs, &control.runs);
            }
            measurements.control = Some(control.runs);
            if let Some(warning) = measurements.rpm_warning() {
                eprintln!("ВНИМАНИЕ · {label} · {warning}");
            }
        }
        print_two_plane_control(
            &measurements,
            weights,
            influence,
            control,
            installed
                .as_ref()
                .map(|loads| loads.each_ref().map(Vec::as_slice)),
        )
        .with_context(|| label.clone())?;
    }
    Ok(())
}

fn print_saved_two_plane_run(
    role: &str,
    run: &RunRefs,
    acquisition: Acquisition,
    measurements: [RunMeasurement; 2],
) {
    for (i, ((source, channel), measurement)) in
        run.sources(acquisition).into_iter().zip(measurements).enumerate()
    {
        let support = i + 1;
        let label = format!("{role} · опора {support} · {}", source.source_label(channel));
        let intervals = RunIqIntervals::from_measurement(&measurement);
        println!(
            "{label} · {measurement} · {} · {} · {} · {} · {intervals}",
            measurement.capture_report_with_intervals(),
            measurement.evaluated_window_report(),
            measurement.partial_edges,
            measurement.saturated_revolutions_report(),
        );
        print_run_warnings(
            format_args!("{label}"),
            format_args!("{}", source.filename),
            support,
            &source.window,
            measurement,
        );
    }
}

fn print_two_plane_trial_responses(initial: &[RunMeasurement; 2], trials: &[[RunMeasurement; 2]; 2]) {
    for (plane, trial) in trials.iter().enumerate() {
        for (support, (initial, trial)) in initial.iter().zip(trial).enumerate() {
            print_trial_response(
                format_args!("Пробный пуск {} · опора {}", plane + 1, support + 1),
                initial,
                trial,
            );
        }
    }
}

fn print_two_plane_calibration(balance: &TwoPlaneBalance) {
    let diag = balance.diagnostics;
    println!(
        "Обусловленность матрицы κ_F = {:.2} · {}",
        diag.condition_number, diag.quality
    );
    if let Some(warning) = diag.matrix_warning() {
        eprintln!("ВНИМАНИЕ. {warning}");
    }
    for (i, ratios) in diag.trial_ratios().into_iter().enumerate() {
        let [first, second] = ratios.map(|ratio| {
            if ratio.is_finite() {
                format!("{:.0} %", ratio * 100.0)
            } else {
                "начальная амплитуда ≈ 0".into()
            }
        });
        println!("Отклик груза {} · опора 1 {first}, опора 2 {second}", i + 1);
    }
    println!("Снимите пробный груз. Углы отсчитываются от метки против вращения.");
    for (i, correction) in balance.correction.into_iter().enumerate() {
        println!("Корректирующий груз в плоскости {} · {correction}°", i + 1);
        println!("{}", balance.uncertainty[i]);
    }
}

fn print_two_plane_control(
    runs: &TwoPlaneMeasurements,
    weights: [TrialWeight; 2],
    influence: InfluenceMatrix,
    control: &TwoPlaneControl,
    installed: Option<[&[TrialWeight]; 2]>,
) -> anyhow::Result<()> {
    let prediction = installed
        .map(|loads| runs.predict_control(weights, influence, loads))
        .transpose()
        .context("Прогноз контрольного пуска")?;
    for (i, ratio) in control.residual_ratios.into_iter().enumerate() {
        if let Some(ratio) = ratio {
            println!(
                "Остаток на опоре {} · {:.2} % начальной амплитуды",
                i + 1,
                ratio * 100.0
            );
        }
        if let Some(expected) = prediction {
            print_control_prediction(
                format_args!("опора {} · ", i + 1),
                expected[i].residual,
                &control.runs[i],
            );
        }
        let comparison = AmplitudeComparison::between(&runs.initial[i], &control.runs[i]);
        println!("Изменение 1× · опора {} · {comparison}", i + 1);
    }
    for (i, trim) in control.trim.into_iter().enumerate() {
        println!("Докоррекция в плоскости {} · {trim}°", i + 1);
        println!("{}", control.uncertainty[i]);
    }
    Ok(())
}
