//! CLI для анализа 1× и просмотра целостности Parquet-записей виброметра.
use std::fmt;
use std::io::{
    self,
    Write,
};
use std::path::{
    Path,
    PathBuf,
};
use std::process::ExitCode;

use anyhow::Context as _;
use clap::{
    Parser,
    ValueEnum,
};
use vibro_receiver::balancing::uncertainty::RunIqIntervals;
use vibro_receiver::order_tracking::Channel;
#[cfg(test)]
use vibro_receiver::recording_file;
use vibro_receiver::recording_file::{
    Recording,
    SYSTIMER_HZ,
    Selection,
    try_load_recording,
};
use vibro_receiver::run_estimate::capture::verified_capture_ranges;
use vibro_receiver::run_estimate::{
    MAX_RPM_CV,
    MIN_REVOLUTIONS,
    RejectedSegment,
    RunError,
    RunLimits,
    RunMeasurement,
    RunRevolution,
    SteadyWindow,
    find_steady_windows_with_diagnostics,
    measure_recording,
    measure_recording_with_revolutions,
};
use vibro_types::SampleRateHz;

#[path = "cli/capture.rs"]
mod capture;
#[path = "cli/channel.rs"]
mod channel;
use channel::ChannelArg;

#[cfg(test)]
#[allow(dead_code)]
#[path = "../../tests/support/steady_rig.rs"]
mod steady_rig;

// --------------------------------------------------------------------------- //
// CLI

#[derive(Parser)]
#[command(
    name = "analyze-phase",
    about = "Анализ 1× в сохранённом выделении или на стационарном участке и сводка целостности Parquet"
)]
struct Cli {
    /// Номера записей (например: 91 92 93 94). Без аргументов — все файлы.
    nums: Vec<u32>,

    /// Директория с записями
    #[arg(long, default_value = "recordings")]
    dir: PathBuf,

    /// Порог CV оборотов (доля, напр. 0.01 = 1%)
    #[arg(long, default_value_t = MAX_RPM_CV)]
    cv: f64,

    /// Минимальное число оборотов в стационарном участке
    #[arg(long, default_value_t = MIN_REVOLUTIONS)]
    min_revs: usize,

    /// Канал для оценки 1× и проверки насыщения.
    #[arg(long, value_enum, default_value_t = ChannelArg::Ch0)]
    channel: ChannelArg,

    /// Показать окна по всей записи, кандидата автовыбора и причины отказа по участкам.
    #[arg(long)]
    list_windows: bool,

    /// Показать 1× каждого полного оборота, расстояние до среднего IQ,
    /// долю амплитуды после усреднения, сравнение IQ, скорости и CV по половинам окна,
    /// чувствительность среднего IQ к краям окна, скачок числа сэмплов IQ, число оборотов вне допуска скорости
    /// и самую длинную последовательность оборотов с насыщением.
    #[arg(long, conflicts_with = "list_windows")]
    list_revolutions: bool,

    /// Показать целостность всей записи, события журнала и пропуски кадров без оценки 1×.
    #[arg(long, conflicts_with_all = ["list_windows", "list_revolutions"])]
    capture_summary: bool,

    /// Задать окно одной записи по абсолютным тикам, включая оба края.
    #[arg(
        long,
        value_name = "ОТ,ДО",
        value_parser = parse_window_ticks,
        requires = "nums",
        conflicts_with = "list_windows"
    )]
    window_ticks: Option<TickWindow>,
}

impl Cli {
    fn mode(&self) -> AnalysisMode {
        if self.list_windows {
            AnalysisMode::ListWindows
        } else if self.list_revolutions {
            AnalysisMode::ListRevolutions
        } else {
            AnalysisMode::Measure
        }
    }
}

#[derive(Clone, Copy)]
struct TickWindow {
    from: u64,
    to:   u64,
}

fn parse_window_ticks(arg: &str) -> anyhow::Result<TickWindow> {
    let (from, to) = arg
        .split_once(',')
        .context("ожидаются два тика в формате ОТ,ДО")?;
    let from = from
        .parse()
        .context("начальный тик должен быть целым неотрицательным числом")?;
    let to = to
        .parse()
        .context("конечный тик должен быть целым неотрицательным числом")?;
    anyhow::ensure!(from <= to, "начальный тик должен быть не больше конечного");
    Ok(TickWindow { from, to })
}

impl TickWindow {
    fn selection(self, rec: &Recording) -> anyhow::Result<Selection> {
        let capture = rec.capture.as_ref().context("в записи нет журнала захвата")?;
        let ranges = verified_capture_ranges(&rec.samples, capture).map_err(anyhow::Error::msg)?;
        let Self { from, to } = self;
        anyhow::ensure!(
            ranges
                .iter()
                .any(|range| range.contains(&from) && range.contains(&to)),
            "окно {from}–{to} должно целиком находиться в одном подтверждённом участке захвата"
        );
        let start = rec.samples[0].tick;
        Ok(Selection {
            t_from: (from - start) as f64 / SYSTIMER_HZ,
            t_to:   (to - start) as f64 / SYSTIMER_HZ,
        })
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum AnalysisMode {
    Measure,
    ListWindows,
    ListRevolutions,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum WindowKind {
    Measured,
    Alternative,
    AutoCandidate,
}

struct AnalysisRow {
    run:    RunMeasurement,
    bounds: Selection,
    kind:   WindowKind,
}

impl fmt::Display for AnalysisRow {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "{} · {} · полные обороты {:.3}–{:.3} с · {} · {} · {} · {} · {}",
            self.run,
            RunIqIntervals::from_measurement(&self.run),
            self.bounds.t_from,
            self.bounds.t_to,
            self.run.capture_report(),
            self.run.evaluated_window_report(),
            self.run.partial_edges,
            self.run.adc_headroom,
            self.run.saturated_revolutions_report()
        )?;
        if self.kind != WindowKind::Measured {
            write!(f, " · разброс IQ {:.2} LSB", self.run.iq_std)?;
        }
        if self.kind == WindowKind::AutoCandidate {
            write!(f, " · кандидат автовыбора")?;
        }
        if let Some(warning) = self.run.saturation_warning() {
            write!(f, " · {warning}")?;
        }
        Ok(())
    }
}

#[derive(Default)]
struct Analysis {
    rows:              Vec<AnalysisRow>,
    rejected_segments: Vec<RejectedSegment>,
    revolutions:       Vec<RunRevolution>,
}

fn analyze(
    path: &Path,
    limits: RunLimits,
    channel: Channel,
    mode: AnalysisMode,
    ticks: Option<TickWindow>,
) -> anyhow::Result<Analysis> {
    let rec = load_recording(path)?;
    if mode == AnalysisMode::ListWindows {
        let search = find_steady_windows_with_diagnostics(&rec, limits)?;
        let candidate = SteadyWindow::longest(&search.windows);
        let rows = search
            .windows
            .iter()
            .map(|window| {
                AnalysisRow {
                    run:    *window.measurement(channel),
                    bounds: window.bounds.clone(),
                    kind:   if candidate.is_some_and(|candidate| std::ptr::eq(window, candidate)) {
                        WindowKind::AutoCandidate
                    } else {
                        WindowKind::Alternative
                    },
                }
            })
            .collect();
        return Ok(Analysis {
            rows,
            rejected_segments: search.rejected_segments,
            ..Default::default()
        });
    }

    let explicit = ticks.map(|ticks| ticks.selection(&rec)).transpose()?;
    let selection = explicit.as_ref().or(rec.selection.as_ref());
    let (run, bounds, revolutions) = if mode == AnalysisMode::ListRevolutions {
        measure_recording_with_revolutions(&rec, selection, limits, channel)?
    } else {
        let ([run], bounds) = measure_recording(&rec, selection, limits, [channel])?;
        (run, bounds, Vec::new())
    };
    Ok(Analysis {
        rows: vec![AnalysisRow {
            run,
            bounds,
            kind: WindowKind::Measured,
        }],
        revolutions,
        ..Default::default()
    })
}

fn load_recording(path: &Path) -> anyhow::Result<Recording> {
    try_load_recording(path, Some(SampleRateHz(7500)))
}

// --------------------------------------------------------------------------- //
// Загрузка comments.json

fn load_comments(dir: &Path) -> std::collections::HashMap<String, String> {
    let path = dir.join("comments.json");
    let Ok(text) = std::fs::read_to_string(path) else {
        return Default::default();
    };
    serde_json::from_str(&text).unwrap_or_default()
}

fn recording_files_sorted(dir: &Path) -> Vec<(u32, PathBuf)> {
    let Ok(rd) = std::fs::read_dir(dir) else {
        return Vec::new();
    };
    let mut files: Vec<(u32, PathBuf)> = rd
        .filter_map(|e| e.ok())
        .filter_map(|e| {
            let name = e.file_name().into_string().ok()?;
            let stem = name.strip_suffix(".parquet")?;
            let num: u32 = stem.parse().ok()?;
            Some((num, e.path()))
        })
        .collect();
    files.sort_by_key(|(n, _)| *n);
    files
}

// --------------------------------------------------------------------------- //
// main

fn run(cli: Cli, mut out: impl Write) -> io::Result<ExitCode> {
    if cli.window_ticks.is_some() && cli.nums.len() != 1 {
        eprintln!("Для --window-ticks укажите номер одной записи");
        return Ok(ExitCode::from(2));
    }
    let limits = if cli.capture_summary {
        None
    } else {
        let Some(limits) = RunLimits::new(cli.cv, cli.min_revs) else {
            eprintln!("CV должен быть конечным и больше нуля, число оборотов должно быть не меньше 2");
            return Ok(ExitCode::from(2));
        };
        Some(limits)
    };
    let comments = load_comments(&cli.dir);
    let all_files = recording_files_sorted(&cli.dir);

    let targets: Vec<(u32, PathBuf)> = if cli.nums.is_empty() {
        all_files
    } else {
        let wanted: std::collections::HashSet<u32> = cli.nums.iter().copied().collect();
        all_files
            .into_iter()
            .filter(|(n, _)| wanted.contains(n))
            .collect()
    };

    if targets.is_empty() {
        eprintln!("Нет подходящих файлов в {:?}", cli.dir);
        return Ok(ExitCode::FAILURE);
    }

    let Some(limits) = limits else {
        let mut summarized = false;
        for (num, path) in targets {
            let key = format!("{num:03}.parquet");
            let comment = comments.get(&key).map_or("—", String::as_str);
            match load_recording(&path) {
                Ok(recording) => {
                    writeln!(out, "{num:>3}  {comment:<16}  Целостность всей записи")?;
                    let window = cli.window_ticks.map(|window| window.from..=window.to);
                    capture::write_summary(&mut out, &recording, window)?;
                    summarized = true;
                }
                Err(e) => writeln!(out, "{num:>3}  {comment:<16}  ОШИБКА: {e}")?,
            }
        }
        return Ok(if summarized {
            ExitCode::SUCCESS
        } else {
            ExitCode::FAILURE
        });
    };
    let channel_value = cli.channel.to_possible_value().expect("канал CLI имеет имя");
    writeln!(
        out,
        "Канал {}. Амплитуды приведены к PGA 1. ± показывает разброс по оборотам.",
        channel_value.get_name()
    )?;

    let mut measured = false;
    for (num, path) in targets {
        let key = format!("{:03}.parquet", num);
        let comment = comments.get(&key).map(|s| s.as_str()).unwrap_or("—");

        match analyze(&path, limits, cli.channel.into(), cli.mode(), cli.window_ticks) {
            Ok(analysis) => {
                if analysis.rows.is_empty() {
                    writeln!(
                        out,
                        "{num:>3}  {comment:<16}  ОШИБКА: {}",
                        limits.no_steady_window()
                    )?;
                } else {
                    measured = true;
                }
                for row in analysis.rows {
                    writeln!(out, "{num:>3}  {comment:<16}  {row}")?;
                    if let Some(warning) = row.run.iq_warning() {
                        writeln!(out, "{num:>3}  {warning}")?;
                    }
                    if cli.list_revolutions {
                        if let Some(counts) = RunRevolution::sample_count_range_label(&analysis.revolutions) {
                            writeln!(out, "{num:>3}  {counts}")?;
                        }
                        let counts =
                            RunRevolution::rpm_out_of_band_counts(&analysis.revolutions, row.run.rpm);
                        writeln!(out, "{num:>3}  {counts}")?;
                        for sequence in counts.longest_sequences() {
                            writeln!(out, "{num:>3}  {sequence}")?;
                        }
                        let ratio =
                            RunRevolution::iq_mean_amplitude_ratio(&analysis.revolutions, row.run.vector);
                        writeln!(out, "{num:>3}  {ratio}")?;
                        if let Some(edges) =
                            RunRevolution::iq_window_edge_sensitivity(&analysis.revolutions, row.run.vector)
                        {
                            for edge in edges {
                                writeln!(out, "{num:>3}  {edge}")?;
                            }
                        }
                    }
                }
                for segment in analysis.rejected_segments {
                    writeln!(out, "{num:>3}  {comment:<16}  {segment}")?;
                }
                if let Some(step) = RunRevolution::largest_sample_count_step(&analysis.revolutions) {
                    writeln!(out, "{num:>3}  {step}")?;
                }
                if let Some(sequence) = RunRevolution::longest_saturated_sequence(&analysis.revolutions) {
                    writeln!(out, "{num:>3}  {sequence}")?;
                }
                if let Some(extrema) = RunRevolution::amplitude_extrema(&analysis.revolutions) {
                    for (label, revolution) in ["Минимум", "Максимум"].into_iter().zip(extrema) {
                        writeln!(out, "{num:>3}  {label} амплитуды 1× · {}", revolution.amplitude_label())?;
                    }
                }
                if let Some(trend) = RunRevolution::amplitude_trend(&analysis.revolutions) {
                    writeln!(out, "{num:>3}  {trend}")?;
                }
                if !analysis.revolutions.is_empty() {
                    let trend = RunRevolution::phase_trend(&analysis.revolutions);
                    writeln!(out, "{num:>3}  {trend}")?;
                }
                if let Some(step) = RunRevolution::largest_rpm_step(&analysis.revolutions) {
                    writeln!(out, "{num:>3}  {step}")?;
                }
                if let Some(step) = RunRevolution::largest_amplitude_step(&analysis.revolutions) {
                    writeln!(out, "{num:>3}  {step}")?;
                }
                if let Some(step) = RunRevolution::largest_phase_step(&analysis.revolutions) {
                    writeln!(out, "{num:>3}  {step}")?;
                }
                if let Some(step) = RunRevolution::largest_iq_step(&analysis.revolutions) {
                    writeln!(out, "{num:>3}  {step}")?;
                }
                if let Some(halves) = RunRevolution::half_window_iq(&analysis.revolutions) {
                    writeln!(out, "{num:>3}  {halves}")?;
                    writeln!(out, "{num:>3}  {}", halves.spread_label())?;
                }
                if let Some(halves) = RunRevolution::half_window_speed(&analysis.revolutions) {
                    writeln!(out, "{num:>3}  {halves}")?;
                }
                let farthest = RunRevolution::farthest_from_mean(&analysis.revolutions);
                for revolution in &analysis.revolutions {
                    let marker = if farthest.is_some_and(|farthest| std::ptr::eq(revolution, farthest)) {
                        " · максимум"
                    } else {
                        ""
                    };
                    writeln!(
                        out,
                        "{num:>3}  {revolution} · расстояние до среднего IQ {}{marker}",
                        revolution.iq_distance
                    )?;
                }
            }
            Err(e) => {
                writeln!(out, "{num:>3}  {comment:<16}  ОШИБКА: {e}")?;
                if let Some(extrema) = e
                    .downcast_ref::<RunError>()
                    .and_then(RunError::unsteady_speed_extrema)
                {
                    for (label, _) in extrema {
                        writeln!(out, "{num:>3}  {label}")?;
                    }
                }
            }
        }
    }
    Ok(if measured {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    })
}

fn main() -> io::Result<ExitCode> {
    run(Cli::parse(), io::stdout().lock())
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;
    use std::sync::Arc;

    use arrow::array::{
        Int32Array,
        UInt8Array,
    };
    use arrow::datatypes::{
        DataType,
        Field,
        Schema,
    };
    use arrow::record_batch::RecordBatch;
    use parquet::arrow::ArrowWriter;
    use parquet::file::metadata::KeyValue;
    use parquet::file::properties::WriterProperties;
    use vibro_analysis::math::complex::VibroVector;
    use vibro_protocol::Sample;
    use vibro_receiver::recording_file::{
        Recording,
        SYSTIMER_HZ,
        write_parquet,
    };
    use vibro_receiver::run_estimate::measure_recording_with_revolutions;
    use vibro_types::{
        AdcCount,
        Rpm,
        SampleCount,
    };

    use super::AnalysisMode::{
        ListWindows,
        Measure,
    };
    use super::{
        Channel,
        Cli,
        ExitCode,
        Parser,
        RunLimits,
        RunRevolution,
        Selection,
        WindowKind,
        analyze,
        load_recording,
        run,
        steady_rig,
    };

    #[test]
    fn run_iq_intervals_reports_the_selected_window_and_channel() {
        let dir = tempfile::tempdir().unwrap();
        let rec = steady_rig::recording_with_run_iq_intervals();
        write_parquet(&dir.path().join(&rec.filename), &rec);

        for (channel, intervals) in ["ch0", "ch1"].into_iter().zip(steady_rig::RUN_IQ_INTERVAL_LABELS) {
            for flags in [&[][..], &["--list-revolutions"][..]] {
                let cli = Cli::try_parse_from(
                    [
                        "analyze-phase",
                        "1",
                        "--dir",
                        dir.path().to_str().unwrap(),
                        "--channel",
                        channel,
                    ]
                    .into_iter()
                    .chain(flags.iter().copied()),
                )
                .unwrap();
                let mut output = Vec::new();
                assert_eq!(run(cli, &mut output).unwrap(), ExitCode::SUCCESS);
                let output = String::from_utf8(output).unwrap();
                let estimate = output
                    .lines()
                    .find(|line| line.contains("полные обороты"))
                    .unwrap();
                assert!(estimate.contains(intervals), "{estimate}");
                assert!(estimate.contains("3000.0 (3000.0–3000.0) об/мин · 10 обор."), "{estimate}");
                assert!(estimate.contains("полные обороты 0.020–0.220 с"), "{estimate}");
            }
        }
    }

    #[test]
    fn run_window_evaluated_fraction_cli() {
        let dir = tempfile::tempdir().unwrap();
        let mut rec = steady_rig::recording_with_partial_window_edges();
        let path = dir.path().join(&rec.filename);
        // Во всех случаях 8 оборотов занимают 0,160 с внутри выбранного окна.
        for ((selection, edges), percent) in steady_rig::PARTIAL_WINDOW_CASES
            .into_iter()
            .zip(["85.11", "100.00", "100.00"])
        {
            rec.selection = Some(selection);
            write_parquet(&path, &rec);
            let cli = Cli::try_parse_from([
                "analyze-phase",
                "1",
                "--dir",
                dir.path().to_str().unwrap(),
                "--list-revolutions",
            ])
            .unwrap();
            let mut output = Vec::new();
            assert_eq!(run(cli, &mut output).unwrap(), ExitCode::SUCCESS);
            let output = String::from_utf8(output).unwrap();
            let row = output
                .lines()
                .find(|line| line.contains("полные обороты"))
                .unwrap();
            assert!(row.contains("полные обороты 0.040–0.200 с"), "{row}");
            assert!(row.contains(edges), "{row}");
            assert!(
                row.contains(&format!("В оценке 1× · 0.160000 с · {percent} % окна")),
                "{row}"
            );
        }
    }

    #[test]
    fn run_revolution_sample_count_range_in_cli() {
        let dir = tempfile::tempdir().unwrap();
        let rec = steady_rig::recording_with_revolution_sample_count_range();
        let path = dir.path().join(&rec.filename);
        write_parquet(&path, &rec);
        let counts = steady_rig::complete_revolution_sample_counts(&load_recording(&path).unwrap());
        assert_eq!(counts, [40, 41, 39, 38, 40, 40, 40, 40]);
        let min = counts.iter().min().unwrap();
        let max = counts.iter().max().unwrap();
        let cli = Cli::try_parse_from([
            "analyze-phase",
            "1",
            "--dir",
            dir.path().to_str().unwrap(),
            "--list-revolutions",
        ])
        .unwrap();
        let mut output = Vec::new();
        assert_eq!(run(cli, &mut output).unwrap(), ExitCode::SUCCESS);
        let output = String::from_utf8(output).unwrap();
        let rows: Vec<_> = output
            .lines()
            .filter_map(|line| line.strip_prefix("  1  Сэмплов в оценке 1× на полный оборот"))
            .collect();
        assert_eq!(rows, [format!(" · минимум {min} · максимум {max}")], "{output}");
    }

    #[test]
    fn run_revolution_sample_count_step_in_cli() {
        let dir = tempfile::tempdir().unwrap();
        let mut rec = steady_rig::recording_with_revolution_sample_count_range();
        let path = dir.path().join(&rec.filename);
        let mut window = rec.selection.clone().unwrap();
        let cases: [(_, &[_], _); 2] = [
            (
                window.t_from,
                &[40, 41, 39, 38, 40, 40, 40, 40],
                "-2 · 0.060000–0.100000 с",
            ),
            (0.070, &[39, 38, 40, 40, 40, 40], "+2 · 0.100000–0.140000 с"),
        ];
        let prefix = "  1  Наибольшее изменение числа сэмплов IQ между соседними оборотами · ";
        for (from, counts, expected) in cases {
            window.t_from = from;
            rec.selection = Some(window.clone());
            write_parquet(&path, &rec);
            let loaded = load_recording(&path).unwrap();
            assert_eq!(steady_rig::complete_revolution_sample_counts(&loaded), counts);

            let args = ["analyze-phase", "1", "--dir", dir.path().to_str().unwrap()];
            for list in [false, true] {
                let flag = list.then_some("--list-revolutions");
                let cli = Cli::try_parse_from(args.into_iter().chain(flag)).unwrap();
                let mut output = Vec::new();
                assert_eq!(run(cli, &mut output).unwrap(), ExitCode::SUCCESS);
                let output = String::from_utf8(output).unwrap();
                let steps: Vec<_> = output
                    .lines()
                    .filter_map(|line| line.strip_prefix(prefix))
                    .collect();
                assert_eq!(steps, list.then_some(expected).as_slice(), "{output}");
            }
        }
    }

    #[test]
    fn run_iq_sample_count_reports_only_accumulated_samples() {
        let dir = tempfile::tempdir().unwrap();
        let mut rec = steady_rig::recording_with_partial_window_edges();
        let path = dir.path().join(&rec.filename);
        let check = |rec: &Recording| {
            write_parquet(&path, rec);
            let cli =
                Cli::try_parse_from(["analyze-phase", "1", "--dir", dir.path().to_str().unwrap()]).unwrap();
            let mut output = Vec::new();
            assert_eq!(run(cli, &mut output).unwrap(), ExitCode::SUCCESS);
            String::from_utf8(output).unwrap()
        };

        rec.selection = Some(steady_rig::PARTIAL_WINDOW_CASES[0].0.clone());
        let output = check(&rec);
        assert!(output.contains("полные обороты 0.040–0.200 с"), "{output}");
        assert!(
            output.contains("принято сэмплов 377 · из них в оценке 1× 320 ·"),
            "{output}"
        );

        // В старой записи с тиками и без журнала отсутствует отсчёт на 0,1005 с.
        rec.capture = None;
        rec.samples.remove(201);
        let output = check(&rec);
        assert!(output.contains("полные обороты 0.040–0.200 с"), "{output}");
        assert!(
            output.contains("принято сэмплов 376 · из них в оценке 1× 319 ·"),
            "{output}"
        );
    }

    #[test]
    fn run_adc_headroom_cli() {
        let dir = tempfile::tempdir().unwrap();
        let mut rec = steady_rig::recording_with_adc_headroom();
        let path = dir.path().join(&rec.filename);
        let report = |channel| {
            let cli = Cli::try_parse_from([
                "analyze-phase",
                "1",
                "--dir",
                dir.path().to_str().unwrap(),
                "--channel",
                channel,
            ])
            .unwrap();
            let mut output = Vec::new();
            assert_eq!(run(cli, &mut output).unwrap(), ExitCode::SUCCESS);
            String::from_utf8(output).unwrap()
        };
        let positive_edge = "Запас ADS1256 · 8 LSB АЦП · код +8388599 · тик 4295279296";
        let negative_edge = "Запас ADS1256 · 0 LSB АЦП · код -8388608 · тик 4298479296";
        let check = |channel, expected| {
            let output = report(channel);
            assert!(output.contains(expected), "{output}");
            assert_eq!(output.matches("Запас ADS1256").count(), 1);
        };

        write_parquet(&path, &rec);
        check("ch0", positive_edge);
        check("ch1", negative_edge);

        // Автовыбор начинается со следующего сэмпла. При равном запасе
        // ch1 остаётся более ранний из двух предельных кодов.
        let saved = rec.selection.take();
        write_parquet(&path, &rec);
        check("ch0", "Запас ADS1256 · 9 LSB АЦП · код -8388599 · тик 4295287296");
        check("ch1", negative_edge);

        rec.selection = saved;
        rec.capture = None;
        write_parquet(&path, &rec);
        check("ch0", positive_edge);
        check("ch1", negative_edge);
    }

    #[test]
    fn run_rpm_range_cli_for_saved_and_automatic_windows() {
        let dir = tempfile::tempdir().unwrap();
        let mut rec = steady_rig::recording_with_rpm_range();
        let path = dir.path().join(&rec.filename);
        let saved = rec.selection.take();
        let mut ranges = Vec::new();
        for selection in [saved, None] {
            rec.selection = selection;
            write_parquet(&path, &rec);
            let reloaded = load_recording(&path).unwrap();
            let (_, _, revolutions) = measure_recording_with_revolutions(
                &reloaded,
                rec.selection.as_ref(),
                RunLimits::default(),
                Channel::Ch0,
            )
            .unwrap();
            let rpm = || revolutions.iter().map(|rev| rev.rpm.as_f64());
            let min = rpm().min_by(f64::total_cmp).unwrap();
            let max = rpm().max_by(f64::total_cmp).unwrap();
            let expected = format!("({min:.1}–{max:.1}) об/мин");
            for flags in [&[][..], &["--list-revolutions"][..]] {
                let cli = Cli::try_parse_from(
                    ["analyze-phase", "1", "--dir", dir.path().to_str().unwrap()]
                        .into_iter()
                        .chain(flags.iter().copied()),
                )
                .unwrap();
                let mut output = Vec::new();
                assert_eq!(run(cli, &mut output).unwrap(), ExitCode::SUCCESS);
                let output = String::from_utf8(output).unwrap();
                let row = output.lines().find(|row| row.contains("полные обороты")).unwrap();
                assert!(row.contains(&expected), "ожидалось {expected}, получено {row}");
            }
            ranges.push(expected);
        }
        assert_ne!(ranges[0], ranges[1]);
    }

    #[test]
    fn run_window_speed_change_matches_listed_revolutions() {
        let dir = tempfile::tempdir().unwrap();
        for (first, last, change) in [
            (323_200, 320_000, 1),
            (320_000, 323_200, -1),
            (320_000, 320_000, 0),
        ] {
            let rec = steady_rig::recording_with_window_speed_change(first, last);
            write_parquet(&dir.path().join(&rec.filename), &rec);
            let cli = Cli::try_parse_from([
                "analyze-phase",
                "1",
                "--dir",
                dir.path().to_str().unwrap(),
                "--list-revolutions",
            ])
            .unwrap();
            let mut output = Vec::new();
            assert_eq!(run(cli, &mut output).unwrap(), ExitCode::SUCCESS);
            let output = String::from_utf8(output).unwrap();
            let listed_rpm: Vec<f64> = output
                .lines()
                .filter_map(|line| line.split_once("  оборот "))
                .map(|(_, row)| {
                    row.split(" · ")
                        .nth(1)
                        .unwrap()
                        .strip_suffix(" об/мин")
                        .unwrap()
                        .parse()
                        .unwrap()
                })
                .collect();
            // Список печатается с тремя десятичными знаками, сводка — с одним.
            let expected = listed_rpm.last().unwrap() - listed_rpm.first().unwrap();
            assert_eq!(expected.partial_cmp(&0.0), Some(change.cmp(&0)));
            let reported = output
                .split_once(" · от начала к концу ")
                .expect(&output)
                .1
                .split_once(" об/мин")
                .unwrap()
                .0;
            assert_eq!(reported, format!("{expected:+.1}"), "{output}");
        }
    }

    #[test]
    fn run_unsteady_speed_extrema_and_speed_report_in_cli() {
        let dir = tempfile::tempdir().unwrap();
        let rec = steady_rig::recording_with_selected_acceleration();
        let path = dir.path().join(&rec.filename);
        write_parquet(&path, &rec);
        let rec = load_recording(&path).unwrap();
        let (_, _, revolutions) = measure_recording_with_revolutions(
            &rec,
            rec.selection.as_ref(),
            RunLimits::new(0.5, 5).unwrap(),
            Channel::Ch0,
        )
        .unwrap();
        let speed = steady_rig::speed_report_from_revolutions(revolutions.iter().map(|rev| rev.rpm.as_f64()));
        let expected = format!("ОШИБКА: нестационарное окно · {speed} при пределе 1.00 %");
        let extrema = steady_rig::unsteady_speed_extrema_rows(
            revolutions.iter().map(|rev| (rev.rpm.as_f64(), &rev.bounds)),
        );

        for flags in [&[][..], &["--list-revolutions"][..]] {
            let cli = Cli::try_parse_from(
                ["analyze-phase", "1", "--dir", dir.path().to_str().unwrap()]
                    .into_iter()
                    .chain(flags.iter().copied()),
            )
            .unwrap();
            let mut output = Vec::new();
            assert_eq!(run(cli, &mut output).unwrap(), ExitCode::FAILURE);
            let output = String::from_utf8(output).unwrap();
            assert!(output.lines().any(|line| line.ends_with(&expected)), "{output}");
            let reported = output
                .lines()
                .filter_map(|line| line.trim_start().strip_prefix("1  "))
                .filter(|line| line.starts_with("Самый "))
                .collect::<Vec<_>>();
            assert_eq!(reported, extrema.each_ref().map(|(label, _)| label.as_str()));
        }
    }

    #[test]
    fn lists_both_verified_windows_and_marks_the_automatic_choice() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("001.parquet");
        let mut rec = steady_rig::recording_with_two_plateaus();
        let [fast, slow] = steady_rig::plateau_windows();
        // Чередуем амплитуду на быстром плато, чтобы проверить ненулевой разброс IQ.
        for sample in &mut rec.samples {
            let rev = rec.kp_ticks.partition_point(|&tick| tick <= sample.tick);
            if rev <= 11 {
                let scale = if rev % 2 == 0 { 1.1 } else { 0.9 };
                sample.ch0 = AdcCount((f64::from(sample.ch0.as_i32()) * scale).round() as i32);
            }
        }
        write_parquet(&path, &rec);
        let limits = RunLimits::default();
        let cli = Cli::try_parse_from(["analyze-phase", "--list-windows"]).unwrap();
        let analysis = analyze(&path, limits, cli.channel.into(), cli.mode(), None).unwrap();
        assert!(analysis.rejected_segments.is_empty());
        let windows = analysis.rows;
        let [first, second] = windows.as_slice() else {
            panic!("ожидались два стационарных окна, найдено {}", windows.len());
        };
        assert_eq!(first.bounds, fast);
        assert_eq!(second.bounds, slow);
        let first_text = first.to_string();
        let second_text = second.to_string();
        assert!(first_text.contains("3000.0 (3000.0–3000.0) об/мин · 10 обор."), "{first_text}");
        assert!(
            first_text.contains("полные обороты 0.020–0.220 с"),
            "{first_text}"
        );
        assert!(first_text.contains("кандидат автовыбора"), "{first_text}");
        assert!((first.run.vector.amplitude - 1200.0).abs() < 1.0, "{first_text}");
        assert!((first.run.iq_std - 126.5).abs() < 1.0, "{first_text}");
        assert!(first_text.contains(&format!("разброс IQ {:.2} LSB", first.run.iq_std)));
        assert!(second_text.contains("1500.0 (1500.0–1500.0) об/мин · 6 обор."), "{second_text}");
        assert!(
            second_text.contains("полные обороты 0.280–0.520 с"),
            "{second_text}"
        );
        assert!(second_text.contains("разброс IQ"), "{second_text}");
        assert!(!second_text.contains("кандидат автовыбора"), "{second_text}");
        assert!((second.run.vector.amplitude - 700.0).abs() < 0.1, "{second_text}");
        assert!(second.run.iq_std < 0.1, "{second_text}");

        let automatic = analyze(&path, limits, Channel::Ch0, Measure, None).unwrap().rows;
        assert_eq!(automatic[0].bounds, first.bounds);
        assert_eq!(automatic[0].run.vector, first.run.vector);
        assert_eq!(automatic[0].run.iq_std, first.run.iq_std);

        rec.selection = Some(slow);
        write_parquet(&path, &rec);
        let selected = analyze(&path, limits, Channel::Ch0, Measure, None).unwrap().rows;
        assert_eq!(selected[0].bounds, second.bounds);
        let windows_with_selection = analyze(&path, limits, Channel::Ch0, ListWindows, None)
            .unwrap()
            .rows;
        assert_eq!(
            windows_with_selection
                .iter()
                .map(ToString::to_string)
                .collect::<Vec<_>>(),
            [first_text, second_text]
        );
    }

    #[test]
    fn reports_saturation_in_the_measured_and_listed_plateau() {
        const WARNING: &str = "Насыщение ADS1256 · число предельных отсчётов 2";
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("001.parquet");
        let mut rec = steady_rig::recording_with_two_plateaus();
        let [fast, slow] = steady_rig::plateau_windows();
        let first = rec
            .samples
            .partition_point(|sample| sample.tick < rec.kp_ticks[2]);
        rec.samples[first].ch0 = AdcCount(8_388_607);
        rec.samples[first + 1].ch0 = AdcCount(-8_388_608);
        write_parquet(&path, &rec);

        let limits = RunLimits::default();
        let windows = analyze(&path, limits, Channel::Ch0, ListWindows, None)
            .unwrap()
            .rows;
        let [first, second] = windows.as_slice() else {
            panic!("ожидались два плато, найдено {}", windows.len());
        };
        assert_eq!(first.bounds, fast);
        assert!(first.to_string().ends_with(WARNING));
        assert_eq!(second.bounds, slow);
        assert!(!second.to_string().contains("Насыщение ADS1256"));

        let automatic = analyze(&path, limits, Channel::Ch0, Measure, None).unwrap().rows;
        assert_eq!(automatic[0].bounds, fast);
        assert!(automatic[0].to_string().ends_with(WARNING));

        rec.selection = Some(slow.clone());
        write_parquet(&path, &rec);
        let selected = analyze(&path, limits, Channel::Ch0, Measure, None).unwrap().rows;
        assert_eq!(selected[0].bounds, slow);
        assert!(!selected[0].to_string().contains("Насыщение ADS1256"));
        let windows = analyze(&path, limits, Channel::Ch0, ListWindows, None)
            .unwrap()
            .rows;
        assert_eq!(windows[0].to_string(), first.to_string());
        assert_eq!(windows[1].to_string(), second.to_string());
    }

    #[test]
    fn uses_the_requested_channel_in_automatic_selected_and_listed_windows() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("001.parquet");
        let mut rec = steady_rig::recording_with_two_plateaus();
        let [fast, slow] = steady_rig::plateau_windows();
        let fast_end = rec.kp_ticks[11];
        let slow_start = rec.kp_ticks[12];
        let slow_end = rec.samples.last().unwrap().tick;
        let starts = [rec.kp_ticks[0], slow_start];
        let periods = [rec.kp_ticks[1] - starts[0], rec.kp_ticks[13] - starts[1]];
        let amplitudes = [450.0, 900.0];
        let phases = [-1.2, 1.1];
        for sample in &mut rec.samples {
            let i = usize::from(sample.tick >= slow_start);
            let theta = TAU * ((sample.tick - starts[i]) % periods[i]) as f64 / periods[i] as f64;
            // Последняя граница окна считается для насыщения, обороты IQ полуоткрытые.
            sample.ch1 = AdcCount(match sample.tick {
                tick if tick == fast_end => 8_388_607,
                tick if tick == slow_end => -8_388_608,
                _ => (amplitudes[i] * (theta - phases[i]).cos()).round() as i32,
            });
        }
        let read = |args: &[&str]| {
            let cli = Cli::try_parse_from(["analyze-phase"].into_iter().chain(args.iter().copied())).unwrap();
            analyze(&path, RunLimits::default(), cli.channel.into(), cli.mode(), None)
                .unwrap()
                .rows
        };
        assert!(Cli::try_parse_from(["analyze-phase", "--channel", "ch2"]).is_err());

        for selected in [None, Some(slow.clone())] {
            let index = usize::from(selected.is_some());
            rec.selection = selected;
            write_parquet(&path, &rec);

            let ch0 = read(&[]);
            let ch1 = read(&["--channel", "ch1"]);
            let explicit_ch0 = read(&["--channel", "ch0"]);
            assert_eq!(ch0[0].to_string(), explicit_ch0[0].to_string());
            assert_eq!(ch0[0].bounds, ch1[0].bounds);
            assert_eq!(ch0[0].run.saturated_samples, SampleCount::ZERO);
            assert!((ch0[0].run.vector.amplitude - [1200.0, 700.0][index]).abs() < 0.2);
            assert!((ch0[0].run.vector.phase - [0.6, -0.4][index]).abs() < 0.001);

            let default_windows = read(&["--list-windows"]);
            let windows = read(&["--list-windows", "--channel", "ch1"]);
            assert_eq!(windows.len(), 2);
            for (i, (default, row)) in default_windows.iter().zip(&windows).enumerate() {
                assert_eq!(&row.bounds, [&fast, &slow][i]);
                assert_eq!(row.bounds, default.bounds);
                assert!(row.kind == default.kind);
                assert!((row.run.vector.amplitude - amplitudes[i]).abs() < 0.2);
                assert!((row.run.vector.phase - phases[i]).abs() < 0.001);
                assert_eq!(row.run.saturated_samples, SampleCount(1));
                assert!(row.to_string().contains("число предельных отсчётов 1"));
                assert!(!default.to_string().contains("Насыщение ADS1256"));
            }
            assert_eq!(ch1[0].bounds, windows[index].bounds);
            assert_eq!(ch1[0].run.vector, windows[index].run.vector);
            assert_eq!(ch1[0].run.saturated_samples, SampleCount(1));
            assert!(ch1[0].to_string().contains("число предельных отсчётов 1"));
        }
    }

    #[test]
    fn lists_only_revolutions_used_in_the_channel_mean() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("001.parquet");
        let mut rec = steady_rig::recording_with_two_plateaus();
        rec.pga = 4;
        rec.capture.as_mut().unwrap().periods[0].pga = rec.pga;
        let start = rec.kp_ticks[0];
        let period = rec.kp_ticks[1] - start;
        let phase_for = |rev| {
            match rev {
                3 => 1.1,
                6 => -0.7,
                _ => 0.25,
            }
        };
        for sample in &mut rec.samples {
            let offset = sample.tick - start;
            let theta = TAU * (offset % period) as f64 / period as f64;
            let phase = phase_for(offset / period);
            sample.ch1 = AdcCount((f64::from(rec.pga) * 900.0 * (theta - phase).cos()).round() as i32);
        }
        let cli = Cli::try_parse_from(["analyze-phase", "--list-revolutions", "--channel", "ch1"]).unwrap();
        assert!(Cli::try_parse_from(["analyze-phase", "--list-revolutions", "--list-windows"]).is_err());

        let selected = Selection {
            t_from: 0.025,
            t_to:   0.215,
        };
        for (selection, included) in [(None, 1..11), (Some(selected), 2..10)] {
            rec.selection = selection;
            write_parquet(&path, &rec);
            let limits = RunLimits::default();
            let channel = cli.channel.into();
            let analysis = analyze(&path, limits, channel, cli.mode(), None).unwrap();
            let ordinary = analyze(&path, limits, channel, Measure, None).unwrap();
            let row = &analysis.rows[0];
            assert_eq!(row.bounds, ordinary.rows[0].bounds);
            assert_eq!(row.run.vector, ordinary.rows[0].run.vector);
            let count = included.len();
            assert_eq!(analysis.revolutions.len(), count);
            assert_eq!(row.run.revolutions, count);

            let mut sum = VibroVector::ZERO.to_complex();
            for (point, rev) in analysis.revolutions.iter().zip(included) {
                let text = point.to_string();
                let time = |r: usize| r as f64 * period as f64 / SYSTIMER_HZ;
                let prefix = format!(
                    "оборот {:.6}–{:.6} с · 3000.000 об/мин · 1× ",
                    time(rev),
                    time(rev + 1)
                );
                let (amp, phase) = text.strip_prefix(&prefix).unwrap().split_once(" LSB @ ").unwrap();
                let amplitude: f64 = amp.parse().unwrap();
                let phase = phase
                    .strip_suffix('°')
                    .unwrap()
                    .parse::<f64>()
                    .unwrap()
                    .to_radians();
                assert!((amplitude - 900.0).abs() < 0.1, "{text}");
                assert!(
                    (phase - phase_for(rev as u64).rem_euclid(TAU)).abs() < 0.001,
                    "{text}"
                );
                sum += VibroVector::new(amplitude, phase).to_complex();
            }
            assert!((sum / count as f64 - row.run.vector.to_complex()).norm() < 0.0001);
        }
    }

    #[test]
    fn run_amplitude_extrema_cli_reports_earliest_complete_revolutions() {
        let dir = tempfile::tempdir().unwrap();
        let rec = steady_rig::recording_with_run_amplitude_extrema();
        write_parquet(&dir.path().join(&rec.filename), &rec);
        let cli = Cli::try_parse_from([
            "analyze-phase",
            "1",
            "--dir",
            dir.path().to_str().unwrap(),
            "--list-revolutions",
        ])
        .unwrap();
        let mut out = Vec::new();
        assert_eq!(run(cli, &mut out).unwrap(), ExitCode::SUCCESS);
        let out = String::from_utf8(out).unwrap();
        let mut extrema = out.lines().filter(|row| row.contains(" амплитуды 1× · "));
        for (label, from, to, expected) in [
            ("Минимум", "0.060000", "0.080000", 1200.0),
            ("Максимум", "0.080000", "0.100000", 3600.0),
        ] {
            let row = extrema.next().unwrap();
            let amplitude = row
                .strip_prefix(&format!("  1  {label} амплитуды 1× · "))
                .and_then(|row| row.strip_suffix(&format!(" LSB при PGA 1 · оборот {from}–{to} с")))
                .unwrap_or_else(|| panic!("неверная строка экстремума: {row}"));
            assert!((amplitude.parse::<f64>().unwrap() - expected).abs() < 1.0, "{row}");
            assert!(
                out.lines().any(|row| row.starts_with(&format!(
                    "  1  оборот {from}–{to} с · 3000.000 об/мин · 1× {amplitude} LSB"
                ))),
                "{out}"
            );
        }
        assert_eq!(extrema.next(), None, "{out}");
    }

    #[test]
    fn run_largest_rpm_step_cli_matches_adjacent_complete_rows() {
        let dir = tempfile::tempdir().unwrap();
        let rec = steady_rig::recording_with_largest_rpm_step();
        let window = rec.selection.as_ref().unwrap();
        write_parquet(&dir.path().join(&rec.filename), &rec);
        let cli = Cli::try_parse_from([
            "analyze-phase",
            "1",
            "--dir",
            dir.path().to_str().unwrap(),
            "--list-revolutions",
        ])
        .unwrap();
        let mut out = Vec::new();
        assert_eq!(run(cli, &mut out).unwrap(), ExitCode::SUCCESS);
        let out = String::from_utf8(out).unwrap();

        let rows: Vec<_> = out
            .lines()
            .filter_map(|line| line.strip_prefix("  1  оборот "))
            .map(|row| {
                let mut fields = row.split(" · ");
                let times = fields.next().unwrap().strip_suffix(" с").unwrap();
                let (from, to) = times.split_once('–').unwrap();
                let rpm = fields.next().unwrap().strip_suffix(" об/мин").unwrap();
                (from, to, rpm.parse::<f64>().unwrap())
            })
            .collect();
        assert!(rows.first().unwrap().0.parse::<f64>().unwrap() > window.t_from);
        assert!(rows.last().unwrap().1.parse::<f64>().unwrap() < window.t_to);
        let (from, to, change) = rows
            .array_windows::<2>()
            .map(|&[(from, _, first_rpm), (_, to, second_rpm)]| (from, to, second_rpm - first_rpm))
            .max_by(|a, b| a.2.abs().total_cmp(&b.2.abs()))
            .unwrap();
        assert!(change < 0.0, "{out}");

        let mut steps = out
            .lines()
            .filter_map(|line| line.strip_prefix("  1  Наибольшее изменение между соседними оборотами · "));
        let (reported, bounds) = steps.next().expect(&out).split_once(" об/мин · ").unwrap();
        assert_eq!(bounds, format!("{from}–{to} с"));
        assert!(reported.starts_with('-'));
        // Каждая напечатанная скорость и сама разность округлены до 0,001 об/мин.
        assert!((reported.parse::<f64>().unwrap() - change).abs() < 0.0015);
        assert_eq!(steps.next(), None);
    }

    #[test]
    fn run_rpm_out_of_band_counts_cli() {
        let dir = tempfile::tempdir().unwrap();
        let mut rec = steady_rig::recording_with_rpm_out_of_band_counts();
        let wide = Selection {
            t_from: 0.550,
            t_to:   1.655,
        };
        for (revolutions, below, above) in [(52, 5, 3), (54, 6, 4)] {
            write_parquet(&dir.path().join(&rec.filename), &rec);
            let cli = Cli::try_parse_from([
                "analyze-phase",
                "1",
                "--dir",
                dir.path().to_str().unwrap(),
                "--list-revolutions",
            ])
            .unwrap();
            let mut out = Vec::new();
            assert_eq!(run(cli, &mut out).unwrap(), ExitCode::SUCCESS);
            let out = String::from_utf8(out).unwrap();
            let rows: Vec<_> = out
                .lines()
                .filter_map(|line| line.strip_prefix("  1  оборот "))
                .map(|row| {
                    let (times, rest) = row.split_once(" с · ").unwrap();
                    let (from, to) = times.split_once('–').unwrap();
                    let (rpm, _) = rest.split_once(" об/мин · ").unwrap();
                    (
                        from.parse::<f64>().unwrap(),
                        to.parse::<f64>().unwrap(),
                        rpm.parse::<f64>().unwrap(),
                    )
                })
                .collect();
            let window = rec.selection.as_ref().unwrap();
            assert_eq!(rows.len(), revolutions, "{out}");
            assert!(rows.first().unwrap().0 > window.t_from, "{out}");
            assert!(rows.last().unwrap().1 < window.t_to, "{out}");
            let mean = rows.iter().map(|row| row.2).sum::<f64>() / rows.len() as f64;
            assert_eq!(
                rows.iter().filter(|row| row.2 < 0.99 * mean).count(),
                below,
                "{out}"
            );
            assert_eq!(
                rows.iter().filter(|row| row.2 > 1.01 * mean).count(),
                above,
                "{out}"
            );
            let label = "  1  Полные обороты вне допуска ±1 % от средней скорости окна";
            let counts: Vec<_> = out.lines().filter_map(|line| line.strip_prefix(label)).collect();
            assert_eq!(counts, [format!(" · ниже {below} · выше {above}")], "{out}");
            rec.selection = Some(wide.clone());
        }
    }

    #[test]
    fn run_rpm_out_of_band_counts_accepts_both_limits() {
        let rec = steady_rig::recording_with_rpm_out_of_band_counts();
        let (_, _, mut revolutions) = measure_recording_with_revolutions(
            &rec,
            rec.selection.as_ref(),
            RunLimits::default(),
            Channel::Ch0,
        )
        .unwrap();
        let revolutions = &mut revolutions[..5];
        for (revolution, rpm) in revolutions
            .iter_mut()
            .zip([2969.999, 2970.0, 3000.0, 3030.0, 3030.001])
        {
            revolution.rpm = Rpm::new(rpm);
        }
        let counts = RunRevolution::rpm_out_of_band_counts(revolutions, Rpm::new(3000.0));
        assert_eq!(
            counts.to_string(),
            "Полные обороты вне допуска ±1 % от средней скорости окна · ниже 1 · выше 1"
        );
        let bounds: Vec<_> = counts
            .longest_sequences()
            .map(|sequence| &sequence.bounds)
            .collect();
        assert_eq!(bounds, [&revolutions[0].bounds, &revolutions[4].bounds]);
        let in_band = RunRevolution::rpm_out_of_band_counts(&revolutions[1..4], Rpm::new(3000.0));
        assert_eq!(in_band.longest_sequences().count(), 0);
    }

    #[test]
    fn run_longest_rpm_out_of_band_sequence_cli() {
        let dir = tempfile::tempdir().unwrap();
        let mut rec = steady_rig::recording_with_rpm_out_of_band_sequences();
        for (below, above, expected_groups) in [
            (
                "8 · 0.561606–0.724387 с",
                "7 · 2.327438–2.465150 с",
                &[(-1, 8), (-1, 1), (-1, 8), (1, 7), (1, 1), (1, 7)][..],
            ),
            (
                "9 · 0.541062–0.724387 с",
                "8 · 3.443438–3.599599 с",
                &[(-1, 9), (-1, 1), (-1, 8), (1, 7), (1, 8)][..],
            ),
        ] {
            write_parquet(&dir.path().join(&rec.filename), &rec);
            let cli = Cli::try_parse_from([
                "analyze-phase",
                "1",
                "--dir",
                dir.path().to_str().unwrap(),
                "--list-revolutions",
            ])
            .unwrap();
            let mut out = Vec::new();
            assert_eq!(run(cli, &mut out).unwrap(), ExitCode::SUCCESS);
            let out = String::from_utf8(out).unwrap();
            let rows: Vec<_> = out
                .lines()
                .filter(|line| line.starts_with("  1  Самый длинный участок "))
                .collect();
            assert_eq!(
                rows,
                [
                    format!("  1  Самый длинный участок ниже допуска скорости · оборотов {below}"),
                    format!("  1  Самый длинный участок выше допуска скорости · оборотов {above}"),
                ],
            );
            let speeds: Vec<f64> = out
                .lines()
                .filter_map(|line| line.strip_prefix("  1  оборот "))
                .map(|row| {
                    let (_, rest) = row.split_once(" с · ").unwrap();
                    rest.split_once(" об/мин · ").unwrap().0.parse().unwrap()
                })
                .collect();
            let mean = speeds.iter().sum::<f64>() / speeds.len() as f64;
            let bands: Vec<_> = speeds
                .iter()
                .map(|&rpm| i8::from(rpm > 1.01 * mean) - i8::from(rpm < 0.99 * mean))
                .collect();
            let groups: Vec<_> = bands
                .chunk_by(|a, b| a == b)
                .filter(|band| band[0] != 0)
                .map(|band| (band[0], band.len()))
                .collect();
            assert_eq!(groups, expected_groups);
            rec.selection = Some(Selection {
                t_from: 0.531,
                t_to:   3.610,
            });
        }
    }

    #[test]
    fn run_largest_rpm_step_prefers_earlier_opposite_change_at_tie() {
        let rec = steady_rig::recording_with_largest_rpm_step();
        let (_, _, mut revolutions) = measure_recording_with_revolutions(
            &rec,
            rec.selection.as_ref(),
            RunLimits::default(),
            Channel::Ch0,
        )
        .unwrap();
        let revolutions = &mut revolutions[..4];
        for (revolution, rpm) in revolutions.iter_mut().zip([3000.0, 2990.0, 3000.0, 3005.0]) {
            revolution.rpm = Rpm::new(rpm);
        }
        assert!(RunRevolution::largest_rpm_step(&[]).is_none());
        assert!(RunRevolution::largest_rpm_step(&revolutions[..1]).is_none());
        let step = RunRevolution::largest_rpm_step(revolutions).unwrap();
        assert_eq!(step.bounds.t_from, revolutions[0].bounds.t_from);
        assert_eq!(step.bounds.t_to, revolutions[1].bounds.t_to);
        assert_eq!(step.change, Rpm::new(-10.0));
    }

    #[test]
    fn run_largest_amplitude_step_cli_reports_both_signs_at_pga_one() {
        let dir = tempfile::tempdir().unwrap();
        let rec = steady_rig::recording_with_largest_amplitude_step();
        write_parquet(&dir.path().join(&rec.filename), &rec);
        let prefix = "  1  Наибольшее изменение амплитуды 1× между соседними оборотами · ";
        for (channel, expected, sign) in [("ch0", 2400.0, '+'), ("ch1", -2400.0, '-')] {
            let args = [
                "analyze-phase",
                "1",
                "--dir",
                dir.path().to_str().unwrap(),
                "--channel",
                channel,
            ];
            let cli = Cli::try_parse_from(args.into_iter().chain(["--list-revolutions"])).unwrap();
            let mut out = Vec::new();
            assert_eq!(run(cli, &mut out).unwrap(), ExitCode::SUCCESS);
            let out = String::from_utf8(out).unwrap();
            let mut steps = out.lines().filter_map(|line| line.strip_prefix(prefix));
            let (change, bounds) = steps.next().expect(&out).split_once(" LSB при PGA 1 · ").unwrap();
            assert_eq!(bounds, "0.100000–0.140000 с");
            assert!(change.starts_with(sign) && (change.parse::<f64>().unwrap() - expected).abs() < 1.0);
            assert_eq!(steps.next(), None);
            for (from, to) in [("0.100000", "0.120000"), ("0.120000", "0.140000")] {
                assert!(out.contains(&format!("  1  оборот {from}–{to} с · 3000.000 об/мин")));
            }

            let mut summary = Vec::new();
            let cli = Cli::try_parse_from(args).unwrap();
            assert_eq!(run(cli, &mut summary).unwrap(), ExitCode::SUCCESS);
            assert!(!String::from_utf8(summary).unwrap().contains(prefix));
        }
    }

    #[test]
    fn run_largest_amplitude_step_prefers_earlier_opposite_change_at_tie() {
        let rec = steady_rig::recording_with_largest_amplitude_step();
        let (_, _, mut revolutions) = measure_recording_with_revolutions(
            &rec,
            rec.selection.as_ref(),
            RunLimits::default(),
            Channel::Ch0,
        )
        .unwrap();
        let revolutions = &mut revolutions[..4];
        for (revolution, amplitude) in revolutions.iter_mut().zip([100.0, 0.0, 100.0, 125.0]) {
            revolution.vector.amplitude = amplitude;
        }
        assert!(RunRevolution::largest_amplitude_step(&[]).is_none());
        assert!(RunRevolution::largest_amplitude_step(&revolutions[..1]).is_none());
        let step = RunRevolution::largest_amplitude_step(revolutions).unwrap();
        assert_eq!(step.bounds.t_from, revolutions[0].bounds.t_from);
        assert_eq!(step.bounds.t_to, revolutions[1].bounds.t_to);
        assert!(step.to_string().contains(" · -100.000000 LSB при PGA 1 · "));
    }

    #[test]
    fn run_largest_phase_step_cli_skips_pairs_with_undefined_phase() {
        let dir = tempfile::tempdir().unwrap();
        let rec = steady_rig::recording_with_largest_phase_step();
        write_parquet(&dir.path().join(&rec.filename), &rec);
        let prefix = "  1  Наибольший скачок фазы 1× между соседними оборотами · ";
        for channel in ["ch0", "ch1"] {
            let cli = Cli::try_parse_from([
                "analyze-phase",
                "1",
                "--dir",
                dir.path().to_str().unwrap(),
                "--channel",
                channel,
                "--list-revolutions",
            ])
            .unwrap();
            let mut out = Vec::new();
            assert_eq!(run(cli, &mut out).unwrap(), ExitCode::SUCCESS);
            let out = String::from_utf8(out).unwrap();
            let mut steps = out.lines().filter_map(|row| row.strip_prefix(prefix));
            assert!(
                out.lines()
                    .any(|row| row.starts_with("  1  оборот 0.040000–0.060000 с"))
            );
            assert!(out.contains("0.000000 LSB @ фаза неопределённа"));
            if channel == "ch0" {
                let (change, bounds) = steps.next().expect(&out).split_once("° · ").unwrap();
                assert_eq!(bounds, "0.040000–0.080000 с");
                assert!(change.starts_with('+') && (change.parse::<f64>().unwrap() - 75.0).abs() < 0.05);
            }
            assert_eq!(steps.next(), None, "{out}");
        }
    }

    #[test]
    fn run_largest_phase_step_prefers_earlier_opposite_change_at_tie() {
        let rec = steady_rig::recording_with_largest_phase_step();
        let (_, _, mut revolutions) = measure_recording_with_revolutions(
            &rec,
            rec.selection.as_ref(),
            RunLimits::default(),
            Channel::Ch0,
        )
        .unwrap();
        let revolutions = &mut revolutions[..4];
        for (revolution, phase) in revolutions.iter_mut().zip([0.0, -1.0, 0.0, 0.5]) {
            revolution.vector.phase = phase;
        }
        assert!(RunRevolution::largest_phase_step(&[]).is_none());
        assert!(RunRevolution::largest_phase_step(&revolutions[..1]).is_none());
        let step = RunRevolution::largest_phase_step(revolutions).unwrap();
        assert_eq!(step.bounds.t_from, revolutions[0].bounds.t_from);
        assert_eq!(step.bounds.t_to, revolutions[1].bounds.t_to);
        assert_eq!(step.change.as_f64(), -1.0);
    }

    #[test]
    fn run_largest_iq_step_cli_reports_phase_reversal_and_earlier_tie() {
        let dir = tempfile::tempdir().unwrap();
        let rec = steady_rig::recording_with_largest_iq_step();
        write_parquet(&dir.path().join(&rec.filename), &rec);
        let prefix = "  1  Наибольшее изменение IQ-вектора 1× между соседними оборотами · ";
        for (channel, expected_distance, expected_bounds) in [
            ("ch0", 2400.0, "0.100000–0.140000 с"),
            ("ch1", 1200.0, "0.060000–0.100000 с"),
        ] {
            let args = [
                "analyze-phase",
                "1",
                "--dir",
                dir.path().to_str().unwrap(),
                "--channel",
                channel,
            ];
            let cli = Cli::try_parse_from(args.into_iter().chain(["--list-revolutions"])).unwrap();
            let mut out = Vec::new();
            assert_eq!(run(cli, &mut out).unwrap(), ExitCode::SUCCESS);
            let out = String::from_utf8(out).unwrap();
            let mut steps = out.lines().filter_map(|row| row.strip_prefix(prefix));
            let (distance, bounds) = steps.next().expect(&out).split_once(" LSB при PGA 1 · ").unwrap();
            assert!(
                (distance.parse::<f64>().unwrap() - expected_distance).abs() < 1.0,
                "{out}"
            );
            assert_eq!(bounds, expected_bounds, "{out}");
            assert_eq!(steps.next(), None, "{out}");

            let mut summary = Vec::new();
            assert_eq!(
                run(Cli::try_parse_from(args).unwrap(), &mut summary).unwrap(),
                ExitCode::SUCCESS
            );
            assert!(!String::from_utf8(summary).unwrap().contains(prefix));
        }
    }

    #[test]
    fn run_half_window_speed_cli() {
        let dir = tempfile::tempdir().unwrap();
        for odd in [false, true] {
            let rec = steady_rig::recording_with_half_window_speed(odd);
            write_parquet(&dir.path().join(&rec.filename), &rec);
            let cli = Cli::try_parse_from([
                "analyze-phase",
                "1",
                "--dir",
                dir.path().to_str().unwrap(),
                "--list-revolutions",
            ])
            .unwrap();
            let mut out = Vec::new();
            assert_eq!(run(cli, &mut out).unwrap(), ExitCode::SUCCESS);
            let out = String::from_utf8(out).unwrap();
            let rpm: Vec<f64> = out
                .lines()
                .filter_map(|row| row.strip_prefix("  1  оборот "))
                .map(|row| {
                    row.split(" · ")
                        .nth(1)
                        .unwrap()
                        .strip_suffix(" об/мин")
                        .unwrap()
                        .parse()
                        .unwrap()
                })
                .collect();
            let mut rows = out
                .lines()
                .filter_map(|row| row.strip_prefix("  1  "))
                .filter(|row| row.starts_with("Сглаженная скорость по половинам окна"));
            steady_rig::assert_half_window_speed_row(rows.next().expect(&out), &rpm, odd);
            assert_eq!(rows.next(), None, "{out}");
        }
    }

    #[test]
    fn run_half_window_iq_cli() {
        let dir = tempfile::tempdir().unwrap();
        for odd in [false, true] {
            let rec = steady_rig::recording_with_half_window_iq(odd);
            write_parquet(&dir.path().join(&rec.filename), &rec);
            for (channel, constant) in [("ch0", true), ("ch1", false)] {
                let cli = Cli::try_parse_from([
                    "analyze-phase",
                    "1",
                    "--dir",
                    dir.path().to_str().unwrap(),
                    "--channel",
                    channel,
                    "--list-revolutions",
                ])
                .unwrap();
                let mut out = Vec::new();
                assert_eq!(run(cli, &mut out).unwrap(), ExitCode::SUCCESS);
                let out = String::from_utf8(out).unwrap();
                let mut rows = out
                    .lines()
                    .filter_map(|row| row.strip_prefix("  1  "))
                    .filter(|row| row.starts_with("Средние векторы 1× по половинам окна"));
                steady_rig::assert_half_window_iq_row(rows.next().expect(&out), constant);
                assert_eq!(rows.next(), None, "{out}");
                assert_eq!(
                    out.lines().filter(|row| row.starts_with("  1  оборот ")).count(),
                    if odd { 9 } else { 8 }
                );
            }
        }
    }

    #[test]
    fn run_half_window_iq_spread_cli() {
        let dir = tempfile::tempdir().unwrap();
        let mut rec = steady_rig::recording_with_half_window_iq_spread();
        let path = dir.path().join(&rec.filename);
        let analyze = || {
            let cli = Cli::try_parse_from([
                "analyze-phase",
                "1",
                "--dir",
                dir.path().to_str().unwrap(),
                "--channel",
                "ch1",
                "--min-revs",
                "2",
                "--list-revolutions",
            ])
            .unwrap();
            let mut out = Vec::new();
            assert_eq!(run(cli, &mut out).unwrap(), ExitCode::SUCCESS);
            String::from_utf8(out).unwrap()
        };
        write_parquet(&path, &rec);
        let out = analyze();
        assert_eq!(
            out.lines().filter(|row| row.starts_with("  1  оборот ")).count(),
            9
        );
        let mut rows = out.lines().filter_map(|row| {
            row.strip_prefix("  1  ")
                .filter(|row| row.starts_with("Разброс IQ 1× по половинам окна"))
        });
        steady_rig::assert_half_window_iq_spread_row(rows.next().expect(&out));
        assert_eq!(rows.next(), None, "{out}");

        rec.selection = Some(Selection {
            t_from: 0.025,
            t_to:   0.093,
        });
        write_parquet(&path, &rec);
        let out = analyze();
        assert_eq!(
            out.lines().filter(|row| row.starts_with("  1  оборот ")).count(),
            2
        );
        assert!(
            out.lines().any(|row| {
                row == "  1  Разброс IQ 1× по половинам окна · первая неопределён · вторая неопределён"
            }),
            "{out}"
        );
    }

    #[test]
    fn run_iq_window_edge_sensitivity_cli() {
        let dir = tempfile::tempdir().unwrap();
        let mut rec = steady_rig::recording_with_iq_window_edges();
        let path = dir.path().join(&rec.filename);
        let mut window = rec.selection.clone().unwrap();
        for (to, count) in [(window.t_to, 5), (0.107, 3), (0.087, 2)] {
            window.t_to = to;
            rec.selection = Some(window.clone());
            write_parquet(&path, &rec);
            let args = [
                "analyze-phase",
                "1",
                "--dir",
                dir.path().to_str().unwrap(),
                "--channel",
                "ch1",
                "--min-revs",
                "2",
            ];
            for list in [true, false] {
                let cli = Cli::try_parse_from(args.into_iter().chain(list.then_some("--list-revolutions")))
                    .unwrap();
                let mut out = Vec::new();
                assert_eq!(run(cli, &mut out).unwrap(), ExitCode::SUCCESS);
                let out = String::from_utf8(out).unwrap();
                let rows = out
                    .lines()
                    .filter_map(|row| row.strip_prefix("  1  "))
                    .filter(|row| row.starts_with(steady_rig::IQ_WINDOW_EDGE_PREFIX));
                if list {
                    assert_eq!(
                        out.lines().filter(|row| row.starts_with("  1  оборот ")).count(),
                        count
                    );
                    steady_rig::assert_iq_window_edge_rows(rows, count);
                } else {
                    assert_eq!(rows.count(), 0, "{out}");
                }
            }
        }
    }

    #[test]
    fn run_revolution_amplitude_trend_cli() {
        let dir = tempfile::tempdir().unwrap();
        for slope in [4000.0, -4000.0, 0.0] {
            let rec = steady_rig::recording_with_amplitude_trend(slope);
            write_parquet(&dir.path().join(&rec.filename), &rec);
            for list in [true, false] {
                let args = [
                    "analyze-phase",
                    "1",
                    "--dir",
                    dir.path().to_str().unwrap(),
                    "--channel",
                    "ch1",
                ];
                let cli = Cli::try_parse_from(args.into_iter().chain(list.then_some("--list-revolutions")))
                    .unwrap();
                let mut out = Vec::new();
                assert_eq!(run(cli, &mut out).unwrap(), ExitCode::SUCCESS);
                let out = String::from_utf8(out).unwrap();
                let rows = out.lines().filter_map(|row| row.strip_prefix("  1  "));
                assert_eq!(
                    rows.clone().filter(|row| row.starts_with("оборот ")).count(),
                    if list { 5 } else { 0 }
                );
                steady_rig::assert_amplitude_trend_rows(rows, list.then_some(slope));
            }
        }
    }

    #[test]
    fn run_revolution_phase_trend_cli() {
        let dir = tempfile::tempdir().unwrap();
        for slope in [Some(500.0), Some(-500.0), Some(0.0), None] {
            let rec = steady_rig::recording_with_phase_trend(slope);
            write_parquet(&dir.path().join(&rec.filename), &rec);
            for list in [true, false] {
                let args = [
                    "analyze-phase",
                    "1",
                    "--dir",
                    dir.path().to_str().unwrap(),
                    "--channel",
                    "ch1",
                ];
                let cli = Cli::try_parse_from(args.into_iter().chain(list.then_some("--list-revolutions")))
                    .unwrap();
                let mut out = Vec::new();
                assert_eq!(run(cli, &mut out).unwrap(), ExitCode::SUCCESS);
                let out = String::from_utf8(out).unwrap();
                let rows = out.lines().filter_map(|row| row.strip_prefix("  1  "));
                if list {
                    assert_eq!(rows.clone().filter(|row| row.starts_with("оборот ")).count(), 5);
                    steady_rig::assert_phase_trend_rows(rows, slope);
                } else {
                    assert!(!out.contains("Линейный тренд фазы 1×"), "{out}");
                }
            }
        }
    }

    #[test]
    fn run_iq_mean_amplitude_ratio_cli() {
        let dir = tempfile::tempdir().unwrap();
        let prefix = "  1  Доля амплитуды 1× после комплексного усреднения · ";
        for (scales, channel, expected) in [
            ([3, -3], "ch0", "100.00 %"),
            ([3, -3], "ch1", "0.00 %"),
            ([3, -1], "ch1", "50.00 %"),
            (
                [0, 0],
                "ch1",
                "не определена (средняя амплитуда оборотов равна нулю)",
            ),
        ] {
            let rec = steady_rig::recording_with_iq_mean_amplitude_ratio(scales);
            write_parquet(&dir.path().join(&rec.filename), &rec);
            let args = [
                "analyze-phase",
                "1",
                "--dir",
                dir.path().to_str().unwrap(),
                "--channel",
                channel,
            ];
            let cli = Cli::try_parse_from(args.into_iter().chain(["--list-revolutions"])).unwrap();
            let mut out = Vec::new();
            assert_eq!(run(cli, &mut out).unwrap(), ExitCode::SUCCESS);
            let out = String::from_utf8(out).unwrap();
            assert_eq!(
                out.lines().filter(|row| row.starts_with("  1  оборот ")).count(),
                8
            );
            let mut ratios = out.lines().filter_map(|row| row.strip_prefix(prefix));
            assert_eq!(ratios.next(), Some(expected), "{out}");
            assert_eq!(ratios.next(), None, "{out}");

            let mut summary = Vec::new();
            assert_eq!(
                run(Cli::try_parse_from(args).unwrap(), &mut summary).unwrap(),
                ExitCode::SUCCESS
            );
            assert!(!String::from_utf8(summary).unwrap().contains(prefix));
        }
    }

    #[test]
    fn revolution_iq_distance_cli() {
        let dir = tempfile::tempdir().unwrap();
        let rec = steady_rig::recording_with_revolution_iq_outlier();
        write_parquet(&dir.path().join(&rec.filename), &rec);

        for (channel, farthest) in [("ch1", 3), ("ch0", 2)] {
            let cli = Cli::try_parse_from([
                "analyze-phase",
                "--dir",
                dir.path().to_str().unwrap(),
                "--list-revolutions",
                "--channel",
                channel,
                "1",
            ])
            .unwrap();
            let mut out = Vec::new();
            assert_eq!(run(cli, &mut out).unwrap(), ExitCode::SUCCESS);
            let out = String::from_utf8(out).unwrap();
            let rows: Vec<_> = out.lines().filter(|line| line.contains("  оборот ")).collect();
            assert_eq!(rows.len(), 8, "{out}");
            for (rev, row) in (2..10).zip(rows) {
                let seconds = |index| f64::from(index) / 50.0;
                assert!(row.starts_with(&format!(
                    "  1  оборот {:.6}–{:.6} с",
                    seconds(rev),
                    seconds(rev + 1)
                )));
                let (_, distance) = row.split_once(" · расстояние до среднего IQ ").unwrap();
                let expected = match (channel, rev == farthest) {
                    ("ch1", true) => steady_rig::OUTLIER_IQ_DISTANCE,
                    ("ch1", false) => "225.003196 LSB при PGA 1",
                    _ => "0.000000 LSB при PGA 1",
                };
                let marker = if rev == farthest {
                    " · максимум"
                } else {
                    ""
                };
                assert_eq!(distance, format!("{expected}{marker}"), "{row}");
            }
        }
    }

    #[test]
    fn run_longest_saturated_revolution_sequence_cli() {
        const LABEL: &str = "Самая длинная последовательность с насыщением ADS1256";
        let dir = tempfile::tempdir().unwrap();
        let rec = steady_rig::recording_with_saturated_revolution_sequences();
        write_parquet(&dir.path().join("001.parquet"), &rec);

        for (channel, sequence) in [
            ("ch0", "оборотов 2 · 0.100000–0.140000 с"),
            ("ch1", "оборотов 3 · 0.140000–0.200000 с"),
        ] {
            let cli = Cli::try_parse_from([
                "analyze-phase",
                "--dir",
                dir.path().to_str().unwrap(),
                "--list-revolutions",
                "--channel",
                channel,
                "1",
            ])
            .unwrap();
            let mut out = Vec::new();
            assert_eq!(run(cli, &mut out).unwrap(), ExitCode::SUCCESS);
            let out = String::from_utf8(out).unwrap();
            let rows: Vec<_> = out.lines().filter(|line| line.contains(LABEL)).collect();
            assert_eq!(rows, [format!("  1  {LABEL} · {sequence}")], "{out}");
        }
    }

    #[test]
    fn run_saturated_revolution_count_cli() {
        let dir = tempfile::tempdir().unwrap();
        let rec = steady_rig::recording_with_run_saturated_revolutions();
        let period = rec.kp_ticks[1] - rec.kp_ticks[0];
        write_parquet(&dir.path().join("001.parquet"), &rec);

        for (channel, total, saturated_revolutions) in
            [("ch0", 1, &[(5, 1)][..]), ("ch1", 5, &[(3, 2), (4, 1)][..])]
        {
            let cli = Cli::try_parse_from([
                "analyze-phase",
                "--dir",
                dir.path().to_str().unwrap(),
                "--list-revolutions",
                "--channel",
                channel,
                "1",
            ])
            .unwrap();
            let mut out = Vec::new();
            assert_eq!(run(cli, &mut out).unwrap(), ExitCode::SUCCESS);
            let out = String::from_utf8(out).unwrap();
            assert!(
                out.contains(&format!("Насыщение ADS1256 · число предельных отсчётов {total}")),
                "{out}"
            );
            assert!(
                out.contains(&format!(
                    "Полные обороты с насыщением ADS1256 · {} из 8",
                    saturated_revolutions.len()
                )),
                "{out}"
            );
            let rows = out
                .lines()
                .filter_map(|line| line.split_once("  оборот ").map(|(_, row)| row))
                .collect::<Vec<_>>();
            assert_eq!(rows.len(), 8, "{out}");
            let seconds = |revolution| (revolution * period) as f64 / SYSTIMER_HZ;
            for (row, revolution) in rows.into_iter().zip(2..10) {
                assert!(
                    row.starts_with(&format!(
                        "{:.6}–{:.6} с · ",
                        seconds(revolution),
                        seconds(revolution + 1)
                    )),
                    "{row}"
                );
                let measurement = row.split_once(" · насыщение ADS1256 · число предельных отсчётов ");
                let count = measurement.map(|(_, suffix)| {
                    let (count, _) = suffix.split_once(" · ").unwrap();
                    count.parse::<usize>().unwrap()
                });
                let expected = saturated_revolutions
                    .iter()
                    .find_map(|&(r, count)| (r == revolution).then_some(count));
                assert_eq!(count, expected, "{row}");
            }
        }
    }

    #[test]
    fn lists_plateaus_separated_by_acceleration_without_capture_loss() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("001.parquet");
        let mut rec = steady_rig::recording_with_acceleration();
        // Плато 3000 об/мин начинается на 95-й метке (90 медленных оборотов и 4 переходных).
        let fast_start = rec.kp_ticks[94];
        for sample in rec.samples.iter_mut().filter(|sample| sample.tick >= fast_start) {
            let revolution = rec.kp_ticks.partition_point(|&tick| tick <= sample.tick);
            let scale = if revolution % 2 == 0 { 1.1 } else { 0.9 };
            sample.ch0 = AdcCount((f64::from(sample.ch0.as_i32()) * scale).round() as i32);
        }
        write_parquet(&path, &rec);
        let limits = RunLimits::default();
        let cli = Cli::try_parse_from(["analyze-phase", "--list-windows"]).unwrap();
        let analysis = analyze(&path, limits, cli.channel.into(), cli.mode(), None).unwrap();
        assert!(analysis.rejected_segments.is_empty());
        let windows = analysis.rows;
        let [slow, fast] = windows.as_slice() else {
            panic!("ожидались два плато, найдено {}", windows.len());
        };
        let slow_text = slow.to_string();
        let fast_text = fast.to_string();
        assert!(slow_text.contains("полные обороты 0.040–3.705 с"), "{slow_text}");
        assert!(fast_text.contains("полные обороты 3.828–6.720 с"), "{fast_text}");
        assert!((slow.run.rpm.as_f64() - 1500.0).abs() < 5.0, "{slow_text}");
        assert!((fast.run.rpm.as_f64() - 3000.0).abs() < 5.0, "{fast_text}");
        assert!((slow.run.vector.amplitude - 700.0).abs() < 15.0, "{slow_text}");
        assert!((fast.run.vector.amplitude - 1200.0).abs() < 35.0, "{fast_text}");
        // Допуск CV оставляет на краях окна обороты перестройки PLL.
        // Их фазы тоже входят в разброс, наряду с модуляцией быстрого плато.
        assert!((slow.run.iq_std - 87.2).abs() < 1.0, "{slow_text}");
        assert!((fast.run.iq_std - 268.7).abs() < 1.0, "{fast_text}");
        assert!(slow_text.contains(&format!("разброс IQ {:.2} LSB", slow.run.iq_std)));
        assert!(fast_text.contains(&format!("разброс IQ {:.2} LSB", fast.run.iq_std)));
        assert!(!slow_text.contains("кандидат автовыбора"), "{slow_text}");
        assert!(fast_text.contains("кандидат автовыбора"), "{fast_text}");

        let automatic = analyze(&path, limits, Channel::Ch0, Measure, None).unwrap().rows;
        assert_eq!(automatic[0].bounds, fast.bounds);
        assert_eq!(automatic[0].run.vector, fast.run.vector);
        assert_eq!(automatic[0].run.iq_std, fast.run.iq_std);
    }

    #[test]
    fn lists_rejected_verified_segments_and_the_automatic_plateau() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("001.parquet");
        let mut rec = steady_rig::recording_with_rejected_segments();
        write_parquet(&path, &rec);

        let cli = Cli::try_parse_from([
            "analyze-phase",
            "--list-windows",
            "--cv",
            "0.01",
            "--min-revs",
            "5",
        ])
        .unwrap();
        let limits = RunLimits::new(cli.cv, cli.min_revs).unwrap();
        let analysis = analyze(&path, limits, cli.channel.into(), cli.mode(), None).unwrap();
        let labels = |analysis: &super::Analysis| {
            analysis
                .rejected_segments
                .iter()
                .map(ToString::to_string)
                .collect::<Vec<_>>()
        };
        let rejected = labels(&analysis);
        assert_eq!(
            rejected,
            [
                "Подтверждённый участок 0.000000–0.079500 с · нет пригодного окна · полных оборотов подряд — 2, нужно 5",
                "Подтверждённый участок 0.080000–0.435500 с · нет пригодного окна · разброс скорости превышает CV 1.00 % во всех окнах от 5 оборотов",
            ]
        );
        let [plateau] = analysis.rows.as_slice() else {
            panic!(
                "ожидалось одно стационарное окно, найдено {}",
                analysis.rows.len()
            );
        };
        let label = plateau.to_string();
        assert!(label.contains("полные обороты 0.456–0.656 с"), "{label}");
        assert!(label.contains("кандидат автовыбора"), "{label}");
        let automatic = analyze(&path, limits, Channel::Ch0, Measure, None).unwrap();
        assert!(automatic.rejected_segments.is_empty());
        assert_eq!(automatic.rows[0].bounds, plateau.bounds);
        assert_eq!(automatic.rows[0].run.vector, plateau.run.vector);
        assert_eq!(automatic.rows[0].run.iq_std, plateau.run.iq_std);

        // Если журнал покрывает лишь первые два участка, список сохраняет обе причины.
        let capture = rec.capture.as_mut().unwrap();
        capture.journal_coverage.as_mut().unwrap().end = *capture.periods[2].ticks.start();
        write_parquet(&path, &rec);
        let analysis = analyze(&path, limits, Channel::Ch0, ListWindows, None).unwrap();
        assert!(analysis.rows.is_empty());
        assert_eq!(labels(&analysis), rejected);
        assert!(analyze(&path, limits, Channel::Ch0, Measure, None).is_err());
    }

    #[test]
    fn synthetic_legacy_parquet_phase() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("001.parquet");
        let schema = Arc::new(Schema::new(vec![
            Field::new("ch0", DataType::Int32, false),
            Field::new("ch1", DataType::Int32, false),
            Field::new("flags", DataType::UInt8, false),
        ]));
        let start_tick = u64::from(u32::MAX) + 42;
        let step = 8_000;
        let samples_per_rev = 40;
        let n = 16 * samples_per_rev + 1;
        let values: Int32Array = (0..n)
            .map(|i| {
                let theta = TAU * i as f64 / samples_per_rev as f64;
                (4.0 * 1200.0 * (theta - 35_f64.to_radians()).cos()).round() as i32
            })
            .collect();
        let flags: UInt8Array = (0..n)
            .map(|i| {
                if i % samples_per_rev < 2 {
                    Sample::KEYPHASOR_LEVEL_FLAG
                } else {
                    0
                }
            })
            .collect();
        let batch = RecordBatch::try_new(
            schema.clone(),
            vec![
                Arc::new(values),
                Arc::new(Int32Array::from(vec![0; n as usize])),
                Arc::new(flags),
            ],
        )
        .unwrap();

        for with_kp_metadata in [true, false] {
            let mut metadata = vec![
                KeyValue::new("sample_rate".into(), "2000".to_string()),
                KeyValue::new("start_tick".into(), start_tick.to_string()),
                KeyValue::new("pga".into(), "4".to_string()),
            ];
            if with_kp_metadata {
                let ticks: Vec<_> = (0..n)
                    .step_by(samples_per_rev as usize)
                    .map(|i| start_tick + i * step)
                    .collect();
                metadata.push(KeyValue::new(
                    "kp_ticks".into(),
                    serde_json::to_string(&ticks).unwrap(),
                ));
            }
            let props = WriterProperties::builder()
                .set_key_value_metadata(Some(metadata))
                .build();
            let mut writer =
                ArrowWriter::try_new(std::fs::File::create(&path).unwrap(), schema.clone(), Some(props))
                    .unwrap();
            writer.write(&batch).unwrap();
            writer.close().unwrap();

            let limits = RunLimits::default();
            let measured = analyze(&path, limits, Channel::Ch0, Measure, None).unwrap().rows;
            let result = measured[0].run;
            assert!(result.capture_report().ends_with("шкала времени восстановлена по номиналу"));
            let bounds = &measured[0].bounds;
            assert_eq!(result.revolutions, 15);
            assert!((result.rpm.as_f64() - 3000.0).abs() < 0.01, "rpm={}", result.rpm);
            assert!((result.vector.amplitude - 1200.0).abs() < 0.1, "{result}");
            assert!((result.vector.phase_deg() - 35.0).abs() < 0.05, "{result}");
            assert!(result.phase_std.unwrap().to_degrees().as_f64() < 0.05, "{result}");
            assert!((bounds.t_from - 0.02).abs() < 1e-8);
            assert!((bounds.t_to - 0.32).abs() < 1e-8);

            let analysis = analyze(&path, limits, Channel::Ch0, ListWindows, None).unwrap();
            assert!(analysis.rejected_segments.is_empty());
            let windows = analysis.rows;
            assert_eq!(windows.len(), 1);
            assert!(windows[0].kind == WindowKind::AutoCandidate);
            assert_eq!(&windows[0].bounds, bounds);
            assert_eq!(windows[0].run.vector, result.vector);
            assert_eq!(windows[0].run.iq_std, result.iq_std);

            let rec = load_recording(&path).unwrap();
            write_parquet(&path, &rec);
            let resaved = load_recording(&path).unwrap();
            assert!(resaved.ticks_reconstructed);
            assert_eq!(resaved.samples[0].tick, start_tick);
        }
    }
}
