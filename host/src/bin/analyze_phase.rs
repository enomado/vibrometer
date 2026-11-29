//! CLI для анализа фазы и амплитуды 1× из Parquet-записей виброметра.
use std::fmt;
use std::path::{
    Path,
    PathBuf,
};

use clap::Parser;
use vibro_receiver::order_tracking::Channel;
#[cfg(test)]
use vibro_receiver::recording_file;
use vibro_receiver::recording_file::{
    Selection,
    try_load_recording,
};
use vibro_receiver::run_estimate::{
    MAX_RPM_CV,
    MIN_REVOLUTIONS,
    RejectedSegment,
    RunLimits,
    RunMeasurement,
    SteadyWindow,
    find_steady_windows_with_diagnostics,
    measure_recording,
};
use vibro_types::SampleRateHz;

#[cfg(test)]
#[allow(dead_code)]
#[path = "../../tests/support/steady_rig.rs"]
mod steady_rig;

// --------------------------------------------------------------------------- //
// CLI

#[derive(Parser)]
#[command(
    name = "analyze-phase",
    about = "Анализ 1× в сохранённом выделении или на самом длинном стационарном участке записи"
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

    /// Показать окна по всей записи, кандидата автовыбора и причины отказа по участкам.
    #[arg(long)]
    list_windows: bool,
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
            "{} · полные обороты {:.3}–{:.3} с · {}",
            self.run,
            self.bounds.t_from,
            self.bounds.t_to,
            self.run.capture_report()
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
}

fn analyze(path: &Path, limits: RunLimits, list_windows: bool) -> anyhow::Result<Analysis> {
    let rec = try_load_recording(path, Some(SampleRateHz(7500)))?;
    if list_windows {
        let search = find_steady_windows_with_diagnostics(&rec, limits)?;
        let candidate = SteadyWindow::longest(&search.windows);
        let rows = search
            .windows
            .iter()
            .map(|window| {
                AnalysisRow {
                    run:    *window.measurement(Channel::Ch0),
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
        });
    }

    let ([run], bounds) = measure_recording(&rec, rec.selection.as_ref(), limits, [Channel::Ch0])?;
    Ok(Analysis {
        rows: vec![AnalysisRow {
            run,
            bounds,
            kind: WindowKind::Measured,
        }],
        ..Default::default()
    })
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

fn main() {
    let cli = Cli::parse();
    let Some(limits) = RunLimits::new(cli.cv, cli.min_revs) else {
        eprintln!("CV должен быть конечным и больше нуля, число оборотов должно быть не меньше 2");
        std::process::exit(2);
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
        std::process::exit(1);
    }

    println!("Амплитуды приведены к PGA 1. ± показывает разброс по оборотам.");

    let mut measured = false;
    for (num, path) in targets {
        let key = format!("{:03}.parquet", num);
        let comment = comments.get(&key).map(|s| s.as_str()).unwrap_or("—");

        match analyze(&path, limits, cli.list_windows) {
            Ok(analysis) => {
                if analysis.rows.is_empty() {
                    println!("{num:>3}  {comment:<16}  ОШИБКА: {}", limits.no_steady_window());
                } else {
                    measured = true;
                }
                for row in analysis.rows {
                    println!("{num:>3}  {comment:<16}  {row}");
                    if let Some(warning) = row.run.iq_warning() {
                        println!("{num:>3}  {warning}");
                    }
                }
                for segment in analysis.rejected_segments {
                    println!("{num:>3}  {comment:<16}  {segment}");
                }
            }
            Err(e) => println!("{:>3}  {:<16}  ОШИБКА: {}", num, comment, e),
        }
    }
    if !measured {
        std::process::exit(1);
    }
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
    use vibro_protocol::Sample;
    use vibro_receiver::recording_file::write_parquet;
    use vibro_types::AdcCount;

    use super::{
        Cli,
        Parser,
        RunLimits,
        WindowKind,
        analyze,
        steady_rig,
    };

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
        let analysis = analyze(&path, limits, cli.list_windows).unwrap();
        assert!(analysis.rejected_segments.is_empty());
        let windows = analysis.rows;
        let [first, second] = windows.as_slice() else {
            panic!("ожидались два стационарных окна, найдено {}", windows.len());
        };
        assert_eq!(first.bounds, fast);
        assert_eq!(second.bounds, slow);
        let first_text = first.to_string();
        let second_text = second.to_string();
        assert!(first_text.contains("3000.0 об/мин · 10 обор."), "{first_text}");
        assert!(
            first_text.contains("полные обороты 0.020–0.220 с"),
            "{first_text}"
        );
        assert!(first_text.contains("кандидат автовыбора"), "{first_text}");
        assert!((first.run.vector.amplitude - 1200.0).abs() < 1.0, "{first_text}");
        assert!((first.run.iq_std - 126.5).abs() < 1.0, "{first_text}");
        assert!(first_text.contains(&format!("разброс IQ {:.2} LSB", first.run.iq_std)));
        assert!(second_text.contains("1500.0 об/мин · 6 обор."), "{second_text}");
        assert!(
            second_text.contains("полные обороты 0.280–0.520 с"),
            "{second_text}"
        );
        assert!(second_text.contains("разброс IQ"), "{second_text}");
        assert!(!second_text.contains("кандидат автовыбора"), "{second_text}");
        assert!((second.run.vector.amplitude - 700.0).abs() < 0.1, "{second_text}");
        assert!(second.run.iq_std < 0.1, "{second_text}");

        let automatic = analyze(&path, limits, false).unwrap().rows;
        assert_eq!(automatic[0].bounds, first.bounds);
        assert_eq!(automatic[0].run.vector, first.run.vector);
        assert_eq!(automatic[0].run.iq_std, first.run.iq_std);

        rec.selection = Some(slow);
        write_parquet(&path, &rec);
        let selected = analyze(&path, limits, false).unwrap().rows;
        assert_eq!(selected[0].bounds, second.bounds);
        let windows_with_selection = analyze(&path, limits, true).unwrap().rows;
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
        let windows = analyze(&path, limits, true).unwrap().rows;
        let [first, second] = windows.as_slice() else {
            panic!("ожидались два плато, найдено {}", windows.len());
        };
        assert_eq!(first.bounds, fast);
        assert!(first.to_string().ends_with(WARNING));
        assert_eq!(second.bounds, slow);
        assert!(!second.to_string().contains("Насыщение ADS1256"));

        let automatic = analyze(&path, limits, false).unwrap().rows;
        assert_eq!(automatic[0].bounds, fast);
        assert!(automatic[0].to_string().ends_with(WARNING));

        rec.selection = Some(slow.clone());
        write_parquet(&path, &rec);
        let selected = analyze(&path, limits, false).unwrap().rows;
        assert_eq!(selected[0].bounds, slow);
        assert!(!selected[0].to_string().contains("Насыщение ADS1256"));
        let windows = analyze(&path, limits, true).unwrap().rows;
        assert_eq!(windows[0].to_string(), first.to_string());
        assert_eq!(windows[1].to_string(), second.to_string());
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
        let analysis = analyze(&path, limits, cli.list_windows).unwrap();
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

        let automatic = analyze(&path, limits, false).unwrap().rows;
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
        let analysis = analyze(&path, limits, cli.list_windows).unwrap();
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
        let automatic = analyze(&path, limits, false).unwrap();
        assert!(automatic.rejected_segments.is_empty());
        assert_eq!(automatic.rows[0].bounds, plateau.bounds);
        assert_eq!(automatic.rows[0].run.vector, plateau.run.vector);
        assert_eq!(automatic.rows[0].run.iq_std, plateau.run.iq_std);

        // Если журнал покрывает лишь первые два участка, список сохраняет обе причины.
        let capture = rec.capture.as_mut().unwrap();
        capture.journal_coverage.as_mut().unwrap().end = *capture.periods[2].ticks.start();
        write_parquet(&path, &rec);
        let analysis = analyze(&path, limits, true).unwrap();
        assert!(analysis.rows.is_empty());
        assert_eq!(labels(&analysis), rejected);
        assert!(analyze(&path, limits, false).is_err());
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
            let measured = analyze(&path, limits, false).unwrap().rows;
            let result = measured[0].run;
            let bounds = &measured[0].bounds;
            assert_eq!(result.revolutions, 15);
            assert!((result.rpm.as_f64() - 3000.0).abs() < 0.01, "rpm={}", result.rpm);
            assert!((result.vector.amplitude - 1200.0).abs() < 0.1, "{result}");
            assert!((result.vector.phase_deg() - 35.0).abs() < 0.05, "{result}");
            assert!(result.phase_std.unwrap().to_degrees().as_f64() < 0.05, "{result}");
            assert!((bounds.t_from - 0.02).abs() < 1e-8);
            assert!((bounds.t_to - 0.32).abs() < 1e-8);

            let analysis = analyze(&path, limits, true).unwrap();
            assert!(analysis.rejected_segments.is_empty());
            let windows = analysis.rows;
            assert_eq!(windows.len(), 1);
            assert!(windows[0].kind == WindowKind::AutoCandidate);
            assert_eq!(&windows[0].bounds, bounds);
            assert_eq!(windows[0].run.vector, result.vector);
            assert_eq!(windows[0].run.iq_std, result.iq_std);
        }
    }
}
