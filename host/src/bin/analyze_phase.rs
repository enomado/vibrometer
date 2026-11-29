//! CLI для анализа фазы и амплитуды 1× из Parquet-записей виброметра.
use std::path::{
    Path,
    PathBuf,
};

use clap::Parser;
use vibro_receiver::order_tracking::Channel;
use vibro_receiver::recording_file::{
    Selection,
    try_load_recording,
};
use vibro_receiver::run_estimate::{
    MAX_RPM_CV,
    MIN_REVOLUTIONS,
    RunLimits,
    RunMeasurement,
    measure_recording,
};
use vibro_types::SampleRateHz;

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
}

fn analyze(path: &Path, limits: RunLimits) -> anyhow::Result<(RunMeasurement, Selection)> {
    let rec = try_load_recording(path, Some(SampleRateHz(7500)))?;
    let ([run], bounds) = measure_recording(&rec, rec.selection.as_ref(), limits, [Channel::Ch0])?;
    Ok((run, bounds))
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

        match analyze(&path, limits) {
            Ok((run, bounds)) => {
                measured = true;
                println!(
                    "{num:>3}  {comment:<16}  {run} · полные обороты {:.3}–{:.3} с · {}",
                    bounds.t_from,
                    bounds.t_to,
                    run.capture_report()
                );
                if let Some(warning) = run.iq_warning() {
                    println!("{num:>3}  {warning}");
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

    use super::{
        RunLimits,
        analyze,
    };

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

            let (result, bounds) = analyze(&path, RunLimits::default()).unwrap();
            assert_eq!(result.revolutions, 15);
            assert!((result.rpm.as_f64() - 3000.0).abs() < 0.01, "rpm={}", result.rpm);
            assert!((result.vector.amplitude - 1200.0).abs() < 0.1, "{result}");
            assert!((result.vector.phase_deg() - 35.0).abs() < 0.05, "{result}");
            assert!(result.phase_std.unwrap().to_degrees().as_f64() < 0.05, "{result}");
            assert!((bounds.t_from - 0.02).abs() < 1e-8);
            assert!((bounds.t_to - 0.32).abs() < 1e-8);
        }
    }
}
