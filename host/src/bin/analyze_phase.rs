/// CLI для анализа фазы и амплитуды 1x из parquet-записей виброметра.
///
/// Алгоритм:
/// 1. Читаем kp_ticks из metadata файла (или детектируем фронты по flags).
/// 2. Запускаем PLL → список PllPoint (aligned_tick, период).
/// 3. Ищем непрерывный участок с постоянной скоростью (CV периода < threshold).
/// 4. IQ-демодуляция 1x по каждому обороту участка.
/// 5. Усреднение амплитуды + circular mean фазы.
use std::f64::consts::PI;
use std::path::{
    Path,
    PathBuf,
};

use clap::Parser;
use vibro_analysis::signal::pll::{
    PllParams,
    PllPoint,
    interpolate_phase,
    run_pll,
};
use vibro_protocol::Sample;
use vibro_receiver::recording_file::{
    SYSTIMER_HZ,
    load_recording,
};
use vibro_types::SampleRateHz;

// --------------------------------------------------------------------------- //
// CLI

#[derive(Parser)]
#[command(
    name = "analyze-phase",
    about = "Анализ фазы и амплитуды 1x из parquet-записей виброметра"
)]
struct Cli {
    /// Номера записей (например: 91 92 93 94). Без аргументов — все файлы.
    nums: Vec<u32>,

    /// Директория с записями
    #[arg(long, default_value = "recordings")]
    dir: PathBuf,

    /// Порог CV периода для поиска стационарного участка (доля, напр. 0.01 = 1%)
    #[arg(long, default_value_t = 0.01)]
    cv: f64,

    /// Минимальное число оборотов в стационарном участке
    #[arg(long, default_value_t = 10)]
    min_revs: usize,
}

// --------------------------------------------------------------------------- //
// Keyphasor: rising edges из flags

/// Rising edge (0→2) по флагам keyphasor (bit1 = KEYPHASOR_LEVEL_FLAG = 0x02).
/// Используется когда kp_ticks в metadata отсутствуют.
fn detect_kp_ticks_from_flags(samples: &[Sample]) -> Vec<u64> {
    let mut ticks = Vec::new();
    let mut prev_level = false;
    for s in samples {
        let level = s.keyphasor_level();
        if level && !prev_level {
            ticks.push(s.tick);
        }
        prev_level = level;
    }
    ticks
}

// --------------------------------------------------------------------------- //
// Поиск стационарного участка

/// Возвращает (start_idx, end_idx) в массиве pll — диапазон оборотов с CV < threshold.
/// Ищет наибольший непрерывный участок.
fn find_steady_segment(pll: &[PllPoint], cv_threshold: f64, min_revs: usize) -> Option<(usize, usize)> {
    // periods[i] = pll[i+1].smooth_period
    let periods: Vec<f64> = pll.windows(2).map(|w| w[0].smooth_period).collect();
    let n = periods.len();

    let mut best: Option<(usize, usize)> = None;
    let mut best_len = 0;

    let mut i = 0;
    while i < n {
        let mut j = i + 1;
        while j <= n {
            let seg = &periods[i..j];
            let mean = seg.iter().copied().sum::<f64>() / seg.len() as f64;
            let std = (seg.iter().map(|&p| (p - mean).powi(2)).sum::<f64>() / seg.len() as f64).sqrt();
            if std / mean < cv_threshold {
                j += 1;
            } else {
                break;
            }
        }
        let seg_len = j - 1 - i;
        if seg_len >= min_revs && seg_len > best_len {
            best_len = seg_len;
            // pll индексы: обороты i..i+seg_len, границы pll[i]..pll[i+seg_len]
            best = Some((i, i + seg_len));
        }
        i += 1;
    }
    best
}

// --------------------------------------------------------------------------- //
// IQ-демодуляция 1x

/// IQ-демодуляция 1x для одного оборота [pll[k]..pll[k+1]).
/// Возвращает (amplitude, phase_rad).
///
/// phase=0 → пик вибрации совпадает с keyphasor mark.
/// amplitude × 2 т.к. ‹cos²θ› = 0.5
fn iq_1x_rev(samples: &[Sample], pll: &[PllPoint], rev_k: usize, pga: f64) -> (f64, f64) {
    let tick_from = pll[rev_k].aligned_tick;
    let tick_to = pll[rev_k + 1].aligned_tick;

    let mut i_sum = 0.0f64;
    let mut q_sum = 0.0f64;
    let mut n = 0usize;

    for s in samples {
        let t = s.tick as f64;
        if t < tick_from || t >= tick_to {
            continue;
        }
        let theta = interpolate_phase(pll, s.tick, SYSTIMER_HZ).1;
        let (sin_t, cos_t) = theta.sin_cos();
        let ch0 = s.ch0.as_f64() / pga;
        i_sum += ch0 * cos_t;
        q_sum += ch0 * sin_t;
        n += 1;
    }

    if n == 0 {
        return (0.0, 0.0);
    }
    let c = n as f64;
    let amp = 2.0 * (i_sum / c).hypot(q_sum / c);
    let phase = (q_sum / c).atan2(i_sum / c);
    (amp, phase)
}

// --------------------------------------------------------------------------- //
// Circular mean фазы

fn circular_mean_deg(phases_rad: &[f64]) -> f64 {
    let sin_m: f64 = phases_rad.iter().map(|&p| p.sin()).sum::<f64>() / phases_rad.len() as f64;
    let cos_m: f64 = phases_rad.iter().map(|&p| p.cos()).sum::<f64>() / phases_rad.len() as f64;
    sin_m.atan2(cos_m).to_degrees().rem_euclid(360.0)
}

fn circular_std_deg(phases_rad: &[f64], mean_rad: f64) -> f64 {
    let variance: f64 = phases_rad
        .iter()
        .map(|&p| {
            let d = p - mean_rad;
            // Нормализация в [-π, π]
            let d = d - (d / (2.0 * PI)).round() * (2.0 * PI);
            d * d
        })
        .sum::<f64>()
        / phases_rad.len() as f64;
    variance.sqrt().to_degrees()
}

// --------------------------------------------------------------------------- //
// Анализ одной записи

struct AnalysisResult {
    num:       u32,
    rpm:       f64,
    revs:      usize,
    amp:       f64,
    phase_deg: f64,
    phase_std: f64,
    t_start_s: f64,
    t_end_s:   f64,
}

fn analyze(path: &Path, num: u32, cv: f64, min_revs: usize) -> Result<AnalysisResult, String> {
    let rec = load_recording(path, Some(SampleRateHz(7500)));
    if rec.samples.is_empty() {
        return Err("пустой файл".into());
    }

    // Keyphasor ticks: из metadata или детектируем из flags
    let kp_ticks = if !rec.kp_ticks.is_empty() {
        rec.kp_ticks
    } else {
        detect_kp_ticks_from_flags(&rec.samples)
    };

    if kp_ticks.len() < 4 {
        return Err(format!("слишком мало KP-событий: {}", kp_ticks.len()));
    }

    // PLL
    let pll = run_pll(&kp_ticks, &PllParams::default_16mhz());
    if pll.len() < min_revs + 1 {
        return Err(format!("мало оборотов: {}", pll.len()));
    }

    // Стационарный участок
    let (seg_start, seg_end) = find_steady_segment(&pll, cv, min_revs)
        // Смягчаем: CV×2, min_revs/2
        .or_else(|| find_steady_segment(&pll, cv * 2.0, min_revs / 2))
        .ok_or("стационарный участок не найден")?;

    let revs = seg_end - seg_start;
    let mean_period: f64 = pll[seg_start..seg_end]
        .iter()
        .map(|p| p.smooth_period)
        .sum::<f64>()
        / revs as f64;
    let rpm = 60.0 * SYSTIMER_HZ / mean_period;

    // IQ по каждому обороту участка
    let start_tick = rec.samples[0].tick;
    let pga = f64::from(rec.pga);
    let mut amps = Vec::with_capacity(revs);
    let mut phases = Vec::with_capacity(revs);
    for k in seg_start..seg_end {
        let (amp, phase) = iq_1x_rev(&rec.samples, &pll, k, pga);
        amps.push(amp);
        phases.push(phase);
    }

    let mean_amp = amps.iter().copied().sum::<f64>() / amps.len() as f64;
    let phase_deg = circular_mean_deg(&phases);
    let mean_rad = phase_deg.to_radians();
    let phase_std = circular_std_deg(&phases, mean_rad);

    let t_start_s = (pll[seg_start].aligned_tick - start_tick as f64) / SYSTIMER_HZ;
    let t_end_s = (pll[seg_end].aligned_tick - start_tick as f64) / SYSTIMER_HZ;

    Ok(AnalysisResult {
        num,
        rpm,
        revs,
        amp: mean_amp,
        phase_deg,
        phase_std,
        t_start_s,
        t_end_s,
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

    println!(
        "{:>3}  {:<16}  {:>6}  {:>5}  {:>12}  {:>7}  {:>5}  Участок, с",
        "#", "Комментарий", "RPM", "Обор", "Амп (LSB)", "Фаза°", "±σ°"
    );
    println!("{}", "-".repeat(80));

    for (num, path) in targets {
        let key = format!("{:03}.parquet", num);
        let comment = comments.get(&key).map(|s| s.as_str()).unwrap_or("—");

        match analyze(&path, num, cli.cv, cli.min_revs) {
            Ok(r) => {
                println!(
                    "{:>3}  {:<16}  {:>6.1}  {:>5}  {:>12.1}  {:>7.1}  {:>5.1}  {:.1}–{:.1} с",
                    r.num, comment, r.rpm, r.revs, r.amp, r.phase_deg, r.phase_std, r.t_start_s, r.t_end_s,
                )
            }
            Err(e) => println!("{:>3}  {:<16}  ОШИБКА: {}", num, comment, e),
        }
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

    use super::analyze;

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

            let result = analyze(&path, 1, 0.01, 10).unwrap();
            assert_eq!(result.revs, 15);
            assert!((result.rpm - 3000.0).abs() < 0.01, "rpm={}", result.rpm);
            assert!((result.amp - 1200.0).abs() < 0.1, "amp={}", result.amp);
            assert!(
                (result.phase_deg - 35.0).abs() < 0.05,
                "phase={}",
                result.phase_deg
            );
            assert!(result.phase_std < 0.05, "phase std={}", result.phase_std);
            assert!((result.t_start_s - 0.02).abs() < 1e-8);
            assert!((result.t_end_s - 0.32).abs() < 1e-8);
        }
    }
}
