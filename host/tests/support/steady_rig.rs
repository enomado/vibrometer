use std::f64::consts::TAU;
use std::ops::RangeInclusive;

use vibro_protocol::{
    CaptureEpoch,
    CaptureEvent,
    CaptureLoss,
    CaptureLossKind,
    CaptureState,
    Sample,
};
use vibro_types::{
    AdcCount,
    SampleRateHz,
};

use super::recording_file::{
    ReceivedFrameGap,
    ReceivedPeriod,
    Recording,
    RecordingCapture,
    SYSTIMER_HZ,
    Selection,
};

const BASE: u64 = 1 << 32;
const FAST_REV: u64 = 320_000;
const SLOW_REV: u64 = 640_000;
const FAST_END: u64 = BASE + 11 * FAST_REV;
const SLOW_START: u64 = BASE + 12 * FAST_REV;
const END: u64 = SLOW_START + 7 * SLOW_REV;
const SAMPLE_STEP: usize = 8000;
const RAMP_PERIODS: [u64; 8] = [
    1_152_000, 1_024_000, 896_000, 768_000, 640_000, 512_000, 384_000, 320_000,
];
const SPEED_EXCURSION: [(u64, u64, f64, f64); 3] = [
    (55, FAST_REV, 1200.0, 0.6),
    (8, 328_000, 1200.0, 0.6),
    (55, FAST_REV, 1200.0, 0.6),
];

pub(super) fn recording_with_two_plateaus() -> Recording {
    recording_with_plateaus(&[
        (BASE..=FAST_END, FAST_REV, 1200.0, 0.6),
        (SLOW_START..=END, SLOW_REV, 700.0, -0.4),
    ])
}

#[allow(dead_code)] // Сценарий проверки оценщика по журналу захвата.
pub(super) fn recording_with_two_capture_epochs() -> Recording {
    let mut rec = recording_with_two_plateaus();
    let capture = rec.capture.as_mut().unwrap();
    let first = &mut capture.periods[0];
    first.ticks = BASE..=FAST_END;
    capture.events.insert(
        0,
        CaptureEvent::Transition {
            tick:  BASE - SAMPLE_STEP as u64,
            state: CaptureState::Armed {
                epoch:       first.epoch.unwrap(),
                sample_rate: first.sample_rate,
                pga:         first.pga,
            },
        },
    );
    let second = ReceivedPeriod {
        epoch: Some(CaptureEpoch(2)),
        ticks: SLOW_START..=END,
        ..first.clone()
    };
    capture.events.push(CaptureEvent::Transition {
        tick:  SLOW_START,
        state: CaptureState::Armed {
            epoch:       second.epoch.unwrap(),
            sample_rate: second.sample_rate,
            pga:         second.pga,
        },
    });
    capture.periods.push(second);
    rec
}

#[allow(dead_code)] // Сценарий проверки строк оценки на графике.
pub(super) fn recording_with_two_channel_plateaus() -> Recording {
    let mut rec = recording_with_two_plateaus();
    rec.pga = 4;
    rec.capture.as_mut().unwrap().periods[0].pga = rec.pga;
    for sample in &mut rec.samples {
        let (start, period, amplitude, phase) = if sample.tick < SLOW_START {
            let phase = if (sample.tick - BASE) / FAST_REV == 3 {
                0.25
            } else {
                -1.2
            };
            (BASE, FAST_REV, 450.0, phase)
        } else {
            (SLOW_START, SLOW_REV, 900.0, 1.1)
        };
        let angle = TAU * ((sample.tick - start) % period) as f64 / period as f64;
        sample.ch0.0 *= i32::from(rec.pga);
        sample.ch1 = AdcCount((f64::from(rec.pga) * amplitude * (angle - phase).cos()).round() as i32);
    }
    rec
}

#[allow(dead_code)] // Общий сценарий CLI и графика.
pub(super) fn recording_with_run_saturated_revolutions() -> Recording {
    let mut rec = recording_with_two_channel_plateaus();
    let sample_idx = |revolution, step_in_revolution| {
        revolution * (FAST_REV as usize / SAMPLE_STEP) + step_in_revolution
    };
    rec.samples[sample_idx(3, 1)].ch1 = AdcCount(8_388_607);
    rec.samples[sample_idx(3, 2)].ch1 = AdcCount(-8_388_608);
    rec.samples[sample_idx(4, 0)].ch1 = AdcCount(8_388_607);
    rec.samples[sample_idx(5, 1)].ch0 = AdcCount(-8_388_608);
    // Первый отсчёт лежит до полных оборотов 2–9, второй на их правой границе.
    rec.samples[sample_idx(1, 20)].ch1 = AdcCount(8_388_607);
    rec.samples[sample_idx(10, 0)].ch1 = AdcCount(-8_388_608);
    rec.selection = Some(Selection {
        t_from: 0.025,
        t_to:   0.215,
    });
    rec
}

#[allow(dead_code)] // Общий сценарий CLI и графика.
pub(super) fn recording_with_saturated_revolution_sequences() -> Recording {
    let mut rec = recording_with_run_saturated_revolutions();
    // CH0: 5–6 и 8–9. CH1: 3–4 и 7–9, плюс отсчёты на неполных краях окна.
    for revolution in [6, 8, 9] {
        rec.samples[revolution * (FAST_REV as usize / SAMPLE_STEP)].ch0 = AdcCount(8_388_607);
    }
    for revolution in 7..=9 {
        rec.samples[revolution * (FAST_REV as usize / SAMPLE_STEP)].ch1 = AdcCount(-8_388_608);
    }
    rec
}

#[allow(dead_code)] // Сценарий для CLI и графика.
pub(super) fn recording_with_adc_headroom() -> Recording {
    let mut rec = continuous_plateaus(&[(11, FAST_REV, 1200.0, 0.6)]);
    rec.filename = "001.parquet".into();
    rec.pga = 8;
    rec.capture.as_mut().unwrap().periods[0].pga = rec.pga;
    let seconds = |index| (index * SAMPLE_STEP) as f64 / SYSTIMER_HZ;
    rec.selection = Some(Selection {
        t_from: seconds(39),
        t_to:   seconds(439),
    });
    // В выделении оба крайних сэмпла лежат в неполных оборотах.
    rec.samples[38].ch0 = AdcCount(-8_388_608);
    rec.samples[38].ch1 = AdcCount(8_388_607);
    rec.samples[39].ch0 = AdcCount(8_388_599);
    rec.samples[40].ch0 = AdcCount(-8_388_599);
    rec.samples[439].ch1 = AdcCount(-8_388_608);
    rec.samples[440].ch1 = AdcCount(8_388_607);
    rec
}

#[allow(dead_code)] // Сценарий для CLI, графика и панели балансировки.
pub(super) fn recording_with_partial_window_edges() -> Recording {
    let mut rec = continuous_plateaus(&[(11, FAST_REV, 1200.0, 0.6)]);
    rec.filename = "001.parquet".into();
    rec
}

pub(super) fn recording_with_revolution_sample_count_range() -> Recording {
    let mut rec = recording_with_partial_window_edges();
    rec.capture = None;
    rec.selection = Some(PARTIAL_WINDOW_CASES[0].0.clone());
    // Переносим первый сэмпл пятого оборота перед его меткой.
    rec.samples[160].tick -= 1;
    rec.samples.drain(200..202);
    // Прореживаем неполные края окна сильнее любого полного оборота.
    rec.samples.drain(410..414);
    rec.samples.drain(55..59);
    rec
}

pub(super) fn complete_revolution_sample_counts(rec: &Recording) -> Vec<usize> {
    let window = rec.selection.as_ref().unwrap();
    let origin = rec.samples[0].tick;
    let from = origin + (window.t_from * SYSTIMER_HZ).round() as u64;
    let to = origin + (window.t_to * SYSTIMER_HZ).round() as u64;
    rec.kp_ticks
        .array_windows::<2>()
        .filter(|&&[start, end]| start >= from && end <= to)
        .map(|&[start, end]| {
            rec.samples
                .iter()
                .filter(|sample| (start..end).contains(&sample.tick))
                .count()
        })
        .collect()
}

#[allow(dead_code)] // Сценарий для CLI и графика.
pub(super) fn recording_with_run_amplitude_extrema() -> Recording {
    let mut rec = recording_with_partial_window_edges();
    rec.selection = Some(PARTIAL_WINDOW_CASES[0].0.clone());
    // Внутри окна полные обороты 2–9. Обе крайние амплитуды
    // повторяются, а неполные обороты содержат ещё более крайние значения.
    let scales = [2, 0, 2, 1, 3, 1, 2, 3, 2, 2, 4, 2];
    for sample in &mut rec.samples {
        let revolution = ((sample.tick - BASE) / FAST_REV) as usize;
        sample.ch0.0 *= scales[revolution];
    }
    rec
}

#[allow(dead_code)] // Сценарий панели оборотов и analyze_phase.
pub(super) fn recording_with_largest_phase_step() -> Recording {
    let mut rec = recording_with_partial_window_edges();
    rec.selection = Some(PARTIAL_WINDOW_CASES[0].0.clone());
    // Для CH0 наибольшая дуга между полными оборотами идёт от 325° к 40°.
    // Нулевой оборот разрывает пару 100° → 220°. Для CH1 все сигнальные обороты изолированы.
    let phases: [Option<f64>; 12] = [
        Some(0.0),
        Some(160.0),
        Some(325.0),
        Some(40.0),
        Some(80.0),
        Some(100.0),
        None,
        Some(220.0),
        Some(250.0),
        Some(260.0),
        Some(90.0),
        None,
    ];
    for sample in &mut rec.samples {
        let tick = sample.tick - BASE;
        let revolution = (tick / FAST_REV) as usize;
        let angle = TAU * (tick % FAST_REV) as f64 / FAST_REV as f64;
        let signal = |phase: f64| AdcCount((1200.0 * (angle - phase.to_radians()).cos()).round() as i32);
        sample.ch0 = phases[revolution].map_or(AdcCount(0), signal);
        sample.ch1 = if revolution.is_multiple_of(2) {
            signal(35.0)
        } else {
            AdcCount(0)
        };
    }
    rec
}

#[allow(dead_code)] // Сценарий панели оборотов и analyze_phase.
pub(super) fn recording_with_largest_iq_step() -> Recording {
    let mut rec = recording_with_partial_window_edges();
    rec.selection = Some(PARTIAL_WINDOW_CASES[0].0.clone());
    rec.pga = 8;
    rec.capture.as_mut().unwrap().periods[0].pga = rec.pga;
    // Полные обороты 2–9. На CH0 вектор разворачивается на 180° при той же
    // амплитуде. На CH1 переходы 0 → вектор и вектор → 0 дают точное равенство.
    for sample in &mut rec.samples {
        let tick = sample.tick - BASE;
        let revolution = tick / FAST_REV;
        let angle = TAU * (tick % FAST_REV) as f64 / FAST_REV as f64;
        let code = (1200.0 * f64::from(rec.pga) * angle.cos()).round() as i32;
        sample.ch0 = AdcCount(match revolution {
            2..=5 => code,
            6..=9 => -code,
            _ => 5 * code,
        });
        sample.ch1 = AdcCount(if revolution == 4 { code } else { 0 });
    }
    rec
}

#[allow(dead_code)] // Сценарий панели оборотов и analyze_phase.
pub(super) fn recording_with_half_window_iq(odd: bool) -> Recording {
    let mut rec = recording_with_partial_window_edges();
    rec.selection = Some(Selection {
        t_from: 0.025,
        t_to:   if odd { 0.22 } else { 0.213 },
    });
    // Полные обороты начинаются с 0,04 с. На CH0 сигнал постоянен,
    // на CH1 вторая половина сдвинута на 90°, а центральный оборот
    // нечётного окна имеет отдельный вектор −2000 + j0 LSB.
    for sample in &mut rec.samples {
        let tick = sample.tick - BASE;
        let angle = TAU * (tick % FAST_REV) as f64 / FAST_REV as f64;
        let signal = match tick / FAST_REV {
            0..=5 => 600.0 * angle.cos(),
            6 if odd => -2000.0 * angle.cos(),
            _ => 600.0 * angle.sin(),
        };
        sample.ch1 = AdcCount(signal.round() as i32);
    }
    rec
}

#[allow(dead_code)] // Сценарий панели оборотов и analyze_phase.
pub(super) fn recording_with_half_window_iq_spread() -> Recording {
    let mut rec = recording_with_half_window_iq(true);
    rec.pga = 8;
    rec.capture.as_mut().unwrap().periods[0].pga = rec.pga;
    for sample in &mut rec.samples {
        sample.ch0.0 *= i32::from(rec.pga);
        let tick = sample.tick - BASE;
        let revolution = tick / FAST_REV;
        let angle = TAU * (tick % FAST_REV) as f64 / FAST_REV as f64;
        // Во второй половине отклонения от j600 равны ±(120 + j160) и ±j150.
        // Первая половина постоянна. Центральный оборот сохраняет отдельный вектор.
        let signal = match revolution {
            7 => 120.0 * angle.cos() + 760.0 * angle.sin(),
            8 => -120.0 * angle.cos() + 440.0 * angle.sin(),
            9 => 750.0 * angle.sin(),
            10 => 450.0 * angle.sin(),
            _ => f64::from(sample.ch1.0),
        };
        sample.ch1 = AdcCount((f64::from(rec.pga) * signal).round() as i32);
    }
    rec
}

#[allow(dead_code)] // Численный оракул для панели и analyze_phase.
pub(super) fn assert_half_window_iq_spread_row(row: &str) {
    let expected = [0.0, (2.0 * (200.0_f64.powi(2) + 150.0_f64.powi(2)) / 3.0).sqrt()];
    let mut parts = row.split(" · ");
    assert_eq!(parts.next(), Some("Разброс IQ 1× по половинам окна"));
    for (label, spread) in ["первая ", "вторая "].into_iter().zip(expected) {
        let actual = parts
            .next()
            .unwrap()
            .strip_prefix(label)
            .unwrap()
            .strip_suffix(" LSB при PGA 1")
            .unwrap()
            .parse::<f64>()
            .unwrap();
        assert!((actual - spread).abs() < 0.05, "{row}, ожидалось {spread}");
    }
    assert_eq!(parts.next(), None);
}

#[allow(dead_code)] // Сценарий панели оборотов и analyze_phase.
pub(super) fn recording_with_iq_window_edges() -> Recording {
    let mut rec = recording_with_partial_window_edges();
    rec.pga = 8;
    rec.capture.as_mut().unwrap().periods[0].pga = rec.pga;
    rec.selection = Some(Selection {
        t_from: 0.025,
        t_to:   0.147,
    });
    // Полные обороты 2–6. На неполных краях CH1 отличается от всех полных.
    for sample in &mut rec.samples {
        let tick = sample.tick - BASE;
        let angle = TAU * (tick % FAST_REV) as f64 / FAST_REV as f64;
        let (i, q) = match tick / FAST_REV {
            2 => (1000.0, -500.0),
            3..=5 => (400.0, 100.0),
            6 => (-300.0, 900.0),
            _ => (5000.0, 7000.0),
        };
        sample.ch1 = AdcCount((f64::from(rec.pga) * (i * angle.cos() + q * angle.sin())).round() as i32);
    }
    rec
}

pub(super) const IQ_WINDOW_EDGE_PREFIX: &str = "Средний вектор 1× без ";

#[allow(dead_code)] // Общая синтетика панели оборотов и analyze_phase.
pub(super) fn recording_with_amplitude_trend(slope_lsb_s: f64) -> Recording {
    let mut rec = recording_with_partial_window_edges();
    rec.pga = 8;
    rec.capture.as_mut().unwrap().periods[0].pga = rec.pga;
    rec.selection = Some(Selection {
        t_from: 0.025,
        t_to:   0.147,
    });
    // Обороты 2–6 длятся по 0,02 с. Амплитуды неполных краёв
    // выбраны далеко от прямой, чтобы обнаружить их попадание в расчёт.
    for sample in &mut rec.samples {
        let tick = sample.tick - BASE;
        let angle = TAU * (tick % FAST_REV) as f64 / FAST_REV as f64;
        let amplitude = match tick / FAST_REV {
            rev @ 2..=6 => 1000.0 + (rev as f64 - 4.0) * 0.02 * slope_lsb_s,
            0..=1 => 6500.0,
            _ => 4000.0,
        };
        sample.ch1 = AdcCount((f64::from(rec.pga) * amplitude * angle.cos()).round() as i32);
    }
    rec
}

#[allow(dead_code)] // Численный оракул для панели и analyze_phase.
pub(super) fn assert_amplitude_trend_rows<'a>(rows: impl Iterator<Item = &'a str>, expected: Option<f64>) {
    let mut slopes = rows.filter_map(|row| row.strip_prefix("Линейный тренд амплитуды 1× · "));
    if let Some(expected) = expected {
        let slope = slopes
            .next()
            .expect("строка линейного тренда")
            .strip_suffix(" LSB/с при PGA 1")
            .unwrap();
        assert!(slope.starts_with(['+', '-']), "{slope}");
        let actual = slope.parse::<f64>().unwrap();
        assert!(
            (actual - expected).abs() < 1.0,
            "наклон {actual}, ожидалось {expected}"
        );
    }
    assert_eq!(slopes.next(), None);
}

#[allow(dead_code)] // Синтетика панели оборотов и analyze_phase.
pub(super) fn recording_with_phase_trend(slope_deg_s: Option<f64>) -> Recording {
    let mut rec = recording_with_partial_window_edges();
    rec.selection = Some(Selection {
        t_from: 0.025,
        t_to:   0.147,
    });
    // Полные обороты 2–6 идут через 0° в обоих направлениях. На краях
    // фаза далека от тренда, а для неопределённого случая оборот 4 нулевой.
    for sample in &mut rec.samples {
        let tick = sample.tick - BASE;
        let angle = TAU * (tick % FAST_REV) as f64 / FAST_REV as f64;
        let (amplitude, phase) = match (tick / FAST_REV, slope_deg_s) {
            (4, None) => (0.0, 0.0),
            (rev @ 2..=6, slope) => (20_000.0, (rev as f64 - 4.0) * 0.02 * slope.unwrap_or(500.0)),
            _ => (20_000.0, 120.0),
        };
        sample.ch1 = AdcCount((amplitude * (angle - phase.to_radians()).cos()).round() as i32);
    }
    rec
}

#[allow(dead_code)] // Численный оракул для панели и analyze_phase.
pub(super) fn assert_phase_trend_rows<'a>(rows: impl Iterator<Item = &'a str>, expected: Option<f64>) {
    let mut slopes = rows.filter_map(|row| row.strip_prefix("Линейный тренд фазы 1× · "));
    let label = slopes.next().expect("строка линейного тренда фазы");
    if let Some(expected) = expected {
        let slope = label.strip_suffix(" °/с").unwrap();
        assert!(slope.starts_with(['+', '-']), "{slope}");
        let actual = slope.parse::<f64>().unwrap();
        assert!(
            (actual - expected).abs() < 0.1,
            "наклон {actual}, ожидалось {expected}"
        );
    } else {
        assert_eq!(label, "неопределён");
    }
    assert_eq!(slopes.next(), None);
}

#[allow(dead_code)] // Численный оракул для панели и analyze_phase.
pub(super) fn assert_iq_window_edge_rows<'a>(mut rows: impl Iterator<Item = &'a str>, count: usize) {
    let ((mean_i, mean_q), shortened): ((f64, f64), _) = match count {
        5 => ((380.0, 140.0), [(225.0, 300.0), (550.0, -50.0)]),
        3 => ((600.0, -100.0), [(400.0, 100.0), (700.0, -200.0)]),
        2 => {
            assert_eq!(rows.next(), None);
            return;
        }
        _ => panic!("для {count} оборотов нет оракула"),
    };
    for (edge, (i, q)) in ["первого", "последнего"].into_iter().zip(shortened) {
        let row = rows.next().expect("строка о чувствительности к границе");
        let (vector, distance) = row
            .strip_prefix(&format!("{IQ_WINDOW_EDGE_PREFIX}{edge} оборота · "))
            .unwrap()
            .split_once(" · модуль изменения IQ ")
            .unwrap();
        let (amplitude, phase) = vector.split_once(" LSB при PGA 1 @ ").unwrap();
        let amplitude: f64 = amplitude.parse().unwrap();
        let phase: f64 = phase.strip_suffix('°').unwrap().parse().unwrap();
        assert!((0.0..360.0).contains(&phase), "{row}");
        let (sin, cos) = phase.to_radians().sin_cos();
        assert!((amplitude * cos - i).hypot(amplitude * sin - q) < 0.08, "{row}");
        let distance: f64 = distance.strip_suffix(" LSB при PGA 1").unwrap().parse().unwrap();
        assert!((distance - (i - mean_i).hypot(q - mean_q)).abs() < 0.08, "{row}");
    }
    assert_eq!(rows.next(), None);
}

#[allow(dead_code)] // Сценарий панели оборотов и analyze_phase.
pub(super) fn recording_with_half_window_speed(odd: bool) -> Recording {
    let mut rec = continuous_plateaus(&[(12, FAST_REV, 1200.0, 0.6), (12, 324_000, 1200.0, 0.6)]);
    rec.filename = "001.parquet".into();
    // По восемь полных оборотов на половину, с дополнительным центральным
    // оборотом в нечётном случае и неполным оборотом на каждом краю.
    let mid = |i: usize| {
        let offset = (rec.kp_ticks[i] - BASE) + (rec.kp_ticks[i + 1] - BASE);
        offset as f64 / (2.0 * SYSTIMER_HZ)
    };
    rec.selection = Some(Selection {
        t_from: mid(3),
        t_to:   mid(20 + usize::from(odd)),
    });
    rec
}

#[allow(dead_code)] // Двухпроходный численный оракул по полным оборотам для панели и CLI.
pub(super) fn assert_half_window_speed_row(row: &str, rpm: &[f64], odd: bool) {
    assert_eq!(rpm.len(), if odd { 17 } else { 16 });
    let mut parts = row.split(" · ");
    assert_eq!(parts.next(), Some("Сглаженная скорость по половинам окна"));
    assert_eq!(parts.next(), Some("по 8 полных оборотов"));
    let halves = [("первая ", &rpm[..8]), ("вторая ", &rpm[rpm.len() - 8..])];
    let [first, second] = halves.map(|(prefix, speeds)| {
        let (reported_mean, reported_cv) = parts
            .next()
            .unwrap()
            .strip_prefix(prefix)
            .unwrap()
            .split_once(" об/мин, CV ")
            .unwrap();
        let reported_mean = reported_mean.parse::<f64>().unwrap();
        let reported_cv = reported_cv.strip_suffix(" %").unwrap().parse::<f64>().unwrap();
        let mean = speeds.iter().sum::<f64>() / speeds.len() as f64;
        let variance = speeds.iter().map(|rpm| (rpm - mean).powi(2)).sum::<f64>() / speeds.len() as f64;
        let cv_percent = 100.0 * variance.sqrt() / mean;
        // CLI печатает исходные скорости с точностью 0,001 об/мин.
        assert!((reported_mean - mean).abs() <= 0.001, "{row}, средняя {mean}");
        assert!((reported_cv - cv_percent).abs() <= 0.0051, "{row}, CV {cv_percent}");
        reported_mean
    });
    assert!(first > second, "{row}");
    assert_eq!(parts.next(), None);
}

#[allow(dead_code)] // Сценарий панели оборотов и analyze_phase.
pub(super) fn recording_with_iq_mean_amplitude_ratio(ch1_scales: [i32; 2]) -> Recording {
    let mut rec = recording_with_partial_window_edges();
    rec.selection = Some(PARTIAL_WINDOW_CASES[0].0.clone());
    // В окно входят полные обороты 2–9. Неполные края содержат другие векторы.
    for sample in &mut rec.samples {
        let (ch0_scale, ch1_scale) = match (sample.tick - BASE) / FAST_REV {
            2..=5 => (1, ch1_scales[0]),
            6..=9 => (3, ch1_scales[1]),
            _ => (-5, 7),
        };
        sample.ch1 = AdcCount(sample.ch0.0 * ch1_scale);
        sample.ch0.0 *= ch0_scale;
    }
    rec
}

#[allow(dead_code)] // Сценарий панели оборотов и analyze_phase.
pub(super) fn recording_with_largest_amplitude_step() -> Recording {
    // На 0,12 с CH0 растёт с 1200 до 3600 LSB, CH1 падает с 2400 до нуля.
    // На неполных краях перепады больше. Все амплитуды указаны при PGA 1.
    let mut rec = recording_with_iq_mean_amplitude_ratio([2, 0]);
    rec.pga = 4;
    rec.capture.as_mut().unwrap().periods[0].pga = rec.pga;
    for sample in &mut rec.samples {
        sample.ch0.0 *= i32::from(rec.pga);
        sample.ch1.0 *= i32::from(rec.pga);
    }
    rec
}

#[allow(dead_code)] // Численный оракул для панели и analyze_phase.
pub(super) fn assert_half_window_iq_row(row: &str, constant: bool) {
    let mut parts = row.split(" · ");
    assert_eq!(parts.next(), Some("Средние векторы 1× по половинам окна"));
    assert_eq!(parts.next(), Some("по 4 полных оборотов"));
    let expected = if constant {
        [(1200.0, 0.6_f64.to_degrees()); 2]
    } else {
        [(600.0, 0.0), (600.0, 90.0)]
    };
    for (label, (amp, phase)) in ["первая ", "вторая "].into_iter().zip(expected) {
        let (actual_amp, actual_phase) = parts
            .next()
            .unwrap()
            .strip_prefix(label)
            .unwrap()
            .split_once(" LSB при PGA 1 @ ")
            .unwrap();
        assert!((actual_amp.parse::<f64>().unwrap() - amp).abs() < 0.25, "{row}");
        let delta = actual_phase.strip_suffix('°').unwrap().parse::<f64>().unwrap() - phase;
        assert!(((delta + 180.0).rem_euclid(360.0) - 180.0).abs() < 0.05, "{row}");
    }
    let actual = parts
        .next()
        .unwrap()
        .strip_prefix("модуль разности ")
        .unwrap()
        .strip_suffix(" LSB при PGA 1")
        .unwrap()
        .parse::<f64>()
        .unwrap();
    let distance = if constant { 0.0 } else { 600.0 * 2.0_f64.sqrt() };
    assert!((actual - distance).abs() < 0.3, "{row}");
    assert_eq!(parts.next(), None);
}

// Границы оборотов при 3000 об/мин идут через 20 мс от начала записи.
#[allow(dead_code)] // Строки в отчётах CLI и приёмника.
pub(super) const PARTIAL_WINDOW_CASES: [(Selection, &str); 3] = [
    (
        Selection {
            t_from: 0.025,
            t_to:   0.213,
        },
        "Вне оценки 1× · в начале 15.000000 мс · в конце 13.000000 мс",
    ),
    (
        // Доли тика на краях не округляются до целого тика.
        Selection {
            t_from: 0.04,
            t_to:   0.200_000_031_25,
        },
        "Вне оценки 1× · в начале 0.000000 мс · в конце 0.000031 мс",
    ),
    (
        Selection {
            t_from: 0.04,
            t_to:   0.20,
        },
        "Вне оценки 1× · в начале 0.000000 мс · в конце 0.000000 мс",
    ),
];

// ДПФ 40 квантованных отсчётов даёт 900,012783768 LSB при PGA 1.
// Семь прямых векторов и один противоположный дают средний ¾ амплитуды.
#[allow(dead_code)] // Сценарий используется приёмником и analyze_phase.
pub(super) const OUTLIER_IQ_DISTANCE: &str = "1575.022372 LSB при PGA 1";

#[allow(dead_code)] // Сценарий используется приёмником и analyze_phase.
pub(super) fn recording_with_revolution_iq_outlier() -> Recording {
    let mut rec = continuous_plateaus(&[(11, FAST_REV, 3600.0, 0.6)]);
    rec.filename = "001.parquet".into();
    rec.pga = 4;
    rec.capture.as_mut().unwrap().periods[0].pga = rec.pga;
    rec.selection = Some(Selection {
        t_from: 0.025,
        t_to:   0.215,
    });
    for sample in &mut rec.samples {
        let outlier = (sample.tick - BASE) / FAST_REV == 3;
        sample.ch1 = if outlier {
            AdcCount(-sample.ch0.0)
        } else {
            sample.ch0
        };
        sample.ch0 = AdcCount(0);
    }
    rec
}

// Границы рассчитаны по гармонике квантованных отсчётов и выборочному
// разбросу десяти оборотов на первом плато.
#[allow(dead_code)] // Сценарий используется приёмником и analyze_phase.
pub(super) const RUN_IQ_INTERVAL_LABELS: [&str; 2] = [
    "Интервалы 1× по диску IQ · 883.80–1516.25 LSB при PGA 1 · 350.0° ± 15.3°",
    "Интервалы 1× по диску IQ · 0.00–1254.07 LSB при PGA 1 · фаза не определена",
];

#[allow(dead_code)] // Сценарий используется приёмником и analyze_phase.
pub(super) fn recording_with_run_iq_intervals() -> Recording {
    let mut rec = recording_with_two_plateaus();
    rec.filename = "001.parquet".into();
    rec.selection = Some(plateau_windows()[0].clone());
    rec.pga = 4;
    rec.capture.as_mut().unwrap().periods[0].pga = rec.pga;
    for sample in &mut rec.samples {
        let (start, period, amplitudes, phases) = if sample.tick < SLOW_START {
            let parity = (((sample.tick - BASE) / FAST_REV) % 2) as usize;
            (
                BASE,
                FAST_REV,
                [[900.0, -800.0], [1500.0, 1200.0]][parity],
                [350.0, 40.0],
            )
        } else {
            (SLOW_START, SLOW_REV, [700.0, 600.0], [330.0, 65.0])
        };
        let theta = TAU * ((sample.tick - start) % period) as f64 / period as f64;
        [sample.ch0, sample.ch1] = std::array::from_fn(|channel| {
            let signal = amplitudes[channel] * (theta - f64::to_radians(phases[channel])).cos();
            AdcCount((f64::from(rec.pga) * signal).round() as i32)
        });
    }
    rec
}

pub(super) fn recording_with_continuous_plateaus() -> Recording {
    // На коротком плато должно хватить оборотов после перестройки PLL.
    continuous_plateaus(&[(125, FAST_REV, 1200.0, 0.6), (80, SLOW_REV, 700.0, -0.4)])
}

#[allow(dead_code)] // Сценарий проверки диапазона скорости на графике и в CLI.
pub(super) fn recording_with_rpm_range() -> Recording {
    let mut rec = continuous_plateaus(&[
        (10, FAST_REV, 1200.0, 0.6),
        (25, 321_600, 1200.0, 0.6),
        (15, 323_200, 1200.0, 0.6),
    ]);
    rec.filename = "001.parquet".into();
    rec.selection = Some(Selection {
        t_from: 0.223,
        t_to:   0.754,
    });
    rec
}

#[allow(dead_code)] // Сценарий для analyze_phase.
pub(super) fn recording_with_window_speed_change(first_period: u64, last_period: u64) -> Recording {
    let middle_period = (first_period + last_period) / 2;
    let mut rec = continuous_plateaus(&[
        (18, first_period, 1200.0, 0.6),
        (20, middle_period, 1200.0, 0.6),
        (22, last_period, 1200.0, 0.6),
    ]);
    rec.filename = "001.parquet".into();
    rec.selection = Some(Selection {
        t_from: 0.145,
        t_to:   1.10,
    });
    rec
}

#[allow(dead_code)] // Сценарий скоростного допуска панели балансировки.
pub(super) fn recording_with_speed_excursion() -> Recording {
    // 3000 об/мин и короткий спад до ≈2927 об/мин. Средняя скорость
    // и CV всего окна остаются в пределах 1 %.
    continuous_plateaus(&SPEED_EXCURSION)
}

#[allow(dead_code)] // Сценарий панели оборотов и analyze_phase.
pub(super) fn recording_with_largest_rpm_step() -> Recording {
    let mut rec = recording_with_speed_excursion();
    rec.filename = "001.parquet".into();
    // Окно пересекает начало спада и обрезает по обороту на каждом краю.
    rec.selection = Some(Selection {
        t_from: 0.905,
        t_to:   1.235,
    });
    rec
}

#[allow(dead_code)] // Сценарий панели оборотов и analyze_phase.
pub(super) fn recording_with_rpm_out_of_band_counts() -> Recording {
    let mut rec = continuous_plateaus(&[
        (24, FAST_REV, 1200.0, 0.6),
        (6, 328_000, 1200.0, 0.6),
        (45, FAST_REV, 1200.0, 0.6),
        (7, 312_000, 1200.0, 0.6),
        (24, FAST_REV, 1200.0, 0.6),
    ]);
    rec.filename = "001.parquet".into();
    // Обрезаем один оборот на спаде и один на подскоке. Оба
    // пересекают границы допуска, если включить их целиком.
    rec.selection = Some(Selection {
        t_from: 0.575,
        t_to:   1.630,
    });
    rec
}

#[allow(dead_code)] // Общий сценарий CLI и графика.
pub(super) fn recording_with_rpm_out_of_band_sequences() -> Recording {
    let mut rec = continuous_plateaus(&[
        (24, FAST_REV, 1200.0, 0.6),
        (8, 328_000, 1200.0, 0.6),
        (24, FAST_REV, 1200.0, 0.6),
        (1, 344_000, 1200.0, 0.6),
        (1, 312_000, 1200.0, 0.6),
        (24, FAST_REV, 1200.0, 0.6),
        (7, 328_000, 1200.0, 0.6),
        (24, FAST_REV, 1200.0, 0.6),
        (6, 312_000, 1200.0, 0.6),
        (24, FAST_REV, 1200.0, 0.6),
        (1, 304_000, 1200.0, 0.6),
        (25, FAST_REV, 1200.0, 0.6),
        (9, 312_000, 1200.0, 0.6),
        (24, FAST_REV, 1200.0, 0.6),
    ]);
    rec.filename = "001.parquet".into();
    // После сглаживания оба края обрезают выходы за допуск.
    // Внутри окна остаются группы 8–1–8 ниже и 7–1–7 выше допуска.
    rec.selection = Some(Selection {
        t_from: 0.551,
        t_to:   3.590,
    });
    rec
}

#[allow(dead_code)] // Сценарий для тестов общего оценщика.
pub(super) fn recording_with_speed_excursion_and_short_plateau() -> Recording {
    recording_with_speed_excursion_and_short_plateau_at(FAST_REV)
}

pub(super) fn recording_with_speed_excursion_and_short_plateau_at(short_period: u64) -> Recording {
    let mut plateaus = Vec::from(SPEED_EXCURSION);
    plateaus.push((71, short_period, 900.0, -0.4));
    let mut rec = continuous_plateaus(&plateaus);
    let plateau_start = SPEED_EXCURSION
        .iter()
        .map(|&(revolutions, ..)| revolutions as usize)
        .sum::<usize>();
    let after_tick = rec.kp_ticks[plateau_start];
    rec.capture.as_mut().unwrap().frame_gaps = Some(vec![ReceivedFrameGap {
        missing_frames: 1,
        before_tick: after_tick - SAMPLE_STEP as u64,
        after_tick,
    }]);
    rec
}

#[allow(dead_code)] // Сценарий для теста общего оценщика.
pub(super) fn recording_with_repeated_fast_plateaus() -> Recording {
    continuous_plateaus(&[
        (100, FAST_REV, 1200.0, 0.6),
        (80, SLOW_REV, 700.0, -0.4),
        (150, FAST_REV, 900.0, -0.4),
    ])
}

#[allow(dead_code)] // Сценарий для теста analyze_phase.
pub(super) fn recording_with_acceleration() -> Recording {
    continuous_plateaus(&[
        (90, SLOW_REV, 700.0, -0.4),
        (1, 576_000, 700.0, -0.4),
        (1, 512_000, 700.0, -0.4),
        (1, 448_000, 1200.0, 0.6),
        (1, 384_000, 1200.0, 0.6),
        (150, FAST_REV, 1200.0, 0.6),
    ])
}

#[allow(dead_code)] // Сценарий отказа по CV на графике, в панели и CLI.
pub(super) fn recording_with_selected_acceleration() -> Recording {
    let mut rec = recording_with_acceleration();
    rec.filename = "001.parquet".into();
    // Оба края лежат внутри оборотов. Между ними есть участки до и после разгона.
    rec.selection = Some(Selection {
        t_from: (rec.kp_ticks[80] - BASE + 8000) as f64 / SYSTIMER_HZ,
        t_to:   (rec.kp_ticks[104] - BASE + 8000) as f64 / SYSTIMER_HZ,
    });
    rec
}

#[allow(dead_code)] // Оракул для графика и CLI по списку оборотов при расширенном допуске CV.
pub(super) fn unsteady_speed_extrema_rows<'a>(
    revolutions: impl DoubleEndedIterator<Item = (f64, &'a Selection)> + Clone,
) -> [(String, Selection); 2] {
    let by_rpm = |a: &(f64, &Selection), b: &(f64, &Selection)| a.0.total_cmp(&b.0);
    let slowest = revolutions.clone().min_by(by_rpm).unwrap();
    let fastest = revolutions.clone().rev().max_by(by_rpm).unwrap();
    assert!(revolutions.filter(|&(rpm, _)| rpm == slowest.0).count() > 1);
    [
        ("Самый медленный полный оборот", slowest),
        ("Самый быстрый полный оборот", fastest),
    ]
    .map(|(label, (rpm, bounds))| {
        (
            format!(
                "{label} · {rpm:.3} об/мин · {:.6}–{:.6} с",
                bounds.t_from, bounds.t_to
            ),
            bounds.clone(),
        )
    })
}

#[allow(dead_code)] // Численный оракул для сообщений приёмника и CLI.
pub(super) fn speed_report_from_revolutions(rpm: impl Iterator<Item = f64> + Clone) -> String {
    let min = rpm.clone().min_by(f64::total_cmp).unwrap();
    let max = rpm.clone().max_by(f64::total_cmp).unwrap();
    let count = rpm.clone().count();
    let mean = rpm.clone().sum::<f64>() / count as f64;
    let change = rpm.clone().last().unwrap() - rpm.clone().next().unwrap();
    let cv = (rpm.map(|rpm| (rpm - mean).powi(2)).sum::<f64>() / count as f64).sqrt() / mean;
    format!(
        "{mean:.1} ({min:.1}–{max:.1}) об/мин · {count} обор. · CV {:.2} % · от начала к концу {change:+.1} об/мин",
        100.0 * cv
    )
}

#[allow(dead_code)] // Сценарий диагностики CLI и графика.
pub(super) fn recording_with_rejected_segments() -> Recording {
    let mut spans = vec![(4, FAST_REV, 1200.0, 0.6)];
    spans.extend(RAMP_PERIODS.map(|period| (1, period, 1200.0, 0.6)));
    spans.push((11, FAST_REV, 1200.0, 0.6));
    let mut rec = continuous_plateaus(&spans);
    let ramp_start = rec.kp_ticks[4];
    let plateau_start = rec.kp_ticks[4 + RAMP_PERIODS.len()];
    let end = rec.samples.last().unwrap().tick;
    rec.capture.as_mut().unwrap().periods = [
        BASE..=ramp_start - SAMPLE_STEP as u64,
        ramp_start..=plateau_start - SAMPLE_STEP as u64,
        plateau_start..=end,
    ]
    .into_iter()
    .zip(1..)
    .map(|(ticks, epoch)| {
        ReceivedPeriod {
            epoch: Some(CaptureEpoch(epoch)),
            sample_rate: rec.sample_rate,
            pga: rec.pga,
            ticks,
        }
    })
    .collect();
    rec
}

#[allow(dead_code)] // Сценарий для теста отказа при подборе оборотов.
pub(super) fn recording_with_ramp_only() -> Recording {
    continuous_plateaus(&RAMP_PERIODS.map(|period| (1, period, 1200.0, 0.6)))
}

#[allow(dead_code)] // Сценарий подбора используется в тестах панели и CLI.
pub(super) fn recording_with_matching_plateaus() -> Recording {
    let third = END + FAST_REV;
    let mut rec = recording_with_plateaus(&[
        (BASE..=FAST_END, FAST_REV, 1200.0, 0.6),
        (SLOW_START..=END, SLOW_REV, 700.0, -0.4),
        (third..=third + 7 * FAST_REV, FAST_REV, 600.0, -0.4),
    ]);
    for sample in &mut rec.samples {
        if sample.tick >= third && ((sample.tick - third) / FAST_REV) % 2 == 0 {
            sample.ch0.0 *= 2;
        }
        // Обе границы короткого окна входят в счётчик насыщения только ch1.
        sample.ch1 = match sample.tick {
            tick if tick == third + FAST_REV => AdcCount(8_388_607),
            tick if tick == third + 7 * FAST_REV => AdcCount(-8_388_608),
            _ => sample.ch0,
        };
    }
    rec.filename = "three-plateaus.parquet".into();
    rec
}

#[allow(dead_code)] // Сценарий подбора используется в тестах панели и CLI.
pub(super) fn recording_with_rpm_match_saturated_revolutions() -> Recording {
    let mut rec = recording_with_matching_plateaus();
    let third = END + FAST_REV;
    for sample in &mut rec.samples {
        match sample.tick {
            tick if tick == BASE + 2 * FAST_REV => {
                sample.ch0 = AdcCount(8_388_607);
                sample.ch1 = AdcCount(8_388_607);
            }
            tick if tick == BASE + 3 * FAST_REV => sample.ch1 = AdcCount(-8_388_608),
            // В коротком окне остаётся только предельный отсчёт на правой границе,
            // которая входит в проверку захвата за пределами полных оборотов.
            tick if tick == third + FAST_REV => sample.ch1 = sample.ch0,
            _ => {}
        }
    }
    rec
}

#[allow(dead_code)] // Сценарий подбора используется в тестах панели и CLI.
pub(super) fn recording_with_saturated_long_rpm_match() -> Recording {
    let mut rec = recording_with_matching_plateaus();
    for sample in &mut rec.samples {
        sample.ch1 = match sample.tick {
            tick if tick == BASE + FAST_REV => AdcCount(8_388_607),
            FAST_END => AdcCount(-8_388_608),
            _ => sample.ch0,
        };
    }
    rec
}

fn continuous_plateaus(plateaus: &[(u64, u64, f64, f64)]) -> Recording {
    let mut start = BASE;
    let spans: Vec<_> = plateaus
        .iter()
        .enumerate()
        .map(|(index, &(revolutions, period, amplitude, phase))| {
            let end = start + revolutions * period;
            // На общей границе и сэмпл, и метка принадлежат следующему плато.
            let last_sample = if index + 1 == plateaus.len() {
                end
            } else {
                end - SAMPLE_STEP as u64
            };
            let span = start..=last_sample;
            start = end;
            (span, period, amplitude, phase)
        })
        .collect();
    let mut rec = recording_with_plateaus(&spans);
    rec.capture.as_mut().unwrap().frame_gaps = Some(Vec::new());
    rec
}

fn recording_with_plateaus(plateaus: &[(RangeInclusive<u64>, u64, f64, f64)]) -> Recording {
    let end = *plateaus.last().unwrap().0.end();
    let samples = plateaus
        .iter()
        .flat_map(|(span, rev, amplitude, phase)| {
            let start = *span.start();
            span.clone().step_by(SAMPLE_STEP).map(move |tick| {
                let angle = TAU * ((tick - start) % rev) as f64 / *rev as f64;
                let signal = amplitude * (angle - phase).cos();
                Sample {
                    tick,
                    flags: 0,
                    ch0: AdcCount(signal.round() as i32),
                    ch1: AdcCount(0),
                }
            })
        })
        .collect();
    let kp_ticks = plateaus
        .iter()
        .flat_map(|(span, rev, _, _)| span.clone().step_by(*rev as usize))
        .collect();
    let sample_rate = SampleRateHz(2000);
    let events = plateaus
        .windows(2)
        .filter_map(|w| {
            let first_lost = w[0].0.end() + SAMPLE_STEP as u64;
            let last_lost = w[1].0.start() - SAMPLE_STEP as u64;
            (first_lost <= last_lost).then(|| {
                CaptureEvent::Loss(CaptureLoss {
                    kind:       CaptureLossKind::SampleSpi,
                    first_tick: first_lost,
                    last_tick:  last_lost,
                    count:      (last_lost - first_lost) / SAMPLE_STEP as u64 + 1,
                })
            })
        })
        .collect();
    Recording {
        samples,
        ticks_reconstructed: false,
        kp_ticks,
        pga: 1,
        sample_rate,
        capture: Some(RecordingCapture {
            periods: vec![ReceivedPeriod {
                epoch: Some(CaptureEpoch(1)),
                sample_rate,
                pga: 1,
                ticks: BASE..=end,
            }],
            events,
            frame_gaps: None,
            journal_coverage: Some(BASE..end + 1),
            ended_by_disconnect: false,
        }),
        filename: "two-plateaus.parquet".into(),
        selection: None,
    }
}

pub(super) fn plateau_windows() -> [Selection; 2] {
    // Первая метка каждого непрерывного участка отводится на инициализацию PLL.
    let seconds = |tick| (tick - BASE) as f64 / SYSTIMER_HZ;
    [(BASE + FAST_REV, FAST_END), (SLOW_START + SLOW_REV, END)].map(|(from, to)| {
        Selection {
            t_from: seconds(from),
            t_to:   seconds(to),
        }
    })
}
