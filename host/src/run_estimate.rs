//! Оценка 1× по полным оборотам выбранного окна. Настройки графика не
//! участвуют в расчёте, фаза — запаздывание пика после метки.

use std::cmp::Ordering;
use std::f64::consts::{
    PI,
    TAU,
};

use vibro_analysis::math::complex::VibroVector;
use vibro_analysis::signal::pll::{
    PllParams,
    run_pll,
};
use vibro_protocol::Sample;
use vibro_types::{
    AdcCount,
    AngleRad,
    Rpm,
    SampleCount,
};

use crate::balancing::{
    MAX_BALANCE_RPM_CHANGE,
    relative_rpm_change,
};
use crate::capture_summary::SampleIntervalStats;
use crate::order_tracking::{
    Channel,
    OrderPoint,
    ads1256_headroom_lsb,
    order_track,
};
#[cfg(test)]
use crate::recording_file;
use crate::recording_file::{
    Recording,
    RecordingCapture,
    SYSTIMER_HZ,
    Selection,
    keyphasor_ticks,
};
#[cfg(test)]
#[path = "../tests/support/steady_rig.rs"]
mod steady_rig;

pub mod capture;

use self::capture::{
    CaptureIntegrity,
    CaptureIssue,
    CaptureSegment,
    CaptureSettings,
    CaptureWindow,
    validate_capture,
    verified_segments,
};

pub const MAX_RPM_CV: f64 = 0.01;
pub const MIN_REVOLUTIONS: usize = 5;

#[derive(Debug, Clone, PartialEq)]
pub enum RunError {
    EmptyRecording,
    ZeroPga,
    TooFewKeyphasorMarks {
        found: usize,
    },
    UnorderedKeyphasorMarks,
    InvalidWindow,
    Capture {
        window: CaptureWindow,
        issue:  CaptureIssue,
    },
    NoFullRevolutionInWindow {
        window: Selection,
    },
    TooFewRevolutions {
        found:    usize,
        required: usize,
    },
    DiscontinuousWindow,
    UnsteadySpeed {
        speed:   RunSpeed,
        limit:   f64,
        extrema: [Selection; 2],
    },
    NoSteadyWindow {
        limit:    f64,
        min_revs: usize,
    },
    SpeedSpreadExceedsLimit {
        limit:    f64,
        min_revs: usize,
    },
    NoSteadyWindowAtRpm {
        limit:     f64,
        min_revs:  usize,
        reference: Rpm,
        nearest:   Option<Rpm>,
    },
    SpeedOutsideBalanceRange {
        measured:  Rpm,
        reference: Rpm,
    },
}

impl std::fmt::Display for RunError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::EmptyRecording => write!(f, "нет сэмплов"),
            Self::ZeroPga => write!(f, "указан PGA 0"),
            Self::TooFewKeyphasorMarks { found } => write!(f, "{found} меток оборота, нужно хотя бы 3"),
            Self::UnorderedKeyphasorMarks => write!(f, "метки оборота идут не по возрастанию времени"),
            Self::InvalidWindow => write!(f, "неверные границы окна"),
            Self::Capture { window, issue } => {
                write!(f, "Окно отклонено проверкой целостности · {window} · {issue}. ")?;
                issue.selection_hint(*window, f)
            }
            Self::NoFullRevolutionInWindow { window } => {
                write!(
                    f,
                    "в окне {:.3}–{:.3} с нет полного оборота",
                    window.t_from, window.t_to
                )
            }
            Self::TooFewRevolutions { found, required } => {
                write!(f, "в окне {found} полных оборотов, нужно {required}")
            }
            Self::DiscontinuousWindow => write!(f, "в окне пропущены обороты"),
            Self::UnsteadySpeed { speed, limit, .. } => {
                write!(
                    f,
                    "нестационарное окно · {speed} при пределе {:.2} %",
                    100.0 * limit
                )
            }
            Self::NoSteadyWindow { limit, min_revs } => {
                write!(
                    f,
                    "нет стационарного участка от {min_revs} оборотов с CV ≤ {:.2} %",
                    100.0 * limit
                )
            }
            Self::SpeedSpreadExceedsLimit { limit, min_revs } => {
                write!(
                    f,
                    "разброс скорости превышает CV {:.2} % во всех окнах от {min_revs} оборотов",
                    100.0 * limit
                )
            }
            Self::NoSteadyWindowAtRpm {
                limit,
                min_revs,
                reference,
                nearest,
            } => {
                write!(
                    f,
                    "нет стационарного участка от {min_revs} оборотов с CV ≤ {:.2} % и скоростью в пределах ±{:.1} % от {:.1} об/мин",
                    100.0 * limit,
                    100.0 * MAX_BALANCE_RPM_CHANGE,
                    reference.as_f64()
                )?;
                if let Some(rpm) = nearest {
                    write!(
                        f,
                        " · ближайшее стационарное плато {:.1} об/мин ({:+.2} %)",
                        rpm.as_f64(),
                        100.0 * relative_rpm_change(*reference, *rpm)
                    )
                } else {
                    write!(f, " · стационарные плато отсутствуют")
                }
            }
            Self::SpeedOutsideBalanceRange { measured, reference } => {
                write!(
                    f,
                    "скорость окна {:.1} об/мин вне допуска ±{:.1} % от {:.1} об/мин",
                    measured.as_f64(),
                    100.0 * MAX_BALANCE_RPM_CHANGE,
                    reference.as_f64()
                )
            }
        }
    }
}

impl std::error::Error for RunError {
}

impl RunError {
    pub fn unsteady_speed_extrema(&self) -> Option<[(String, &Selection); 2]> {
        let Self::UnsteadySpeed { speed, extrema, .. } = self else {
            return None;
        };
        Some(
            [
                ("Самый медленный полный оборот", speed.rpm_min, &extrema[0]),
                ("Самый быстрый полный оборот", speed.rpm_max, &extrema[1]),
            ]
            .map(|(label, rpm, bounds)| {
                let label = format!(
                    "{label} · {:.3} об/мин · {:.6}–{:.6} с",
                    rpm.as_f64(),
                    bounds.t_from,
                    bounds.t_to
                );
                (label, bounds)
            }),
        )
    }
}

/// Скорость по полным оборотам окна, включая окна, отклонённые по CV.
/// Формат `{:#}` сокращает строку для списка назначений.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RunSpeed {
    pub rpm:         Rpm,
    pub rpm_min:     Rpm,
    pub rpm_max:     Rpm,
    /// Сглаженная скорость последнего полного оборота минус скорость первого.
    pub rpm_change:  Rpm,
    pub revolutions: usize,
    pub rpm_cv:      f64,
}

impl std::fmt::Display for RunSpeed {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "{:.1} ({:.1}–{:.1}) об/мин · {} обор. · CV {:.2} %",
            self.rpm.as_f64(),
            self.rpm_min.as_f64(),
            self.rpm_max.as_f64(),
            self.revolutions,
            self.rpm_cv * 100.0,
        )?;
        if !f.alternate() {
            write!(f, " · от начала к концу {:+.1} об/мин", self.rpm_change.as_f64())?;
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy)]
pub struct RunMeasurement {
    pub vector:            VibroVector,
    pub capture_integrity: CaptureIntegrity,
    pub capture_settings:  CaptureSettings,
    pub capture_window:    CaptureWindow,
    pub(crate) window_sample_timing: WindowSampleTiming,
    /// Число записанных отсчётов в окне захвата с обоими краями.
    pub(crate) window_sample_count: SampleCount,
    /// Число отсчётов в суммах IQ по полным оборотам окна.
    pub(crate) iq_sample_count: SampleCount,
    pub partial_edges:     PartialWindowEdges,
    /// Число предельных кодов выбранного канала во всём окне захвата, включая его края.
    pub saturated_samples: SampleCount,
    /// Число полных оборотов оценки с предельным кодом выбранного канала.
    pub(crate) saturated_revolutions: usize,
    /// Ближайший к предельному коду отсчёт в том же окне.
    pub adc_headroom:      AdcHeadroom,
    pub revolutions:       usize,
    pub rpm:               Rpm,
    /// Границы сглаженных RPM по полным оборотам, вошедшим в оценку 1×.
    pub rpm_min:           Rpm,
    pub rpm_max:           Rpm,
    pub rpm_change:        Rpm,
    /// Отношение СКО сглаженных RPM к среднему.
    pub rpm_cv:            f64,
    /// Разброс амплитуд отдельных оборотов, LSB при PGA 1.
    pub amplitude_std:     f64,
    /// СКО кратчайших угловых отклонений от кругового среднего.
    /// При нулевом сигнале или неопределённом круговом среднем фазы нет.
    pub phase_std:         Option<AngleRad>,
    /// СКО расстояния от IQ-вектора оборота до среднего IQ-вектора, LSB при PGA 1.
    pub iq_std:            f64,
}

/// Время между краями проверенного окна и крайними полными оборотами.
#[derive(Debug, Clone, Copy, Default)]
pub struct PartialWindowEdges {
    leading_ticks:  f64,
    trailing_ticks: f64,
}

#[derive(Debug, Clone, Copy)]
pub(crate) enum WindowSampleTiming {
    Measured(SampleIntervalStats),
    Reconstructed,
    Unknown,
}

impl WindowSampleTiming {
    fn report(self) -> String {
        match self {
            Self::Measured(stats) => format!("фактическая частота сэмплов {} Гц", stats.actual_sample_rate()),
            Self::Reconstructed => "шкала времени восстановлена по номиналу".into(),
            Self::Unknown => "фактическая частота сэмплов неизвестна".into(),
        }
    }
}

impl PartialWindowEdges {
    fn between(window: CaptureWindow, bounds: &Selection) -> Self {
        let used = selection_capture_window(window.recording_start_tick, bounds);
        Self {
            leading_ticks:  used.from - window.from,
            trailing_ticks: window.to - used.to,
        }
    }
}

impl std::fmt::Display for PartialWindowEdges {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let milliseconds = |ticks| 1000.0 * ticks / SYSTIMER_HZ;
        write!(
            f,
            "Вне оценки 1× · в начале {:.6} мс · в конце {:.6} мс",
            milliseconds(self.leading_ticks),
            milliseconds(self.trailing_ticks),
        )
    }
}

#[derive(Debug, Clone, Copy)]
pub struct AdcHeadroom {
    pub tick:      u64,
    code:          AdcCount,
    remaining_lsb: u32,
}

impl AdcHeadroom {
    pub(crate) fn new(tick: u64, code: AdcCount) -> Self {
        Self {
            tick,
            code,
            remaining_lsb: ads1256_headroom_lsb(code),
        }
    }

    pub fn remaining_lsb(&self) -> u32 {
        self.remaining_lsb
    }

    pub fn code_report(&self) -> String {
        format!(
            "Запас ADS1256 · {} LSB АЦП · код {:+}",
            self.remaining_lsb,
            self.code.as_i32()
        )
    }
}

impl std::fmt::Display for AdcHeadroom {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{} · тик {}", self.code_report(), self.tick)
    }
}

/// Вклад одного полного оборота в вектор выбранного канала при PGA 1.
pub struct RunRevolution {
    pub bounds:            Selection,
    pub rpm:               Rpm,
    pub vector:            VibroVector,
    pub iq_distance:       IqDistance,
    pub iq_sample_count:   SampleCount,
    pub saturated_samples: SampleCount,
}

pub struct RunRevolutionSequence {
    pub bounds:  Selection,
    revolutions: usize,
    label:       &'static str,
}

impl RunRevolutionSequence {
    fn from_revolutions(label: &'static str, sequence: &[RunRevolution]) -> Option<Self> {
        Some(Self {
            bounds: Selection {
                t_from: sequence.first()?.bounds.t_from,
                t_to:   sequence.last().unwrap().bounds.t_to,
            },
            revolutions: sequence.len(),
            label,
        })
    }
}

impl std::fmt::Display for RunRevolutionSequence {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "{} · оборотов {} · {:.6}–{:.6} с",
            self.label, self.revolutions, self.bounds.t_from, self.bounds.t_to,
        )
    }
}

pub type RunSaturatedRevolutionSequence = RunRevolutionSequence;

pub struct RunIqMeanAmplitudeRatio(Option<f64>);

impl std::fmt::Display for RunIqMeanAmplitudeRatio {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("Доля амплитуды 1× после комплексного усреднения · ")?;
        match self.0 {
            Some(ratio) => write!(f, "{:.2} %", 100.0 * ratio),
            None => f.write_str("не определена (средняя амплитуда оборотов равна нулю)"),
        }
    }
}

#[derive(Default)]
struct RpmExcursions {
    count:   usize,
    longest: Option<RunRevolutionSequence>,
}

#[derive(Default)]
pub struct RunRpmOutOfBandCounts {
    below: RpmExcursions,
    above: RpmExcursions,
}

impl RunRpmOutOfBandCounts {
    pub fn longest_sequences(&self) -> impl Iterator<Item = &RunRevolutionSequence> {
        self.below.longest.iter().chain(&self.above.longest)
    }
}

impl std::fmt::Display for RunRpmOutOfBandCounts {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "Полные обороты вне допуска ±{:.0} % от средней скорости окна · ниже {} · выше {}",
            100.0 * MAX_BALANCE_RPM_CHANGE,
            self.below.count,
            self.above.count,
        )
    }
}

/// Изменение сглаженной скорости от первого оборота пары ко второму.
pub struct RunRpmStep {
    pub bounds: Selection,
    pub change: Rpm,
}

impl std::fmt::Display for RunRpmStep {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "Наибольшее изменение между соседними оборотами · {:+.3} об/мин · {:.6}–{:.6} с",
            self.change.as_f64(),
            self.bounds.t_from,
            self.bounds.t_to,
        )
    }
}

/// Разность числа сэмплов IQ от первого полного оборота пары ко второму.
pub struct RunSampleCountStep {
    pub bounds: Selection,
    change:     i128,
}

impl std::fmt::Display for RunSampleCountStep {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "Наибольшее изменение числа сэмплов IQ между соседними оборотами · {:+} · {:.6}–{:.6} с",
            self.change, self.bounds.t_from, self.bounds.t_to,
        )
    }
}

/// Изменение амплитуды 1× от первого оборота пары ко второму в LSB при PGA 1.
pub struct RunAmplitudeStep {
    pub bounds: Selection,
    change_lsb: f64,
}

impl std::fmt::Display for RunAmplitudeStep {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "Наибольшее изменение амплитуды 1× между соседними оборотами · {:+.6} LSB при PGA 1 · {:.6}–{:.6} с",
            self.change_lsb, self.bounds.t_from, self.bounds.t_to,
        )
    }
}

/// Наклон линейной аппроксимации амплитуды 1× в LSB/с при PGA 1.
pub struct RunAmplitudeTrend(f64);

impl std::fmt::Display for RunAmplitudeTrend {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "Линейный тренд амплитуды 1× · {:+.3} LSB/с при PGA 1", self.0)
    }
}

/// Наклон развёрнутой фазы 1× в градусах в секунду.
pub struct RunPhaseTrend(Option<f64>);

impl std::fmt::Display for RunPhaseTrend {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self.0 {
            Some(slope) => write!(f, "Линейный тренд фазы 1× · {slope:+.3} °/с"),
            None => f.write_str("Линейный тренд фазы 1× · неопределён"),
        }
    }
}

/// Кратчайшее знаковое изменение фазы 1× от первого оборота пары ко второму.
pub struct RunPhaseStep {
    pub bounds: Selection,
    pub change: AngleRad,
}

impl std::fmt::Display for RunPhaseStep {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "Наибольший скачок фазы 1× между соседними оборотами · {:+.6}° · {:.6}–{:.6} с",
            self.change.to_degrees().as_f64(),
            self.bounds.t_from,
            self.bounds.t_to,
        )
    }
}

/// Евклидово расстояние между IQ-векторами в LSB при PGA 1.
pub struct IqDistance(f64);

impl IqDistance {
    /// Выборочный разброс вокруг комплексного среднего требует двух векторов.
    fn sample_spread(sum_squared_distances: f64, count: usize) -> Option<Self> {
        (count >= 2).then(|| Self((sum_squared_distances / (count - 1) as f64).sqrt()))
    }
}

impl std::fmt::Display for IqDistance {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{:.6} LSB при PGA 1", self.0)
    }
}

pub struct RunIqStep {
    pub bounds: Selection,
    distance:   IqDistance,
}

impl std::fmt::Display for RunIqStep {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "Наибольшее изменение IQ-вектора 1× между соседними оборотами · {} · {:.6}–{:.6} с",
            self.distance, self.bounds.t_from, self.bounds.t_to,
        )
    }
}

pub struct RunHalfWindowIq {
    revolutions_per_half: usize,
    first:                VibroVector,
    second:               VibroVector,
    distance:             IqDistance,
    spreads:              [Option<IqDistance>; 2],
}

impl RunHalfWindowIq {
    pub fn spread_label(&self) -> String {
        let [first, second] = self.spreads.each_ref().map(|spread| {
            spread
                .as_ref()
                .map_or_else(|| "неопределён".into(), ToString::to_string)
        });
        format!("Разброс IQ 1× по половинам окна · первая {first} · вторая {second}")
    }
}

impl std::fmt::Display for RunHalfWindowIq {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "Средние векторы 1× по половинам окна · по {} полных оборотов",
            self.revolutions_per_half
        )?;
        for (label, vector) in [("первая", self.first), ("вторая", self.second)] {
            write!(f, " · {label} ")?;
            write_iq_amplitude_phase(f, vector)?;
        }
        write!(f, " · модуль разности {}", self.distance)
    }
}

fn write_iq_amplitude_phase(f: &mut std::fmt::Formatter<'_>, vector: VibroVector) -> std::fmt::Result {
    write!(f, "{:.6} LSB при PGA 1 @ ", vector.amplitude)?;
    if vector.amplitude > 0.0 {
        write!(f, "{:.6}°", vector.phase_deg().rem_euclid(360.0))
    } else {
        f.write_str("фаза неопределённа")
    }
}

pub struct RunIqWindowEdge {
    omitted:  &'static str,
    vector:   VibroVector,
    distance: IqDistance,
}

impl std::fmt::Display for RunIqWindowEdge {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "Средний вектор 1× без {} оборота · ", self.omitted)?;
        write_iq_amplitude_phase(f, self.vector)?;
        write!(f, " · модуль изменения IQ {}", self.distance)
    }
}

pub struct RunHalfWindowSpeed {
    halves: [Moments; 2],
}

impl std::fmt::Display for RunHalfWindowSpeed {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "Сглаженная скорость по половинам окна · по {} полных оборотов",
            self.halves[0].n
        )?;
        for (label, speed) in ["первая", "вторая"].into_iter().zip(self.halves) {
            write!(f, " · {label} {:.3} об/мин, CV {:.2} %", speed.mean, 100.0 * speed.cv())?;
        }
        Ok(())
    }
}

impl RunRevolution {
    /// При равном числе сэмплов выбираем первый оборот хронологического списка.
    pub fn sample_count_extrema(revolutions: &[Self]) -> Option<[&Self; 2]> {
        let sample_count = |rev: &&Self| rev.iq_sample_count;
        let min = revolutions.iter().min_by_key(sample_count)?;
        // max_by_key выбирает последний из равных, поэтому обходим список с конца.
        let max = revolutions.iter().rev().max_by_key(sample_count).unwrap();
        Some([min, max])
    }

    pub fn sample_count_range_label(revolutions: &[Self]) -> Option<String> {
        let [min, max] = Self::sample_count_extrema(revolutions)?.map(|rev| rev.iq_sample_count);
        Some(format!(
            "Сэмплов в оценке 1× на полный оборот · минимум {min} · максимум {max}"
        ))
    }

    /// Список оценки содержит смежные полные обороты в порядке времени.
    pub fn largest_sample_count_step(revolutions: &[Self]) -> Option<RunSampleCountStep> {
        let count = |rev: &Self| rev.iq_sample_count.as_usize() as i128;
        let (bounds, change) = Self::largest_adjacent_step(
            revolutions,
            |first, second| count(second) - count(first),
            |a, b| a.abs().cmp(&b.abs()),
        )?;
        Some(RunSampleCountStep { bounds, change })
    }

    /// Список оценки содержит смежные полные обороты в порядке времени.
    pub fn longest_saturated_sequence(revolutions: &[Self]) -> Option<RunSaturatedRevolutionSequence> {
        // max_by_key берёт последний из равных. Обратный обход сохраняет раннюю группу.
        let sequence = revolutions
            .rsplit(|revolution| revolution.saturated_samples == SampleCount::ZERO)
            .max_by_key(|sequence| sequence.len())?;
        RunRevolutionSequence::from_revolutions(
            "Самая длинная последовательность с насыщением ADS1256",
            sequence,
        )
    }

    /// Средний вектор и список полных оборотов берутся из одной оценки канала.
    pub fn iq_mean_amplitude_ratio(revolutions: &[Self], mean: VibroVector) -> RunIqMeanAmplitudeRatio {
        let amplitude_sum: f64 = revolutions.iter().map(|rev| rev.vector.amplitude).sum();
        RunIqMeanAmplitudeRatio((amplitude_sum > 0.0).then(|| {
            let mean_amplitude = amplitude_sum / revolutions.len() as f64;
            mean.amplitude / mean_amplitude
        }))
    }

    /// Средняя скорость берётся из оценки по этому же списку полных оборотов.
    /// Границы допуска включены. Список содержит смежные обороты в порядке времени.
    pub fn rpm_out_of_band_counts(revolutions: &[Self], mean: Rpm) -> RunRpmOutOfBandCounts {
        #[derive(PartialEq)]
        enum RpmBand {
            Below,
            Within,
            Above,
        }

        let mean = mean.as_f64();
        let tolerance = mean * MAX_BALANCE_RPM_CHANGE;
        let (lower, upper) = (mean - tolerance, mean + tolerance);
        let band = |revolution: &Self| {
            let rpm = revolution.rpm.as_f64();
            if rpm < lower {
                RpmBand::Below
            } else if rpm > upper {
                RpmBand::Above
            } else {
                RpmBand::Within
            }
        };
        let mut counts = RunRpmOutOfBandCounts::default();
        for sequence in revolutions.chunk_by(|a, b| band(a) == band(b)) {
            let (side, label) = match band(&sequence[0]) {
                RpmBand::Below => (&mut counts.below, "Самый длинный участок ниже допуска скорости"),
                RpmBand::Above => (&mut counts.above, "Самый длинный участок выше допуска скорости"),
                RpmBand::Within => continue,
            };
            side.count += sequence.len();
            // При равной длине остаётся первый участок по времени.
            if side
                .longest
                .as_ref()
                .is_none_or(|longest| sequence.len() > longest.revolutions)
            {
                side.longest = RunRevolutionSequence::from_revolutions(label, sequence);
            }
        }
        counts
    }

    /// Сравниваем равные половины хронологического списка. Средний оборот
    /// нечётного окна остаётся в общей оценке, но не входит в сравнение.
    fn window_halves(revolutions: &[Self]) -> Option<[&[Self]; 2]> {
        let half = revolutions.len() / 2;
        (half != 0).then(|| [&revolutions[..half], &revolutions[revolutions.len() - half..]])
    }

    pub fn half_window_iq(revolutions: &[Self]) -> Option<RunHalfWindowIq> {
        let halves = Self::window_halves(revolutions)?;
        let half = halves[0].len();
        let [(first, first_spread), (second, second_spread)] = halves.map(|half_window| {
            let vectors = half_window
                .iter()
                .map(|revolution| revolution.vector.to_complex());
            let mean = vectors.clone().reduce(|a, b| a + b).unwrap() / half as f64;
            let sum_squared_distances = vectors.map(|vector| (vector - mean).norm_sqr()).sum();
            (mean, IqDistance::sample_spread(sum_squared_distances, half))
        });
        Some(RunHalfWindowIq {
            revolutions_per_half: half,
            first:                VibroVector::from_complex(first),
            second:               VibroVector::from_complex(second),
            distance:             IqDistance((second - first).norm()),
            spreads:              [first_spread, second_spread],
        })
    }

    /// Средний вектор и полные обороты берутся из одной оценки канала.
    /// После исключения первого или последнего оборота должны остаться хотя бы два.
    pub fn iq_window_edge_sensitivity(
        revolutions: &[Self],
        mean: VibroVector,
    ) -> Option<[RunIqWindowEdge; 2]> {
        let [first, middle @ .., last] = revolutions else {
            return None;
        };
        // При двух полных оборотах середина пуста. Для обоих сокращённых окон
        // переиспользуем одну сумму, добавляя к ней только оставшийся край.
        let middle_sum = middle
            .iter()
            .map(|revolution| revolution.vector.to_complex())
            .reduce(|sum, vector| sum + vector)?;
        let count = (revolutions.len() - 1) as f64;
        let mean = mean.to_complex();
        Some([("первого", last), ("последнего", first)].map(|(omitted, retained)| {
            let trimmed_mean = (middle_sum + retained.vector.to_complex()) / count;
            RunIqWindowEdge {
                omitted,
                vector: VibroVector::from_complex(trimmed_mean),
                distance: IqDistance((trimmed_mean - mean).norm()),
            }
        }))
    }

    pub fn half_window_speed(revolutions: &[Self]) -> Option<RunHalfWindowSpeed> {
        let halves = Self::window_halves(revolutions)?.map(|half_window| {
            let mut speed = Moments::default();
            for revolution in half_window {
                speed.push(revolution.rpm.as_f64());
            }
            speed
        });
        Some(RunHalfWindowSpeed { halves })
    }

    /// Полные обороты оценки передаются в порядке времени.
    pub fn largest_rpm_step(revolutions: &[Self]) -> Option<RunRpmStep> {
        let (bounds, change) = Self::largest_step_by(revolutions, |rev| rev.rpm.as_f64())?;
        Some(RunRpmStep {
            bounds,
            change: Rpm::new(change),
        })
    }

    /// Амплитуды уже приведены к PGA 1 при расчёте векторов полных оборотов.
    pub fn largest_amplitude_step(revolutions: &[Self]) -> Option<RunAmplitudeStep> {
        let (bounds, change_lsb) = Self::largest_step_by(revolutions, |rev| rev.vector.amplitude)?;
        Some(RunAmplitudeStep { bounds, change_lsb })
    }

    pub fn amplitude_trend(revolutions: &[Self]) -> Option<RunAmplitudeTrend> {
        let amplitudes = revolutions.iter().map(|rev| rev.vector.amplitude);
        Self::linear_trend(revolutions, amplitudes).map(RunAmplitudeTrend)
    }

    pub fn phase_trend(revolutions: &[Self]) -> RunPhaseTrend {
        // При нулевой амплитуде переход через этот оборот неоднозначен.
        if revolutions.iter().any(|rev| rev.vector.amplitude <= 0.0) {
            return RunPhaseTrend(None);
        }
        let steps = revolutions
            .array_windows::<2>()
            .map(|[first, second]| Self::phase_change(first, second).as_f64());
        let phases = std::iter::once(0.0).chain(steps).scan(0.0, |phase, step| {
            *phase += step;
            Some(*phase)
        });
        RunPhaseTrend(Self::linear_trend(revolutions, phases).map(f64::to_degrees))
    }

    /// МНК по серединам полных оборотов с одинаковым весом каждого оборота.
    fn linear_trend(revolutions: &[Self], values: impl Iterator<Item = f64> + Clone) -> Option<f64> {
        let [first, _, ..] = revolutions else {
            return None;
        };
        let origin = first.bounds.t_from;
        let times = revolutions
            .iter()
            .map(|rev| (rev.bounds.t_from - origin).midpoint(rev.bounds.t_to - origin));
        let points = times.zip(values);
        let (time_sum, value_sum) = points
            .clone()
            .fold((0.0, 0.0), |(t, v), (time, value)| (t + time, v + value));
        let count = revolutions.len() as f64;
        let (time_mean, value_mean) = (time_sum / count, value_sum / count);
        let (covariance, time_variance) = points.fold((0.0, 0.0), |(xy, xx), (time, value)| {
            let dt = time - time_mean;
            (xy + dt * (value - value_mean), xx + dt * dt)
        });
        (time_variance > 0.0).then(|| covariance / time_variance)
    }

    fn largest_step_by(revolutions: &[Self], value: impl Fn(&Self) -> f64) -> Option<(Selection, f64)> {
        Self::largest_adjacent_step(
            revolutions,
            |first, second| value(second) - value(first),
            |a, b| a.abs().total_cmp(&b.abs()),
        )
    }

    fn largest_adjacent_step<T>(
        revolutions: &[Self],
        change: impl Fn(&Self, &Self) -> T,
        compare_magnitude: impl Fn(&T, &T) -> Ordering,
    ) -> Option<(Selection, T)> {
        // max_by выбирает последний из равных. Обратный обход сохраняет раннюю пару.
        revolutions
            .array_windows::<2>()
            .rev()
            .map(|[first, second]| {
                (
                    Selection {
                        t_from: first.bounds.t_from,
                        t_to:   second.bounds.t_to,
                    },
                    change(first, second),
                )
            })
            .max_by(|(_, a), (_, b)| compare_magnitude(a, b))
    }

    /// Обороты с неопределённой фазой исключают обе соседние пары.
    pub fn largest_phase_step(revolutions: &[Self]) -> Option<RunPhaseStep> {
        // Как и для скорости, при равенстве модулей остаётся ранняя пара.
        revolutions
            .array_windows::<2>()
            .rev()
            .filter(|[first, second]| first.vector.amplitude > 0.0 && second.vector.amplitude > 0.0)
            .map(|[first, second]| {
                RunPhaseStep {
                    bounds: Selection {
                        t_from: first.bounds.t_from,
                        t_to:   second.bounds.t_to,
                    },
                    change: Self::phase_change(first, second),
                }
            })
            .max_by(|a, b| a.change.as_f64().abs().total_cmp(&b.change.as_f64().abs()))
    }

    fn phase_change(first: &Self, second: &Self) -> AngleRad {
        AngleRad::new(second.vector.phase - first.vector.phase).normalized()
    }

    /// Оценка даёт последовательные полные обороты с IQ-векторами при PGA 1.
    pub fn largest_iq_step(revolutions: &[Self]) -> Option<RunIqStep> {
        // max_by берёт последний из равных. Обратный обход сохраняет раннюю пару.
        revolutions
            .array_windows::<2>()
            .rev()
            .map(|[first, second]| {
                RunIqStep {
                    bounds:   Selection {
                        t_from: first.bounds.t_from,
                        t_to:   second.bounds.t_to,
                    },
                    distance: IqDistance((second.vector.to_complex() - first.vector.to_complex()).norm()),
                }
            })
            .max_by(|a, b| a.distance.0.total_cmp(&b.distance.0))
    }

    pub fn amplitude_extrema(revolutions: &[Self]) -> Option<[&Self; 2]> {
        let by_amplitude = |a: &&Self, b: &&Self| a.vector.amplitude.total_cmp(&b.vector.amplitude);
        let min = revolutions.iter().min_by(by_amplitude)?;
        // max_by выбирает последний из равных. Обратный обход сохраняет ранний оборот.
        let max = revolutions.iter().rev().max_by(by_amplitude).unwrap();
        Some([min, max])
    }

    pub fn amplitude_label(&self) -> String {
        format!(
            "{:.6} LSB при PGA 1 · оборот {:.6}–{:.6} с",
            self.vector.amplitude, self.bounds.t_from, self.bounds.t_to
        )
    }

    pub fn farthest_from_mean(revolutions: &[Self]) -> Option<&Self> {
        // max_by выбирает последний из равных. В обратном обходе это первый оборот окна.
        revolutions
            .iter()
            .rev()
            .max_by(|a, b| a.iq_distance.0.total_cmp(&b.iq_distance.0))
    }
}

impl std::fmt::Display for RunRevolution {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "оборот {:.6}–{:.6} с · {:.3} об/мин · 1× {:.6} LSB @ ",
            self.bounds.t_from,
            self.bounds.t_to,
            self.rpm.as_f64(),
            self.vector.amplitude,
        )?;
        if self.vector.amplitude > 0.0 {
            write!(f, "{:.6}°", self.vector.phase_deg().rem_euclid(360.0))?;
        } else {
            f.write_str("фаза неопределённа")?;
        }
        if self.saturated_samples != SampleCount::ZERO {
            write!(
                f,
                " · насыщение ADS1256 · число предельных отсчётов {}",
                self.saturated_samples
            )?;
        }
        Ok(())
    }
}

impl RunMeasurement {
    pub fn evaluated_window_report(&self) -> String {
        let window_ticks = self.capture_window.to - self.capture_window.from;
        // Полные обороты смежны, поэтому из длительности окна вычитаются только края.
        let evaluated_ticks =
            window_ticks - self.partial_edges.leading_ticks - self.partial_edges.trailing_ticks;
        format!(
            "В оценке 1× · {:.6} с · {:.2} % окна",
            evaluated_ticks / SYSTIMER_HZ,
            100.0 * evaluated_ticks / window_ticks,
        )
    }

    pub fn speed_report(&self) -> String {
        self.speed().to_string()
    }

    pub fn speed(&self) -> RunSpeed {
        RunSpeed {
            rpm:         self.rpm,
            rpm_min:     self.rpm_min,
            rpm_max:     self.rpm_max,
            rpm_change:  self.rpm_change,
            revolutions: self.revolutions,
            rpm_cv:      self.rpm_cv,
        }
    }

    pub fn rpm_range_warning(&self, reference: Rpm) -> Option<String> {
        let limits = RunLimits::default().with_reference_rpm(reference);
        (limits.accepts_rpm(self.rpm) && !limits.accepts_rpm_range(self.speed())).then(|| {
            format!(
                "часть оборотов вне допуска ±{:.1} % от {:.1} об/мин · диапазон {:.1}–{:.1} об/мин",
                MAX_BALANCE_RPM_CHANGE * 100.0,
                reference.as_f64(),
                self.rpm_min.as_f64(),
                self.rpm_max.as_f64()
            )
        })
    }

    pub fn capture_report(&self) -> String {
        let source = match self.capture_integrity {
            CaptureIntegrity::Verified => "настройки периода захвата",
            CaptureIntegrity::Unknown => "параметры записи без журнала захвата",
        };
        format!(
            "{} · {} · принято сэмплов {} · из них в оценке 1× {} · PGA {} · номинальная частота АЦП {} Гц ({source}) · {}",
            self.capture_integrity,
            self.capture_window,
            self.window_sample_count,
            self.iq_sample_count,
            self.capture_settings.pga,
            self.capture_settings.sample_rate.as_u16(),
            self.window_sample_timing.report(),
        )
    }

    pub fn capture_report_with_intervals(&self) -> String {
        let report = self.capture_report();
        match self.sample_intervals() {
            Some(intervals) => format!("{report} · {intervals}"),
            None => report,
        }
    }

    pub fn sample_intervals(&self) -> Option<SampleIntervalStats> {
        match self.window_sample_timing {
            WindowSampleTiming::Measured(stats) => Some(stats),
            WindowSampleTiming::Reconstructed | WindowSampleTiming::Unknown => None,
        }
    }

    pub fn saturation_warning(&self) -> Option<String> {
        (self.saturated_samples != SampleCount::ZERO).then(|| {
            format!(
                "Насыщение ADS1256 · число предельных отсчётов {}",
                self.saturated_samples
            )
        })
    }

    pub fn saturated_revolutions_report(&self) -> String {
        format!(
            "Полные обороты с насыщением ADS1256 · {} из {}",
            self.saturated_revolutions, self.revolutions
        )
    }

    /// Если область разброса достигает нуля, направление среднего вектора ненадёжно.
    pub fn iq_warning(&self) -> Option<String> {
        (self.iq_std >= self.vector.amplitude).then(|| {
            format!(
                "Фаза 1× ненадёжна · радиус разброса IQ {:.2} LSB ≥ амплитуды среднего вектора {:.2} LSB",
                self.iq_std, self.vector.amplitude
            )
        })
    }
}

impl std::fmt::Display for RunMeasurement {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "1× {:.2} ± {:.2} LSB @ ",
            self.vector.amplitude, self.amplitude_std
        )?;
        if let Some(phase_std) = self.phase_std {
            write!(
                f,
                "{:.1}° ± {:.1}°",
                self.vector.phase_deg().rem_euclid(360.0),
                phase_std.to_degrees().as_f64()
            )?;
        } else {
            write!(f, "фаза неопределённа")?;
        }
        write!(f, " · {}", self.speed_report())
    }
}

#[derive(Debug)]
pub struct SteadyWindow {
    pub bounds:   Selection,
    measurements: [RunMeasurement; 2],
}

impl SteadyWindow {
    pub fn measurement(&self, channel: Channel) -> &RunMeasurement {
        match channel {
            Channel::Ch0 => &self.measurements[0],
            Channel::Ch1 => &self.measurements[1],
        }
    }

    pub fn longest(windows: &[Self]) -> Option<&Self> {
        // max_by_key при равенстве берёт последний элемент. Обратный
        // порядок сохраняет более раннее окно.
        windows
            .iter()
            .rev()
            .max_by_key(|window| window.measurements[0].revolutions)
    }

    /// При равной пригодности диапазона оборотов предпочитаем окно без насыщения
    /// на всех используемых каналах. Затем учитываем длину и время начала окна.
    pub fn best_rpm_match<'a>(windows: &'a [Self], reference: Rpm, channels: &[Channel]) -> Option<&'a Self> {
        let limits = RunLimits::default().with_reference_rpm(reference);
        windows.iter().rev().max_by_key(|window| {
            let (rpm_in_range, revolutions) = limits.window_rank(window.measurements[0].speed());
            let unsaturated = channels
                .iter()
                .all(|&channel| window.measurement(channel).saturated_samples == SampleCount::ZERO);
            (rpm_in_range, unsaturated, revolutions)
        })
    }
}

#[derive(Debug)]
pub struct RejectedSegment {
    bounds: Selection,
    reason: RunError,
}

impl std::fmt::Display for RejectedSegment {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "Подтверждённый участок {:.6}–{:.6} с · нет пригодного окна · ",
            self.bounds.t_from, self.bounds.t_to
        )?;
        match &self.reason {
            RunError::TooFewRevolutions { found, required } => {
                write!(f, "полных оборотов подряд — {found}, нужно {required}")
            }
            reason => write!(f, "{reason}"),
        }
    }
}

#[derive(Debug, Default)]
pub struct SteadyWindowSearch {
    pub windows:           Vec<SteadyWindow>,
    pub rejected_segments: Vec<RejectedSegment>,
}

/// Непересекающиеся стационарные окна подтверждённых участков в порядке времени.
/// Длина измеряется числом полных оборотов. При равенстве берётся раннее окно.
/// При подборе по оборотам средний RPM каждого кандидата в допуске.
/// Для автовыбора между ними используется [`SteadyWindow::best_rpm_match`].
/// Для записи без журнала и подбора оборотов возвращается одно самое длинное окно.
pub fn find_steady_windows(rec: &Recording, limits: RunLimits) -> Result<Vec<SteadyWindow>, RunError> {
    let search = find_steady_windows_with_diagnostics(rec, limits)?;
    if search.windows.is_empty() {
        let nearest = limits.nearest_rpm(search.rejected_segments.iter().filter_map(|segment| {
            match segment.reason {
                RunError::NoSteadyWindowAtRpm { nearest, .. } => nearest,
                _ => None,
            }
        }));
        return Err(limits.no_steady_window_with_nearest(nearest));
    }
    Ok(search.windows)
}

/// Поиск по всей записи с причинами отказа для участков без единого окна.
/// В подтверждённой записи отсутствие окон сохраняет диагностику участков.
pub fn find_steady_windows_with_diagnostics(
    rec: &Recording,
    limits: RunLimits,
) -> Result<SteadyWindowSearch, RunError> {
    let channels = [Channel::Ch0, Channel::Ch1];
    let start = rec.samples.first().ok_or(RunError::EmptyRecording)?.tick;
    let full_window = CaptureWindow {
        recording_start_tick: start,
        from: start as f64,
        to: rec.samples.last().unwrap().tick as f64,
    };
    let Some(capture) = &rec.capture else {
        if limits.reference_rpm.is_none() {
            let (measurements, bounds) = measure_recording(rec, None, limits, channels)?;
            return Ok(SteadyWindowSearch {
                windows: vec![SteadyWindow { bounds, measurements }],
                ..Default::default()
            });
        }
        let (settings, integrity) = validate_capture(rec, full_window.from, full_window.to)
            .expect("для записи без журнала берутся параметры записи");
        let points = recording_run_points(rec, None, full_window, settings.pga)?;
        let windows = RunWindow::steady_plateaus(&points, limits);
        if windows.is_empty() {
            return Err(limits.no_steady_window_with_nearest(RunWindow::nearest_steady_rpm(&points, limits)));
        }
        return Ok(SteadyWindowSearch {
            windows: windows
                .iter()
                .map(|window| {
                    let (measurements, bounds) =
                        window.measure_in_bounds(rec, start, channels, integrity, settings);
                    SteadyWindow { bounds, measurements }
                })
                .collect(),
            ..Default::default()
        });
    };
    let mut search = SteadyWindowSearch::default();
    // Считаем фактически пригодные для IQ обороты и на коротких участках.
    visit_verified_run_points(rec, capture, full_window, 1, |segment, points, _| {
        let windows = RunWindow::steady_plateaus(points, limits);
        if windows.is_empty() {
            let found = continuous_run_points(points).map(<[_]>::len).max().unwrap_or(0);
            let reason = if segment.settings.pga == 0 {
                RunError::ZeroPga
            } else if found < limits.min_revs {
                RunError::TooFewRevolutions {
                    found,
                    required: limits.min_revs,
                }
            } else if limits.reference_rpm.is_some() {
                limits.no_steady_window_with_nearest(RunWindow::nearest_steady_rpm(points, limits))
            } else {
                RunError::SpeedSpreadExceedsLimit {
                    limit:    limits.max_cv,
                    min_revs: limits.min_revs,
                }
            };
            let seconds = |tick| (tick - start) as f64 / SYSTIMER_HZ;
            search.rejected_segments.push(RejectedSegment {
                bounds: Selection {
                    t_from: seconds(segment.samples[0].tick),
                    t_to:   seconds(segment.samples.last().unwrap().tick),
                },
                reason,
            });
        } else {
            for window in windows {
                let (measurements, bounds) = window.measure_in_bounds(
                    rec,
                    start,
                    channels,
                    CaptureIntegrity::Verified,
                    segment.settings,
                );
                search.windows.push(SteadyWindow { bounds, measurements });
            }
        }
    })?;
    Ok(search)
}

fn run_points(samples: &[Sample], ticks: &[u64], start: u64, pga: u8) -> Vec<OrderPoint> {
    let pll = run_pll(ticks, &PllParams::default_16mhz());
    order_track(samples, &pll, start, SYSTIMER_HZ, pga, false, false)
}

fn selection_tick(start: u64, seconds: f64) -> f64 {
    let offset = seconds * SYSTIMER_HZ;
    let rounded = offset.round();
    // Обратный перевод секунд может сдвинуть ровную границу на долю тика,
    // например за последний сэмпл периода. Сохраняем дробные границы.
    let offset = if rounded / SYSTIMER_HZ == seconds {
        rounded
    } else {
        offset
    };
    start as f64 + offset
}

fn selection_capture_window(start: u64, selection: &Selection) -> CaptureWindow {
    CaptureWindow {
        recording_start_tick: start,
        from: selection_tick(start, selection.t_from),
        to: selection_tick(start, selection.t_to),
    }
}

/// Проверка охватывает всё выделение, включая неполные обороты на его краях.
/// PLL инициализируется на непрерывном участке с подтверждённым захватом.
/// Без выделения поиск идёт по всем таким участкам. В записях без журнала
/// PLL обрабатывает всю запись.
pub fn measure_recording<const N: usize>(
    rec: &Recording,
    selection: Option<&Selection>,
    limits: RunLimits,
    channels: [Channel; N],
) -> Result<([RunMeasurement; N], Selection), RunError> {
    let (measurements, bounds, ()) = measure_recording_impl(rec, selection, limits, channels, |_, _| ())?;
    Ok((measurements, bounds))
}

/// Та же оценка с точками IQ, из которых рассчитан итог выбранного канала.
pub fn measure_recording_with_revolutions(
    rec: &Recording,
    selection: Option<&Selection>,
    limits: RunLimits,
    channel: Channel,
) -> Result<(RunMeasurement, Selection, Vec<RunRevolution>), RunError> {
    let ([measurement], bounds, revolutions) =
        measure_recording_impl(rec, selection, limits, [channel], |[run], points| {
            let mean = run.vector.to_complex();
            points
                .iter()
                .map(|p| {
                    let vector = p.vv_1x(channel);
                    RunRevolution {
                        bounds: Selection {
                            t_from: p.t_from,
                            t_to:   p.t_to,
                        },
                        rpm: Rpm::new(p.rpm),
                        vector,
                        iq_distance: IqDistance((vector.to_complex() - mean).norm()),
                        iq_sample_count: p.iq_sample_count,
                        saturated_samples: p.saturated_samples(channel),
                    }
                })
                .collect()
        })?;
    Ok((measurement, bounds, revolutions))
}

fn measure_recording_impl<const N: usize, D>(
    rec: &Recording,
    selection: Option<&Selection>,
    limits: RunLimits,
    channels: [Channel; N],
    details: impl Fn(&[RunMeasurement; N], &[OrderPoint]) -> D,
) -> Result<([RunMeasurement; N], Selection, D), RunError> {
    let start = rec.samples.first().ok_or(RunError::EmptyRecording)?.tick;
    let last = rec.samples.last().unwrap().tick;
    let (from, to) = match selection {
        Some(window) => {
            if !window.t_from.is_finite() || !window.t_to.is_finite() || window.t_from > window.t_to {
                return Err(RunError::InvalidWindow);
            }
            let from = selection_tick(start, window.t_from).max(start as f64);
            let to = selection_tick(start, window.t_to).min(last as f64);
            if from > to {
                return Err(RunError::NoFullRevolutionInWindow {
                    window: window.clone(),
                });
            }
            (from, to)
        }
        None => (start as f64, last as f64),
    };
    let capture_window = CaptureWindow {
        recording_start_tick: start,
        from,
        to,
    };
    if selection.is_none()
        && let Some(capture) = &rec.capture
    {
        return measure_longest_verified(rec, capture, capture_window, limits, channels, details);
    }
    let (settings, integrity) = validate_capture(rec, from, to).map_err(|issue| {
        RunError::Capture {
            window: capture_window,
            issue,
        }
    })?;
    let points = recording_run_points(rec, selection, capture_window, settings.pga)?;
    let window = match selection {
        Some(selection) => RunWindow::select(&points, selection, limits)?,
        None => {
            RunWindow::preferred_steady(&points, limits).ok_or_else(|| {
                limits.no_steady_window_with_nearest(RunWindow::nearest_steady_rpm(&points, limits))
            })?
        }
    };
    let bounds = window.bounds();
    let capture_window = if selection.is_none() {
        selection_capture_window(start, &bounds)
    } else {
        capture_window
    };
    let measurements = window.measure_channels(rec, channels, integrity, capture_window, settings);
    Ok((measurements, bounds, details(&measurements, window.points)))
}

fn recording_run_points(
    rec: &Recording,
    selection: Option<&Selection>,
    capture_window: CaptureWindow,
    pga: u8,
) -> Result<Vec<OrderPoint>, RunError> {
    if pga == 0 {
        return Err(RunError::ZeroPga);
    }
    let ticks = keyphasor_ticks(&rec.samples, &rec.kp_ticks);
    if ticks.len() < 3 {
        return Err(RunError::TooFewKeyphasorMarks { found: ticks.len() });
    }
    check_mark_order(&ticks)?;
    let start = capture_window.recording_start_tick;
    if let (Some(selection), Some(capture)) = (selection, &rec.capture) {
        let segments = verified_segments(&rec.samples, capture).map_err(|issue| {
            RunError::Capture {
                window: capture_window,
                issue,
            }
        })?;
        // Проверка всего окна уже исключила пересечение разрыва. Край
        // выделения может лежать между крайним сэмплом участка и разрывом,
        // поэтому ищем участок по пересечению с его сэмплами.
        let segment = segments
            .into_iter()
            .find(|segment| segment.intersects(capture_window.from, capture_window.to))
            .ok_or_else(|| {
                RunError::NoFullRevolutionInWindow {
                    window: selection.clone(),
                }
            })?;
        let ticks = segment.keyphasor_ticks(&ticks);
        if ticks.len() < 3 {
            return Err(RunError::TooFewKeyphasorMarks { found: ticks.len() });
        }
        Ok(run_points(segment.samples, ticks, start, pga))
    } else {
        Ok(run_points(&rec.samples, &ticks, start, pga))
    }
}

fn measure_longest_verified<const N: usize, D>(
    rec: &Recording,
    capture: &RecordingCapture,
    full_window: CaptureWindow,
    limits: RunLimits,
    channels: [Channel; N],
    details: impl Fn(&[RunMeasurement; N], &[OrderPoint]) -> D,
) -> Result<([RunMeasurement; N], Selection, D), RunError> {
    let start = full_window.recording_start_tick;
    let mut best = None;
    let mut nearest = None;
    visit_verified_run_points(
        rec,
        capture,
        full_window,
        limits.min_revs,
        |segment, points, min_revs| {
            if let Some(window) = RunWindow::preferred_steady(
                points,
                RunLimits {
                    min_revs: *min_revs,
                    ..limits
                },
            ) {
                let rank = limits.window_rank(window.speed_summary());
                if best.as_ref().is_some_and(|(best_rank, _)| *best_rank >= rank) {
                    return;
                }
                // Пока есть только окно со средней скоростью в допуске,
                // целиком подходящее плато может оказаться короче.
                if rank.0 {
                    *min_revs = window.speed.n + 1;
                }
                let (measurements, bounds) = window.measure_in_bounds(
                    rec,
                    start,
                    channels,
                    CaptureIntegrity::Verified,
                    segment.settings,
                );
                best = Some((
                    rank,
                    (measurements, bounds, details(&measurements, window.points)),
                ));
            } else if best.is_none() {
                nearest = limits.nearest_rpm(
                    nearest
                        .into_iter()
                        .chain(RunWindow::nearest_steady_rpm(points, limits)),
                );
            }
        },
    )?;
    best.map(|(_, result)| result)
        .ok_or_else(|| limits.no_steady_window_with_nearest(nearest))
}

fn visit_verified_run_points(
    rec: &Recording,
    capture: &RecordingCapture,
    full_window: CaptureWindow,
    mut min_revs: usize,
    mut visit: impl FnMut(&CaptureSegment<'_>, &[OrderPoint], &mut usize),
) -> Result<(), RunError> {
    let segments = verified_segments(&rec.samples, capture).map_err(|issue| {
        RunError::Capture {
            window: full_window,
            issue,
        }
    })?;
    let ticks = keyphasor_ticks(&rec.samples, &rec.kp_ticks);
    check_mark_order(&ticks)?;
    let start = full_window.recording_start_tick;
    for segment in segments {
        let ticks = segment.keyphasor_ticks(&ticks);
        // Первая метка инициализирует PLL. Между оставшимися метками должно
        // хватить оборотов для окна.
        // PLL получает метки только этого участка, поэтому пропущенная
        // метка между участками не растягивает оценку периода следующего.
        let points = if segment.settings.pga != 0 && ticks.len().saturating_sub(2) >= min_revs {
            run_points(segment.samples, ticks, start, segment.settings.pga)
        } else {
            Vec::new()
        };
        visit(&segment, &points, &mut min_revs);
    }
    Ok(())
}

fn check_mark_order(ticks: &[u64]) -> Result<(), RunError> {
    if !ticks.is_sorted_by(|a, b| a < b) {
        return Err(RunError::UnorderedKeyphasorMarks);
    }
    Ok(())
}

#[derive(Clone, Copy)]
pub struct RunLimits {
    max_cv:        f64,
    min_revs:      usize,
    reference_rpm: Option<Rpm>,
}

impl Default for RunLimits {
    fn default() -> Self {
        Self {
            max_cv:        MAX_RPM_CV,
            min_revs:      MIN_REVOLUTIONS,
            reference_rpm: None,
        }
    }
}

impl RunLimits {
    pub fn new(max_cv: f64, min_revs: usize) -> Option<Self> {
        (max_cv.is_finite() && max_cv > 0.0 && min_revs >= 2).then_some(Self {
            max_cv,
            min_revs,
            reference_rpm: None,
        })
    }

    /// Ограничить среднюю скорость допуском балансировки и предпочитать
    /// при автовыборе плато, у которых в допуске весь диапазон.
    pub fn with_reference_rpm(mut self, reference: Rpm) -> Self {
        self.reference_rpm = Some(reference);
        self
    }

    fn accepts_rpm(self, rpm: Rpm) -> bool {
        self.reference_rpm
            .is_none_or(|reference| relative_rpm_change(reference, rpm).abs() <= MAX_BALANCE_RPM_CHANGE)
    }

    fn accepts_rpm_range(self, speed: RunSpeed) -> bool {
        self.accepts_rpm(speed.rpm_min) && self.accepts_rpm(speed.rpm_max)
    }

    fn window_rank(self, speed: RunSpeed) -> (bool, usize) {
        (self.accepts_rpm_range(speed), speed.revolutions)
    }

    fn nearest_rpm(self, candidates: impl IntoIterator<Item = Rpm>) -> Option<Rpm> {
        let reference = self.reference_rpm?;
        let distance = |rpm: Rpm| relative_rpm_change(reference, rpm).abs();
        candidates
            .into_iter()
            .min_by(|a, b| distance(*a).total_cmp(&distance(*b)))
    }

    pub fn no_steady_window(self) -> RunError {
        self.no_steady_window_with_nearest(None)
    }

    fn no_steady_window_with_nearest(self, nearest: Option<Rpm>) -> RunError {
        match self.reference_rpm {
            Some(reference) => {
                RunError::NoSteadyWindowAtRpm {
                    limit: self.max_cv,
                    min_revs: self.min_revs,
                    reference,
                    nearest,
                }
            }
            None => {
                RunError::NoSteadyWindow {
                    limit:    self.max_cv,
                    min_revs: self.min_revs,
                }
            }
        }
    }
}

fn continuous_run_points(points: &[OrderPoint]) -> impl Iterator<Item = &[OrderPoint]> {
    points.chunk_by(|a, b| a.t_to == b.t_from)
}

#[derive(Clone, Copy, Default)]
struct Moments {
    n:    usize,
    mean: f64,
    m2:   f64,
}

impl Moments {
    fn push(&mut self, x: f64) {
        self.n += 1;
        let delta = x - self.mean;
        self.mean += delta / self.n as f64;
        self.m2 += delta * (x - self.mean);
    }

    fn cv(self) -> f64 {
        (self.m2.max(0.0) / self.n as f64).sqrt() / self.mean
    }
}

/// Качество скорости проверено один раз для всех каналов окна.
struct RunWindow<'a> {
    points: &'a [OrderPoint],
    speed:  Moments,
}

impl<'a> RunWindow<'a> {
    fn select(points: &'a [OrderPoint], window: &Selection, limits: RunLimits) -> Result<Self, RunError> {
        let from = points.partition_point(|p| p.t_from < window.t_from);
        let to = points.partition_point(|p| p.t_to <= window.t_to);
        let points = &points[from..to.max(from)];
        if points.is_empty() {
            return Err(RunError::NoFullRevolutionInWindow {
                window: window.clone(),
            });
        }
        if points.len() < limits.min_revs {
            return Err(RunError::TooFewRevolutions {
                found:    points.len(),
                required: limits.min_revs,
            });
        }
        if points.windows(2).any(|w| w[0].t_to != w[1].t_from) {
            return Err(RunError::DiscontinuousWindow);
        }
        let mut speed = Moments::default();
        for p in points {
            speed.push(p.rpm);
        }
        let selected = Self { points, speed };
        if speed.cv() > limits.max_cv {
            let (speed, extrema) = selected.speed_summary_with_extrema();
            return Err(RunError::UnsteadySpeed {
                speed,
                limit: limits.max_cv,
                extrema: extrema.map(|point| {
                    Selection {
                        t_from: point.t_from,
                        t_to:   point.t_to,
                    }
                }),
            });
        }
        let measured = Rpm::new(speed.mean);
        if let Some(reference) = limits.reference_rpm
            && !limits.accepts_rpm(measured)
        {
            return Err(RunError::SpeedOutsideBalanceRange { measured, reference });
        }
        Ok(selected)
    }

    /// Самое длинное непрерывное окно с допустимыми CV и средней скоростью.
    /// CV и среднее могут вернуться в допуск при добавлении оборотов.
    fn longest_steady(points: &'a [OrderPoint], limits: RunLimits) -> Option<Self> {
        let mut best = None;
        let mut min_len = limits.min_revs;
        for segment in continuous_run_points(points) {
            // Среднее не может попасть в допуск, если все обороты лежат
            // по одну его сторону. Такой участок не требует перебора окон.
            if let Some(reference) = limits.reference_rpm {
                let change = |point: &OrderPoint| relative_rpm_change(reference, Rpm::new(point.rpm));
                if segment
                    .iter()
                    .all(|point| change(point) < -MAX_BALANCE_RPM_CHANGE)
                    || segment.iter().all(|point| change(point) > MAX_BALANCE_RPM_CHANGE)
                {
                    continue;
                }
            }
            for from in 0..segment.len() {
                if segment.len() - from < min_len {
                    break;
                }
                let mut speed = Moments::default();
                for p in &segment[from..] {
                    speed.push(p.rpm);
                    if speed.n >= min_len
                        && speed.cv() <= limits.max_cv
                        && limits.accepts_rpm(Rpm::new(speed.mean))
                    {
                        best = Some(Self {
                            points: &segment[from..from + speed.n],
                            speed,
                        });
                        min_len = speed.n + 1;
                    }
                }
            }
        }
        best
    }

    fn steady_plateaus(points: &'a [OrderPoint], limits: RunLimits) -> Vec<Self> {
        let mut windows = Vec::new();
        let mut remaining = vec![points];
        while let Some(points) = remaining.pop() {
            let Some(window) = Self::longest_steady(points, limits) else {
                continue;
            };
            // Сохраняем результат автовыбора и ищем другие плато только
            // среди ещё не занятых оборотов по обе стороны окна.
            let from = points
                .iter()
                .position(|p| std::ptr::eq(p, &window.points[0]))
                .expect("окно найдено в текущем срезе оборотов");
            remaining.extend([&points[..from], &points[from + window.speed.n..]]);
            windows.push(window);
        }
        windows.sort_unstable_by(|a, b| a.points[0].t_from.total_cmp(&b.points[0].t_from));
        windows
    }

    fn preferred_steady(points: &'a [OrderPoint], limits: RunLimits) -> Option<Self> {
        if limits.reference_rpm.is_none() {
            return Self::longest_steady(points, limits);
        }
        Self::steady_plateaus(points, limits)
            .into_iter()
            .rev()
            .max_by_key(|window| limits.window_rank(window.speed_summary()))
    }

    fn nearest_steady_rpm(points: &'a [OrderPoint], limits: RunLimits) -> Option<Rpm> {
        limits.reference_rpm?;
        // Для подсказки используем те же границы плато, минимум оборотов и CV,
        // что и при поиске по всей записи, до фильтра по целевой скорости.
        let windows = Self::steady_plateaus(
            points,
            RunLimits {
                reference_rpm: None,
                ..limits
            },
        );
        limits.nearest_rpm(windows.into_iter().map(|window| Rpm::new(window.speed.mean)))
    }

    fn bounds(&self) -> Selection {
        Selection {
            t_from: self.points[0].t_from,
            t_to:   self.points.last().unwrap().t_to,
        }
    }

    fn speed_summary(&self) -> RunSpeed {
        self.speed_summary_with_extrema().0
    }

    fn speed_summary_with_extrema(&self) -> (RunSpeed, [&OrderPoint; 2]) {
        let first = &self.points[0];
        let last = self.points.last().unwrap();
        // Строгое сравнение оставляет ранний оборот при равной скорости.
        let extrema = self.points[1..].iter().fold([first, first], |[min, max], point| {
            [
                if point.rpm < min.rpm { point } else { min },
                if point.rpm > max.rpm { point } else { max },
            ]
        });
        let [min, max] = extrema;
        let speed = RunSpeed {
            rpm:         Rpm::new(self.speed.mean),
            rpm_min:     Rpm::new(min.rpm),
            rpm_max:     Rpm::new(max.rpm),
            rpm_change:  Rpm::new(last.rpm - first.rpm),
            revolutions: self.speed.n,
            rpm_cv:      self.speed.cv(),
        };
        (speed, extrema)
    }

    fn measure_in_bounds<const N: usize>(
        &self,
        rec: &Recording,
        start: u64,
        channels: [Channel; N],
        integrity: CaptureIntegrity,
        settings: CaptureSettings,
    ) -> ([RunMeasurement; N], Selection) {
        let bounds = self.bounds();
        let capture_window = selection_capture_window(start, &bounds);
        let measurements = self.measure_channels(rec, channels, integrity, capture_window, settings);
        (measurements, bounds)
    }

    fn measure_channels<const N: usize>(
        &self,
        rec: &Recording,
        channels: [Channel; N],
        capture_integrity: CaptureIntegrity,
        capture_window: CaptureWindow,
        capture_settings: CaptureSettings,
    ) -> [RunMeasurement; N] {
        let samples = &rec.samples[..];
        // Проверка захвата гарантирует порядок тиков. В старых файлах
        // поиск по всему срезу сохраняет подсчёт и без этой гарантии.
        let samples = match capture_integrity {
            CaptureIntegrity::Verified => {
                let from = samples.partition_point(|sample| (sample.tick as f64) < capture_window.from);
                let to = samples.partition_point(|sample| (sample.tick as f64) <= capture_window.to);
                &samples[from..to]
            }
            CaptureIntegrity::Unknown => samples,
        };
        let window_samples = || {
            samples
                .iter()
                .filter(|sample| (capture_window.from..=capture_window.to).contains(&(sample.tick as f64)))
        };
        let window_sample_count = SampleCount(match capture_integrity {
            CaptureIntegrity::Verified => samples.len(),
            CaptureIntegrity::Unknown => window_samples().count(),
        });
        let iq_sample_count = SampleCount(self.points.iter().map(|p| p.iq_sample_count.as_usize()).sum());
        let window_sample_timing = if rec.ticks_reconstructed {
            WindowSampleTiming::Reconstructed
        } else {
            SampleIntervalStats::measure(window_samples().map(|sample| sample.tick))
                .map_or(WindowSampleTiming::Unknown, WindowSampleTiming::Measured)
        };
        let speed = self.speed_summary();
        channels.map(|channel| {
            let mut saturated_samples = 0;
            let mut adc_headroom: Option<AdcHeadroom> = None;
            for sample in window_samples() {
                let code = match channel {
                    Channel::Ch0 => sample.ch0,
                    Channel::Ch1 => sample.ch1,
                };
                let headroom = AdcHeadroom::new(sample.tick, code);
                saturated_samples += usize::from(headroom.remaining_lsb == 0);
                // При равном запасе показываем более ранний тик, в том числе в старых записях.
                if adc_headroom.is_none_or(|best| {
                    (headroom.remaining_lsb, headroom.tick) < (best.remaining_lsb, best.tick)
                }) {
                    adc_headroom = Some(headroom);
                }
            }
            self.measure(
                channel,
                capture_integrity,
                capture_window,
                capture_settings,
                window_sample_timing,
                window_sample_count,
                iq_sample_count,
                SampleCount(saturated_samples),
                adc_headroom.expect("оценка по полным оборотам содержит отсчёты в окне захвата"),
                speed,
            )
        })
    }

    fn measure(
        &self,
        channel: Channel,
        capture_integrity: CaptureIntegrity,
        capture_window: CaptureWindow,
        capture_settings: CaptureSettings,
        window_sample_timing: WindowSampleTiming,
        window_sample_count: SampleCount,
        iq_sample_count: SampleCount,
        saturated_samples: SampleCount,
        adc_headroom: AdcHeadroom,
        speed: RunSpeed,
    ) -> RunMeasurement {
        let n = speed.revolutions;
        let vectors = || self.points.iter().map(|p| p.vv_1x(channel));
        let mean = vectors().map(|v| v.to_complex()).reduce(|a, b| a + b).unwrap() / n as f64;
        let mut amps = Moments::default();
        let mut unit_sum = VibroVector::ZERO.to_complex();
        let mut iq_m2 = 0.0;
        let mut phase_count = 0;
        let mut saturated_revolutions = 0;
        for point in self.points {
            saturated_revolutions += usize::from(point.saturated_samples(channel) != SampleCount::ZERO);
            let v = point.vv_1x(channel);
            amps.push(v.amplitude);
            iq_m2 += (v.to_complex() - mean).norm_sqr();
            if v.amplitude > 0.0 {
                unit_sum += VibroVector::new(1.0, v.phase).to_complex();
                phase_count += 1;
            }
        }
        let phase_std = (phase_count >= 2
            && unit_sum.norm() > 1e-12 * phase_count as f64
            && mean.norm() > 1e-12 * amps.mean)
            .then(|| {
                let center = unit_sum.arg();
                let sum = vectors()
                    .filter(|v| v.amplitude > 0.0)
                    .map(|v| ((v.phase - center + PI).rem_euclid(TAU) - PI).powi(2))
                    .sum::<f64>();
                AngleRad::new((sum / (phase_count - 1) as f64).sqrt())
            });
        let dof = (n - 1) as f64;
        RunMeasurement {
            vector: VibroVector::from_complex(mean),
            capture_integrity,
            capture_window,
            capture_settings,
            window_sample_timing,
            window_sample_count,
            iq_sample_count,
            partial_edges: PartialWindowEdges::between(capture_window, &self.bounds()),
            saturated_samples,
            saturated_revolutions,
            adc_headroom,
            revolutions: n,
            rpm: speed.rpm,
            rpm_min: speed.rpm_min,
            rpm_max: speed.rpm_max,
            rpm_change: speed.rpm_change,
            rpm_cv: speed.rpm_cv,
            amplitude_std: (amps.m2.max(0.0) / dof).sqrt(),
            phase_std,
            iq_std: IqDistance::sample_spread(iq_m2, n)
                .expect("оценка содержит минимум два оборота")
                .0,
        }
    }
}

#[cfg(test)]
mod tests {
    use vibro_protocol::{
        CaptureEvent,
        CaptureState,
    };
    use vibro_types::SampleRateHz;

    use super::*;
    use crate::recording_file::{
        ReceivedFrameGap,
        load_recording,
        write_parquet,
    };

    #[test]
    fn selection_round_trip_preserves_sample_tick_and_fractional_edge() {
        let tick = 4_160_039.0;
        assert_eq!(selection_tick(0, tick / SYSTIMER_HZ), tick);
        let seconds = (tick + 0.25) / SYSTIMER_HZ;
        assert_eq!(selection_tick(0, seconds), seconds * SYSTIMER_HZ);
    }

    #[test]
    fn counts_raw_ads1256_saturation_per_channel_in_manual_and_found_windows() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("saturated-plateau.parquet");
        let mut rec = steady_rig::recording_with_two_plateaus();
        rec.pga = 8;
        rec.capture.as_mut().unwrap().periods[0].pga = 8;
        // Начало найденного окна соответствует сэмплу 40, конец — сэмплу 440.
        rec.samples[39].ch1 = AdcCount(-8_388_608);
        rec.samples[40].ch1 = AdcCount(8_388_607);
        rec.samples[41].ch1 = AdcCount(-8_388_608);
        rec.samples[42].ch1 = AdcCount(-8_388_607);
        rec.samples[43].ch1 = AdcCount(8_388_606);
        rec.samples[440].ch1 = AdcCount(8_388_607);
        rec.samples[441].ch1 = AdcCount(-8_388_608);
        write_parquet(&path, &rec);
        let mut rec = load_recording(&path, None);
        let limits = RunLimits::default();
        let [saturated, clean] = steady_rig::plateau_windows();
        let windows = find_steady_windows(&rec, limits).unwrap();
        assert_eq!(windows.len(), 2);
        for ((window, bounds), expected) in windows.iter().zip([&saturated, &clean]).zip([3, 0]) {
            assert_eq!(&window.bounds, bounds);
            assert_eq!(
                window.measurement(Channel::Ch1).saturated_samples,
                SampleCount(expected)
            );
            assert_eq!(
                window.measurement(Channel::Ch0).saturated_samples,
                SampleCount::ZERO
            );
            let ([manual], used) = measure_recording(&rec, Some(bounds), limits, [Channel::Ch1]).unwrap();
            assert_eq!(&used, bounds);
            assert_eq!(manual.saturated_samples, SampleCount(expected));
        }
        let ([auto], used) = measure_recording(&rec, None, limits, [Channel::Ch1]).unwrap();
        assert_eq!(used, saturated);
        assert_eq!(auto.saturated_samples, SampleCount(3));

        let extended = Selection {
            t_from: saturated.t_from - 8000.0 / SYSTIMER_HZ,
            t_to:   saturated.t_to,
        };
        let ([manual], used) = measure_recording(&rec, Some(&extended), limits, [Channel::Ch1]).unwrap();
        assert_eq!(used, saturated);
        assert_eq!(manual.saturated_samples, SampleCount(4));

        rec.capture = None;
        let ([legacy], used) = measure_recording(&rec, Some(&extended), limits, [Channel::Ch1]).unwrap();
        assert_eq!(used, saturated);
        assert_eq!(legacy.capture_integrity, CaptureIntegrity::Unknown);
        assert_eq!(legacy.saturated_samples, SampleCount(4));
    }

    #[test]
    fn verified_search_finds_both_plateaus_across_adc_loss() {
        let rec = steady_rig::recording_with_two_plateaus();
        let limits = RunLimits::default();
        let expected = steady_rig::plateau_windows();
        let windows = find_steady_windows(&rec, limits).unwrap();
        assert_eq!(windows.len(), 2);
        for ((window, bounds), (rpm, revolutions)) in
            windows.iter().zip(&expected).zip([(3000.0, 10), (1500.0, 6)])
        {
            assert_eq!(&window.bounds, bounds);
            let run = window.measurement(Channel::Ch0);
            assert_eq!(run.revolutions, revolutions);
            assert!((run.rpm.as_f64() - rpm).abs() < 0.01);
            assert!(run.rpm_cv < 1e-10);

            let ([manual], used) = measure_recording(&rec, Some(bounds), limits, [Channel::Ch0]).unwrap();
            assert_eq!(&used, bounds);
            assert_eq!(manual.capture_integrity, CaptureIntegrity::Verified);
            assert_eq!(manual.revolutions, run.revolutions);
            assert_eq!(manual.rpm, run.rpm);
            assert_eq!(manual.rpm_cv, run.rpm_cv);
            assert_eq!(manual.vector, run.vector);
            assert_eq!(manual.iq_std, run.iq_std);
        }
        // Медленное плато длится дольше в секундах, но содержит меньше оборотов.
        assert!(expected[0].t_to - expected[0].t_from < expected[1].t_to - expected[1].t_from);
        let ([auto], used) = measure_recording(&rec, None, limits, [Channel::Ch0]).unwrap();
        assert_eq!(used, expected[0]);
        assert_eq!(auto.capture_integrity, CaptureIntegrity::Verified);
        let first = windows[0].measurement(Channel::Ch0);
        assert_eq!(auto.revolutions, first.revolutions);
        assert_eq!(auto.rpm, first.rpm);
        assert_eq!(auto.rpm_cv, first.rpm_cv);
    }

    #[test]
    fn capture_epoch_settings_conflict_rejects_manual_window_and_skips_epoch_in_search() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("adc-settings.parquet");
        let [fast, slow] = steady_rig::plateau_windows();
        let limits = RunLimits::default();
        let cases = [Some((4, 2000)), Some((1, 3750)), Some((1, 2000)), None];
        for admission in cases {
            let mut rec = steady_rig::recording_with_two_capture_epochs();
            let capture = rec.capture.as_mut().unwrap();
            let first = &capture.periods[0];
            let from_frames = CaptureSettings::from(first);
            let epoch = first.epoch.unwrap();
            let frame_tick = *first.ticks.start();
            let CaptureEvent::Transition { tick: armed_at, .. } = capture.events.remove(0) else {
                panic!("ожидался допуск DRDY первой эпохи перед записью");
            };
            let conflict = admission.and_then(|(pga, rate)| {
                let sample_rate = SampleRateHz(rate);
                capture.events.insert(
                    0,
                    CaptureEvent::Transition {
                        tick:  armed_at,
                        state: CaptureState::Armed {
                            epoch,
                            sample_rate,
                            pga,
                        },
                    },
                );
                let from_journal = CaptureSettings { pga, sample_rate };
                (from_frames != from_journal).then_some(CaptureIssue::EpochSettingsConflict {
                    epoch,
                    armed_at,
                    frame_tick,
                    from_frames,
                    from_journal,
                })
            });
            write_parquet(&path, &rec);
            let rec = load_recording(&path, None);

            let manual = measure_recording(&rec, Some(&fast), limits, [Channel::Ch0]);
            let windows = find_steady_windows(&rec, limits).unwrap();
            let ([auto], used) = measure_recording(&rec, None, limits, [Channel::Ch0]).unwrap();
            let (rpm, amplitude, phase) = if let Some(conflict) = conflict {
                let error = manual.unwrap_err();
                assert!(matches!(&error, RunError::Capture { issue, .. } if issue == &conflict));
                let (pga, rate) = admission.unwrap();
                assert!(error.to_string().contains(&format!(
                    "расхождение настроек эпохи 1 · кадры с тика {frame_tick}, PGA ×1, 2000 Гц · допуск DRDY на тике {armed_at}, PGA ×{pga}, {rate} Гц"
                )));
                assert_eq!(windows.len(), 1);
                assert_eq!(windows[0].bounds, slow);
                assert_eq!(used, slow);
                (1500.0, 700.0, -0.4)
            } else {
                let ([manual], bounds) = manual.unwrap();
                assert_eq!(bounds, fast);
                assert_eq!(manual.capture_integrity, CaptureIntegrity::Verified);
                assert_eq!(manual.vector, auto.vector);
                assert_eq!(windows.len(), 2);
                assert_eq!(windows[0].bounds, fast);
                assert_eq!(windows[1].bounds, slow);
                assert_eq!(used, fast);
                (3000.0, 1200.0, 0.6)
            };
            assert_eq!(auto.capture_integrity, CaptureIntegrity::Verified);
            assert!((auto.rpm.as_f64() - rpm).abs() < 0.01);
            assert!((auto.vector.amplitude - amplitude).abs() < 0.2);
            assert!((auto.vector.phase - phase).abs() < 0.001);
        }
    }

    #[test]
    fn parquet_frame_gap_splits_stationary_run_at_nominal_sample_step() {
        const REV: u64 = 320_000;
        const SAMPLE_STEP: u64 = 8_000;
        let mut rec = steady_rig::recording_with_continuous_plateaus();
        // Оставляем только плато на 3000 об/мин, чтобы скорость не разбивала окно.
        let start = rec.samples[0].tick;
        let end = start + 25 * REV;
        rec.samples.retain(|sample| sample.tick <= end);
        rec.kp_ticks.retain(|&tick| tick <= end);
        let capture = rec.capture.as_mut().unwrap();
        capture.periods[0].ticks = start..=end;
        capture.journal_coverage = Some(start..end + 1);
        let after_tick = start + 12 * REV;
        let before_tick = after_tick - SAMPLE_STEP;
        let gap = ReceivedFrameGap {
            missing_frames: 3,
            before_tick,
            after_tick,
        };
        capture.frame_gaps = Some(vec![gap.clone()]);
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("frame-gap.parquet");
        write_parquet(&path, &rec);
        let rec = load_recording(&path, None);
        assert!(
            rec.samples
                .windows(2)
                .any(|w| [w[0].tick, w[1].tick] == [before_tick, after_tick])
        );

        let window = |from, to| {
            Selection {
                t_from: (from - start) as f64 / SYSTIMER_HZ,
                t_to:   (to - start) as f64 / SYSTIMER_HZ,
            }
        };
        let limits = RunLimits::default();
        // Полные обороты заканчиваются слева от пропуска, но выделение доходит до него.
        let crossing = window(start + REV, before_tick + 1);
        let error = measure_recording(&rec, Some(&crossing), limits, [Channel::Ch0]).unwrap_err();
        assert!(
            matches!(&error, RunError::Capture { issue: CaptureIssue::FrameGap(actual), .. } if actual == &gap)
        );
        assert!(error.to_string().contains(&format!(
            "пропуск кадров данных (3), тики соседних сэмплов {before_tick}–{after_tick}"
        )));

        let windows = find_steady_windows(&rec, limits).unwrap();
        assert_eq!(windows.len(), 2);
        for (candidate, (selection, expected, revolutions)) in windows.iter().zip([
            (
                window(start + REV, before_tick),
                window(start + REV, start + 11 * REV),
                10,
            ),
            (window(after_tick, end), window(after_tick + REV, end), 12),
        ]) {
            assert_eq!(candidate.bounds, expected);
            let run = candidate.measurement(Channel::Ch0);
            assert_eq!(run.revolutions, revolutions);
            assert!((run.rpm.as_f64() - 3000.0).abs() < 0.01);
            let ([manual], used) = measure_recording(&rec, Some(&selection), limits, [Channel::Ch0]).unwrap();
            assert_eq!(used, expected);
            assert_eq!(manual.capture_integrity, CaptureIntegrity::Verified);
            assert_eq!(manual.revolutions, revolutions);
            assert!((manual.vector.amplitude - 1200.0).abs() < 0.2);
            assert!((manual.vector.phase - 0.6).abs() < 0.001);
        }
        let ([auto], used) = measure_recording(&rec, None, limits, [Channel::Ch0]).unwrap();
        assert_eq!(used, windows[1].bounds);
        assert_eq!(auto.revolutions, windows[1].measurement(Channel::Ch0).revolutions);
    }

    #[test]
    fn rpm_matched_search_finds_shorter_plateau_within_one_verified_segment() {
        let rec = steady_rig::recording_with_continuous_plateaus();
        assert_eq!(
            verified_segments(&rec.samples, rec.capture.as_ref().unwrap())
                .unwrap()
                .len(),
            1
        );
        let limits = RunLimits::default();
        let unfiltered = find_steady_windows(&rec, limits).unwrap();
        let longer = SteadyWindow::longest(&unfiltered).unwrap();
        let longer_run = longer.measurement(Channel::Ch0);
        assert!((longer_run.rpm.as_f64() - 3000.0).abs() < 15.0);

        let reference = Rpm::new(1500.0);
        let limits = limits.with_reference_rpm(reference);
        let windows = find_steady_windows(&rec, limits).unwrap();
        assert_eq!(windows.len(), 1);
        let matched = &windows[0];
        assert!(matched.bounds.t_from >= 2.5 && matched.bounds.t_to > 5.6);
        let run = matched.measurement(Channel::Ch0);
        assert!(run.revolutions >= 60 && run.revolutions < longer_run.revolutions);
        assert!((run.rpm.as_f64() - 1500.0).abs() <= 15.0);
        assert!(run.rpm_cv <= MAX_RPM_CV);

        let ([measured], bounds) =
            measure_recording(&rec, Some(&matched.bounds), limits, [Channel::Ch0]).unwrap();
        assert_eq!(bounds, matched.bounds);
        assert_eq!(measured.rpm, run.rpm);
        assert_eq!(measured.revolutions, run.revolutions);
        assert!(matches!(
            measure_recording(&rec, Some(&longer.bounds), limits, [Channel::Ch0]),
            Err(RunError::SpeedOutsideBalanceRange { .. })
        ));
    }

    #[test]
    fn rpm_matched_search_lists_repeated_plateaus_and_selects_the_longer_one() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("repeated-plateaus.parquet");
        write_parquet(&path, &steady_rig::recording_with_repeated_fast_plateaus());
        let rec = load_recording(&path, None);
        let capture = rec.capture.as_ref().unwrap();
        assert_eq!(capture.periods.len(), 1);
        assert!(capture.events.is_empty());
        assert_eq!(capture.frame_gaps.as_deref(), Some([].as_slice()));
        assert_eq!(verified_segments(&rec.samples, capture).unwrap().len(), 1);

        let limits = RunLimits::default().with_reference_rpm(Rpm::new(3000.0));
        let windows = find_steady_windows(&rec, limits).unwrap();
        let [early, late] = windows.as_slice() else {
            panic!("ожидались два окна на 3000 об/мин, найдено {}", windows.len());
        };
        assert_eq!(early.bounds.t_from, 0.020);
        assert!((2.0..2.1).contains(&early.bounds.t_to));
        assert!((5.2..5.5).contains(&late.bounds.t_from));
        assert!((8.18..=8.2).contains(&late.bounds.t_to));
        for (window, (amplitude, phase, revolutions)) in
            [(early, (1200.0, 0.6, 101)), (late, (900.0, -0.4, 143))]
        {
            let run = window.measurement(Channel::Ch0);
            assert_eq!(run.capture_integrity, CaptureIntegrity::Verified);
            assert_eq!(run.revolutions, revolutions);
            assert!((run.rpm.as_f64() - 3000.0).abs() < 10.0, "{run}");
            assert!(run.rpm_cv <= MAX_RPM_CV, "{run}");
            // В окно с допустимым CV входят и крайние обороты переходного процесса PLL.
            assert!((run.vector.amplitude / amplitude - 1.0).abs() < 0.02, "{run}");
            assert!((run.vector.phase - phase).abs() < 0.03, "{run}");
        }
        assert!(late.measurement(Channel::Ch0).revolutions > early.measurement(Channel::Ch0).revolutions);
        assert_eq!(SteadyWindow::longest(&windows).unwrap().bounds, late.bounds);
        let ([auto], used) = measure_recording(&rec, None, limits, [Channel::Ch0]).unwrap();
        assert_eq!(used, late.bounds);
        assert_eq!(auto.vector, late.measurement(Channel::Ch0).vector);
    }

    #[test]
    fn nearest_rejected_rpm_plateau_is_chosen_by_speed() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("rejected-plateaus.parquet");
        let continuous = steady_rig::recording_with_continuous_plateaus();
        let mut legacy = continuous.clone();
        legacy.capture = None;
        for rec in [steady_rig::recording_with_two_plateaus(), continuous, legacy] {
            write_parquet(&path, &rec);
            let rec = load_recording(&path, None);
            // Для 2200 об/мин ближе медленное плато, хотя оно короче быстрого.
            for (target, nominal) in [(2200.0, 1500.0), (4500.0, 3000.0)] {
                let reference = Rpm::new(target);
                let limits = RunLimits::default().with_reference_rpm(reference);
                let error = find_steady_windows(&rec, limits).unwrap_err();
                let RunError::NoSteadyWindowAtRpm {
                    nearest: Some(rpm), ..
                } = error
                else {
                    panic!("{error}");
                };
                assert!((rpm.as_f64() - nominal).abs() < 10.0, "{error}");
                let change = 100.0 * (rpm.as_f64() / target - 1.0);
                let message = error.to_string();
                assert!(message.contains(&format!("±1.0 % от {target:.1} об/мин")));
                assert!(message.ends_with(&format!(
                    "ближайшее стационарное плато {:.1} об/мин ({change:+.2} %)",
                    rpm.as_f64()
                )));
                assert_eq!(
                    measure_recording(&rec, None, limits, [Channel::Ch0]).unwrap_err(),
                    error
                );
            }
        }
    }

    #[test]
    fn nearest_rejected_rpm_plateau_is_absent_on_a_ramp() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("ramp.parquet");
        write_parquet(&path, &steady_rig::recording_with_ramp_only());
        let rec = load_recording(&path, None);
        let reference = Rpm::new(2200.0);
        let limits = RunLimits::default().with_reference_rpm(reference);
        let search = find_steady_windows_with_diagnostics(&rec, limits).unwrap();
        assert!(search.windows.is_empty());
        let [rejected] = search.rejected_segments.as_slice() else {
            panic!("{search:?}");
        };
        let error = RunError::NoSteadyWindowAtRpm {
            limit: MAX_RPM_CV,
            min_revs: MIN_REVOLUTIONS,
            reference,
            nearest: None,
        };
        assert_eq!(rejected.reason, error);
        assert_eq!(find_steady_windows(&rec, limits).unwrap_err(), error);
        assert_eq!(
            measure_recording(&rec, None, limits, [Channel::Ch0]).unwrap_err(),
            error
        );
        assert!(error.to_string().ends_with("стационарные плато отсутствуют"));
    }

    #[test]
    fn prefer_unsaturated_rpm_match() {
        let mut rec = steady_rig::recording_with_saturated_long_rpm_match();
        let reference = Rpm::new(3000.0);
        let limits = RunLimits::default().with_reference_rpm(reference);
        let windows = find_steady_windows(&rec, limits).unwrap();
        let [long, short] = windows.as_slice() else {
            panic!("ожидались два плато, найдено {}", windows.len());
        };
        for window in &windows {
            let run = window.measurement(Channel::Ch0);
            assert!((run.rpm.as_f64() - 3000.0).abs() < 0.01);
            assert!(limits.accepts_rpm_range(run.speed()));
            assert_eq!(run.saturated_samples, SampleCount::ZERO);
        }
        assert_eq!(long.measurement(Channel::Ch0).revolutions, 10);
        assert_eq!(short.measurement(Channel::Ch0).revolutions, 6);
        assert_eq!(long.measurement(Channel::Ch1).saturated_samples, SampleCount(2));
        assert_eq!(
            short.measurement(Channel::Ch1).saturated_samples,
            SampleCount::ZERO
        );
        let choose = |channels| SteadyWindow::best_rpm_match(&windows, reference, channels).unwrap();
        assert_eq!(choose(&[Channel::Ch0][..]).bounds, long.bounds);
        assert_eq!(choose(&[Channel::Ch1]).bounds, short.bounds);
        assert_eq!(choose(&[Channel::Ch0, Channel::Ch1]).bounds, short.bounds);

        // По одной насыщенной опоре в каждом окне: выигрывает длинное окно,
        // а счётчик предупреждения остаётся привязан к его второй опоре.
        rec.samples.last_mut().unwrap().ch0 = AdcCount(8_388_607);
        let fallback = find_steady_windows(&rec, limits).unwrap();
        assert_eq!(
            fallback[1].measurement(Channel::Ch0).saturated_samples,
            SampleCount(1)
        );
        let best = SteadyWindow::best_rpm_match(&fallback, reference, &[Channel::Ch0, Channel::Ch1]).unwrap();
        assert_eq!(best.bounds, long.bounds);
        assert_eq!(
            best.measurement(Channel::Ch1).saturation_warning().as_deref(),
            Some("Насыщение ADS1256 · число предельных отсчётов 2")
        );

        // Для ch1 тоже оставляем длинное окно, если оба дают предупреждение.
        rec.samples.last_mut().unwrap().ch1 = AdcCount(8_388_607);
        let fallback = find_steady_windows(&rec, limits).unwrap();
        assert_eq!(
            fallback[1].measurement(Channel::Ch1).saturated_samples,
            SampleCount(1)
        );
        let best = SteadyWindow::best_rpm_match(&fallback, reference, &[Channel::Ch1]).unwrap();
        assert_eq!(best.bounds, long.bounds);
        assert!(best.measurement(Channel::Ch1).saturation_warning().is_some());
    }

    #[test]
    fn prefer_unsaturated_rpm_match_without_capture_journal() {
        let mut rec = steady_rig::recording_with_repeated_fast_plateaus();
        rec.capture = None;
        rec.samples.last_mut().unwrap().ch1 = AdcCount(-8_388_608);
        let reference = Rpm::new(3000.0);
        let limits = RunLimits::default().with_reference_rpm(reference);
        let windows = find_steady_windows(&rec, limits).unwrap();
        let [short, long] = windows.as_slice() else {
            panic!("ожидались два плато, найдено {}", windows.len());
        };
        assert!(short.measurement(Channel::Ch0).revolutions < long.measurement(Channel::Ch0).revolutions);
        assert_eq!(long.measurement(Channel::Ch1).saturated_samples, SampleCount(1));
        assert_eq!(
            SteadyWindow::best_rpm_match(&windows, reference, &[Channel::Ch0])
                .unwrap()
                .bounds,
            long.bounds
        );
        let used = SteadyWindow::best_rpm_match(&windows, reference, &[Channel::Ch1]).unwrap();
        assert_eq!(used.bounds, short.bounds);
        assert_eq!(
            used.measurement(Channel::Ch1).capture_integrity,
            CaptureIntegrity::Unknown
        );
    }

    #[test]
    fn prefer_rpm_range_in_tolerance_over_longer_plateau() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("two-rpm-ranges.parquet");
        write_parquet(
            &path,
            &steady_rig::recording_with_speed_excursion_and_short_plateau(),
        );
        let mut rec = load_recording(&path, None);
        rec.samples.last_mut().unwrap().ch0 = AdcCount(8_388_607);
        let reference = Rpm::new(3000.0);
        let limits = RunLimits::default().with_reference_rpm(reference);
        let windows = find_steady_windows(&rec, limits).unwrap();
        let [long, short] = windows.as_slice() else {
            panic!("ожидались два плато, найдено {}", windows.len());
        };
        let long_run = long.measurement(Channel::Ch0);
        let short_run = short.measurement(Channel::Ch0);
        assert_eq!(short_run.revolutions, 70);
        assert!(long_run.revolutions > short_run.revolutions);
        assert!((2970.0..=3030.0).contains(&long_run.rpm.as_f64()));
        assert!(long_run.rpm_min.as_f64() < 2970.0);
        assert!(short_run.rpm_min.as_f64() >= 2970.0 && short_run.rpm_max.as_f64() <= 3030.0);
        assert_eq!(long_run.saturated_samples, SampleCount::ZERO);
        assert_eq!(short_run.saturated_samples, SampleCount(1));

        assert_eq!(
            SteadyWindow::best_rpm_match(&windows, reference, &[Channel::Ch0])
                .unwrap()
                .bounds,
            short.bounds
        );
        let ([auto], bounds) = measure_recording(&rec, None, limits, [Channel::Ch0]).unwrap();
        assert_eq!(bounds, short.bounds);
        assert_eq!(auto.vector, short_run.vector);
        assert!(auto.rpm_range_warning(reference).is_none());
    }

    #[test]
    fn prefer_rpm_range_in_tolerance_falls_back_to_mean_speed() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("only-mean-rpm-in-tolerance.parquet");
        write_parquet(
            &path,
            &steady_rig::recording_with_speed_excursion_and_short_plateau(),
        );
        let rec = load_recording(&path, None);
        let reference = Rpm::new(3000.0);
        // Короткому плато и каждой части длинного до или после спада
        // не хватает оборотов. Длинное плато целиком проходит по среднему и CV.
        let limits = RunLimits::new(MAX_RPM_CV, 80)
            .unwrap()
            .with_reference_rpm(reference);
        let windows = find_steady_windows(&rec, limits).unwrap();
        let [long] = windows.as_slice() else {
            panic!("ожидалось одно плато, найдено {}", windows.len());
        };
        let (auto, bounds, revolutions) =
            measure_recording_with_revolutions(&rec, None, limits, Channel::Ch0).unwrap();
        assert_eq!(bounds, long.bounds);
        assert_eq!(
            SteadyWindow::best_rpm_match(&windows, reference, &[Channel::Ch0])
                .unwrap()
                .bounds,
            bounds
        );
        assert!((2970.0..=3030.0).contains(&auto.rpm.as_f64()));
        assert!(auto.rpm_min.as_f64() < 2970.0);
        assert!(auto.rpm_cv <= MAX_RPM_CV);
        assert!(revolutions.windows(80).all(|window| {
            window
                .iter()
                .any(|rev| !(2970.0..=3030.0).contains(&rev.rpm.as_f64()))
        }));
        let warning = auto.rpm_range_warning(reference).unwrap();
        assert!(warning.contains("часть оборотов вне допуска ±1.0 % от 3000.0 об/мин"));
    }

    #[test]
    fn iq_spread_warns_when_opposite_phases_cancel_at_constant_speed() {
        const REV_TICKS: u64 = 320_000;
        let samples = (0..=13 * REV_TICKS)
            .step_by(8_000)
            .map(|tick| {
                let angle = TAU * (tick % REV_TICKS) as f64 / REV_TICKS as f64;
                let signal = (1200.0 * (angle - 0.6).cos()).round() as i32;
                let opposite = (tick / REV_TICKS) % 2 == 1;
                Sample {
                    tick,
                    flags: 0,
                    ch0: AdcCount(signal),
                    ch1: AdcCount(if opposite { -signal } else { signal }),
                }
            })
            .collect();
        let rec = Recording {
            samples,
            ticks_reconstructed: false,
            kp_ticks: (0..=13 * REV_TICKS).step_by(REV_TICKS as usize).collect(),
            pga: 1,
            sample_rate: SampleRateHz(2000),
            capture: None,
            filename: String::new(),
            selection: None,
        };
        let ([steady, alternating], _) =
            measure_recording(&rec, None, RunLimits::default(), [Channel::Ch0, Channel::Ch1]).unwrap();
        assert_eq!(steady.revolutions, 12);
        assert_eq!(steady.rpm, alternating.rpm);
        assert!((steady.rpm.as_f64() - 3000.0).abs() < 0.01);
        assert!(alternating.rpm_cv < 1e-10);
        assert!((steady.vector.amplitude - 1200.0).abs() < 0.2);
        assert!((steady.vector.phase - 0.6).abs() < 0.001);
        assert!(steady.iq_std < 0.01);
        assert!(steady.iq_warning().is_none());
        assert!(alternating.vector.amplitude < 0.01);
        assert!((alternating.iq_std - 1200.0 * (12.0_f64 / 11.0).sqrt()).abs() < 0.2);
        assert!(alternating.iq_warning().is_some());

        let on_threshold = RunMeasurement {
            iq_std: steady.vector.amplitude,
            ..steady
        };
        assert!(on_threshold.iq_warning().is_some());
    }

    #[test]
    fn ramp_rejected_and_jittery_noisy_plateau_measured() {
        // 25 → 50 Гц за 30 оборотов, затем 100 оборотов на 50 Гц.
        let start = (1_u64 << 32) + 1_000;
        let mut true_ticks = vec![start];
        for rev in 0..130 {
            let hz = 25.0 + 25.0 * f64::from(rev.min(30)) / 30.0;
            true_ticks.push(true_ticks[rev as usize] + (SYSTIMER_HZ / hz).round() as u64);
        }
        let ticks: Vec<_> = true_ticks
            .iter()
            .enumerate()
            .map(|(i, &tick)| if i % 2 == 0 { tick + 400 } else { tick - 400 })
            .collect();
        let mut noise = 1_u32;
        let pga = 8;
        let samples: Vec<_> = (start..=*true_ticks.last().unwrap())
            .step_by(2_000)
            .map(|tick| {
                let rev = true_ticks.partition_point(|t| *t <= tick).min(130) - 1;
                let position =
                    (tick - true_ticks[rev]) as f64 / (true_ticks[rev + 1] - true_ticks[rev]) as f64;
                let sign = if rev % 2 == 0 { 1.0 } else { -1.0 };
                // Фазы по обе стороны 0°, разброс амплитуд 30 LSB.
                let angle = TAU * position - (sign * 2.0_f64).to_radians();
                noise = noise.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                let noise_lsb = f64::from(noise >> 24) / 8.0 - 16.0;
                let signal = (1000.0 + sign * 30.0) * angle.cos() + noise_lsb;
                Sample {
                    tick,
                    flags: 0,
                    ch0: AdcCount((signal * f64::from(pga)).round() as i32),
                    ch1: AdcCount(0),
                }
            })
            .collect();
        let t = |rev: usize| (true_ticks[rev] - start) as f64 / SYSTIMER_HZ;
        let ramp = Selection {
            t_from: t(0),
            t_to:   t(30),
        };
        let limits = RunLimits::default();
        let rec = Recording {
            samples,
            ticks_reconstructed: false,
            kp_ticks: ticks,
            pga,
            sample_rate: SampleRateHz(8000),
            capture: None,
            filename: String::new(),
            selection: None,
        };
        assert!(matches!(
            measure_recording(&rec, Some(&ramp), limits, [Channel::Ch0]),
            Err(RunError::UnsteadySpeed { .. })
        ));
        let plateau = Selection {
            t_from: t(55),
            t_to:   t(125),
        };
        let ([run], _) = measure_recording(&rec, Some(&plateau), limits, [Channel::Ch0]).unwrap();
        assert!((run.rpm.as_f64() - 3000.0).abs() < 0.5, "{run}");
        assert!(run.rpm_cv < 0.001, "{run}");
        assert!((run.vector.amplitude - 999.4).abs() < 3.0, "{run}");
        assert!(run.vector.phase_deg().abs() < 0.5, "{run}");
        assert!((run.amplitude_std - 30.0).abs() < 2.0, "{run}");
        let phase_std = run.phase_std.unwrap().to_degrees().as_f64();
        assert!((phase_std - 2.0).abs() < 0.3, "{run}");

        let ([auto_ch0, auto_ch1], bounds) =
            measure_recording(&rec, None, limits, [Channel::Ch0, Channel::Ch1]).unwrap();
        assert!(bounds.t_from > t(20));
        assert!(auto_ch0.revolutions >= 90);
        assert!(auto_ch1.phase_std.is_none());
        let ([same], _) = measure_recording(&rec, Some(&bounds), limits, [Channel::Ch0]).unwrap();
        assert_eq!(same.vector, auto_ch0.vector);
        assert_eq!(same.revolutions, auto_ch0.revolutions);
        assert_eq!(same.capture_window, auto_ch0.capture_window);
    }
}
