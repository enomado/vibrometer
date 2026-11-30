use std::fmt;

use vibro_analysis::balance::influence::{
    Correction,
    TrialWeight,
    sum_weights,
};
use vibro_analysis::math::complex::VibroVector;
use vibro_types::{
    AngleRad,
    MassGrams,
    Rpm,
};

use super::{
    MAX_BALANCE_RPM_CHANGE,
    ResidualPrediction,
    relative_rpm_change,
};
use crate::run_estimate::RunMeasurement;

/// Оценка погрешности по разбросу IQ оборотов. Масса и угол получены
/// из радиуса диска в комплексной плоскости груза.
#[derive(Debug, Clone, Copy)]
pub struct CorrectionUncertainty {
    pub mass:  MassGrams,
    pub angle: Option<AngleRad>,
}

impl fmt::Display for CorrectionUncertainty {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "Оценка погрешности по оборотам · ±{} г · ", self.mass)?;
        match self.angle {
            Some(angle) => write!(f, "±{:.1}°", angle.to_degrees().as_f64()),
            None => write!(f, "угол неопределён"),
        }
    }
}

/// Модуль разности векторов 1× и радиус её разброса, в LSB при PGA 1.
pub struct IqVectorDifference {
    pub magnitude: f64,
    pub spread:    f64,
}

impl IqVectorDifference {
    pub fn between(before: &RunMeasurement, after: &RunMeasurement) -> Self {
        Self {
            magnitude: (after.vector - before.vector).amplitude,
            spread:    before.iq_std + after.iq_std,
        }
    }

    /// Изменение различимо при строгом зазоре между дисками IQ.
    pub fn is_distinguishable(&self) -> bool {
        self.magnitude > self.spread
    }
}

/// Половина углового диапазона диска. Если он содержит нуль, угол неопределён.
pub fn disk_phase_half_width(amplitude: f64, radius: f64) -> Option<AngleRad> {
    // Касательная к диску образует прямоугольный треугольник с гипотенузой |IQ|.
    (radius < amplitude).then(|| AngleRad::new((radius / amplitude).asin()))
}

/// Интервал амплитуды 1× в LSB при PGA 1 по радиусу разброса IQ.
pub struct AmplitudeInterval {
    lower: f64,
    upper: f64,
}

impl AmplitudeInterval {
    pub fn around(amplitude: f64, iq_radius: f64) -> Self {
        // Если диск разброса накрывает начало координат, нижняя граница равна нулю.
        Self {
            lower: (amplitude - iq_radius).max(0.0),
            upper: amplitude + iq_radius,
        }
    }
}

impl fmt::Display for AmplitudeInterval {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:.2}–{:.2}", self.lower, self.upper)
    }
}

/// Сравнение начальной амплитуды 1× с измерением или прогнозом по разбросу IQ.
pub struct AmplitudeComparison {
    initial: AmplitudeInterval,
    after:   AmplitudeInterval,
}

impl AmplitudeComparison {
    pub fn between(initial: &RunMeasurement, control: &RunMeasurement) -> Self {
        Self::with_residual(initial, control.vector.amplitude, control.iq_std)
    }

    pub fn against_prediction(initial: &RunMeasurement, prediction: ResidualPrediction) -> Self {
        Self::with_residual(initial, prediction.vector.amplitude, prediction.spread)
    }

    fn with_residual(initial: &RunMeasurement, amplitude: f64, spread: f64) -> Self {
        Self {
            initial: AmplitudeInterval::around(initial.vector.amplitude, initial.iq_std),
            after:   AmplitudeInterval::around(amplitude, spread),
        }
    }

    pub fn is_decrease(&self) -> bool {
        self.after.upper < self.initial.lower
    }

    pub fn relative_reduction_label(&self, support_label: &str) -> String {
        format!("Относительное снижение 1× · {support_label}{}", self.relative_reduction_range())
    }

    pub fn relative_reduction_range(&self) -> String {
        if self.initial.lower == 0.0 {
            return "диапазон не определён (нижняя граница начальной амплитуды равна нулю)".into();
        }
        // 1 − Aпосле/Aнач убывает по остаточной амплитуде и растёт по начальной.
        let lower_percent = 100.0 * (1.0 - self.after.upper / self.initial.lower);
        let upper_percent = 100.0 * (1.0 - self.after.lower / self.initial.upper);
        format!("{lower_percent:.2}–{upper_percent:.2} %")
    }
}

impl fmt::Display for AmplitudeComparison {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let verdict = if self.is_decrease() {
            "снижение различимо"
        } else if self.initial.upper < self.after.lower {
            "рост различим"
        } else {
            "интервалы перекрываются"
        };
        write!(f, "{verdict} · {} → {} LSB при PGA 1", self.initial, self.after)
    }
}

/// Угловой интервал 1× на окружности, заданный центром и полушириной.
#[derive(Clone, Copy)]
enum PhaseInterval {
    Bounded {
        center:     AngleRad,
        half_width: AngleRad,
    },
    Undefined,
}

impl PhaseInterval {
    fn around(vector: VibroVector, radius: f64) -> Self {
        disk_phase_half_width(vector.amplitude, radius).map_or(Self::Undefined, |half_width| {
            Self::Bounded {
                center: AngleRad::new(vector.phase),
                half_width,
            }
        })
    }
}

impl fmt::Display for PhaseInterval {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::Bounded { center, half_width } => {
                write!(
                    f,
                    "{:.1}° ± {:.1}°",
                    center.to_degrees().as_f64().rem_euclid(360.0),
                    half_width.to_degrees().as_f64(),
                )
            }
            Self::Undefined => write!(f, "фаза не определена"),
        }
    }
}

/// Интервалы одного пуска по диску с центром в среднем IQ и радиусом `iq_std`.
pub struct RunIqIntervals {
    amplitude: AmplitudeInterval,
    phase:     PhaseInterval,
}

impl RunIqIntervals {
    pub fn from_measurement(run: &RunMeasurement) -> Self {
        Self {
            amplitude: AmplitudeInterval::around(run.vector.amplitude, run.iq_std),
            phase:     PhaseInterval::around(run.vector, run.iq_std),
        }
    }
}

impl fmt::Display for RunIqIntervals {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if f.alternate() {
            return write!(f, "IQ {} · {}", self.amplitude, self.phase);
        }
        write!(
            f,
            "Интервалы 1× по диску IQ · {} LSB при PGA 1 · {}",
            self.amplitude, self.phase
        )
    }
}

pub struct PhaseComparison {
    before: PhaseInterval,
    after:  PhaseInterval,
}

impl PhaseComparison {
    fn between(before: &RunMeasurement, after: &RunMeasurement) -> Self {
        Self {
            before: PhaseInterval::around(before.vector, before.iq_std),
            after:  PhaseInterval::around(after.vector, after.iq_std),
        }
    }
}

impl fmt::Display for PhaseComparison {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let verdict = match (self.before, self.after) {
            (
                PhaseInterval::Bounded {
                    center: before,
                    half_width: a,
                },
                PhaseInterval::Bounded {
                    center: after,
                    half_width: b,
                },
            ) => {
                // Кратчайшая дуга учитывает перекрытие через 0°.
                let distance = AngleRad::new(after - before).normalized().as_f64().abs();
                if distance <= a.as_f64() + b.as_f64() {
                    "интервалы перекрываются"
                } else {
                    "сдвиг различим"
                }
            }
            _ => "сдвиг фазы не определён",
        };
        write!(f, "{verdict} · {} → {}", self.before, self.after)
    }
}

/// Сравнение соседних контрольных пусков на одной опоре.
pub struct AdjacentControlComparison {
    before: Rpm,
    after:  Rpm,
    change: f64,
    iq:     Option<AdjacentIqComparison>,
}

pub struct AdjacentIqComparison {
    pub amplitude: AmplitudeComparison,
    pub phase:     PhaseComparison,
    pub vector:    IqVectorDifference,
}

impl AdjacentControlComparison {
    pub fn between(before: &RunMeasurement, after: &RunMeasurement) -> Self {
        let change = relative_rpm_change(before.rpm, after.rpm);
        Self {
            before: before.rpm,
            after: after.rpm,
            change,
            iq: (change.abs() <= MAX_BALANCE_RPM_CHANGE).then(|| {
                AdjacentIqComparison {
                    amplitude: AmplitudeComparison::between(before, after),
                    phase:     PhaseComparison::between(before, after),
                    vector:    IqVectorDifference::between(before, after),
                }
            }),
        }
    }

    /// При превышении допуска по оборотам измерения 1× несопоставимы.
    pub fn rpm_matches(&self) -> bool {
        self.iq.is_some()
    }

    pub fn iq(&self) -> Option<&AdjacentIqComparison> {
        self.iq.as_ref()
    }

    pub fn rpm_report(&self) -> String {
        let verdict = if self.rpm_matches() {
            "в допуске"
        } else {
            "превышен допуск"
        };
        format!(
            "обороты {:.1} → {:.1} об/мин ({:+.2} %, {verdict} ±{:.1} %)",
            self.before.as_f64(),
            self.after.as_f64(),
            self.change * 100.0,
            MAX_BALANCE_RPM_CHANGE * 100.0,
        )
    }
}

/// Сравнение измеренного и прогнозного остатка 1×.
pub struct ResidualComparison {
    /// Модуль разности и радиус её разброса в LSB при PGA 1.
    pub difference:   f64,
    pub spread:       f64,
    measured_spread:  f64,
    predicted_spread: f64,
    /// Угловые интервалы в порядке «прогноз → измерение».
    pub phase:        PhaseComparison,
}

impl ResidualComparison {
    pub fn between(measured: &RunMeasurement, expected: ResidualPrediction) -> Self {
        Self {
            difference:       (measured.vector - expected.vector).amplitude,
            spread:           measured.iq_std + expected.spread,
            measured_spread:  measured.iq_std,
            predicted_spread: expected.spread,
            phase:            PhaseComparison {
                before: PhaseInterval::around(expected.vector, expected.spread),
                after:  PhaseInterval::around(measured.vector, measured.iq_std),
            },
        }
    }

    pub fn spread_sources_report(&self, support: impl fmt::Display) -> String {
        format!(
            "Слагаемые порога расхождения 1× · {support}контрольный пуск {:.2} LSB при PGA 1 · прогноз {:.2} LSB при PGA 1",
            self.measured_spread, self.predicted_spread,
        )
    }

    pub fn exceeds_spread(&self) -> bool {
        self.difference > self.spread
    }

    pub fn verdict(&self) -> &'static str {
        if self.exceeds_spread() {
            "выше разброса"
        } else {
            "в пределах разброса"
        }
    }
}

/// Вклады калибровочных пусков в радиус на одной опоре, в LSB при PGA 1.
#[derive(Clone, Copy)]
pub struct PredictionSpread<const N: usize> {
    pub initial: f64,
    pub trials:  [f64; N],
}

impl<const N: usize> PredictionSpread<N> {
    pub fn total(self) -> f64 {
        self.initial + self.trials.iter().sum::<f64>()
    }
}

/// Вклады в разброс 1× на каждой опоре. Пробные пуски и грузы упорядочены по плоскостям.
pub(super) fn residual_prediction_spread_contributions<const N: usize>(
    initial: &[RunMeasurement; N],
    trials: &[[RunMeasurement; N]; N],
    weights: [TrialWeight; N],
    installed: [&[TrialWeight]; N],
) -> [PredictionSpread<N>; N] {
    // При rⱼ = ΣWⱼ/Tⱼ прогноз равен (1 − Σrⱼ)·V₀ + Σrⱼ·Vⱼ.
    // Все столбцы используют один V₀ на опоре, поэтому складываем его веса до взятия модуля.
    let ratios = std::array::from_fn(|j| {
        let trial = weights[j];
        let load = sum_weights(installed[j].iter().copied());
        (load / trial.mass_g.as_f64()) * VibroVector::new(1.0, -trial.angle_rad.as_f64()).to_complex()
    });
    let sum = ratios
        .into_iter()
        .fold(VibroVector::ZERO.to_complex(), |a, b| a + b);
    vibration_spread_contributions(initial, trials, (1.0 - sum).norm(), ratios.map(|r| r.norm()))
}

pub(super) fn propagate<const N: usize>(
    corrections: [Correction; N],
    weights: [TrialWeight; N],
    inverse_columns: [[f64; N]; N],
    initial: [RunMeasurement; N],
    trials: [[RunMeasurement; N]; N],
    control: Option<[RunMeasurement; N]>,
) -> [CorrectionUncertainty; N] {
    // A W = −V, A_j = (V_j − V_0)/T_j. Линеаризация даёт
    // dW = −A⁻¹[dV + Σ (W_j/T_j)(dV_j − dV_0)].
    // При коррекции dV = dV_0, поэтому общий начальный пуск учитываем один раз.
    let ratios = std::array::from_fn::<_, N, _>(|j| {
        let w = corrections[j];
        VibroVector::new(w.mass_g.as_f64(), w.angle_rad.as_f64()).to_complex() / weights[j].to_complex()
    });
    let direct = if control.is_none() { 1.0 } else { 0.0 };
    let sum = ratios
        .iter()
        .copied()
        .fold(VibroVector::ZERO.to_complex(), |a, b| a + b);
    let contributions = vibration_spread_contributions(
        &initial,
        &trials,
        (direct - sum).norm(),
        ratios.map(|r| r.norm()),
    );
    let vibration_radii = std::array::from_fn::<_, N, _>(|support| {
        contributions[support].total() + control.as_ref().map_or(0.0, |run| run[support].iq_std)
    });
    std::array::from_fn(|plane| {
        let radius = inverse_columns
            .iter()
            .zip(vibration_radii)
            .map(|(column, vibration)| column[plane] * vibration)
            .sum::<f64>();
        let mass = corrections[plane].mass_g.as_f64();
        CorrectionUncertainty {
            mass:  MassGrams::new(radius),
            angle: disk_phase_half_width(mass, radius),
        }
    })
}

fn vibration_spread_contributions<const N: usize>(
    initial: &[RunMeasurement; N],
    trials: &[[RunMeasurement; N]; N],
    initial_factor: f64,
    trial_factors: [f64; N],
) -> [PredictionSpread<N>; N] {
    // Сумма радиусов допускает общие источники разброса между пусками.
    std::array::from_fn(|support| {
        PredictionSpread {
            initial: initial_factor * initial[support].iq_std,
            trials:  std::array::from_fn(|plane| trial_factors[plane] * trials[plane][support].iq_std),
        }
    })
}
