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

/// Отклик пробного груза и радиус разброса разности IQ, в LSB при PGA 1.
pub struct TrialResponse {
    pub magnitude: f64,
    pub spread:    f64,
}

impl TrialResponse {
    pub fn between(initial: &RunMeasurement, with_trial: &RunMeasurement) -> Self {
        Self {
            magnitude: (with_trial.vector - initial.vector).amplitude,
            spread:    initial.iq_std + with_trial.iq_std,
        }
    }

    /// Нуль лежит вне диска разброса отклика, если расстояние больше его радиуса.
    pub fn is_distinguishable(&self) -> bool {
        self.magnitude > self.spread
    }
}

/// Сравнение амплитуд 1× в LSB при PGA 1 по разбросу IQ отдельных оборотов.
pub struct AmplitudeComparison {
    initial: [f64; 2],
    control: [f64; 2],
}

impl AmplitudeComparison {
    pub fn between(initial: &RunMeasurement, control: &RunMeasurement) -> Self {
        // Модули точек диска вокруг среднего IQ лежат в интервале A ± радиус.
        // Если диск накрывает начало координат, нижняя граница равна нулю.
        let interval = |run: &RunMeasurement| {
            let amplitude = run.vector.amplitude;
            [(amplitude - run.iq_std).max(0.0), amplitude + run.iq_std]
        };
        Self {
            initial: interval(initial),
            control: interval(control),
        }
    }

    pub fn is_decrease(&self) -> bool {
        self.control[1] < self.initial[0]
    }
}

impl fmt::Display for AmplitudeComparison {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let [initial_lo, initial_hi] = self.initial;
        let [control_lo, control_hi] = self.control;
        let verdict = if self.is_decrease() {
            "снижение различимо"
        } else if initial_hi < control_lo {
            "рост различим"
        } else {
            "интервалы перекрываются"
        };
        write!(
            f,
            "{verdict} · {initial_lo:.2}–{initial_hi:.2} → {control_lo:.2}–{control_hi:.2} LSB при PGA 1"
        )
    }
}

/// Радиус разброса разности «измерение − прогноз» в LSB при PGA 1.
pub fn control_residual_spread(
    initial: &RunMeasurement,
    with_trial: &RunMeasurement,
    control: &RunMeasurement,
    trial: TrialWeight,
    installed: &[TrialWeight],
) -> f64 {
    let [spread] = control_residual_spreads(&[*initial], &[[*with_trial]], &[*control], [trial], [installed]);
    spread
}

/// Радиусы разброса разности «измерение − прогноз» на каждой опоре, в LSB при PGA 1.
/// Пробные пуски и установленные грузы упорядочены по плоскостям.
pub fn control_residual_spreads<const N: usize>(
    initial: &[RunMeasurement; N],
    trials: &[[RunMeasurement; N]; N],
    control: &[RunMeasurement; N],
    weights: [TrialWeight; N],
    installed: [&[TrialWeight]; N],
) -> [f64; N] {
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
    vibration_radii(
        initial,
        trials,
        Some(control),
        (1.0 - sum).norm(),
        ratios.map(|r| r.norm()),
    )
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
    let vibration_radii = vibration_radii(
        &initial,
        &trials,
        control.as_ref(),
        (direct - sum).norm(),
        ratios.map(|r| r.norm()),
    );
    std::array::from_fn(|plane| {
        let radius = inverse_columns
            .iter()
            .zip(vibration_radii)
            .map(|(column, vibration)| column[plane] * vibration)
            .sum::<f64>();
        let mass = corrections[plane].mass_g.as_f64();
        CorrectionUncertainty {
            mass:  MassGrams::new(radius),
            angle: (radius < mass).then(|| AngleRad::new((radius / mass).asin())),
        }
    })
}

fn vibration_radii<const N: usize>(
    initial: &[RunMeasurement; N],
    trials: &[[RunMeasurement; N]; N],
    control: Option<&[RunMeasurement; N]>,
    initial_factor: f64,
    trial_factors: [f64; N],
) -> [f64; N] {
    // Сумма радиусов допускает общие источники разброса между пусками.
    std::array::from_fn(|support| {
        let trial_radius = trials
            .iter()
            .zip(trial_factors)
            .map(|(run, factor)| factor * run[support].iq_std)
            .sum::<f64>();
        initial_factor * initial[support].iq_std
            + trial_radius
            + control.map_or(0.0, |run| run[support].iq_std)
    })
}
