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

/// Радиус разброса разности «измерение − прогноз» в LSB при PGA 1.
pub fn control_residual_spread(
    initial: &RunMeasurement,
    with_trial: &RunMeasurement,
    control: &RunMeasurement,
    trial: TrialWeight,
    installed: &[TrialWeight],
) -> f64 {
    // При r = ΣW/T прогноз равен (1 − r)·V₀ + r·V₁. Сначала объединяем
    // оба вклада V₀, затем складываем радиусы по пускам, как для груза.
    let installed = sum_weights(installed.iter().copied());
    let ratio =
        (installed / trial.mass_g.as_f64()) * VibroVector::new(1.0, -trial.angle_rad.as_f64()).to_complex();
    (1.0 - ratio).norm() * initial.iq_std + ratio.norm() * with_trial.iq_std + control.iq_std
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
    let initial_factor = (direct - sum).norm();
    // Сумма радиусов допускает общие источники разброса между оборотами и опорами.
    let vibration_radii = std::array::from_fn::<_, N, _>(|support| {
        let trial_radius = trials
            .iter()
            .zip(ratios)
            .map(|(run, ratio)| ratio.norm() * run[support].iq_std)
            .sum::<f64>();
        initial_factor * initial[support].iq_std
            + trial_radius
            + control.map_or(0.0, |run| run[support].iq_std)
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
            angle: (radius < mass).then(|| AngleRad::new((radius / mass).asin())),
        }
    })
}
