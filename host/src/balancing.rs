//! Балансировка по записям приёмника: вектор 1× пуска из записи и окна,
//! расчёт корректирующего груза методом коэффициентов влияния.
//!
//! # Конвенция фазы и угла
//!
//! Фаза вектора пуска — запаздывание пика 1× после метки оборота:
//! сигнал x(θ) = A·cos(θ − φ), где θ растёт от 0 на метке до 2π к следующей.
//! Так считает `order_track` без переключателей `invert_ch0` и `velocity_sensor`.
//!
//! Угол груза отсчитывается от метки keyphasor **против направления вращения** —
//! в том порядке, в каком точки ротора проходят мимо неподвижного датчика.
//! Груз на угле β проходит датчик на θ = β, и отклик линеен по m·e^{jβ}. Поэтому
//! `solve_1plane` возвращает угол в той же конвенции.
//!
//! Переключатель `velocity_sensor` в окне приёмника меняет знак фазы (−φ + π/2).
//! Постоянный сдвиг сократился бы в коэффициенте влияния, а смена знака
//! переворачивает направление отсчёта угла. Инверсия канала (множитель −1)
//! сокращается, но балансировка не принимает и её: вектор пуска не зависит
//! от настроек отображения.

use vibro_analysis::balance::influence::{
    BalanceError,
    Correction,
    InfluenceCoefficient,
    InfluenceMatrix,
    TrialQuality,
    TrialWeight,
    TwoPlaneDiagnostics,
    TwoPlaneRuns,
    check_trial_response,
    diagnose_2planes,
    solve_2planes,
};
use vibro_analysis::math::complex::VibroVector;
use vibro_analysis::signal::pll::{
    PllParams,
    run_pll,
};
use vibro_types::Rpm;

use crate::order_tracking::{
    Channel,
    mean_1x_in_range,
    order_track,
};
use crate::recording_file::{
    Recording,
    SYSTIMER_HZ,
    Selection,
};

/// Почему из записи нельзя получить вектор пуска.
#[derive(Debug, Clone, PartialEq)]
pub enum RunError {
    /// В записи нет сэмплов.
    EmptyRecording,
    /// PGA должен быть ненулевым для приведения амплитуды к PGA 1.
    ZeroPga,
    /// PLL нужно хотя бы три метки оборота, чтобы получить два полных оборота.
    TooFewKeyphasorMarks { found: usize },
    /// В окне нет ни одного оборота, обе границы которого лежат в записи.
    NoFullRevolutionInWindow { window: Selection },
}

impl std::fmt::Display for RunError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            RunError::EmptyRecording => write!(f, "в записи нет сэмплов"),
            RunError::ZeroPga => write!(f, "в записи указан PGA 0"),
            RunError::TooFewKeyphasorMarks { found } => {
                write!(f, "в записи {found} меток оборота, нужно хотя бы 3")
            }
            RunError::NoFullRevolutionInWindow { window } => {
                write!(
                    f,
                    "в окне {:.3}–{:.3} с нет полного оборота",
                    window.t_from, window.t_to
                )
            }
        }
    }
}

impl std::error::Error for RunError {
}

/// Вектор 1× одного пуска.
#[derive(Debug, Clone, Copy)]
pub struct RunMeasurement {
    /// Средний 1× по оборотам окна: амплитуда в LSB при PGA 1,
    /// фаза — запаздывание после метки (см. конвенцию модуля).
    pub vector:      VibroVector,
    /// Число полных оборотов, середина которых попала в окно.
    pub revolutions: usize,
    /// Средние обороты по этим оборотам.
    pub rpm:         Rpm,
}

/// Окно на всю запись: секунды от первого до последнего сэмпла.
///
/// Предусловие: запись не пуста.
pub fn whole_recording(rec: &Recording) -> Selection {
    let first = rec.samples.first().unwrap().tick;
    let last = rec.samples.last().unwrap().tick;
    Selection {
        t_from: 0.0,
        t_to:   (last - first) as f64 / SYSTIMER_HZ,
    }
}

/// Вектор 1× пуска: PLL по меткам записи, IQ-демодуляция `order_track`,
/// среднее по оборотам, середина которых лежит в `window`.
///
/// `window` — секунды от первого сэмпла записи, как `Recording::selection`.
pub fn measure_run(
    rec: &Recording,
    window: &Selection,
    channel: Channel,
) -> Result<RunMeasurement, RunError> {
    let [measurement] = measure_channels(rec, window, [channel])?;
    Ok(measurement)
}

/// Опора 1 — ch0, опора 2 — ch1. Обе опоры используют одни обороты и окно.
pub fn measure_run_pair(rec: &Recording, window: &Selection) -> Result<[RunMeasurement; 2], RunError> {
    measure_channels(rec, window, [Channel::Ch0, Channel::Ch1])
}

fn measure_channels<const N: usize>(
    rec: &Recording,
    window: &Selection,
    channels: [Channel; N],
) -> Result<[RunMeasurement; N], RunError> {
    let Some(first) = rec.samples.first() else {
        return Err(RunError::EmptyRecording);
    };
    if rec.pga == 0 {
        return Err(RunError::ZeroPga);
    }
    if rec.kp_ticks.len() < 3 {
        return Err(RunError::TooFewKeyphasorMarks {
            found: rec.kp_ticks.len(),
        });
    }

    let pll = run_pll(&rec.kp_ticks, &PllParams::default_16mhz());
    // Без invert_ch0 и velocity_sensor: см. конвенцию в заголовке модуля.
    let points = order_track(&rec.samples, &pll, first.tick, SYSTIMER_HZ, rec.pga, false, false);
    let (revolutions, rpm_sum) = points
        .iter()
        .filter(|p| p.t_mid >= window.t_from && p.t_mid <= window.t_to)
        .fold((0, 0.0), |(count, sum), point| (count + 1, sum + point.rpm));
    if revolutions == 0 {
        return Err(RunError::NoFullRevolutionInWindow {
            window: window.clone(),
        });
    }

    let rpm = Rpm::new(rpm_sum / revolutions as f64);
    Ok(channels.map(|channel| {
        RunMeasurement {
            vector: mean_1x_in_range(&points, channel, window.t_from, window.t_to)
                .expect("в окне есть точки для среднего"),
            revolutions,
            rpm,
        }
    }))
}

/// Результат одноплоскостной балансировки.
#[derive(Debug, Clone, Copy)]
pub struct OnePlaneBalance {
    /// Корректирующий груз; угол — от метки против вращения.
    pub correction:    Correction,
    pub influence:     InfluenceCoefficient,
    /// |V1 − V0| / |V0|.
    pub trial_ratio:   f64,
    pub trial_quality: TrialQuality,
    /// Относительное изменение оборотов пробного пуска к начальному:
    /// (rpm1 − rpm0) / rpm0. Коэффициент влияния зависит от оборотов,
    /// пуски на разных оборотах дают неверный груз.
    pub rpm_change:    f64,
}

/// Груз в одной плоскости по начальному и пробному пускам.
///
/// `trial.angle_rad` — угол пробного груза от метки против вращения.
pub fn balance_1plane(
    initial: &RunMeasurement,
    with_trial: &RunMeasurement,
    trial: TrialWeight,
) -> Result<OnePlaneBalance, BalanceError> {
    let influence = InfluenceCoefficient::from_trial(initial.vector, with_trial.vector, trial)?;
    balance_with_influence(initial, with_trial, influence)
}

/// Восстановить расчёт по сохранённому коэффициенту влияния того же стенда и пусков.
pub fn balance_with_influence(
    initial: &RunMeasurement,
    with_trial: &RunMeasurement,
    influence: InfluenceCoefficient,
) -> Result<OnePlaneBalance, BalanceError> {
    let correction = influence.correction(initial.vector)?;
    let (trial_ratio, trial_quality) = check_trial_response(initial.vector, with_trial.vector);
    let rpm_change = (with_trial.rpm.as_f64() - initial.rpm.as_f64()) / initial.rpm.as_f64();
    Ok(OnePlaneBalance {
        correction,
        influence,
        trial_ratio,
        trial_quality,
        rpm_change,
    })
}

/// Для каждого состояния ротора измерены опоры в порядке [1, 2].
pub struct TwoPlaneMeasurements {
    pub initial: [RunMeasurement; 2],
    /// Пуски с одним пробным грузом: сначала плоскость 1, затем плоскость 2.
    pub trials:  [[RunMeasurement; 2]; 2],
    pub control: Option<[RunMeasurement; 2]>,
}

pub struct TwoPlaneBalance {
    pub correction:  [Correction; 2],
    pub influence:   InfluenceMatrix,
    pub diagnostics: TwoPlaneDiagnostics,
    pub control:     Option<TwoPlaneControl>,
}

pub struct TwoPlaneControl {
    /// В долях начальной амплитуды на той же опоре, если она отличается от нуля.
    pub residual_ratios: [Option<f64>; 2],
    pub trim:            [Correction; 2],
}

impl TwoPlaneMeasurements {
    pub fn balance(
        &self,
        [trial_1, trial_2]: [TrialWeight; 2],
        saved: Option<InfluenceMatrix>,
    ) -> Result<TwoPlaneBalance, BalanceError> {
        let vectors = |run: [RunMeasurement; 2]| run.map(|m| m.vector);
        let runs = TwoPlaneRuns {
            v0: vectors(self.initial),
            v1: vectors(self.trials[0]),
            v2: vectors(self.trials[1]),
            trial_1,
            trial_2,
        };
        let (influence, correction, diagnostics) = match saved {
            Some(matrix) => (matrix, matrix.correction(runs.v0)?, matrix.diagnose(&runs)),
            None => {
                (
                    InfluenceMatrix::from_runs(&runs)?,
                    solve_2planes(&runs)?,
                    diagnose_2planes(&runs),
                )
            }
        };
        let control = self
            .control
            .map(|control| {
                let [v1, v2] = vectors(control);
                let residual_ratio = |v: VibroVector, initial: VibroVector| {
                    (initial.amplitude > 1e-10).then(|| v.amplitude / initial.amplitude)
                };
                Ok(TwoPlaneControl {
                    residual_ratios: [residual_ratio(v1, runs.v0[0]), residual_ratio(v2, runs.v0[1])],
                    trim:            influence.correction([v1, v2])?,
                })
            })
            .transpose()?;
        Ok(TwoPlaneBalance {
            correction,
            influence,
            diagnostics,
            control,
        })
    }

    pub fn rpm_warning(&self) -> Option<String> {
        let reference = self.initial[0].rpm.as_f64();
        let max_change = self
            .initial
            .iter()
            .chain(self.trials.iter().flatten())
            .chain(self.control.iter().flatten())
            .map(|m| ((m.rpm.as_f64() - reference) / reference).abs())
            .fold(0.0, f64::max);
        (max_change > 0.01).then(|| format!(
            "Обороты отличаются от начального замера на опоре 1 до {:.1} %. Проверьте применимость матрицы.",
            max_change * 100.0
        ))
    }
}

#[cfg(test)]
#[path = "../tests/support/balancing_rig.rs"]
mod rig;

#[cfg(test)]
mod tests {
    use vibro_types::AngleDeg;

    use super::rig::{
        Mass,
        Rig,
    };
    use super::*;
    use crate::recording_file::{
        load_recording,
        write_parquet,
    };

    fn through_parquet(rec: &Recording) -> Recording {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join(&rec.filename);
        write_parquet(&path, rec);
        load_recording(&path, None)
    }

    fn measure(rec: &Recording) -> RunMeasurement {
        // Первые обороты PLL сходится к меткам, окно берём после них.
        let window = Selection {
            t_from: 0.3,
            t_to:   whole_recording(rec).t_to,
        };
        measure_run(rec, &window, Channel::Ch0).unwrap()
    }

    /// Остаток дисбаланса после установки груза, в долях начального.
    fn residual(unbalance: Mass, correction: Correction) -> f64 {
        // Груз как вектор m·e^{jβ}: та же арифметика, что у вибровекторов.
        let u = VibroVector::new(unbalance.grams, unbalance.angle_deg.to_radians());
        let w = VibroVector::new(correction.mass_g.as_f64(), correction.angle_rad.as_f64());
        (u + w).amplitude / u.amplitude
    }

    #[test]
    fn one_plane_correction_cancels_unbalance_from_geometry() {
        let rig = Rig {
            gain:       150.0,
            sensor_deg: 70.0,
            lag_deg:    35.0,
        };
        let unbalance = Mass {
            grams:     4.0,
            angle_deg: 200.0,
        };
        // Пробный угол ≠ 0 и ≠ 180°: при зеркальной конвенции угол груза уйдёт.
        let trial = Mass {
            grams:     3.0,
            angle_deg: 60.0,
        };

        let r0 = through_parquet(&rig.recording(&[unbalance], 8, "010.parquet"));
        let r1 = through_parquet(&rig.recording(&[unbalance, trial], 8, "011.parquet"));
        let v0 = measure(&r0);
        let v1 = measure(&r1);
        assert!((v0.rpm.as_f64() - 3000.0).abs() < 0.5, "rpm {}", v0.rpm);
        // 29 полных оборотов по 20 мс, окно с 0,3 с оставляет 14.
        assert_eq!(v0.revolutions, 14);
        // Амплитуда в LSB при PGA 1: gain · масса.
        assert!((v0.vector.amplitude - 600.0).abs() < 1.0, "{}", v0.vector);

        let result = balance_1plane(
            &v0,
            &v1,
            TrialWeight::new(trial.grams, AngleDeg::new(trial.angle_deg).to_radians()),
        )
        .unwrap();
        assert_eq!(result.trial_quality, TrialQuality::Good);
        assert!(result.rpm_change.abs() < 1e-4);

        // Груз должен лечь напротив дисбаланса: 4 г на 20°.
        let c = result.correction;
        assert!((c.mass_g.as_f64() - 4.0).abs() < 0.02, "{c}");
        assert!((c.angle_deg().as_f64() - 20.0).abs() < 0.5, "{c}");
        assert!(residual(unbalance, c) < 0.01);

        // Контрольный пуск с поставленным грузом почти не вибрирует.
        let corrected = Mass {
            grams:     c.mass_g.as_f64(),
            angle_deg: c.angle_deg().as_f64(),
        };
        let r2 = through_parquet(&rig.recording(&[unbalance, corrected], 8, "012.parquet"));
        let v2 = measure(&r2);
        assert!(v2.vector.amplitude < 0.01 * v0.vector.amplitude, "{}", v2.vector);
    }

    #[test]
    fn one_plane_correction_independent_of_sensor_position_and_lag() {
        let unbalance = Mass {
            grams:     2.5,
            angle_deg: 315.0,
        };
        // Пробный груз не на одной прямой с дисбалансом: иначе зеркальная
        // конвенция угла случайно даёт верный ответ.
        let trial = Mass {
            grams:     2.0,
            angle_deg: 100.0,
        };
        for (sensor_deg, lag_deg) in [(0.0, 0.0), (90.0, 10.0), (250.0, 170.0)] {
            let rig = Rig {
                gain: 200.0,
                sensor_deg,
                lag_deg,
            };
            let v0 = measure(&rig.recording(&[unbalance], 4, "020.parquet"));
            let v1 = measure(&rig.recording(&[unbalance, trial], 4, "021.parquet"));
            let result = balance_1plane(
                &v0,
                &v1,
                TrialWeight::new(trial.grams, AngleDeg::new(trial.angle_deg).to_radians()),
            )
            .unwrap();
            assert!(
                residual(unbalance, result.correction) < 0.01,
                "sensor {sensor_deg}°, lag {lag_deg}°: {}",
                result.correction
            );
        }
    }

    #[test]
    fn measure_run_reports_missing_revolutions() {
        let rig = Rig {
            gain:       100.0,
            sensor_deg: 0.0,
            lag_deg:    0.0,
        };
        let mut rec = rig.recording(
            &[Mass {
                grams:     1.0,
                angle_deg: 0.0,
            }],
            1,
            "030.parquet",
        );
        let window = Selection {
            t_from: 100.0,
            t_to:   101.0,
        };
        assert_eq!(
            measure_run(&rec, &window, Channel::Ch0).unwrap_err(),
            RunError::NoFullRevolutionInWindow { window }
        );

        rec.kp_ticks.truncate(2);
        assert_eq!(
            measure_run(&rec, &whole_recording(&rec), Channel::Ch0).unwrap_err(),
            RunError::TooFewKeyphasorMarks { found: 2 }
        );
    }
}
