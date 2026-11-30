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
use vibro_types::Rpm;

use crate::order_tracking::Channel;
use crate::recording_file::{
    Recording,
    SYSTIMER_HZ,
    Selection,
};
use crate::run_estimate::{
    RunError,
    RunLimits,
    RunMeasurement,
    measure_recording,
};

pub mod report;
pub mod session;
pub mod uncertainty;

use self::uncertainty::{
    CorrectionUncertainty,
    PredictionSpread,
    propagate,
    residual_prediction_spread_contributions,
};

pub const MAX_BALANCE_RPM_CHANGE: f64 = 0.01;

pub fn relative_rpm_change(reference: Rpm, measured: Rpm) -> f64 {
    (measured.as_f64() - reference.as_f64()) / reference.as_f64()
}

/// Окно на всю запись, в секундах от первого до последнего сэмпла.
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

/// Вектор 1× пуска по полным оборотам стационарного окна.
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
    measure_recording(rec, Some(window), RunLimits::default(), channels).map(|(measurements, _)| measurements)
}

/// Результат одноплоскостной балансировки.
#[derive(Debug, Clone, Copy)]
pub struct OnePlaneBalance {
    /// Корректирующий груз; угол — от метки против вращения.
    pub correction:    Correction,
    pub uncertainty:   CorrectionUncertainty,
    pub influence:     InfluenceCoefficient,
    /// |V1 − V0| / |V0|.
    pub trial_ratio:   f64,
    pub trial_quality: TrialQuality,
    /// Относительное изменение оборотов пробного пуска к начальному:
    /// (rpm1 − rpm0) / rpm0. Коэффициент влияния зависит от оборотов,
    /// пуски на разных оборотах дают неверный груз.
    pub rpm_change:    f64,
}

#[derive(Clone, Copy)]
pub struct ResidualPrediction {
    pub vector: VibroVector,
    /// Радиус разброса прогноза по калибровочным пускам в LSB при PGA 1.
    pub spread: f64,
}

#[derive(Clone, Copy)]
pub struct OnePlaneResidualPrediction {
    pub residual:             ResidualPrediction,
    pub spread_contributions: PredictionSpread<1>,
}

#[derive(Clone, Copy)]
pub struct TwoPlaneResidualPrediction {
    pub residual:             ResidualPrediction,
    /// Вклады грузов на эту опору в порядке плоскостей.
    pub contributions:        [VibroVector; 2],
    pub spread_contributions: PredictionSpread<2>,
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
    balance_with_influence(initial, with_trial, trial, influence)
}

/// Восстановить расчёт по сохранённому коэффициенту влияния того же стенда и пусков.
pub fn balance_with_influence(
    initial: &RunMeasurement,
    with_trial: &RunMeasurement,
    trial: TrialWeight,
    influence: InfluenceCoefficient,
) -> Result<OnePlaneBalance, BalanceError> {
    let correction = influence.correction(initial.vector)?;
    let uncertainty = one_plane_uncertainty(correction, influence, initial, with_trial, trial, None)?;
    let (trial_ratio, trial_quality) = check_trial_response(initial.vector, with_trial.vector);
    let rpm_change = relative_rpm_change(initial.rpm, with_trial.rpm);
    Ok(OnePlaneBalance {
        correction,
        uncertainty,
        influence,
        trial_ratio,
        trial_quality,
        rpm_change,
    })
}

impl OnePlaneBalance {
    pub fn predict_control(
        &self,
        initial: &RunMeasurement,
        with_trial: &RunMeasurement,
        trial: TrialWeight,
        installed: &[TrialWeight],
    ) -> Result<OnePlaneResidualPrediction, BalanceError> {
        let vector = self
            .influence
            .predict_residual(initial.vector, installed.iter().copied())?;
        let [spread_contributions] =
            residual_prediction_spread_contributions(&[*initial], &[[*with_trial]], [trial], [installed]);
        Ok(OnePlaneResidualPrediction {
            residual: ResidualPrediction {
                vector,
                spread: spread_contributions.total(),
            },
            spread_contributions,
        })
    }

    pub fn trim(
        &self,
        initial: &RunMeasurement,
        with_trial: &RunMeasurement,
        control: &RunMeasurement,
        trial: TrialWeight,
    ) -> Result<(Correction, CorrectionUncertainty), BalanceError> {
        let correction = self.influence.correction(control.vector)?;
        let uncertainty = one_plane_uncertainty(
            correction,
            self.influence,
            initial,
            with_trial,
            trial,
            Some(control),
        )?;
        Ok((correction, uncertainty))
    }
}

fn one_plane_uncertainty(
    correction: Correction,
    influence: InfluenceCoefficient,
    initial: &RunMeasurement,
    with_trial: &RunMeasurement,
    trial: TrialWeight,
    control: Option<&RunMeasurement>,
) -> Result<CorrectionUncertainty, BalanceError> {
    let response = influence.correction(VibroVector::new(1.0, 0.0))?;
    let [uncertainty] = propagate(
        [correction],
        [trial],
        [[response.mass_g.as_f64()]],
        [*initial],
        [[*with_trial]],
        control.map(|m| [*m]),
    );
    Ok(uncertainty)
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
    pub uncertainty: [CorrectionUncertainty; 2],
    pub influence:   InfluenceMatrix,
    pub diagnostics: TwoPlaneDiagnostics,
    pub control:     Option<TwoPlaneControl>,
}

pub struct TwoPlaneControl {
    pub runs:            [RunMeasurement; 2],
    /// В долях начальной амплитуды на той же опоре, если она отличается от нуля.
    pub residual_ratios: [Option<f64>; 2],
    pub trim:            [Correction; 2],
    pub uncertainty:     [CorrectionUncertainty; 2],
}

impl TwoPlaneMeasurements {
    pub fn runs(&self, [trial_1, trial_2]: [TrialWeight; 2]) -> TwoPlaneRuns {
        let vectors = |run: [RunMeasurement; 2]| run.map(|m| m.vector);
        TwoPlaneRuns {
            v0: vectors(self.initial),
            v1: vectors(self.trials[0]),
            v2: vectors(self.trials[1]),
            trial_1,
            trial_2,
        }
    }

    pub fn balance(
        &self,
        weights: [TrialWeight; 2],
        saved: Option<InfluenceMatrix>,
    ) -> Result<TwoPlaneBalance, BalanceError> {
        let runs = self.runs(weights);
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
        let inverse = inverse_magnitudes(influence)?;
        let uncertainty = propagate(correction, weights, inverse, self.initial, self.trials, None);
        let control = self
            .control
            .map(|control| self.control_result(control, weights, influence, inverse))
            .transpose()?;
        Ok(TwoPlaneBalance {
            correction,
            uncertainty,
            influence,
            diagnostics,
            control,
        })
    }

    /// Докоррекция по остаткам конкретного пуска с коэффициентами той же калибровки.
    pub fn trim(
        &self,
        control: [RunMeasurement; 2],
        weights: [TrialWeight; 2],
        influence: InfluenceMatrix,
    ) -> Result<TwoPlaneControl, BalanceError> {
        self.control_result(control, weights, influence, inverse_magnitudes(influence)?)
    }

    pub fn predict_control(
        &self,
        weights: [TrialWeight; 2],
        influence: InfluenceMatrix,
        installed: [&[TrialWeight]; 2],
    ) -> Result<[TwoPlaneResidualPrediction; 2], BalanceError> {
        let predictions = influence.predict_residual_with_contributions(
            self.initial.map(|run| run.vector),
            installed.map(|loads| loads.iter().copied()),
        )?;
        let spreads = residual_prediction_spread_contributions(&self.initial, &self.trials, weights, installed);
        Ok(std::array::from_fn(|i| {
            TwoPlaneResidualPrediction {
                residual:             ResidualPrediction {
                    vector: predictions[i].vector,
                    spread: spreads[i].total(),
                },
                contributions:        predictions[i].contributions,
                spread_contributions: spreads[i],
            }
        }))
    }

    fn control_result(
        &self,
        control: [RunMeasurement; 2],
        weights: [TrialWeight; 2],
        influence: InfluenceMatrix,
        inverse: [[f64; 2]; 2],
    ) -> Result<TwoPlaneControl, BalanceError> {
        let residual_ratios = std::array::from_fn(|support| {
            let initial = self.initial[support].vector.amplitude;
            (initial > 1e-10).then(|| control[support].vector.amplitude / initial)
        });
        let trim = influence.correction(control.map(|m| m.vector))?;
        Ok(TwoPlaneControl {
            runs: control,
            residual_ratios,
            trim,
            uncertainty: propagate(trim, weights, inverse, self.initial, self.trials, Some(control)),
        })
    }

    pub fn rpm_warning(&self) -> Option<String> {
        let reference = self.initial[0].rpm;
        let max_change = self
            .initial
            .iter()
            .chain(self.trials.iter().flatten())
            .chain(self.control.iter().flatten())
            .map(|m| relative_rpm_change(reference, m.rpm).abs())
            .fold(0.0, f64::max);
        (max_change > MAX_BALANCE_RPM_CHANGE).then(|| format!(
            "Обороты отличаются от начального замера на опоре 1 до {:.1} %. Проверьте применимость матрицы.",
            max_change * 100.0
        ))
    }
}

// Столбцы −A⁻¹: отклик грузов на единичную вариацию каждой опоры.
fn inverse_magnitudes(influence: InfluenceMatrix) -> Result<[[f64; 2]; 2], BalanceError> {
    let unit = VibroVector::new(1.0, 0.0);
    let zero = VibroVector::ZERO;
    Ok([
        influence.correction([unit, zero])?,
        influence.correction([zero, unit])?,
    ]
    .map(|column| column.map(|c| c.mass_g.as_f64())))
}

#[cfg(test)]
#[path = "../tests/support/balancing_rig.rs"]
mod rig;

#[cfg(test)]
#[path = "../tests/support/capture_rig.rs"]
mod capture_rig;

#[cfg(test)]
use crate::recording_file;

#[cfg(test)]
mod tests {
    use vibro_protocol::{
        CaptureEpoch,
        CaptureEvent,
        CaptureJournalGap,
        CaptureLoss,
        CaptureLossKind,
        CaptureLosses,
        CapturePause,
        CaptureState,
    };
    use vibro_types::{
        AngleDeg,
        Rpm,
        SampleRateHz,
    };

    use super::capture_rig::{
        BASE,
        BOUNDARY,
        END,
        REV,
        legacy_recording,
        recording_with_gain_change,
        recording_with_gain_change_and_lost_mark,
        window_between,
    };
    use super::rig::{
        Mass,
        Rig,
    };
    use super::*;
    use crate::recording_file::{
        load_recording,
        write_parquet,
    };
    use crate::run_estimate::capture::{
        CaptureIntegrity,
        CaptureIssue,
        CaptureSettings,
        CaptureWindow,
    };
    use crate::run_estimate::{
        AdcHeadroom,
        PartialWindowEdges,
        WindowSampleTiming,
    };

    fn run_with_scatter(amplitude: f64, iq_std: f64) -> RunMeasurement {
        RunMeasurement {
            vector: VibroVector::new(amplitude, 0.0),
            capture_integrity: CaptureIntegrity::Unknown,
            capture_settings: CaptureSettings {
                pga:         1,
                sample_rate: vibro_types::SampleRateHz(1000),
            },
            capture_window: capture_window(BASE, BASE + 20 * REV),
            window_sample_timing: WindowSampleTiming::Unknown,
            window_sample_count: vibro_types::SampleCount(401),
            iq_sample_count: vibro_types::SampleCount(400),
            partial_edges: PartialWindowEdges::default(),
            saturated_samples: vibro_types::SampleCount::ZERO,
            saturated_revolutions: 0,
            adc_headroom: AdcHeadroom::new(BASE, vibro_types::AdcCount::ZERO),
            iq_std,
            revolutions: 20,
            rpm: Rpm::new(3000.0),
            rpm_min: Rpm::new(3000.0),
            rpm_max: Rpm::new(3000.0),
            rpm_change: Rpm::ZERO,
            rpm_cv: 0.0,
            amplitude_std: iq_std,
            phase_std: None,
        }
    }

    #[test]
    fn correction_and_trim_propagate_initial_trial_and_control_scatter() {
        let initial = run_with_scatter(400.0, 10.0);
        let with_trial = run_with_scatter(600.0, 20.0);
        let control = run_with_scatter(50.0, 5.0);
        let trial = TrialWeight::new(2.0, AngleDeg::new(0.0).to_radians());
        let balance = balance_1plane(&initial, &with_trial, trial).unwrap();
        assert!((balance.correction.mass_g.as_f64() - 4.0).abs() < 1e-10);
        // α = 100 LSB/г, W/T = −2. Начальный пуск входит в результат с весом 3.
        assert!((balance.uncertainty.mass.as_f64() - 0.7).abs() < 1e-10);
        assert!((balance.uncertainty.angle.unwrap().as_f64() - (0.7_f64 / 4.0).asin()).abs() < 1e-10);
        let (trim, uncertainty) = balance.trim(&initial, &with_trial, &control, trial).unwrap();
        assert!((trim.mass_g.as_f64() - 0.5).abs() < 1e-10);
        assert!((uncertainty.mass.as_f64() - 0.125).abs() < 1e-10);
        let (_, uncertainty) = balance
            .trim(&initial, &with_trial, &run_with_scatter(1.0, 5.0), trial)
            .unwrap();
        assert!(uncertainty.angle.is_none());
    }

    #[test]
    fn two_plane_uncertainty_includes_both_supports() {
        let pair = |amplitudes: [f64; 2], scatter: [f64; 2]| {
            std::array::from_fn(|i| run_with_scatter(amplitudes[i], scatter[i]))
        };
        // A = [[2, 1], [1, 3]] и W = [−2, −3] г.
        let measurements = TwoPlaneMeasurements {
            initial: pair([7.0, 11.0], [0.01, 0.02]),
            trials:  [pair([11.0, 13.0], [0.03, 0.04]), pair([10.0, 20.0], [0.05, 0.06])],
            control: None,
        };
        let weights = [2.0, 3.0].map(|mass| TrialWeight::new(mass, AngleDeg::new(0.0).to_radians()));
        let balance = measurements.balance(weights, None).unwrap();
        // W_j / T_j = −1. Радиусы по опорам 0,11 и 0,16, затем
        // умножаем на поэлементные модули A⁻¹ = [[0,6, −0,2], [−0,2, 0,4]].
        for (estimate, expected) in balance.uncertainty.into_iter().zip([0.098, 0.086]) {
            assert!((estimate.mass.as_f64() - expected).abs() < 1e-10);
        }
    }

    fn through_parquet(rec: &Recording) -> Recording {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join(&rec.filename);
        write_parquet(&path, rec);
        load_recording(&path, None)
    }

    fn capture_window(from: u64, to: u64) -> CaptureWindow {
        CaptureWindow {
            recording_start_tick: BASE,
            from: from as f64,
            to: to as f64,
        }
    }

    fn capture_error(issue: CaptureIssue, from: u64, to: u64) -> RunError {
        RunError::Capture {
            issue,
            window: capture_window(from, to),
        }
    }

    #[test]
    fn parquet_auto_selects_longer_plateau_after_gain_change_and_lost_mark() {
        let rec = through_parquet(&recording_with_gain_change_and_lost_mark());
        let (runs, bounds) =
            measure_recording(&rec, None, RunLimits::default(), [Channel::Ch0, Channel::Ch1]).unwrap();
        assert_eq!(bounds, window_between(BOUNDARY + REV, END));
        for (run, amplitude) in runs.into_iter().zip([1200.0, 600.0]) {
            assert_eq!(run.capture_integrity, CaptureIntegrity::Verified);
            assert_eq!(run.capture_window, capture_window(BOUNDARY + REV, END));
            assert_eq!(run.revolutions, 11);
            assert!((run.vector.amplitude - amplitude).abs() < 0.2, "{run}");
            assert!((run.vector.phase - 0.6).abs() < 0.001, "{run}");
            assert!((run.rpm.as_f64() - 3000.0).abs() < 0.01, "{run}");
        }
    }

    #[test]
    fn parquet_auto_restarts_pll_after_loss_within_one_period() {
        let mut rec = recording_with_gain_change();
        let lost_tick = BOUNDARY + 2 * REV;
        rec.kp_ticks.retain(|&tick| tick != lost_tick);
        let capture = rec.capture.as_mut().unwrap();
        capture.journal_coverage = Some(BOUNDARY - 4 * REV..END);
        let loss = CaptureLoss {
            kind:       CaptureLossKind::KeyphasorQueue,
            first_tick: lost_tick,
            last_tick:  lost_tick,
            count:      1,
        };
        capture.events.push(CaptureEvent::Loss(loss));
        let rec = through_parquet(&rec);
        let limits = RunLimits::default();
        let channels = [Channel::Ch0, Channel::Ch1];
        let (auto, bounds) = measure_recording(&rec, None, limits, channels).unwrap();
        assert_eq!(bounds, window_between(lost_tick + 2 * REV, END - REV));
        for (run, amplitude) in auto.into_iter().zip([1200.0, 600.0]) {
            assert_eq!(run.revolutions, 7);
            assert!((run.vector.amplitude - amplitude).abs() < 0.2, "{run}");
            assert!((run.vector.phase - 0.6).abs() < 0.001, "{run}");
            assert!((run.rpm.as_f64() - 3000.0).abs() < 0.01, "{run}");
        }

        // Левый край расширенного окна лежит после потери, но ещё до
        // первого сэмпла непрерывного участка.
        let extended = window_between(lost_tick + 1, END - REV);
        for selection in [&bounds, &extended] {
            let (manual, used) = measure_recording(&rec, Some(selection), limits, channels).unwrap();
            assert_eq!(used, bounds);
            for (manual, auto) in manual.into_iter().zip(auto) {
                assert_eq!(manual.revolutions, auto.revolutions);
                assert_eq!(manual.rpm, auto.rpm);
                assert_eq!(manual.vector.amplitude, auto.vector.amplitude);
                assert_eq!(manual.vector.phase, auto.vector.phase);
            }
        }

        let crossing = window_between(lost_tick - 1, END - REV);
        assert_eq!(
            measure_recording(&rec, Some(&crossing), limits, channels).unwrap_err(),
            capture_error(CaptureIssue::Loss(loss), lost_tick - 1, END - REV),
        );
    }

    #[test]
    fn parquet_auto_rejects_when_coverage_and_sample_gap_leave_only_short_spans() {
        let mut rec = recording_with_gain_change();
        let capture = rec.capture.as_mut().unwrap();
        capture.journal_coverage = Some(BOUNDARY - 4 * REV..END);
        // Обе половины второго периода по отдельности содержат меньше пяти
        // полных оборотов. Покрытие журнала отсекает начало первого периода.
        let dropped = BOUNDARY + 6 * REV;
        rec.samples.retain(|sample| sample.tick != dropped);
        let rec = through_parquet(&rec);
        let limits = RunLimits::default();
        assert!(matches!(
            measure_recording(&rec, None, limits, [Channel::Ch0]),
            Err(RunError::NoSteadyWindow { min_revs: 5, .. })
        ));
    }

    #[test]
    fn parquet_run_uses_gain_of_selected_period() {
        let rec = recording_with_gain_change();
        let loaded = through_parquet(&rec);
        let before = window_between(BASE, BOUNDARY - 8000);
        let after = window_between(BOUNDARY, END);
        for window in [&before, &after] {
            let runs = measure_run_pair(&loaded, window).unwrap();
            for (run, expected_amplitude) in runs.into_iter().zip([1200.0, 600.0]) {
                assert_eq!(run.capture_integrity, CaptureIntegrity::Verified);
                assert!((run.vector.amplitude - expected_amplitude).abs() < 0.2, "{run}");
                assert!((run.vector.phase - 0.6).abs() < 0.001, "{run}");
                assert!((run.rpm.as_f64() - 3000.0).abs() < 0.01, "{run}");
            }
        }
        // Захвачен только один сэмпл новой эпохи. Полные обороты лежат
        // раньше, но граница всё равно попала в выбранное окно.
        let crossing = window_between(BASE + REV, BOUNDARY);
        assert_eq!(
            measure_run(&loaded, &crossing, Channel::Ch0).unwrap_err(),
            capture_error(CaptureIssue::PeriodBoundary {
                previous_sample_tick: BOUNDARY - 8000,
                next_sample_tick: BOUNDARY,
            }, BASE + REV, BOUNDARY)
        );
        let unobserved = window_between(BOUNDARY - 7999, BOUNDARY - 1);
        assert_eq!(
            measure_run(&loaded, &unobserved, Channel::Ch0).unwrap_err(),
            capture_error(CaptureIssue::MissingPeriod, BOUNDARY - 7999, BOUNDARY - 1)
        );

        let legacy = through_parquet(&legacy_recording(&rec));
        let run = measure_run(&legacy, &before, Channel::Ch0).unwrap();
        assert_eq!(run.capture_integrity, CaptureIntegrity::Unknown);
        assert!((run.vector.amplitude - 1200.0).abs() < 0.2, "{run}");
        assert!((run.vector.phase - 0.6).abs() < 0.001, "{run}");
    }

    #[test]
    fn parquet_run_rejects_events_in_its_window() {
        let mut rec = recording_with_gain_change();
        let window = window_between(BOUNDARY, END - REV);
        let tick = BOUNDARY + 4 * REV;
        let gap = CaptureJournalGap {
            first_tick:          tick,
            last_tick:           tick + 1,
            omitted_transitions: 1,
            losses:              CaptureLosses::default(),
        };
        let paused = CaptureState::Paused(CapturePause::Retry);
        let armed = CaptureState::Armed {
            epoch:       CaptureEpoch(3),
            sample_rate: SampleRateHz(1000),
            pga:         8,
        };
        let sample_loss = CaptureLoss {
            kind:       CaptureLossKind::SampleQueue,
            first_tick: tick,
            last_tick:  tick,
            count:      1,
        };
        // Свёрнутые потери меток начинаются раньше окна и задевают его край.
        let keyphasor_loss = CaptureLoss {
            kind:       CaptureLossKind::KeyphasorQueue,
            first_tick: BOUNDARY - REV,
            last_tick:  BOUNDARY,
            count:      2,
        };
        for (event, issue) in [
            (
                CaptureEvent::Transition { tick, state: paused },
                CaptureIssue::Transition { tick, state: paused },
            ),
            (
                CaptureEvent::Transition { tick, state: armed },
                CaptureIssue::Transition { tick, state: armed },
            ),
            (CaptureEvent::Loss(sample_loss), CaptureIssue::Loss(sample_loss)),
            (
                CaptureEvent::Loss(keyphasor_loss),
                CaptureIssue::Loss(keyphasor_loss),
            ),
            (CaptureEvent::JournalGap(gap), CaptureIssue::JournalGap(gap)),
        ] {
            rec.capture.as_mut().unwrap().events = vec![event];
            let loaded = through_parquet(&rec);
            assert_eq!(
                measure_run(&loaded, &window, Channel::Ch0).unwrap_err(),
                capture_error(issue, BOUNDARY, END - REV)
            );
        }

        let prior_pause = BOUNDARY - 1;
        let matching_arm = CaptureState::Armed {
            epoch:       CaptureEpoch(2),
            sample_rate: SampleRateHz(1000),
            pga:         8,
        };
        let capture = rec.capture.as_mut().unwrap();
        capture.events = vec![CaptureEvent::Transition {
            tick:  prior_pause,
            state: paused,
        }];
        let loaded = through_parquet(&rec);
        assert_eq!(
            measure_run(&loaded, &window, Channel::Ch0).unwrap_err(),
            capture_error(CaptureIssue::Transition {
                tick:  prior_pause,
                state: paused,
            }, BOUNDARY, END - REV)
        );
        rec.capture.as_mut().unwrap().events.extend([
            CaptureEvent::Transition {
                tick:  BOUNDARY,
                state: matching_arm,
            },
            CaptureEvent::Loss(sample_loss),
        ]);
        let after_fault = window_between(tick + 16_000, END);
        assert!(measure_run(&through_parquet(&rec), &after_fault, Channel::Ch0).is_ok());
    }

    #[test]
    fn parquet_run_requires_coverage_and_rejects_stream_breaks() {
        let mut rec = recording_with_gain_change();
        let to = END - REV;
        let window = window_between(BOUNDARY, to);
        for coverage in [None, Some(BOUNDARY + 1..END + 1), Some(BASE..to)] {
            rec.capture.as_mut().unwrap().journal_coverage = coverage.clone();
            let loaded = through_parquet(&rec);
            assert_eq!(
                measure_run_pair(&loaded, &window).unwrap_err(),
                capture_error(CaptureIssue::IncompleteJournal { coverage }, BOUNDARY, to)
            );
        }

        let capture = rec.capture.as_mut().unwrap();
        capture.journal_coverage = Some(BOUNDARY..END + 1);
        capture.ended_by_disconnect = true;
        let loaded = through_parquet(&rec);
        assert!(measure_run(&loaded, &window, Channel::Ch0).is_ok());
        assert_eq!(
            measure_run(&loaded, &window_between(BOUNDARY, END), Channel::Ch0).unwrap_err(),
            capture_error(CaptureIssue::Disconnected {
                last_sample_tick: END,
            }, BOUNDARY, END)
        );

        let dropped = BOUNDARY + 2 * REV;
        rec.samples.retain(|sample| sample.tick != dropped);
        let loaded = through_parquet(&rec);
        assert_eq!(
            measure_run(&loaded, &window, Channel::Ch0).unwrap_err(),
            capture_error(CaptureIssue::SampleGap {
                previous_tick: dropped - 16_000,
                next_tick: dropped + 16_000,
            }, BOUNDARY, to)
        );
        let after_gap = window_between(dropped + 16_000, to);
        assert!(measure_run(&loaded, &after_gap, Channel::Ch0).is_ok());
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
