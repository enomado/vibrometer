//! Текст отчёта оператора для панели и CLI.

use std::fmt::Write as _;
use std::path::Path;

use anyhow::Context as _;
use vibro_analysis::balance::influence::{
    Correction,
    InfluenceCoefficient,
    InfluenceMatrix,
    sum_weights,
};
use vibro_analysis::math::complex::VibroVector;
use vibro_types::AngleDeg;

use super::session::{
    ControlIndex,
    Entry,
    Installed,
    Mode,
    OnePlaneCalibration,
    OnePlaneSession,
    OnePlaneSetup,
    RunRef,
    RunRefs,
    SavedHistory,
    SessionFile,
    TwoPlaneCalibration,
    TwoPlaneSession,
    TwoPlaneSetup,
    check_distinct,
    installed_weights,
    overlapping_run_windows,
};
use super::uncertainty::{
    AdjacentControlComparison,
    AmplitudeComparison,
    CorrectionUncertainty,
    IqVectorDifference,
    ResidualComparison,
    RunIqIntervals,
};
use super::{
    OnePlaneResidualPrediction,
    ResidualPrediction,
    TwoPlaneBalance,
    TwoPlaneControl,
    TwoPlaneResidualPrediction,
};
use crate::order_tracking::Channel;
use crate::run_estimate::RunMeasurement;

pub const LOAD_ANGLE_CONVENTION: &str = "Углы грузов отсчитываются от метки оборота против вращения.";
pub const PREDICTION_HINT: &str = "Для прогноза укажите установленные грузы и нажмите «Рассчитать».";
pub const CALIBRATION_LABELS: [&str; 3] = ["Начальный", "Пробный 1", "Пробный 2"];
pub const CONTROL_HISTORY_TITLE: &str = "История контрольных пусков";

pub fn replay(dir: &Path, file: &SessionFile, mode: Mode) -> anyhow::Result<String> {
    let source = file.calibration_source(mode);
    match mode {
        Mode::OnePlane => {
            let OnePlaneSession {
                setup,
                influence,
                history,
                ..
            } = file.read(dir, mode)?;
            check_distinct(setup.runs().chain(history.runs()))?;
            let measure = |run: &RunRef| run.measure_parquet(dir, setup.channel).map(|value| [value]);
            let influence = InfluenceCoefficient::from_components(influence)?;
            let calibration = setup.calibrate(Some(influence), |run| Ok(measure(run)?[0]))?;
            replay_control(
                &history,
                setup.control.as_ref(),
                [calibration.initial],
                |run| [(run, setup.channel)],
                measure,
                |[run], installed| OnePlaneControlResult::evaluate(&calibration, run, installed),
                |control| one_plane_text(&setup, &calibration, &source, control),
            )
        }
        Mode::TwoPlanes => {
            let TwoPlaneSession {
                setup,
                influence,
                history,
                ..
            } = file.read(dir, mode)?;
            check_distinct(setup.references().chain(history.runs().flat_map(RunRefs::refs)))?;
            let recording = |run: &RunRef| run.recording_parquet(dir);
            let influence = InfluenceMatrix::from_components(influence)?;
            let calibration = setup.calibrate(Some(influence), recording)?;
            replay_control(
                &history,
                setup.control.as_ref(),
                calibration.measurements.initial,
                |runs| runs.sources(setup.acquisition),
                |runs| runs.measure(setup.acquisition, recording),
                |runs, installed| TwoPlaneControlResult::evaluate(&calibration, runs, installed),
                |control| two_plane_text(&setup, &calibration, &source, control),
            )
        }
    }
}

fn replay_control<R, T: ControlRunIq<N>, const N: usize>(
    history: &SavedHistory<R, Installed<N>>,
    legacy: Option<&R>,
    initial: [RunMeasurement; N],
    sources: impl Fn(&R) -> [(&RunRef, Channel); N],
    measure: impl Fn(&R) -> anyhow::Result<[RunMeasurement; N]>,
    evaluate: impl Fn([RunMeasurement; N], Option<&Installed<N>>) -> anyhow::Result<T>,
    render: impl FnOnce(Option<ReportControl<'_, R, T, N>>) -> String,
) -> anyhow::Result<String> {
    if let Some((index, entry)) = history.selected_entry()? {
        let label = || format!("Контрольный пуск {}", index.0 + 1);
        let measurements = history
            .entries
            .iter()
            .enumerate()
            .map(|(index, entry)| {
                measure(&entry.runs).with_context(|| format!("Контрольный пуск {}", index + 1))
            })
            .collect::<anyhow::Result<Vec<_>>>()?;
        let current = measurements[index.0];
        let installed = Some(&entry.installed);
        let result = evaluate(current, installed).with_context(label)?;
        let mut text = render(Some(ReportControl {
            runs: &entry.runs,
            installed,
            result: &result,
        }));
        let previous = index.0.checked_sub(1).map(|previous| {
            let measured = measurements[previous];
            let installed = &history.entries[previous].installed;
            // Если прошлый прогноз недоступен, измеренное сравнение остаётся доступным.
            let predicted = evaluate(measured, Some(installed))
                .ok()
                .and_then(|control| control.iq().predicted);
            ControlIq { measured, predicted }
        });
        write_adjacent_comparison(&mut text, index, previous, result.iq());
        write_control_history(
            &mut text,
            index,
            history.entries.iter().zip(measurements),
            sources,
            initial,
        );
        Ok(text)
    } else if let Some(runs) = legacy {
        let result = measure(runs)
            .and_then(|values| evaluate(values, None))
            .context("Контрольный пуск")?;
        Ok(render(Some(ReportControl {
            runs,
            installed: None,
            result: &result,
        })))
    } else {
        Ok(render(None))
    }
}

pub struct OnePlaneControlResult {
    pub run:         RunMeasurement,
    pub expected:    Option<OnePlaneResidualPrediction>,
    pub trim:        Correction,
    pub uncertainty: CorrectionUncertainty,
}

pub struct ControlIq<const N: usize> {
    pub measured: [RunMeasurement; N],
    predicted:    Option<[VibroVector; N]>,
}

pub trait ControlRunIq<const N: usize> {
    fn iq(&self) -> ControlIq<N>;
}

impl ControlRunIq<1> for OnePlaneControlResult {
    fn iq(&self) -> ControlIq<1> {
        ControlIq {
            measured:  [self.run],
            predicted: self.expected.map(|prediction| [prediction.residual.vector]),
        }
    }
}

impl OnePlaneControlResult {
    pub fn evaluate(
        calibration: &OnePlaneCalibration,
        run: RunMeasurement,
        installed: Option<&Installed<1>>,
    ) -> anyhow::Result<Self> {
        let OnePlaneCalibration {
            initial,
            with_trial,
            trial,
            balance,
        } = calibration;
        let (trim, uncertainty) = balance.trim(initial, with_trial, &run, *trial)?;
        let expected = installed
            .map(|[loads]| {
                balance
                    .predict_control(initial, with_trial, *trial, &installed_weights(loads)?)
                    .context("Прогноз контрольного пуска")
            })
            .transpose()?;
        Ok(Self {
            run,
            expected,
            trim,
            uncertainty,
        })
    }
}

pub struct TwoPlaneControlResult {
    pub measured: TwoPlaneControl,
    pub expected: Option<[TwoPlaneResidualPrediction; 2]>,
}

impl ControlRunIq<2> for TwoPlaneControlResult {
    fn iq(&self) -> ControlIq<2> {
        ControlIq {
            measured:  self.measured.runs,
            predicted: self
                .expected
                .map(|predictions| predictions.map(|p| p.residual.vector)),
        }
    }
}

impl TwoPlaneControlResult {
    pub fn evaluate(
        calibration: &TwoPlaneCalibration,
        runs: [RunMeasurement; 2],
        installed: Option<&Installed<2>>,
    ) -> anyhow::Result<Self> {
        let TwoPlaneCalibration {
            measurements,
            weights,
            balance,
        } = calibration;
        let influence = balance.influence;
        let measured = measurements.trim(runs, *weights, influence)?;
        let expected = installed
            .map(|[first, second]| {
                let installed = [installed_weights(first)?, installed_weights(second)?];
                measurements
                    .predict_control(*weights, influence, installed.each_ref().map(Vec::as_slice))
                    .context("Прогноз контрольного пуска")
            })
            .transpose()?;
        Ok(Self { measured, expected })
    }
}

pub struct ReportControl<'a, R, T, const N: usize> {
    pub runs:      &'a R,
    pub installed: Option<&'a Installed<N>>,
    pub result:    &'a T,
}

pub fn one_plane_text(
    setup: &OnePlaneSetup,
    calibration: &OnePlaneCalibration,
    source: &str,
    control: Option<ReportControl<'_, RunRef, OnePlaneControlResult, 1>>,
) -> String {
    let OnePlaneCalibration {
        initial,
        with_trial,
        balance,
        ..
    } = calibration;
    let correction = balance.correction;
    let uncertainty = balance.uncertainty;
    let mut text = format!(
        "Одноплоскостная балансировка\n\
         {LOAD_ANGLE_CONVENTION}\n\
         Корректирующий груз · {correction}°\n\
         {uncertainty}\n"
    );
    write_influence_coefficient(&mut text, "Коэффициент влияния", balance.influence.components());
    writeln!(text, "{source}\nКалибровочные пуски").unwrap();
    let channel = setup.channel;
    write_run_iq_intervals(&mut text, "Начальный пуск", &setup.initial, channel, initial);
    writeln!(text, "Пробный груз · {}", setup.trial).unwrap();
    write_run_iq_intervals(&mut text, "Пробный пуск", &setup.with_trial, channel, with_trial);
    let response = IqVectorDifference::between(initial, with_trial);
    writeln!(text, "{}", trial_response_text("Пробный", &response)).unwrap();
    if let Some(ReportControl {
        runs,
        installed,
        result,
    }) = control
    {
        write_run_iq_intervals(&mut text, "Контрольный пуск", runs, channel, &result.run);
        write_installed_loads(&mut text, installed);
        write_control_residual(
            &mut text,
            None,
            initial,
            &result.run,
            result.expected.map(|prediction| prediction.residual),
        );
        if let Some(prediction) = result.expected {
            writeln!(text, "{}", one_plane_prediction_spread_line(prediction)).unwrap();
        } else {
            writeln!(text, "{PREDICTION_HINT}").unwrap();
        }
        writeln!(text, "Докоррекция · {}°", result.trim).unwrap();
        writeln!(text, "{}", result.uncertainty).unwrap();
    }
    let assignments = [("Начальный", &setup.initial), ("Пробный", &setup.with_trial)]
        .into_iter()
        .chain(control.map(|entry| ("Контрольный", entry.runs)));
    for warning in overlapping_run_windows(assignments.map(|(role, run)| (role, run, channel))) {
        writeln!(text, "ВНИМАНИЕ · {warning}").unwrap();
    }
    text
}

pub fn two_plane_text(
    setup: &TwoPlaneSetup,
    calibration: &TwoPlaneCalibration,
    source: &str,
    control: Option<ReportControl<'_, RunRefs, TwoPlaneControlResult, 2>>,
) -> String {
    let TwoPlaneCalibration {
        balance,
        measurements,
        ..
    } = calibration;
    let mut text = format!("Двухплоскостная балансировка\n{LOAD_ANGLE_CONVENTION}\n");
    writeln!(text, "{}", matrix_conditioning_text(balance)).unwrap();
    if let Some(warning) = balance.diagnostics.matrix_warning() {
        writeln!(text, "{warning}").unwrap();
    }
    for (i, correction) in balance.correction.into_iter().enumerate() {
        writeln!(text, "Корректирующий груз в плоскости {} · {correction}°", i + 1).unwrap();
        writeln!(text, "{}", balance.uncertainty[i]).unwrap();
    }
    for (support, row) in balance.influence.components().into_iter().enumerate() {
        for (plane, coefficient) in row.into_iter().enumerate() {
            let label = format!(
                "Коэффициент влияния · опора {}, плоскость {}",
                support + 1,
                plane + 1
            );
            write_influence_coefficient(&mut text, &label, coefficient);
        }
    }
    writeln!(text, "{source}\nКалибровочные пуски").unwrap();
    let acquisition = setup.acquisition;
    let [trial1, trial2] = &measurements.trials;
    let calibration_runs = [&measurements.initial, trial1, trial2];
    let [load1, load2] = setup.trials;
    let trial_loads = [None, Some((1, load1)), Some((2, load2))];
    for (((label, runs), measured), trial_load) in CALIBRATION_LABELS
        .into_iter()
        .zip(&setup.calibration)
        .zip(calibration_runs)
        .zip(trial_loads)
    {
        if let Some((plane, load)) = trial_load {
            writeln!(text, "Пробный груз в плоскости {plane} · {load}").unwrap();
        }
        for (i, ((run, channel), measurement)) in
            runs.sources(acquisition).into_iter().zip(measured).enumerate()
        {
            write_run_iq_intervals(
                &mut text,
                &format!("{label} · опора {}", i + 1),
                run,
                channel,
                measurement,
            );
        }
    }
    let [_, trial_roles @ ..] = CALIBRATION_LABELS;
    for (role, runs) in trial_roles.into_iter().zip(&measurements.trials) {
        for (i, (initial, with_trial)) in measurements.initial.iter().zip(runs).enumerate() {
            let response = IqVectorDifference::between(initial, with_trial);
            let line = trial_response_text(&format!("{role} · опора {}", i + 1), &response);
            writeln!(text, "{line}").unwrap();
        }
    }
    if let Some(ReportControl {
        runs,
        installed,
        result,
    }) = control
    {
        for (i, (run, channel)) in runs.sources(acquisition).into_iter().enumerate() {
            let support = i + 1;
            let measured = &result.measured.runs[i];
            write_run_iq_intervals(
                &mut text,
                &format!("Контрольный пуск · опора {support}"),
                run,
                channel,
                measured,
            );
            write_control_residual(
                &mut text,
                Some(support),
                &measurements.initial[i],
                measured,
                result.expected.map(|predictions| predictions[i].residual),
            );
            if let Some(predictions) = result.expected {
                for line in prediction_detail_lines(
                    support,
                    measurements.initial[i].vector.amplitude,
                    predictions[i],
                ) {
                    writeln!(text, "{line}").unwrap();
                }
            }
        }
        write_installed_loads(&mut text, installed);
        if result.expected.is_none() {
            writeln!(text, "{PREDICTION_HINT}").unwrap();
        }
        for (i, trim) in result.measured.trim.into_iter().enumerate() {
            writeln!(text, "Докоррекция в плоскости {} · {trim}°", i + 1).unwrap();
            writeln!(text, "{}", result.measured.uncertainty[i]).unwrap();
        }
    }
    let assignments = CALIBRATION_LABELS
        .into_iter()
        .zip(&setup.calibration)
        .chain(control.map(|entry| ("Контрольный", entry.runs)));
    let sources = assignments.flat_map(|(role, run)| run.assignments(role, acquisition));
    for warning in overlapping_run_windows(sources) {
        writeln!(text, "ВНИМАНИЕ · {warning}").unwrap();
    }
    text
}

pub fn matrix_conditioning_text(balance: &TwoPlaneBalance) -> String {
    let diag = balance.diagnostics;
    format!(
        "Обусловленность матрицы κ_F = {:.2} · {}",
        diag.condition_number, diag.quality
    )
}

fn write_run_iq_intervals(
    text: &mut String,
    label: &str,
    source: &RunRef,
    channel: Channel,
    run: &RunMeasurement,
) {
    let intervals = RunIqIntervals::from_measurement(run);
    writeln!(text, "{label} · {}", source.source_label(channel)).unwrap();
    if let Some(warning) = run.saturation_warning() {
        writeln!(text, "  {warning}").unwrap();
    }
    writeln!(
        text,
        "  {}\n  Обороты · {}\n  {}\n  {}\n  {}\n  {intervals}",
        run.capture_report_with_intervals(),
        run.speed_report(),
        run.evaluated_window_report(),
        run.partial_edges,
        run.saturated_revolutions_report(),
    )
    .unwrap();
    if let Some(warning) = run.iq_warning() {
        writeln!(text, "  {warning}").unwrap();
    }
}

pub fn trial_response_text(role: &str, response: &IqVectorDifference) -> String {
    let verdict = if response.is_distinguishable() {
        "различим"
    } else {
        "неразличим"
    };
    format!(
        "{role} · отклик 1× {:.2} LSB · сумма радиусов IQ {:.2} LSB · {verdict}",
        response.magnitude, response.spread,
    )
}

fn write_influence_coefficient(text: &mut String, label: &str, [re, im]: [f64; 2]) {
    let magnitude = re.hypot(im);
    let phase = if magnitude == 0.0 {
        "неопределённа".into()
    } else {
        format!("{:.1}°", im.atan2(re).to_degrees())
    };
    writeln!(
        text,
        "{label} · {magnitude:.6} LSB при PGA 1 на грамм · фаза {phase}"
    )
    .unwrap();
}

pub enum AdjacentLineKind {
    Info,
    RpmMismatch,
    Amplitude { decrease: bool },
}

pub fn write_adjacent_comparison<const N: usize>(
    text: &mut String,
    index: ControlIndex,
    previous: Option<ControlIq<N>>,
    current: ControlIq<N>,
) {
    for_each_adjacent_line(index, previous, current, |line, _| {
        writeln!(text, "{line}").unwrap()
    });
}

pub fn for_each_adjacent_line<const N: usize>(
    index: ControlIndex,
    previous: Option<ControlIq<N>>,
    current: ControlIq<N>,
    mut line: impl FnMut(String, AdjacentLineKind),
) {
    let Some(previous) = previous else {
        line(
            "Сравнение 1× · у первого контрольного пуска нет предыдущего".into(),
            AdjacentLineKind::Info,
        );
        return;
    };
    let pair = format!("пуск {} → {}", index.0, index.0 + 1);
    let predictions = previous.predicted.zip(current.predicted);
    for (i, (before, after)) in previous.measured.iter().zip(&current.measured).enumerate() {
        let support = if N > 1 {
            format!("опора {} · ", i + 1)
        } else {
            String::new()
        };
        let comparison = AdjacentControlComparison::between(before, after);
        if let Some(iq) = comparison.iq() {
            line(
                format!("Сравнение 1× · {pair} · {support}{}", iq.amplitude),
                AdjacentLineKind::Amplitude {
                    decrease: iq.amplitude.is_decrease(),
                },
            );
            line(
                format!("Сравнение фаз 1× · {pair} · {support}{}", iq.phase),
                AdjacentLineKind::Info,
            );
            let verdict = if iq.vector.is_distinguishable() {
                "изменение различимо"
            } else {
                "в пределах разброса"
            };
            line(
                format!(
                    "Изменение вектора 1× · {pair} · {support}|Δ1×| {:.2} LSB при PGA 1 · сумма радиусов IQ {:.2} LSB · {verdict}",
                    iq.vector.magnitude, iq.vector.spread,
                ),
                AdjacentLineKind::Info,
            );
            let measured = after.vector.to_complex() - before.vector.to_complex();
            let measured_text = iq_components(measured.re, measured.im);
            let response = match predictions {
                Some((before, after)) => {
                    // Начальный 1× сокращается в разности прогнозов для двух наборов грузов.
                    let predicted = after[i].to_complex() - before[i].to_complex();
                    let predicted_text = iq_components(predicted.re, predicted.im);
                    let difference = (measured - predicted).norm();
                    format!("прогноз {predicted_text} · |измерение − прогноз| {difference:.2} LSB при PGA 1")
                }
                None => "LSB при PGA 1 · прогноз недоступен".into(),
            };
            line(
                format!(
                    "Отклик 1× на замену грузов · {pair} · {support}Δ(I, Q) измерено {measured_text} · {response}"
                ),
                AdjacentLineKind::Info,
            );
        } else {
            line(
                format!(
                    "Сравнение 1× · {pair} · {support}пуски несопоставимы · {}",
                    comparison.rpm_report()
                ),
                AdjacentLineKind::RpmMismatch,
            );
        }
    }
}

fn iq_components(i: f64, q: f64) -> String {
    let [i, q] = [i, q].map(|value| if value.abs() < 0.005 { 0.0 } else { value });
    format!("({i:+.2}, {q:+.2})")
}

pub fn installed_load_lines<const N: usize>(installed: &Installed<N>) -> impl Iterator<Item = String> {
    installed.iter().enumerate().map(|(plane, loads)| {
        let label = if N == 1 {
            "Установлено".into()
        } else {
            format!("Установлено в плоскости {}", plane + 1)
        };
        let values = if loads.is_empty() {
            "без груза".into()
        } else {
            loads
                .iter()
                .map(ToString::to_string)
                .collect::<Vec<_>>()
                .join(" + ")
        };
        format!("{label} · {values}")
    })
}

pub fn write_control_history<'a, R: 'a, const N: usize>(
    text: &mut String,
    selected: ControlIndex,
    entries: impl IntoIterator<Item = (&'a Entry<R, Installed<N>>, [RunMeasurement; N])>,
    sources: impl Fn(&'a R) -> [(&'a RunRef, Channel); N],
    initial: [RunMeasurement; N],
) {
    writeln!(text, "\n{CONTROL_HISTORY_TITLE}").unwrap();
    let mut previous = None;
    for (index, (entry, measurements)) in entries.into_iter().enumerate() {
        let selected_label = if index == selected.0 {
            " · выбран"
        } else {
            ""
        };
        writeln!(text, "Контрольный пуск {}{selected_label}", index + 1).unwrap();
        for (support, (((source, channel), measured), initial)) in sources(&entry.runs)
            .into_iter()
            .zip(measurements)
            .zip(initial)
            .enumerate()
        {
            let support = if N > 1 {
                format!("Опора {} · ", support + 1)
            } else {
                String::new()
            };
            let residual = residual_vector_text(measured.vector, initial.vector.amplitude);
            writeln!(
                text,
                "  {support}{} · остаток 1× {residual}",
                source.source_label(channel)
            )
            .unwrap();
        }
        for line in installed_load_lines(&entry.installed) {
            writeln!(text, "  {line}").unwrap();
        }
        if let Some(previous) = previous {
            write_installed_load_change(text, previous, &entry.installed);
        }
        previous = Some(&entry.installed);
    }
}

fn write_installed_load_change<const N: usize>(
    text: &mut String,
    previous: &Installed<N>,
    current: &Installed<N>,
) {
    for (plane, (before, after)) in previous.iter().zip(current).enumerate() {
        let change = installed_weights(before).and_then(|before| {
            let delta = sum_weights(installed_weights(after)?) - sum_weights(before);
            let mass = delta.norm();
            anyhow::ensure!(mass.is_finite(), "разность векторов вне числового диапазона");
            // Если масса округляется до нуля, направление в отчёте не показываем.
            let angle = if mass >= 0.005 {
                let angle = AngleDeg::new(delta.arg().to_degrees().rem_euclid(360.0));
                format!(" @ {angle}°")
            } else {
                String::new()
            };
            Ok(format!("{mass:.2} г{angle}"))
        });
        let value = change.unwrap_or_else(|error| format!("недоступно · {error}"));
        let label = if N == 1 {
            "Изменение грузов".into()
        } else {
            format!("Изменение грузов в плоскости {}", plane + 1)
        };
        writeln!(text, "  {label} · {value}").unwrap();
    }
}

fn write_installed_loads<const N: usize>(text: &mut String, installed: Option<&Installed<N>>) {
    if let Some(installed) = installed {
        for line in installed_load_lines(installed) {
            writeln!(text, "{line}").unwrap();
        }
    } else {
        writeln!(text, "Установлено · нет сведений о грузах").unwrap();
    }
}

pub fn residual_text(amplitude: f64, initial_amplitude: f64) -> String {
    let ratio = (initial_amplitude > 1e-10).then(|| amplitude / initial_amplitude);
    let ratio = ratio.map_or_else(String::new, |ratio| {
        format!(" ({:.2} % начальной)", ratio * 100.0)
    });
    format!("{amplitude:.2} LSB при PGA 1{ratio}")
}

pub fn residual_vector_text(vector: VibroVector, initial_amplitude: f64) -> String {
    let amplitude = residual_text(vector.amplitude, initial_amplitude);
    if vector.amplitude > 1e-10 {
        format!("{amplitude} · фаза {:.1}°", vector.phase_deg())
    } else {
        amplitude
    }
}

pub fn plane_contribution_lines(
    support: usize,
    initial_amplitude: f64,
    contributions: [VibroVector; 2],
) -> impl Iterator<Item = String> {
    contributions.into_iter().enumerate().map(move |(plane, vector)| {
        let vector = residual_vector_text(vector, initial_amplitude);
        format!("Вклад плоскости {} в 1× · опора {support} · {vector}", plane + 1)
    })
}

pub fn one_plane_prediction_spread_line(prediction: OnePlaneResidualPrediction) -> String {
    let contributions = prediction.spread_contributions;
    let [trial] = contributions.trials;
    format!(
        "Разброс прогноза 1× · {:.2} LSB при PGA 1 · начальный пуск {:.2} · пробный пуск {trial:.2}",
        prediction.residual.spread, contributions.initial,
    )
}

pub fn prediction_detail_lines(
    support: usize,
    initial_amplitude: f64,
    prediction: TwoPlaneResidualPrediction,
) -> impl Iterator<Item = String> {
    let contributions = prediction.spread_contributions;
    let [first, second] = contributions.trials;
    let detail = format!(
        "Разброс прогноза 1× · опора {support} · {:.2} LSB при PGA 1 · начальный пуск {:.2} · пробный пуск 1 {first:.2} · пробный пуск 2 {second:.2}",
        prediction.residual.spread, contributions.initial,
    );
    plane_contribution_lines(support, initial_amplitude, prediction.contributions).chain([detail])
}

pub fn amplitude_comparison_text(support: Option<usize>, comparison: &AmplitudeComparison) -> String {
    let support = support.map_or_else(String::new, |support| format!("опора {support} · "));
    format!("Изменение 1× · {support}{comparison}")
}

pub struct PredictionComparisonText {
    pub expected:       String,
    pub difference:     String,
    pub spread_sources: String,
    pub phase:          String,
    pub exceeds_spread: bool,
}

impl PredictionComparisonText {
    pub fn new(
        support_label: &str,
        initial_amplitude: f64,
        control: &RunMeasurement,
        expected: ResidualPrediction,
    ) -> Self {
        let vector = residual_vector_text(expected.vector, initial_amplitude);
        let comparison = ResidualComparison::between(control, expected);
        let difference = residual_text(comparison.difference, initial_amplitude);
        Self {
            expected:       format!("Ожидаемый 1× · {support_label}{vector}"),
            difference:     format!(
                "Расхождение 1× · {support_label}{difference} · разброс по оборотам {:.2} LSB при PGA 1 · {}",
                comparison.spread,
                comparison.verdict(),
            ),
            spread_sources: comparison.spread_sources_report(support_label),
            phase:          format!(
                "Фазы остатка 1× · {support_label}прогноз → измерение · {}",
                comparison.phase,
            ),
            exceeds_spread: comparison.exceeds_spread(),
        }
    }
}

fn write_control_residual(
    text: &mut String,
    support: Option<usize>,
    initial: &RunMeasurement,
    control: &RunMeasurement,
    expected: Option<ResidualPrediction>,
) {
    let support_label = support.map_or_else(String::new, |support| format!("опора {support} · "));
    let initial_amplitude = initial.vector.amplitude;
    let measured = residual_text(control.vector.amplitude, initial_amplitude);
    writeln!(text, "Остаток 1× · {support_label}{measured}").unwrap();
    if let Some(expected) = expected {
        let prediction = PredictionComparisonText::new(&support_label, initial_amplitude, control, expected);
        writeln!(
            text,
            "{}\n{}\n{}\n{}",
            prediction.expected, prediction.difference, prediction.spread_sources, prediction.phase
        )
        .unwrap();
    }
    let comparison = AmplitudeComparison::between(initial, control);
    writeln!(text, "{}", amplitude_comparison_text(support, &comparison)).unwrap();
    writeln!(text, "{}", comparison.relative_reduction_label(&support_label)).unwrap();
}
