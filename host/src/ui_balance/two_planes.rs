use std::fmt::Write as _;
use std::path::Path;
use std::sync::Mutex;

use anyhow::{
    Context as _,
    ensure,
};
use eframe::egui;
use serde::{
    Deserialize,
    Serialize,
};
use vibro_analysis::balance::influence::{
    BalanceError,
    InfluenceMatrix,
    TrialWeight,
};
use vibro_analysis::math::complex::VibroVector;
use vibro_receiver::balancing::session::{
    Installed,
    Load,
    Mode,
    RunRef,
    SavedHistory,
    SessionFile,
    SessionName,
    check_distinct,
    installed_weights,
    same_influence,
};
use vibro_receiver::balancing::uncertainty::{
    AmplitudeComparison,
    TrialResponse,
    control_residual_spreads,
    residual_prediction_spreads,
};
use vibro_receiver::balancing::{
    ResidualPrediction,
    TwoPlaneBalance,
    TwoPlaneControl,
    TwoPlaneMeasurements,
    measure_run,
    measure_run_pair,
};
use vibro_receiver::order_tracking::Channel;
use vibro_receiver::recording_file::Recording;
use vibro_receiver::run_estimate::RunMeasurement;

use super::controls::{
    History,
    InstalledFields,
    PREDICTION_HINT,
    amplitude_comparison_text,
    new_session,
    residual_text,
    show_prediction_preview,
    show_residual_comparison,
};
use super::sessions::{
    Action,
    Picker,
};
use super::{
    COPY_RESULT_LABEL,
    LOAD_ANGLE_CONVENTION,
    PanelRun,
    RunAction,
    RunChannels,
    RunRows,
    RunSlot,
    RunSource,
    run_row,
    show_iq_warning,
    show_rpm_warning,
    show_saturation_warning,
    show_status,
    show_trial_response,
    trial_fields,
    trial_response_text,
};
use crate::recording::Shared;
use crate::ui_polar::{
    ControlVectors,
    draw_balance_polar,
};

const CALIBRATION_LABELS: [&str; 3] = ["Начальный", "Пробный 1", "Пробный 2"];

#[derive(Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
enum Acquisition {
    #[default]
    Together,
    MoveSensor(Channel),
}

#[derive(Default)]
struct RunSlots {
    first:  RunSlot,
    second: RunSlot,
}

impl RunSlots {
    fn measurements(&self, acquisition: Acquisition) -> [Option<&RunMeasurement>; 2] {
        match acquisition {
            Acquisition::Together => [Channel::Ch0, Channel::Ch1].map(|ch| self.first.measurement(ch)),
            Acquisition::MoveSensor(ch) => [&self.first, &self.second].map(|slot| slot.measurement(ch)),
        }
    }

    fn ui(
        &mut self,
        ui: &mut egui::Ui,
        role: &str,
        acquisition: Acquisition,
        rows: &mut RunRows<'_>,
        initial: Option<&RunSlot>,
    ) -> bool {
        let initial_rpm = initial.and_then(RunSlot::rpm);
        match acquisition {
            Acquisition::Together => run_row(ui, role, &mut self.first, RunChannels::Pair, rows, initial_rpm),
            Acquisition::MoveSensor(channel) => {
                let channels = RunChannels::Single(channel);
                let first = run_row(
                    ui,
                    &format!("{role} · опора 1"),
                    &mut self.first,
                    channels,
                    rows,
                    initial_rpm,
                );
                // В начальном пуске опора 1 задаёт эталон и для опоры 2.
                let reference_rpm = initial.unwrap_or(&self.first).rpm();
                let second = run_row(
                    ui,
                    &format!("{role} · опора 2"),
                    &mut self.second,
                    channels,
                    rows,
                    reference_rpm,
                );
                first || second
            }
        }
    }

    fn run(&self, role: &str, acquisition: Acquisition) -> anyhow::Result<RunRefs> {
        let first = self
            .first
            .assigned
            .clone()
            .with_context(|| format!("{role}. Назначьте первую запись"))?;
        let second = match acquisition {
            Acquisition::Together => None,
            Acquisition::MoveSensor(_) => {
                Some(
                    self.second
                        .assigned
                        .clone()
                        .with_context(|| format!("{role}. Назначьте запись опоры 2"))?,
                )
            }
        };
        Ok(RunRefs { first, second })
    }

    fn control(&self, acquisition: Acquisition) -> anyhow::Result<Option<RunRefs>> {
        let has_first = self.first.assigned.is_some();
        let has_second = matches!(acquisition, Acquisition::MoveSensor(_)) && self.second.assigned.is_some();
        (has_first || has_second)
            .then(|| self.run("Контрольный пуск", acquisition))
            .transpose()
    }
}

#[derive(Clone, Serialize, Deserialize)]
struct RunRefs {
    first:  RunRef,
    second: Option<RunRef>,
}

impl RunRefs {
    fn refs(&self) -> impl Iterator<Item = &RunRef> {
        std::iter::once(&self.first).chain(self.second.as_ref())
    }

    fn sources(&self, acquisition: Acquisition) -> [(&RunRef, Channel); 2] {
        match acquisition {
            Acquisition::Together => [(&self.first, Channel::Ch0), (&self.first, Channel::Ch1)],
            Acquisition::MoveSensor(channel) => {
                [
                    (&self.first, channel),
                    (self.second.as_ref().expect("проверена запись опоры 2"), channel),
                ]
            }
        }
    }

    fn measure(
        &self,
        acquisition: Acquisition,
        recording: impl Fn(&RunRef) -> anyhow::Result<Recording>,
    ) -> anyhow::Result<[RunMeasurement; 2]> {
        match (acquisition, &self.second) {
            (Acquisition::Together, None) => {
                let rec = recording(&self.first)?;
                self.first
                    .measurement_context(measure_run_pair(&rec, &self.first.window))
            }
            (Acquisition::MoveSensor(channel), Some(second)) => {
                ensure!(
                    self.first.filename != second.filename,
                    "перестановка датчика требует двух разных записей"
                );
                let measure = |run: &RunRef| {
                    let rec = recording(run)?;
                    run.measurement_context(measure_run(&rec, &run.window, channel))
                };
                Ok([
                    measure(&self.first).context("Опора 1")?,
                    measure(second).context("Опора 2")?,
                ])
            }
            _ => anyhow::bail!("число записей пуска не соответствует способу измерения"),
        }
    }
}

impl From<RunRefs> for RunSlots {
    fn from(run: RunRefs) -> Self {
        let mut slots = Self::default();
        slots.first.assign(Some(run.first));
        slots.second.assign(run.second);
        slots
    }
}

#[derive(Clone, Serialize, Deserialize)]
struct Setup {
    acquisition: Acquisition,
    calibration: [RunRefs; 3],
    control:     Option<RunRefs>,
    trials:      [Load; 2],
}

#[derive(Serialize, Deserialize)]
struct Session {
    setup:     Setup,
    // [опора][плоскость][Re, Im], LSB при PGA 1 на грамм.
    influence: [[[f64; 2]; 2]; 2],
    #[serde(default, skip_serializing_if = "SavedHistory::is_empty")]
    history:   SavedHistory<RunRefs, Installed<2>>,
}

struct Report {
    setup:        Setup,
    balance:      TwoPlaneBalance,
    measurements: TwoPlaneMeasurements,
    weights:      [TrialWeight; 2],
    control:      Option<ControlResult>,
}

struct ControlResult {
    measured: TwoPlaneControl,
    expected: Option<[ResidualPrediction; 2]>,
}

#[derive(Default)]
struct ResidualPreview {
    open:  bool,
    loads: InstalledFields<2>,
}

impl Setup {
    fn references(&self) -> impl Iterator<Item = &RunRef> {
        self.calibration
            .iter()
            .chain(self.control.as_ref())
            .flat_map(RunRefs::refs)
    }

    fn calibrate(&self, source: &RunSource<'_>, saved: Option<InfluenceMatrix>) -> anyhow::Result<Report> {
        let [load1, load2] = self.trials;
        let weights = [
            load1.weight().context("Плоскость 1")?,
            load2.weight().context("Плоскость 2")?,
        ];

        let measure = |run: &RunRefs, label: &str| {
            run.measure(self.acquisition, |run| {
                // При сверке нужны данные с диска, где Parquet могли заменить под тем же именем.
                if saved.is_some() {
                    run.recording_parquet(source.dir)
                } else {
                    run.recording(source.dir, source.shared)
                }
            })
            .with_context(|| format!("{label} пуск"))
        };
        let [initial, trial1, trial2] = &self.calibration;
        let measurements = TwoPlaneMeasurements {
            initial: measure(initial, CALIBRATION_LABELS[0])?,
            trials:  [
                measure(trial1, CALIBRATION_LABELS[1])?,
                measure(trial2, CALIBRATION_LABELS[2])?,
            ],
            control: None,
        };
        if let Some(matrix) = saved {
            let recalculated = measurements.runs(weights).influence_components();
            for (support, (saved_row, recalculated_row)) in
                matrix.components().into_iter().zip(recalculated).enumerate()
            {
                for (plane, (saved, recalculated)) in saved_row.into_iter().zip(recalculated_row).enumerate()
                {
                    let (initial, channel) = initial.sources(self.acquisition)[support];
                    let (trial, _) = self.calibration[plane + 1].sources(self.acquisition)[support];
                    ensure!(
                        same_influence(saved, recalculated),
                        "Сохранённый коэффициент влияния расходится с расчётом по закреплённым окнам · опора {}, плоскость {} ({}; {})",
                        support + 1,
                        plane + 1,
                        initial.source_label(channel),
                        trial.source_label(channel),
                    );
                }
            }
        }
        Ok(Report {
            setup: self.clone(),
            balance: measurements.balance(weights, saved)?,
            measurements,
            weights,
            control: None,
        })
    }
}

#[derive(Default)]
pub(super) struct Panel {
    acquisition:       Acquisition,
    calibration:       [RunSlots; 3],
    control:           RunSlots,
    installed:         InstalledFields<2>,
    history:           History<RunRefs, Installed<2>, ControlResult>,
    masses:            [String; 2],
    angles:            [String; 2],
    influence:         Option<InfluenceMatrix>,
    report:            Option<Report>,
    preview:           ResidualPreview,
    sessions:          Picker,
    pub(super) status: Option<Result<String, String>>,
}

impl Panel {
    fn setup(&self) -> anyhow::Result<Setup> {
        let acquisition = self.acquisition;
        let [initial, trial1, trial2] = &self.calibration;
        Ok(Setup {
            acquisition,
            calibration: [
                initial.run("Начальный пуск", acquisition)?,
                trial1.run("Пробный пуск 1", acquisition)?,
                trial2.run("Пробный пуск 2", acquisition)?,
            ],
            control: None,
            trials: [
                Load::parse(&self.masses[0], &self.angles[0]).context("Плоскость 1")?,
                Load::parse(&self.masses[1], &self.angles[1]).context("Плоскость 2")?,
            ],
        })
    }

    fn calculate(
        &mut self,
        dir: &Path,
        shared: &Mutex<Shared>,
        installed: Option<&Installed<2>>,
    ) -> anyhow::Result<()> {
        let mut setup = self.setup()?;
        setup.control = self.control.control(self.acquisition)?;
        check_distinct(
            setup
                .references()
                .chain(self.history.runs().flat_map(RunRefs::refs)),
        )?;
        let source = RunSource { dir, shared };
        let mut report = setup
            .calibrate(&source, self.influence)
            .inspect_err(|_| self.report = None)?;
        report.measure_draft(&source, installed)?;
        self.influence = Some(report.balance.influence);
        self.report = Some(report);
        Ok(())
    }

    fn add_control(&mut self, dir: &Path, shared: &Mutex<Shared>) -> anyhow::Result<()> {
        let installed = self.installed.parse()?;
        let runs = self.control.run("Контрольный пуск", self.acquisition)?;
        self.calculate(dir, shared, Some(&installed))?;
        let result = self.report.as_mut().unwrap().control.take().unwrap();
        self.history.push(runs, installed, result);
        self.control = RunSlots::default();
        self.installed = InstalledFields::default();
        Ok(())
    }

    fn save(&self, dir: &Path, name: &SessionName) -> anyhow::Result<()> {
        let report = self.report.as_ref().context("Сначала рассчитайте коррекцию")?;
        let mut setup = self.setup()?;
        if self.history.is_empty() && report.control.is_some() {
            setup.control = self.control.control(self.acquisition)?;
        }
        for run in setup
            .references()
            .chain(self.history.runs().flat_map(RunRefs::refs))
        {
            run.check_file(dir)?;
        }
        self.sessions.write(
            dir,
            Mode::TwoPlanes,
            name,
            &Session {
                setup,
                influence: report.balance.influence.components(),
                history: self.history.snapshot(),
            },
        )
    }

    fn load(&mut self, dir: &Path, file: &SessionFile, shared: &Mutex<Shared>) -> anyhow::Result<()> {
        let Session {
            setup,
            influence,
            history,
        } = file.read(dir, Mode::TwoPlanes)?;
        let influence = InfluenceMatrix::from_components(influence)?;
        let runs = || setup.references().chain(history.runs().flat_map(RunRefs::refs));
        for run in runs() {
            run.check_file(dir)?;
        }
        check_distinct(runs())?;
        let source = RunSource { dir, shared };
        let mut calibration = setup.calibrate(&source, Some(influence))?;
        let report = if history.is_empty() {
            None
        } else {
            calibration.measure_draft(&source, None)?;
            Some(calibration)
        };
        let history = History::restore(history, |runs, installed| {
            report
                .as_ref()
                .expect("для истории рассчитана калибровка")
                .measure_control(runs, setup.acquisition, &source, Some(installed))
        })?;
        self.acquisition = setup.acquisition;
        self.calibration = setup.calibration.map(RunSlots::from);
        self.control = setup.control.map(RunSlots::from).unwrap_or_default();
        self.installed = InstalledFields::default();
        self.preview = ResidualPreview::default();
        self.history = history;
        self.masses = setup.trials.map(|load| load.mass_g.as_f64().to_string());
        self.angles = setup.trials.map(|load| load.angle_deg.as_f64().to_string());
        self.influence = Some(influence);
        self.report = report;
        Ok(())
    }

    pub(super) fn ui(
        &mut self,
        ui: &mut egui::Ui,
        current: Option<&RunRef>,
        dir: &Path,
        shared: &Mutex<Shared>,
        run_action: &mut Option<RunAction>,
    ) {
        let editable = self.history.is_empty();
        let mut rows = RunRows {
            current,
            source: RunSource { dir, shared },
            editable,
            run_action,
        };
        let mut calibration_changed = ui.add_enabled_ui(editable, |ui| {
            let old_acquisition = self.acquisition;
            let current_channel = match self.acquisition {
                Acquisition::MoveSensor(channel) => channel,
                Acquisition::Together => Channel::Ch0,
            };
            ui.horizontal_wrapped(|ui| {
                ui.radio_value(&mut self.acquisition, Acquisition::Together, "Два канала ch0/ch1");
                ui.radio_value(
                    &mut self.acquisition,
                    Acquisition::MoveSensor(current_channel),
                    "Перестановка датчика",
                );
            });
            match &mut self.acquisition {
                Acquisition::Together => {
                    ui.label("Опора 1 — ch0, опора 2 — ch1.");
                }
                Acquisition::MoveSensor(channel) => {
                    ui.label("Для каждого пуска запишите опоры по очереди. Сохраняйте груз, обороты и метку фазы, устанавливайте датчик на каждой опоре одинаково во всех пусках.");
                    ui.horizontal(|ui| {
                        ui.label("Канал всех записей");
                        ui.radio_value(channel, Channel::Ch0, "ch0");
                        ui.radio_value(channel, Channel::Ch1, "ch1");
                    });
                }
            }
            self.acquisition != old_acquisition
        }).inner;
        let [initial, trials @ ..] = &mut self.calibration;
        let [initial_role, trial_roles @ ..] = CALIBRATION_LABELS;
        calibration_changed |= initial.ui(ui, initial_role, self.acquisition, &mut rows, None);
        let reference = Some(&initial.first);
        let initial_measurements = initial.measurements(self.acquisition);
        for (role, slot) in trial_roles.into_iter().zip(trials) {
            calibration_changed |= slot.ui(ui, role, self.acquisition, &mut rows, reference);
            for (i, (initial, with_trial)) in initial_measurements
                .into_iter()
                .zip(slot.measurements(self.acquisition))
                .enumerate()
            {
                show_trial_response(ui, &format!("{role} · опора {}", i + 1), initial, with_trial);
            }
        }
        calibration_changed |= ui
            .add_enabled_ui(editable, |ui| {
                let mut changed = false;
                for (i, (mass, angle)) in self.masses.iter_mut().zip(&mut self.angles).enumerate() {
                    changed |= trial_fields(ui, &format!("Груз в плоскости {}", i + 1), mass, angle);
                }
                changed
            })
            .inner;
        rows.editable = true;
        if self
            .control
            .ui(ui, "Контрольный", self.acquisition, &mut rows, reference)
        {
            self.installed = InstalledFields::default();
            if let Some(report) = &mut self.report {
                report.control = None;
            }
            self.status = None;
        }
        ui.label("Пробный груз ставьте только в указанной плоскости. Углы — от метки против вращения. Сохраняйте радиус установки в каждой плоскости.");
        if calibration_changed {
            self.installed = InstalledFields::default();
            self.preview = ResidualPreview::default();
            self.influence = None;
            self.report = None;
            self.status = None;
        }

        let action = ui
            .horizontal_wrapped(|ui| {
                if ui.button("Рассчитать").clicked() {
                    let installed = self.installed.parse().ok();
                    self.status = self
                        .calculate(dir, shared, installed.as_ref())
                        .err()
                        .map(|e| Err(format!("{e:#}")));
                }
                self.sessions.ui(ui, dir, Mode::TwoPlanes, self.report.is_some())
            })
            .inner;
        if let Some(action) = action {
            let result = match &action {
                Action::Save(name) => self.save(dir, name),
                Action::Open(file) => self.load(dir, file, shared),
            };
            self.status = Some(self.sessions.finish(Mode::TwoPlanes, action, result));
        }
        if !self.history.is_empty() && new_session(ui) {
            *self = Self::default();
            return;
        }
        let control_ready = self.control.first.assigned.is_some()
            && (self.acquisition == Acquisition::Together || self.control.second.assigned.is_some());
        if control_ready {
            let action = self.installed.ui(ui);
            if action.changed()
                && let Some(control) = self.report.as_mut().and_then(|report| report.control.as_mut())
            {
                control.expected = None;
            }
            if action.clicked() {
                self.status = self.add_control(dir, shared).err().map(|e| Err(format!("{e:#}")));
            }
        }
        show_status(ui, &self.status);
        if let Some(report) = &self.report {
            let acquisition = report.setup.acquisition;
            report.show(ui, &self.history, &mut self.preview);
            let initial_rpm = Some(report.measurements.initial[0].rpm);
            self.history.show(
                ui,
                |ui, runs, control| {
                    match acquisition {
                        Acquisition::MoveSensor(channel) => {
                            for (support, run) in runs.refs().enumerate() {
                                ui.horizontal_wrapped(|ui| {
                                    ui.label(format!("Опора {} · {}", support + 1, run.label()));
                                    run.chart_links(ui, RunChannels::Single(channel), run_action);
                                });
                            }
                        }
                        Acquisition::Together => {
                            ui.horizontal_wrapped(|ui| {
                                ui.label(runs.first.label());
                                runs.first.chart_links(ui, RunChannels::Pair, run_action);
                            });
                        }
                    }
                    control.show_residuals(ui, report.measurements.initial);
                    for (support, ((source, channel), run)) in runs
                        .sources(acquisition)
                        .into_iter()
                        .zip(&control.measured.runs)
                        .enumerate()
                    {
                        let label = format!("Опора {}", support + 1);
                        show_saturation_warning(ui, &label, source, channel, run);
                        show_iq_warning(ui, &label, run);
                        show_rpm_warning(ui, &label, initial_rpm, run.rpm);
                    }
                },
                |ui, control| control.show_trim(ui),
            );
        }
    }
}

impl Report {
    fn measure_draft(
        &mut self,
        source: &RunSource<'_>,
        installed: Option<&Installed<2>>,
    ) -> anyhow::Result<()> {
        self.control = self
            .setup
            .control
            .as_ref()
            .map(|runs| {
                self.measure_control(runs, self.setup.acquisition, source, installed)
                    .context("Контрольный пуск")
            })
            .transpose()?;
        Ok(())
    }

    fn predict_residual(&self, loads: [&[TrialWeight]; 2]) -> Result<[VibroVector; 2], BalanceError> {
        self.balance.influence.predict_residual(
            self.measurements.initial.map(|run| run.vector),
            loads.map(|loads| loads.iter().copied()),
        )
    }

    fn measure_control(
        &self,
        runs: &RunRefs,
        acquisition: Acquisition,
        source: &RunSource<'_>,
        installed: Option<&Installed<2>>,
    ) -> anyhow::Result<ControlResult> {
        let control = runs.measure(acquisition, |run| run.recording(source.dir, source.shared))?;
        let influence = self.balance.influence;
        let measured = self.measurements.trim(control, self.weights, influence)?;
        let expected = installed
            .map(|[first, second]| -> anyhow::Result<_> {
                let installed = [installed_weights(first)?, installed_weights(second)?];
                let vectors = self
                    .predict_residual(installed.each_ref().map(Vec::as_slice))
                    .context("Прогноз контрольного пуска")?;
                let spreads = control_residual_spreads(
                    &self.measurements.initial,
                    &self.measurements.trials,
                    &control,
                    self.weights,
                    installed.each_ref().map(Vec::as_slice),
                );
                Ok(std::array::from_fn(|i| {
                    ResidualPrediction {
                        vector: vectors[i],
                        spread: spreads[i],
                    }
                }))
            })
            .transpose()?;
        Ok(ControlResult { measured, expected })
    }

    fn operator_text(&self, control: Option<(&RunRefs, &ControlResult)>) -> String {
        let mut text = format!("Двухплоскостная балансировка\n{LOAD_ANGLE_CONVENTION}\n");
        for (i, correction) in self.balance.correction.into_iter().enumerate() {
            writeln!(text, "Корректирующий груз в плоскости {} · {correction}°", i + 1).unwrap();
        }
        writeln!(text, "Калибровочные пуски").unwrap();
        let acquisition = self.setup.acquisition;
        for (label, runs) in CALIBRATION_LABELS.into_iter().zip(&self.setup.calibration) {
            for (i, (run, channel)) in runs.sources(acquisition).into_iter().enumerate() {
                writeln!(text, "{label} · опора {} · {}", i + 1, run.source_label(channel)).unwrap();
            }
        }
        let [_, trial_roles @ ..] = CALIBRATION_LABELS;
        for (role, runs) in trial_roles.into_iter().zip(&self.measurements.trials) {
            for (i, (initial, with_trial)) in self.measurements.initial.iter().zip(runs).enumerate() {
                let response = TrialResponse::between(initial, with_trial);
                let line = trial_response_text(&format!("{role} · опора {}", i + 1), &response);
                writeln!(text, "{line}").unwrap();
            }
        }
        if let Some((runs, result)) = control {
            for (i, (run, channel)) in runs.sources(acquisition).into_iter().enumerate() {
                let support = i + 1;
                let source = run.source_label(channel);
                let initial = &self.measurements.initial[i];
                let measured = &result.measured.runs[i];
                let residual = residual_text(measured.vector.amplitude, initial.vector.amplitude);
                let comparison = AmplitudeComparison::between(initial, measured);
                let change = amplitude_comparison_text(Some(support), &comparison);
                writeln!(
                    text,
                    "Контрольный пуск · опора {support} · {source}\nОстаток 1× · опора {support} · {residual}\n{change}"
                )
                .unwrap();
            }
            for (i, trim) in result.measured.trim.into_iter().enumerate() {
                writeln!(text, "Докоррекция в плоскости {} · {trim}°", i + 1).unwrap();
            }
        }
        text
    }

    fn show(
        &self,
        ui: &mut egui::Ui,
        history: &History<RunRefs, Installed<2>, ControlResult>,
        preview: &mut ResidualPreview,
    ) {
        ui.separator();
        let selected = history
            .selected()
            .or_else(|| self.setup.control.as_ref().zip(self.control.as_ref()));
        let diag = self.balance.diagnostics;
        ui.horizontal_wrapped(|ui| {
            ui.label(format!(
                "Обусловленность матрицы κ_F = {:.2} · {}",
                diag.condition_number, diag.quality
            ));
            if ui.button(COPY_RESULT_LABEL).clicked() {
                ui.ctx().copy_text(self.operator_text(selected));
            }
            ui.toggle_value(&mut preview.open, "Прогноз остатка 1×");
        });
        if let Some(warning) = diag.matrix_warning() {
            ui.colored_label(ui.visuals().warn_fg_color, warning);
        }
        for (i, correction) in self.balance.correction.into_iter().enumerate() {
            ui.strong(format!(
                "Корректирующий груз в плоскости {} · {correction}°",
                i + 1
            ));
            ui.label(self.balance.uncertainty[i].to_string());
        }
        ui.small("Снимите пробный груз перед установкой коррекции.");
        if preview.open {
            ui.push_id("candidate_loads", |ui| {
                self.show_residual_preview(ui, &mut preview.loads)
            });
        }
        if let Some(control) = &self.control {
            ui.strong("Черновик контрольного пуска");
            control.show_residuals(ui, self.measurements.initial);
            control.show_trim(ui);
        }
        egui::Grid::new("balance_two_plane_vectors").show(ui, |ui| {
            ui.label("");
            ui.strong("Опора 1");
            ui.strong("Опора 2");
            ui.end_row();
            for (i, ratios) in diag.trial_ratios().into_iter().enumerate() {
                ui.label(format!("Отклик груза {}", i + 1));
                for ratio in ratios {
                    ui.label(if ratio.is_finite() {
                        format!("{:.0} % начальной", ratio * 100.0)
                    } else {
                        "Начальная ≈ 0".into()
                    });
                }
                ui.end_row();
            }
        });
        ui.collapsing("Векторы пусков 1×", |ui| {
            let [initial, trial1, trial2] = CALIBRATION_LABELS;
            for (support, initial_run) in self.measurements.initial.iter().enumerate() {
                let vectors = |control: &ControlResult| {
                    ControlVectors {
                        measured: control.measured.runs[support].vector,
                        expected: control.expected.map(|predictions| predictions[support].vector),
                    }
                };
                ui.strong(format!("Опора {}", support + 1));
                let calibration = [
                    (initial, initial_run.vector),
                    (trial1, self.measurements.trials[0][support].vector),
                    (trial2, self.measurements.trials[1][support].vector),
                ];
                let controls = history.results().chain(self.control.as_ref()).map(vectors);
                let control = selected.map(|(_, result)| vectors(result));
                draw_balance_polar(ui, &calibration, control, controls);
            }
        });
        history.show_amplitudes(ui, self.measurements.initial, |control| control.measured.runs);
    }

    fn show_residual_preview(&self, ui: &mut egui::Ui, loads: &mut InstalledFields<2>) {
        loads.show_loads(ui, "Доступные грузы");
        ui.small("При оборотах начального пуска и радиусе установки пробного груза в каждой плоскости.");
        if !loads.is_complete() {
            return;
        }
        let predicted = loads.parse().and_then(|[first, second]| {
            let installed = [installed_weights(&first)?, installed_weights(&second)?];
            let loads = installed.each_ref().map(Vec::as_slice);
            let vectors = self.predict_residual(loads)?;
            let spreads = residual_prediction_spreads(
                &self.measurements.initial,
                &self.measurements.trials,
                self.weights,
                loads,
            );
            Ok(vectors
                .into_iter()
                .zip(spreads)
                .map(|(vector, spread)| ResidualPrediction { vector, spread }))
        });
        match predicted {
            Ok(predictions) => {
                for (i, (prediction, initial)) in predictions.zip(self.measurements.initial).enumerate() {
                    show_prediction_preview(prediction, ui, Some(i + 1), initial.vector.amplitude);
                }
            }
            Err(error) => {
                ui.colored_label(ui.visuals().error_fg_color, format!("{error:#}"));
            }
        }
    }
}

impl ControlResult {
    fn show_residuals(&self, ui: &mut egui::Ui, initial: [RunMeasurement; 2]) {
        let expected = self
            .expected
            .map_or([None; 2], |predictions| predictions.map(Some));
        for (i, ((run, initial), expected)) in self
            .measured
            .runs
            .into_iter()
            .zip(initial)
            .zip(expected)
            .enumerate()
        {
            show_residual_comparison(ui, Some(i + 1), &initial, &run, expected);
        }
        if self.expected.is_none() {
            ui.small(PREDICTION_HINT);
        }
    }

    fn show_trim(&self, ui: &mut egui::Ui) {
        for (i, trim) in self.measured.trim.into_iter().enumerate() {
            ui.strong(format!("Докоррекция в плоскости {} · {trim}°", i + 1));
            ui.label(self.measured.uncertainty[i].to_string());
        }
        ui.small("Добавьте эти грузы к уже установленным грузам выбранного пуска.");
    }
}
