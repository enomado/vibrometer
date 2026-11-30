use std::fmt::Write as _;
use std::path::Path;
use std::sync::Mutex;

use anyhow::Context as _;
use eframe::egui;
use vibro_analysis::balance::influence::{
    InfluenceMatrix,
    TrialWeight,
};
use vibro_receiver::balancing::session::{
    Acquisition,
    Installed,
    Load,
    Mode,
    RunRef,
    RunRefs,
    SessionFile,
    SessionName,
    TwoPlaneCalibration,
    TwoPlaneSession,
    TwoPlaneSetup,
    check_distinct,
    installed_weights,
};
use vibro_receiver::balancing::uncertainty::TrialResponse;
use vibro_receiver::balancing::{
    ResidualPrediction,
    TwoPlaneBalance,
    TwoPlaneControl,
    TwoPlaneMeasurements,
};
use vibro_receiver::order_tracking::Channel;
use vibro_receiver::run_estimate::RunMeasurement;

use super::controls::{
    DraftControl,
    History,
    InstalledFields,
    PREDICTION_HINT,
    PREFILL_PREVIEW_LABEL,
    TRANSFER_PREVIEW_LABEL,
    TRANSFER_PREVIEW_STATUS,
    new_session,
    recommended_load,
    show_prediction_preview,
    show_residual_comparison,
    write_control_residual,
    write_installed_loads,
};
use super::sessions::{
    Action,
    Picker,
};
use super::{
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
    write_influence_coefficient,
    write_run_iq_intervals,
};
use crate::recording::Shared;
use crate::ui_polar::{
    ControlVectors,
    draw_balance_polar,
};

const CALIBRATION_LABELS: [&str; 3] = ["Начальный", "Пробный 1", "Пробный 2"];

#[derive(Default)]
struct RunSlots {
    first:  RunSlot,
    second: RunSlot,
}

impl RunSlots {
    fn is_ready(&self, acquisition: Acquisition) -> bool {
        self.first.assigned.is_some()
            && (acquisition == Acquisition::Together || self.second.assigned.is_some())
    }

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
        initial: Option<&Self>,
    ) -> bool {
        let initial_rpm = initial.and_then(|slots| slots.first.rpm());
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
                // Сопоставляем пробные и контрольные окна с начальным окном той же опоры.
                // В самом начальном пуске сверяем скорость двух записей между собой.
                let reference_rpm = initial.map_or(&self.first, |slots| &slots.second).rpm();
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

impl From<RunRefs> for RunSlots {
    fn from(run: RunRefs) -> Self {
        let mut slots = Self::default();
        slots.first.assign(Some(run.first));
        slots.second.assign(run.second);
        slots
    }
}

struct Report {
    setup:        TwoPlaneSetup,
    balance:      TwoPlaneBalance,
    measurements: TwoPlaneMeasurements,
    weights:      [TrialWeight; 2],
    control:      Option<DraftControl<ControlResult, 2>>,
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
    fn setup(&self) -> anyhow::Result<TwoPlaneSetup> {
        let acquisition = self.acquisition;
        let [initial, trial1, trial2] = &self.calibration;
        Ok(TwoPlaneSetup {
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
        installed: Option<Installed<2>>,
    ) -> anyhow::Result<()> {
        let mut setup = self.setup()?;
        setup.control = self.control.control(self.acquisition)?;
        check_distinct(
            setup
                .references()
                .chain(self.history.runs().flat_map(RunRefs::refs)),
        )?;
        let source = RunSource { dir, shared };
        let mut report =
            Report::calibrate(setup, &source, self.influence).inspect_err(|_| self.report = None)?;
        report.measure_draft(&source, installed)?;
        self.influence = Some(report.balance.influence);
        self.report = Some(report);
        Ok(())
    }

    fn add_control(&mut self, dir: &Path, shared: &Mutex<Shared>) -> anyhow::Result<()> {
        let installed = self.installed.parse()?;
        let runs = self.control.run("Контрольный пуск", self.acquisition)?;
        self.calculate(dir, shared, Some(installed))?;
        let DraftControl { result, installed } = self.report.as_mut().unwrap().control.take().unwrap();
        self.history.push(
            runs,
            installed.expect("грузы проверены для сохранения пуска"),
            result,
        );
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
            &TwoPlaneSession {
                setup,
                influence: report.balance.influence.components(),
                history: self.history.snapshot(),
            },
        )
    }

    fn load(&mut self, dir: &Path, file: &SessionFile, shared: &Mutex<Shared>) -> anyhow::Result<()> {
        let TwoPlaneSession {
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
        let mut calibration = Report::calibrate(setup.clone(), &source, Some(influence))?;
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
        let reference = Some(&*initial);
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
        let had_control = self.control.is_ready(self.acquisition);
        if self
            .control
            .ui(ui, "Контрольный", self.acquisition, &mut rows, reference)
        {
            if had_control {
                self.installed = InstalledFields::default();
            }
            if let Some(report) = &mut self.report {
                report.control = None;
            }
            self.status = None;
        }
        ui.label("Пробный груз ставьте только в указанной плоскости. Углы — от метки против вращения. Сохраняйте радиус установки в каждой плоскости.");
        if calibration_changed {
            self.sessions.calibration_changed();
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
                        .calculate(dir, shared, installed)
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
        if self.control.is_ready(self.acquisition) {
            let action = self.installed.ui(ui);
            if action.changed()
                && let Some(control) = self.report.as_mut().and_then(|report| report.control.as_mut())
            {
                control.result.expected = None;
                control.installed = None;
            }
            if action.clicked() {
                self.status = self.add_control(dir, shared).err().map(|e| Err(format!("{e:#}")));
            }
        }
        show_status(ui, &self.status);
        if let Some(report) = &mut self.report {
            let acquisition = report.setup.acquisition;
            if report.show(
                ui,
                &self.history,
                &mut self.preview,
                &mut self.installed,
                |ui, report| {
                    if let Some(status) = self.sessions.result_buttons(ui, dir, Mode::TwoPlanes, || {
                        report.operator_text(&self.history, &self.sessions)
                    }) {
                        self.status = Some(status);
                    }
                },
            ) {
                self.status = Some(Ok(TRANSFER_PREVIEW_STATUS.into()));
            }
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
                        show_rpm_warning(ui, &label, Some(report.measurements.initial[support].rpm), run);
                    }
                },
                |ui, control| control.show_trim(ui),
            );
        }
    }
}

impl Report {
    fn calibrate(
        setup: TwoPlaneSetup,
        source: &RunSource<'_>,
        saved: Option<InfluenceMatrix>,
    ) -> anyhow::Result<Self> {
        let TwoPlaneCalibration {
            measurements,
            weights,
            balance,
        } = setup.calibrate(saved, |run| {
            // При сверке нужны данные с диска, где Parquet могли заменить под тем же именем.
            if saved.is_some() {
                run.recording_parquet(source.dir)
            } else {
                run.recording(source.dir, source.shared)
            }
        })?;
        Ok(Self {
            setup,
            balance,
            measurements,
            weights,
            control: None,
        })
    }

    fn measure_draft(
        &mut self,
        source: &RunSource<'_>,
        installed: Option<Installed<2>>,
    ) -> anyhow::Result<()> {
        self.control = self
            .setup
            .control
            .as_ref()
            .map(|runs| {
                let result = self
                    .measure_control(runs, self.setup.acquisition, source, installed.as_ref())
                    .context("Контрольный пуск")?;
                Ok::<_, anyhow::Error>(DraftControl { result, installed })
            })
            .transpose()?;
        Ok(())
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
                self.measurements
                    .predict_control(self.weights, influence, installed.each_ref().map(Vec::as_slice))
                    .context("Прогноз контрольного пуска")
            })
            .transpose()?;
        Ok(ControlResult { measured, expected })
    }

    fn matrix_conditioning_text(&self) -> String {
        let diag = self.balance.diagnostics;
        format!(
            "Обусловленность матрицы κ_F = {:.2} · {}",
            diag.condition_number, diag.quality
        )
    }

    fn operator_text(
        &self,
        history: &History<RunRefs, Installed<2>, ControlResult>,
        sessions: &Picker,
    ) -> String {
        let mut text = format!("Двухплоскостная балансировка\n{LOAD_ANGLE_CONVENTION}\n");
        writeln!(text, "{}", self.matrix_conditioning_text()).unwrap();
        if let Some(warning) = self.balance.diagnostics.matrix_warning() {
            writeln!(text, "{warning}").unwrap();
        }
        for (i, correction) in self.balance.correction.into_iter().enumerate() {
            writeln!(text, "Корректирующий груз в плоскости {} · {correction}°", i + 1).unwrap();
            writeln!(text, "{}", self.balance.uncertainty[i]).unwrap();
        }
        for (support, row) in self.balance.influence.components().into_iter().enumerate() {
            for (plane, coefficient) in row.into_iter().enumerate() {
                let label = format!(
                    "Коэффициент влияния · опора {}, плоскость {}",
                    support + 1,
                    plane + 1
                );
                write_influence_coefficient(&mut text, &label, coefficient);
            }
        }
        writeln!(text, "{}", sessions.calibration_source(Mode::TwoPlanes)).unwrap();
        writeln!(text, "Калибровочные пуски").unwrap();
        let acquisition = self.setup.acquisition;
        let [trial1, trial2] = &self.measurements.trials;
        let measurements = [&self.measurements.initial, trial1, trial2];
        let [load1, load2] = self.setup.trials;
        let trial_loads = [None, Some((1, load1)), Some((2, load2))];
        for (((label, runs), measured), trial_load) in CALIBRATION_LABELS
            .into_iter()
            .zip(&self.setup.calibration)
            .zip(measurements)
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
        for (role, runs) in trial_roles.into_iter().zip(&self.measurements.trials) {
            for (i, (initial, with_trial)) in self.measurements.initial.iter().zip(runs).enumerate() {
                let response = TrialResponse::between(initial, with_trial);
                let line = trial_response_text(&format!("{role} · опора {}", i + 1), &response);
                writeln!(text, "{line}").unwrap();
            }
        }
        let control = history
            .selected()
            .map(|(entry, result)| (&entry.runs, Some(&entry.installed), result))
            .or_else(|| {
                let (runs, draft) = self.setup.control.as_ref().zip(self.control.as_ref())?;
                Some((runs, draft.installed.as_ref(), &draft.result))
            });
        if let Some((runs, installed, result)) = control {
            for (i, (run, channel)) in runs.sources(acquisition).into_iter().enumerate() {
                let support = i + 1;
                let initial = &self.measurements.initial[i];
                let vectors = result.vectors(i);
                write_run_iq_intervals(
                    &mut text,
                    &format!("Контрольный пуск · опора {support}"),
                    run,
                    channel,
                    vectors.measured,
                );
                write_control_residual(
                    &mut text,
                    Some(support),
                    initial,
                    vectors.measured,
                    vectors.expected,
                );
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
        history.write_adjacent_comparison(&mut text, |control| control.measured.runs);
        text
    }

    fn show(
        &mut self,
        ui: &mut egui::Ui,
        history: &History<RunRefs, Installed<2>, ControlResult>,
        preview: &mut ResidualPreview,
        fields: &mut InstalledFields<2>,
        result_buttons: impl FnOnce(&mut egui::Ui, &Self),
    ) -> bool {
        ui.separator();
        let selected = history.selected();
        let diag = self.balance.diagnostics;
        ui.horizontal_wrapped(|ui| {
            ui.label(self.matrix_conditioning_text());
            result_buttons(ui, self);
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
        let transferred = if preview.open
            && let Some((installed, predictions)) = ui
                .push_id("candidate_loads", |ui| {
                    self.show_residual_preview(ui, &mut preview.loads)
                })
                .inner
        {
            fields.fill(&installed);
            if let Some(draft) = &mut self.control {
                draft.installed = Some(installed);
                draft.result.expected = Some(predictions);
            }
            true
        } else {
            false
        };
        let draft = self.control.as_ref().map(|draft| &draft.result);
        if let Some(control) = draft {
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
                ui.strong(format!("Опора {}", support + 1));
                let calibration = [
                    (initial, initial_run),
                    (trial1, &self.measurements.trials[0][support]),
                    (trial2, &self.measurements.trials[1][support]),
                ];
                let controls = history
                    .results()
                    .chain(draft)
                    .map(|result| result.vectors(support));
                let control = selected
                    .map(|(_, result)| result)
                    .or(draft)
                    .map(|result| result.vectors(support));
                draw_balance_polar(ui, &calibration, control, controls);
            }
        });
        history.show_amplitudes(ui, self.measurements.initial, |control| control.measured.runs);
        transferred
    }

    fn show_residual_preview(
        &self,
        ui: &mut egui::Ui,
        loads: &mut InstalledFields<2>,
    ) -> Option<(Installed<2>, [ResidualPrediction; 2])> {
        if ui.button(PREFILL_PREVIEW_LABEL).clicked() {
            let installed = self
                .balance
                .correction
                .map(|correction| recommended_load(correction).into_iter().collect());
            loads.fill(&installed);
        }
        loads.show_loads(ui, "Доступные грузы");
        ui.small("При оборотах начального пуска и радиусе установки пробного груза в каждой плоскости.");
        if !loads.is_complete() {
            return None;
        }
        let predicted = loads.parse().and_then(|installed| {
            let [first, second] = &installed;
            let weights = [installed_weights(first)?, installed_weights(second)?];
            let predictions = self.measurements.predict_control(
                self.weights,
                self.balance.influence,
                weights.each_ref().map(Vec::as_slice),
            )?;
            Ok((installed, predictions))
        });
        match predicted {
            Ok((installed, predictions)) => {
                for (i, (prediction, initial)) in
                    predictions.into_iter().zip(self.measurements.initial).enumerate()
                {
                    show_prediction_preview(prediction, ui, Some(i + 1), initial.vector.amplitude);
                }
                ui.button(TRANSFER_PREVIEW_LABEL)
                    .on_hover_text("Заменить грузы черновика списками из прогноза")
                    .clicked()
                    .then_some((installed, predictions))
            }
            Err(error) => {
                ui.colored_label(ui.visuals().error_fg_color, format!("{error:#}"));
                None
            }
        }
    }
}

impl ControlResult {
    fn vectors(&self, support: usize) -> ControlVectors<'_> {
        ControlVectors {
            measured: &self.measured.runs[support],
            expected: self.expected.map(|predictions| predictions[support]),
        }
    }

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
