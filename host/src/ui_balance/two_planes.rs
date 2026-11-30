use std::path::Path;
use std::sync::Mutex;

use anyhow::Context as _;
use eframe::egui;
use vibro_analysis::balance::influence::{
    InfluenceMatrix,
    TrialWeight,
};
use vibro_receiver::balancing::TwoPlaneResidualPrediction;
use vibro_receiver::balancing::report::{
    CALIBRATION_LABELS,
    PREDICTION_HINT,
    TwoPlaneControlResult as ControlResult,
    matrix_conditioning_text,
    plane_contribution_lines,
    prediction_detail_lines,
    residual_vector_text,
    two_plane_text,
};
use vibro_receiver::balancing::session::{
    Acquisition,
    Installed,
    Load,
    Mode,
    MountingSetup,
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
use vibro_receiver::order_tracking::Channel;
use vibro_receiver::run_estimate::RunMeasurement;

use super::controls::{
    DraftControl,
    History,
    InstalledFields,
    PREFILL_PREVIEW_LABEL,
    TRANSFER_PREVIEW_LABEL,
    TRANSFER_PREVIEW_STATUS,
    new_session,
    recommended_load,
    show_ideal_prediction_comparison,
    show_mounting_setup,
    show_predicted_relative_reduction,
    show_prediction_preview,
    show_residual_comparison,
};
use super::sessions::{
    Action,
    Picker,
};
use super::{
    COPY_HISTORY_LOADS_LABEL,
    COPY_RESULT_LABEL,
    PanelRun,
    RunAction,
    RunChannels,
    RunRows,
    RunSlot,
    RunSource,
    run_row,
    show_iq_warning,
    show_rpm_warning,
    show_run_overlaps,
    show_saturation_warning,
    show_status,
    show_trial_response,
    trial_fields,
};
use crate::recording::Shared;
use crate::ui_polar::{
    ControlVectors,
    draw_balance_polar,
};

#[derive(Default)]
struct RunSlots {
    first:  RunSlot,
    second: RunSlot,
}

impl RunSlots {
    fn sources(&self, acquisition: Acquisition) -> [Option<(&RunRef, Channel)>; 2] {
        let first = self.first.assigned.as_ref();
        match acquisition {
            Acquisition::Together => {
                [Channel::Ch0, Channel::Ch1].map(|channel| first.map(|run| (run, channel)))
            }
            Acquisition::MoveSensor(channel) => {
                [first, self.second.assigned.as_ref()].map(|run| run.map(|run| (run, channel)))
            }
        }
    }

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
    setup:       TwoPlaneSetup,
    calibration: TwoPlaneCalibration,
    control:     Option<DraftControl<ControlResult, 2>>,
}

#[derive(Default)]
struct ResidualPreview {
    open:     bool,
    loads:    InstalledFields<2>,
    mounting: [MountingSetup; 2],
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
        self.influence = Some(report.calibration.balance.influence);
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
                influence: report.calibration.balance.influence.components(),
                history: self.history.snapshot(),
                mounting: self.preview.mounting.clone(),
            },
        )
    }

    fn load(&mut self, dir: &Path, file: &SessionFile, shared: &Mutex<Shared>) -> anyhow::Result<()> {
        let TwoPlaneSession {
            setup,
            influence,
            history,
            mounting,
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
        self.preview = ResidualPreview {
            mounting,
            ..ResidualPreview::default()
        };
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
        let mut control = self.control.sources(self.acquisition);
        if control == [None, None]
            && let Some((entry, _)) = self.history.selected()
        {
            control = entry.runs.sources(self.acquisition).map(Some);
        }
        let sources = self
            .calibration
            .each_ref()
            .map(|slots| slots.sources(self.acquisition));
        let assignments = CALIBRATION_LABELS
            .into_iter()
            .zip(sources)
            .chain([("Контрольный", control)]);
        let assigned = assignments.flat_map(|(role, sources)| {
            sources
                .into_iter()
                .flatten()
                .map(move |(run, channel)| (role, run, channel))
        });
        show_run_overlaps(ui, assigned);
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
            let mut copied_loads = false;
            if let Some((entry, _)) = self.history.selected()
                && ui.small_button(COPY_HISTORY_LOADS_LABEL).clicked()
            {
                self.installed.fill(&entry.installed);
                copied_loads = true;
            }
            let action = self.installed.ui(ui);
            if (copied_loads || action.changed())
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
            let mut primary_copy_visible = false;
            if report.show(
                ui,
                &self.history,
                &mut self.preview,
                &mut self.installed,
                |ui, report| {
                    let actions = self.sessions.result_buttons(ui, dir, Mode::TwoPlanes, || {
                        report.operator_text(&self.history, &self.sessions)
                    });
                    primary_copy_visible = ui.clip_rect().contains_rect(actions.response.rect);
                    if let Some(status) = actions.inner {
                        self.status = Some(status);
                    }
                },
            ) {
                self.status = Some(Ok(TRANSFER_PREVIEW_STATUS.into()));
            }
            let mut copy_selected = false;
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
                    control.show_residuals(ui, report.calibration.measurements.initial);
                    for (support, ((source, channel), run)) in runs
                        .sources(acquisition)
                        .into_iter()
                        .zip(&control.measured.runs)
                        .enumerate()
                    {
                        let label = format!("Опора {}", support + 1);
                        show_saturation_warning(ui, &label, source, channel, run);
                        show_iq_warning(ui, &label, run);
                        show_rpm_warning(
                            ui,
                            &label,
                            Some(report.calibration.measurements.initial[support].rpm),
                            run,
                        );
                    }
                },
                |ui, control| {
                    // Когда общий результат ушёл вверх, отчёт доступен рядом с докоррекцией.
                    if !primary_copy_visible {
                        copy_selected |= ui.button(COPY_RESULT_LABEL).clicked();
                    }
                    control.show_trim(ui);
                },
            );
            if copy_selected {
                ui.ctx()
                    .copy_text(report.operator_text(&self.history, &self.sessions));
            }
        }
    }
}

impl Report {
    fn calibrate(
        setup: TwoPlaneSetup,
        source: &RunSource<'_>,
        saved: Option<InfluenceMatrix>,
    ) -> anyhow::Result<Self> {
        let calibration = setup.calibrate(saved, |run| {
            // При сверке нужны данные с диска, где Parquet могли заменить под тем же именем.
            if saved.is_some() {
                run.recording_parquet(source.dir)
            } else {
                run.recording(source.dir, source.shared)
            }
        })?;
        Ok(Self {
            setup,
            calibration,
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
        ControlResult::evaluate(&self.calibration, control, installed)
    }

    fn operator_text(
        &self,
        history: &History<RunRefs, Installed<2>, ControlResult>,
        sessions: &Picker,
    ) -> String {
        let control = history.report_control(self.setup.control.as_ref().zip(self.control.as_ref()));
        let mut text = two_plane_text(
            &self.setup,
            &self.calibration,
            &sessions.calibration_source(Mode::TwoPlanes),
            control,
        );
        history.write_report(&mut text, self.calibration.measurements.initial, |runs| {
            runs.sources(self.setup.acquisition)
        });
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
        let TwoPlaneCalibration {
            balance,
            measurements,
            ..
        } = &self.calibration;
        let diag = balance.diagnostics;
        ui.horizontal_wrapped(|ui| {
            ui.label(matrix_conditioning_text(balance));
            result_buttons(ui, self);
            ui.toggle_value(&mut preview.open, "Прогноз остатка 1×");
        });
        if let Some(warning) = diag.matrix_warning() {
            ui.colored_label(ui.visuals().warn_fg_color, warning);
        }
        for (i, correction) in balance.correction.into_iter().enumerate() {
            ui.strong(format!(
                "Корректирующий груз в плоскости {} · {correction}°",
                i + 1
            ));
            ui.label(balance.uncertainty[i].to_string());
        }
        ui.small("Снимите пробный груз перед установкой коррекции.");
        let transferred = if preview.open
            && let Some((installed, predictions)) = ui
                .push_id("candidate_loads", |ui| self.show_residual_preview(ui, preview))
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
            control.show_residuals(ui, measurements.initial);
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
            let previous = history.previous_result();
            for (support, initial_run) in measurements.initial.iter().enumerate() {
                ui.strong(format!("Опора {}", support + 1));
                let calibration = [
                    (initial, initial_run),
                    (trial1, &measurements.trials[0][support]),
                    (trial2, &measurements.trials[1][support]),
                ];
                let controls = history
                    .results()
                    .chain(draft)
                    .map(|result| result.vectors(support));
                let control = selected
                    .map(|(_, result)| result)
                    .or(draft)
                    .map(|result| result.vectors(support));
                let previous = previous.map(|result| &result.measured.runs[support]);
                draw_balance_polar(ui, &calibration, control, previous, controls);
            }
        });
        history.show_amplitudes(ui, measurements.initial);
        transferred
    }

    fn show_residual_preview(
        &self,
        ui: &mut egui::Ui,
        preview: &mut ResidualPreview,
    ) -> Option<(Installed<2>, [TwoPlaneResidualPrediction; 2])> {
        let recommended = self.calibration.balance.correction.map(recommended_load);
        let mut installed: Installed<2> = Default::default();
        let mut can_prefill = true;
        for (i, ((mounting, recommended), loads)) in preview
            .mounting
            .iter_mut()
            .zip(recommended)
            .zip(&mut installed)
            .enumerate()
        {
            ui.push_id(("mounting_positions", i), |ui| {
                let plane = i + 1;
                show_mounting_setup(
                    ui,
                    mounting,
                    &format!("Привязать подстановку к позициям · плоскость {plane}"),
                    &format!("Привязать подстановку к шагу массы · плоскость {plane}"),
                );
                if let Some(load) = recommended {
                    match mounting.place(load) {
                        Ok(load) => loads.extend(load),
                        Err(error) => {
                            can_prefill = false;
                            ui.colored_label(
                                ui.visuals().error_fg_color,
                                format!("Плоскость {plane} · {error}"),
                            );
                        }
                    }
                }
            });
        }
        let loads = &mut preview.loads;
        if ui
            .add_enabled(can_prefill, egui::Button::new(PREFILL_PREVIEW_LABEL))
            .clicked()
        {
            loads.fill(&installed);
        }
        loads.show_loads(ui, "Доступные грузы");
        ui.small("При оборотах начального пуска и радиусе установки пробного груза в каждой плоскости.");
        egui::CollapsingHeader::new("Сравнение с коррекцией в одной плоскости")
            .show(ui, |ui| self.show_single_plane_comparison(ui))
            .header_response
            .on_hover_text("Подбор по минимуму суммы квадратов остатков 1× с равными весами опор.");
        if !loads.is_complete() {
            return None;
        }
        let predicted = loads.parse().and_then(|installed| {
            let [first, second] = &installed;
            let weights = [installed_weights(first)?, installed_weights(second)?];
            let calibration = &self.calibration;
            let predictions = calibration.measurements.predict_control(
                calibration.weights,
                calibration.balance.influence,
                weights.each_ref().map(Vec::as_slice),
            )?;
            let [first, second] = recommended;
            let ideal = calibration.balance.influence.predict_residual(
                calibration.measurements.initial.map(|run| run.vector),
                [
                    first.map(Load::weight).transpose()?,
                    second.map(Load::weight).transpose()?,
                ],
            )?;
            Ok((installed, predictions, ideal))
        });
        match predicted {
            Ok((installed, predictions, ideal)) => {
                for (i, (prediction, initial)) in predictions
                    .into_iter()
                    .zip(self.calibration.measurements.initial)
                    .enumerate()
                {
                    let support = i + 1;
                    let initial_amplitude = initial.vector.amplitude;
                    show_prediction_preview(prediction.residual, ui, Some(support), initial_amplitude);
                    for line in plane_contribution_lines(support, initial_amplitude, prediction.contributions)
                    {
                        ui.small(line);
                    }
                }
                for (i, (prediction, initial)) in predictions
                    .into_iter()
                    .zip(self.calibration.measurements.initial)
                    .enumerate()
                {
                    show_predicted_relative_reduction(ui, Some(i + 1), &initial, prediction.residual);
                }
                let transfer = ui
                    .button(TRANSFER_PREVIEW_LABEL)
                    .on_hover_text("Заменить грузы черновика списками из прогноза")
                    .clicked();
                for (i, ((prediction, initial), ideal)) in predictions
                    .into_iter()
                    .zip(self.calibration.measurements.initial)
                    .zip(ideal)
                    .enumerate()
                {
                    show_ideal_prediction_comparison(
                        ui,
                        Some(i + 1),
                        initial.vector.amplitude,
                        prediction.residual.vector,
                        ideal,
                    );
                }
                transfer.then_some((installed, predictions))
            }
            Err(error) => {
                ui.colored_label(ui.visuals().error_fg_color, format!("{error:#}"));
                None
            }
        }
    }

    fn show_single_plane_comparison(&self, ui: &mut egui::Ui) {
        let calibration = &self.calibration;
        let initial = calibration.measurements.initial.map(|run| run.vector);
        let influence = calibration.balance.influence;
        let single = match influence.single_plane_corrections(initial) {
            Ok(corrections) => corrections,
            Err(error) => {
                ui.colored_label(ui.visuals().error_fg_color, error.to_string());
                return;
            }
        };
        let load_title = |plane: usize| {
            let correction = single[plane];
            if correction.mass_g.as_f64() == 0.0 {
                format!("Только плоскость {} · без груза", plane + 1)
            } else {
                format!("Только плоскость {} · {correction}°", plane + 1)
            }
        };
        for (title, corrections) in [
            ("Обе плоскости".into(), calibration.balance.correction.map(Some)),
            (load_title(0), [Some(single[0]), None]),
            (load_title(1), [None, Some(single[1])]),
        ] {
            ui.strong(title);
            let installed = corrections.map(|correction| {
                correction
                    .filter(|correction| correction.mass_g.as_f64() > 0.0)
                    .map(|correction| TrialWeight::new(correction.mass_g, correction.angle_rad))
            });
            match influence.predict_residual(initial, installed) {
                Ok(prediction) => {
                    for (i, (vector, initial)) in prediction.into_iter().zip(initial).enumerate() {
                        let residual = residual_vector_text(vector, initial.amplitude);
                        ui.label(format!("Опора {} · {residual}", i + 1));
                    }
                }
                Err(error) => {
                    ui.colored_label(ui.visuals().error_fg_color, error.to_string());
                }
            }
        }
    }
}

trait ShowControlResult {
    fn vectors(&self, support: usize) -> ControlVectors<'_>;
    fn show_residuals(&self, ui: &mut egui::Ui, initial: [RunMeasurement; 2]);
    fn show_trim(&self, ui: &mut egui::Ui);
}

impl ShowControlResult for ControlResult {
    fn vectors(&self, support: usize) -> ControlVectors<'_> {
        ControlVectors {
            measured: &self.measured.runs[support],
            expected: self.expected.map(|predictions| predictions[support].residual),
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
            let support = i + 1;
            show_residual_comparison(ui, Some(support), &initial, &run, expected.map(|p| p.residual));
            if let Some(prediction) = expected {
                for line in prediction_detail_lines(support, initial.vector.amplitude, prediction) {
                    ui.small(line);
                }
            }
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
