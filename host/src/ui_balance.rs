use std::fmt::Write as _;
use std::ops::RangeInclusive;
use std::path::{
    Path,
    PathBuf,
};
use std::sync::Mutex;

use anyhow::Context as _;
use eframe::egui;
use vibro_analysis::balance::influence::InfluenceCoefficient;
use vibro_receiver::balancing::report::{
    LOAD_ANGLE_CONVENTION,
    OnePlaneControlResult as ControlResult,
    PREDICTION_HINT,
    one_plane_prediction_spread_line,
    one_plane_text,
    residual_vector_text,
    trial_response_text,
};
use vibro_receiver::balancing::session::{
    Installed,
    Load,
    Mode,
    MountingSetup,
    OnePlaneCalibration,
    OnePlaneSession,
    OnePlaneSetup,
    RunRef,
    SessionFile,
    SessionName,
    check_distinct,
    overlapping_run_windows,
};
use vibro_receiver::balancing::uncertainty::{
    IqVectorDifference,
    RunIqIntervals,
};
use vibro_receiver::balancing::{
    MAX_BALANCE_RPM_CHANGE,
    OnePlaneResidualPrediction,
    measure_run,
    measure_run_pair,
    relative_rpm_change,
};
use vibro_receiver::order_tracking::Channel;
use vibro_receiver::recording_file::{
    Recording,
    Selection,
};
use vibro_receiver::run_estimate::{
    RunLimits,
    RunMeasurement,
    SteadyWindow,
    find_steady_windows,
};
use vibro_types::{
    Rpm,
    SampleCount,
};

use self::controls::{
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
use self::sessions::{
    Action,
    Picker,
};
use crate::recording::Shared;
use crate::strip::RunPreview;
use crate::ui_polar::{
    ControlVectors,
    draw_balance_polar,
};

mod controls;
mod sessions;
mod two_planes;

const COPY_RESULT_LABEL: &str = "Копировать результат";
const EXPORT_RESULT_LABEL: &str = "Выгрузить в TXT";
const COPY_HISTORY_LOADS_LABEL: &str = "Подставить грузы выбранного пуска";

pub(crate) struct ChartRun {
    pub filename:        String,
    pub preview:         RunPreview,
    pub sample_interval: Option<RangeInclusive<u64>>,
}

impl ChartRun {
    fn new(assigned: &RunRef, channel: Channel) -> Self {
        Self {
            filename:        assigned.filename.clone(),
            preview:         RunPreview {
                window: assigned.window.clone(),
                channel,
            },
            sample_interval: None,
        }
    }
}

pub(crate) enum RunAction {
    OpenOnChart(ChartRun),
    ApplyWindow(Selection),
    SearchFailed(String),
}

trait PanelRun {
    fn recording(&self, dir: &Path, shared: &Mutex<Shared>) -> anyhow::Result<Recording>;
    fn measure(&self, dir: &Path, shared: &Mutex<Shared>, channel: Channel)
    -> anyhow::Result<RunMeasurement>;
    fn measure_pair(&self, dir: &Path, shared: &Mutex<Shared>) -> anyhow::Result<[RunMeasurement; 2]>;
    fn match_initial_rpm(&self, source: &RunSource<'_>, reference: Rpm) -> anyhow::Result<RpmMatches>;
    fn chart_links(&self, ui: &mut egui::Ui, channels: RunChannels, run_action: &mut Option<RunAction>);
}

impl PanelRun for RunRef {
    fn measure(
        &self,
        dir: &Path,
        shared: &Mutex<Shared>,
        channel: Channel,
    ) -> anyhow::Result<RunMeasurement> {
        let rec = self.recording(dir, shared)?;
        self.measurement_context(measure_run(&rec, &self.window, channel))
    }

    fn measure_pair(&self, dir: &Path, shared: &Mutex<Shared>) -> anyhow::Result<[RunMeasurement; 2]> {
        let rec = self.recording(dir, shared)?;
        self.measurement_context(measure_run_pair(&rec, &self.window))
    }

    fn match_initial_rpm(&self, source: &RunSource<'_>, reference: Rpm) -> anyhow::Result<RpmMatches> {
        let rec = self.recording(source.dir, source.shared)?;
        let windows = find_steady_windows(&rec, RunLimits::default().with_reference_rpm(reference))
            .with_context(|| format!("запись {}", self.filename))?;
        Ok(RpmMatches {
            filename: self.filename.clone(),
            reference,
            windows,
        })
    }

    fn recording(&self, dir: &Path, shared: &Mutex<Shared>) -> anyhow::Result<Recording> {
        self.check_file(dir)?;
        // Снять копию под мьютексом. PLL и IQ не должны удерживать очередь приёма TCP.
        shared
            .lock()
            .unwrap()
            .recordings
            .iter()
            .find(|rec| rec.filename == self.filename)
            .cloned()
            .with_context(|| format!("запись {} не загружена в приёмник", self.filename))
    }

    fn chart_links(&self, ui: &mut egui::Ui, channels: RunChannels, run_action: &mut Option<RunAction>) {
        let links: &[_] = match channels {
            RunChannels::Single(channel) => &[("На графике", channel)],
            RunChannels::Pair => {
                &[
                    ("На графике · ch0", Channel::Ch0),
                    ("На графике · ch1", Channel::Ch1),
                ]
            }
        };
        for &(label, channel) in links {
            if ui.link(label).clicked() {
                *run_action = Some(RunAction::OpenOnChart(ChartRun::new(self, channel)));
            }
        }
    }
}

#[derive(Clone, Copy, PartialEq)]
enum RunChannels {
    Single(Channel),
    Pair,
}

impl RunChannels {
    fn as_slice(&self) -> &[Channel] {
        match self {
            Self::Single(channel) => std::slice::from_ref(channel),
            Self::Pair => &[Channel::Ch0, Channel::Ch1],
        }
    }
}

enum RunVectors {
    Single(RunMeasurement),
    Pair([RunMeasurement; 2]),
}

#[derive(Default)]
struct RunSlot {
    assigned:    Option<RunRef>,
    // Переиспользуем результат между кадрами, пока назначение и каналы те же.
    checked:     Option<(RunChannels, anyhow::Result<RunVectors>)>,
    rpm_matches: Option<RpmMatches>,
}

impl RunSlot {
    fn assign(&mut self, run: Option<RunRef>) -> bool {
        self.rpm_matches = None;
        self.set_assignment(run)
    }

    fn set_assignment(&mut self, run: Option<RunRef>) -> bool {
        let changed = self.assigned != run;
        self.assigned = run;
        self.checked = None;
        changed
    }

    fn rpm(&self) -> Option<Rpm> {
        match &self.checked.as_ref()?.1 {
            Ok(RunVectors::Single(run) | RunVectors::Pair([run, _])) => Some(run.rpm),
            Err(_) => None,
        }
    }

    fn measurement(&self, channel: Channel) -> Option<&RunMeasurement> {
        match self.checked.as_ref()? {
            (RunChannels::Single(cached), Ok(RunVectors::Single(run))) if *cached == channel => Some(run),
            (RunChannels::Pair, Ok(RunVectors::Pair([first, second]))) => {
                Some(match channel {
                    Channel::Ch0 => first,
                    Channel::Ch1 => second,
                })
            }
            _ => None,
        }
    }

    fn show_check(
        &mut self,
        ui: &mut egui::Ui,
        role: &str,
        channels: RunChannels,
        rows: &mut RunRows<'_>,
        reference_rpm: Option<Rpm>,
    ) {
        let Some(assigned) = &self.assigned else { return };
        if self
            .checked
            .as_ref()
            .is_none_or(|(cached, _)| *cached != channels)
        {
            let source = &rows.source;
            let result = match channels {
                RunChannels::Single(channel) => {
                    assigned
                        .measure(source.dir, source.shared, channel)
                        .map(RunVectors::Single)
                }
                RunChannels::Pair => {
                    assigned
                        .measure_pair(source.dir, source.shared)
                        .map(RunVectors::Pair)
                }
            };
            self.checked = Some((channels, result));
        }
        match &self.checked.as_ref().unwrap().1 {
            Ok(RunVectors::Single(run)) => {
                let RunChannels::Single(channel) = channels else {
                    unreachable!("для пуска рассчитан один канал");
                };
                ui.horizontal_wrapped(|ui| {
                    show_run(ui, "Готов", run);
                    show_run_window(ui, run, assigned, channel, rows.run_action);
                });
                show_saturation_warning(ui, role, assigned, channel, run);
                show_iq_warning(ui, role, run);
                show_rpm_warning(ui, role, reference_rpm, run);
            }
            Ok(RunVectors::Pair([first, second])) => {
                let first_label = "Опора 1 · ch0";
                let second_label = "Опора 2 · ch1";
                ui.horizontal_wrapped(|ui| show_run(ui, first_label, first));
                show_saturation_warning(ui, "Опора 1", assigned, Channel::Ch0, first);
                show_iq_warning(ui, first_label, first);
                ui.horizontal_wrapped(|ui| {
                    show_run(ui, second_label, second);
                    show_run_window(ui, second, assigned, Channel::Ch1, rows.run_action);
                });
                show_saturation_warning(ui, "Опора 2", assigned, Channel::Ch1, second);
                show_iq_warning(ui, second_label, second);
                // Оба канала одной записи используют один набор оборотов PLL.
                show_rpm_warning(ui, &format!("{role} · опоры 1 и 2"), reference_rpm, first);
            }
            Err(error) => {
                let message = egui::RichText::new(format!("Пуск отклонён · {error:#}"))
                    .color(ui.visuals().error_fg_color);
                ui.add(egui::Label::new(message).wrap());
            }
        }
    }
}

fn show_run_window(
    ui: &mut egui::Ui,
    run: &RunMeasurement,
    assigned: &RunRef,
    channel: Channel,
    run_action: &mut Option<RunAction>,
) {
    if let Some(intervals) = run.sample_intervals()
        && ui
            .link(egui::RichText::new(format!("{intervals:#}")).small())
            .on_hover_text(format!(
                "Показать максимальный интервал на графике · {intervals}\n{}",
                intervals.shortest_interval()
            ))
            .clicked()
    {
        *run_action = Some(RunAction::OpenOnChart(ChartRun {
            sample_interval: Some(intervals.longest_interval()),
            ..ChartRun::new(assigned, channel)
        }));
    }
    ui.small(run.capture_report());
    ui.small(run.evaluated_window_report());
    ui.small(run.partial_edges.to_string());
}

struct RunSource<'a> {
    dir:    &'a Path,
    shared: &'a Mutex<Shared>,
}

#[derive(Default)]
struct LoadFields {
    mass:  String,
    angle: String,
}

impl From<&Load> for LoadFields {
    fn from(load: &Load) -> Self {
        Self {
            mass:  load.mass_g.as_f64().to_string(),
            angle: load.angle_deg.as_f64().to_string(),
        }
    }
}

struct ResidualPreview {
    open:     bool,
    load:     Option<LoadFields>,
    mounting: MountingSetup,
}

impl Default for ResidualPreview {
    fn default() -> Self {
        Self {
            open:     false,
            load:     Some(LoadFields::default()),
            mounting: MountingSetup::default(),
        }
    }
}

struct Report {
    setup:       OnePlaneSetup,
    calibration: OnePlaneCalibration,
    control:     Option<DraftControl<ControlResult, 1>>,
}

impl Report {
    fn calibrate(
        setup: &OnePlaneSetup,
        source: &RunSource<'_>,
        saved: Option<InfluenceCoefficient>,
    ) -> anyhow::Result<Self> {
        let calibration = setup.calibrate(saved, |run| {
            // Запись в памяти могла остаться от файла, который заменили под тем же именем.
            if saved.is_some() {
                run.measure_parquet(source.dir, setup.channel)
            } else {
                run.measure(source.dir, source.shared, setup.channel)
            }
        })?;
        Ok(Self {
            setup: setup.clone(),
            calibration,
            control: None,
        })
    }
}

pub(crate) struct BalancePanel {
    pub(crate) open: bool,
    dir:             PathBuf,
    initial:         RunSlot,
    with_trial:      RunSlot,
    control:         RunSlot,
    installed:       InstalledFields<1>,
    preview:         ResidualPreview,
    history:         History<RunRef, Installed<1>, ControlResult>,
    channel:         Channel,
    mass:            String,
    angle:           String,
    influence:       Option<InfluenceCoefficient>,
    report:          Option<Report>,
    sessions:        Picker,
    status:          Option<Result<String, String>>,
    show_two_planes: bool,
    two_planes:      two_planes::Panel,
}

impl BalancePanel {
    pub(crate) fn new(dir: PathBuf) -> Self {
        Self {
            open: false,
            dir,
            initial: RunSlot::default(),
            with_trial: RunSlot::default(),
            control: RunSlot::default(),
            installed: InstalledFields::default(),
            preview: ResidualPreview::default(),
            history: History::default(),
            channel: Channel::Ch0,
            mass: String::new(),
            angle: String::new(),
            influence: None,
            report: None,
            sessions: Picker::default(),
            status: None,
            show_two_planes: false,
            two_planes: two_planes::Panel::default(),
        }
    }

    fn setup(&self) -> anyhow::Result<OnePlaneSetup> {
        let initial = self
            .initial
            .assigned
            .clone()
            .context("Назначьте начальный пуск")?;
        let with_trial = self
            .with_trial
            .assigned
            .clone()
            .context("Назначьте пробный пуск")?;
        Ok(OnePlaneSetup {
            initial,
            with_trial,
            control: None,
            channel: self.channel,
            trial: Load::parse(&self.mass, &self.angle)?,
        })
    }

    fn calculate(&mut self, shared: &Mutex<Shared>, installed: Option<Installed<1>>) -> anyhow::Result<()> {
        let mut setup = self.setup()?;
        setup.control = self.control.assigned.clone();
        check_distinct(setup.runs().chain(self.history.runs()))?;
        let source = RunSource {
            dir: &self.dir,
            shared,
        };
        let mut report =
            Report::calibrate(&setup, &source, self.influence).inspect_err(|_| self.report = None)?;
        report.measure_draft(&source, installed)?;
        self.influence = Some(report.calibration.balance.influence);
        self.report = Some(report);
        Ok(())
    }

    fn add_control(&mut self, shared: &Mutex<Shared>) -> anyhow::Result<()> {
        let installed = self.installed.parse()?;
        let run = self
            .control
            .assigned
            .clone()
            .context("Назначьте контрольный пуск")?;
        self.calculate(shared, Some(installed))?;
        let DraftControl { result, installed } = self.report.as_mut().unwrap().control.take().unwrap();
        self.history.push(
            run,
            installed.expect("грузы проверены для сохранения пуска"),
            result,
        );
        self.control = RunSlot::default();
        self.installed = InstalledFields::default();
        Ok(())
    }

    fn save(&self, name: &SessionName) -> anyhow::Result<()> {
        let report = self.report.as_ref().context("Сначала рассчитайте коррекцию")?;
        let mut setup = self.setup()?;
        // Старое поле сохраняет рассчитанный черновик для сеансов без истории.
        if self.history.is_empty() && report.control.is_some() {
            setup.control = self.control.assigned.clone();
        }
        for run in setup.runs().chain(self.history.runs()) {
            run.check_file(&self.dir)?;
        }
        let session = OnePlaneSession {
            setup,
            influence: report.calibration.balance.influence.components(),
            history: self.history.snapshot(),
            mounting: self.preview.mounting.clone(),
        };
        self.sessions.write(&self.dir, Mode::OnePlane, name, &session)
    }

    fn load(&mut self, file: &SessionFile, shared: &Mutex<Shared>) -> anyhow::Result<()> {
        let OnePlaneSession {
            setup,
            influence,
            history,
            mounting,
        } = file.read(&self.dir, Mode::OnePlane)?;
        let influence = InfluenceCoefficient::from_components(influence)?;
        let runs = || setup.runs().chain(history.runs());
        for run in runs() {
            run.check_file(&self.dir)?;
        }
        check_distinct(runs())?;
        let source = RunSource {
            dir: &self.dir,
            shared,
        };
        let mut calibration = Report::calibrate(&setup, &source, Some(influence))?;
        let report = if history.is_empty() {
            None
        } else {
            calibration.measure_draft(&source, None)?;
            Some(calibration)
        };
        let history = History::restore(history, |run, installed| {
            report
                .as_ref()
                .expect("для истории рассчитана калибровка")
                .measure_control(run, setup.channel, &source, Some(installed))
        })?;
        self.initial.assign(Some(setup.initial));
        self.with_trial.assign(Some(setup.with_trial));
        self.control.assign(setup.control);
        self.installed = InstalledFields::default();
        self.preview = ResidualPreview {
            mounting,
            ..ResidualPreview::default()
        };
        self.history = history;
        self.channel = setup.channel;
        self.mass = setup.trial.mass_g.as_f64().to_string();
        self.angle = setup.trial.angle_deg.as_f64().to_string();
        self.influence = Some(influence);
        self.report = report;
        Ok(())
    }

    pub(crate) fn show(
        &mut self,
        ctx: &egui::Context,
        shared: &Mutex<Shared>,
        viewed: Option<usize>,
        selection: Option<&Selection>,
    ) -> Option<RunAction> {
        if !self.open {
            return None;
        }
        let current = viewed.and_then(|idx| {
            let shared = shared.lock().unwrap();
            RunRef::capture(shared.recordings.get(idx)?, selection)
        });
        let mut open = self.open;
        let mut run_action = None;
        egui::Window::new("Балансировка ротора")
            .id(egui::Id::unique("balance_panel"))
            .open(&mut open)
            .default_width(940.0)
            .default_height(810.0)
            .vscroll(true)
            .show(ctx, |ui| self.ui(ui, current.as_ref(), shared, &mut run_action));
        self.open = open;
        run_action
    }

    pub(crate) fn set_run_action_error(&mut self, message: Option<String>) {
        let status = message.map(Err);
        if self.show_two_planes {
            self.two_planes.status = status;
        } else {
            self.status = status;
        }
    }

    fn ui(
        &mut self,
        ui: &mut egui::Ui,
        current: Option<&RunRef>,
        shared: &Mutex<Shared>,
        run_action: &mut Option<RunAction>,
    ) {
        ui.horizontal(|ui| {
            ui.selectable_value(&mut self.show_two_planes, false, "Одна плоскость");
            ui.selectable_value(&mut self.show_two_planes, true, "Две плоскости");
        });
        ui.label("Выберите запись. Участок на графике выделяется перетаскиванием с Shift. Без выделения используется вся запись.");
        if let Some(run) = current {
            ui.label(format!("Выбрана {}", run.label()));
        }
        if self.show_two_planes {
            self.two_planes.ui(ui, current, &self.dir, shared, run_action);
            return;
        }
        let editable = self.history.is_empty();
        let mut rows = RunRows {
            current,
            source: RunSource {
                dir: &self.dir,
                shared,
            },
            editable,
            run_action,
        };
        let mut calibration_changed = ui
            .add_enabled_ui(editable, |ui| {
                let mut changed = false;
                ui.horizontal(|ui| {
                    ui.label("Канал всех пусков");
                    changed |= ui.radio_value(&mut self.channel, Channel::Ch0, "ch0").changed();
                    changed |= ui.radio_value(&mut self.channel, Channel::Ch1, "ch1").changed();
                });
                changed
            })
            .inner;
        let channels = RunChannels::Single(self.channel);
        calibration_changed |= run_row(ui, "Начальный", &mut self.initial, channels, &mut rows, None);
        calibration_changed |= run_row(
            ui,
            "Пробный",
            &mut self.with_trial,
            channels,
            &mut rows,
            self.initial.rpm(),
        );
        show_trial_response(
            ui,
            "Пробный",
            self.initial.measurement(self.channel),
            self.with_trial.measurement(self.channel),
        );
        calibration_changed |= ui
            .add_enabled_ui(editable, |ui| {
                trial_fields(ui, "Пробный груз", &mut self.mass, &mut self.angle)
            })
            .inner;
        rows.editable = true;
        let had_control = self.control.assigned.is_some();
        if run_row(
            ui,
            "Контрольный",
            &mut self.control,
            channels,
            &mut rows,
            self.initial.rpm(),
        ) {
            if had_control {
                self.installed = InstalledFields::default();
            }
            if let Some(report) = &mut self.report {
                report.control = None;
            }
            self.status = None;
        }
        let control = self.control.assigned.as_ref().or_else(|| {
            self.history.selected().map(|(entry, _)| &entry.runs)
        });
        let assignments = [
            ("Начальный", self.initial.assigned.as_ref()),
            ("Пробный", self.with_trial.assigned.as_ref()),
            ("Контрольный", control),
        ];
        show_run_overlaps(ui, assignments.into_iter().filter_map(|(role, run)| {
            Some((role, run?, self.channel))
        }));
        ui.label(format!("{LOAD_ANGLE_CONVENTION} Сохраняйте радиус установки."));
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
                        .calculate(shared, installed)
                        .err()
                        .map(|e| Err(format!("{e:#}")));
                }
                self.sessions
                    .ui(ui, &self.dir, Mode::OnePlane, self.report.is_some())
            })
            .inner;
        if let Some(action) = action {
            let result = match &action {
                Action::Save(name) => self.save(name),
                Action::Open(file) => self.load(file, shared),
            };
            self.status = Some(self.sessions.finish(Mode::OnePlane, action, result));
        }
        if !self.history.is_empty() && new_session(ui) {
            let mut fresh = Self::new(self.dir.clone());
            fresh.open = self.open;
            fresh.two_planes = std::mem::take(&mut self.two_planes);
            *self = fresh;
            return;
        }
        if self.control.assigned.is_some() {
            let mut copied_loads = false;
            if let Some((entry, _)) = self.history.selected()
                && ui.small_button(COPY_HISTORY_LOADS_LABEL).clicked()
            {
                self.installed.fill(&entry.installed);
                copied_loads = true;
            }
            let action = self.installed.ui(ui);
            if (copied_loads || action.changed())
                && let Some(control) = self.report.as_mut().and_then(|r| r.control.as_mut())
            {
                control.result.expected = None;
                control.installed = None;
            }
            if action.clicked() {
                self.status = self.add_control(shared).err().map(|e| Err(format!("{e:#}")));
            }
        }
        show_status(ui, &self.status);
        if let Some(report) = &mut self.report {
            let channel = report.setup.channel;
            let mut primary_copy_visible = false;
            if report.show(
                ui,
                &self.history,
                &mut self.preview,
                &mut self.installed,
                |ui, report| {
                    let actions = self.sessions.result_buttons(ui, &self.dir, Mode::OnePlane, || {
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
                |ui, run, control| {
                    ui.horizontal_wrapped(|ui| {
                        ui.label(run.label());
                        run.chart_links(ui, RunChannels::Single(channel), run_action);
                    });
                    control.show_residual(ui, &report.calibration.initial);
                    show_saturation_warning(ui, "Контрольный пуск", run, channel, &control.run);
                    show_iq_warning(ui, "Контрольный пуск", &control.run);
                    show_rpm_warning(
                        ui,
                        "Контрольный пуск",
                        Some(report.calibration.initial.rpm),
                        &control.run,
                    );
                },
                |ui, control| {
                    if !primary_copy_visible {
                        copy_selected = ui.button(COPY_RESULT_LABEL).clicked();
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

fn trial_fields(ui: &mut egui::Ui, label: &str, mass: &mut String, angle: &mut String) -> bool {
    ui.horizontal(|ui| {
        ui.label(label);
        let mass_changed = ui
            .add(
                egui::TextEdit::singleline(mass)
                    .desired_width(65.0)
                    .hint_text("Масса"),
            )
            .changed();
        ui.label("г");
        let angle_changed = ui
            .add(
                egui::TextEdit::singleline(angle)
                    .desired_width(65.0)
                    .hint_text("Угол"),
            )
            .changed();
        ui.label("°");
        mass_changed || angle_changed
    })
    .inner
}

fn show_status(ui: &mut egui::Ui, status: &Option<Result<String, String>>) {
    match status {
        Some(Ok(message)) => {
            ui.label(message);
        }
        Some(Err(error)) => {
            ui.colored_label(ui.visuals().error_fg_color, error);
        }
        None => {}
    }
}

struct RunRows<'a> {
    current:    Option<&'a RunRef>,
    source:     RunSource<'a>,
    editable:   bool,
    run_action: &'a mut Option<RunAction>,
}

struct RpmMatches {
    filename:  String,
    reference: Rpm,
    windows:   Vec<SteadyWindow>,
}

impl RpmMatches {
    fn choose(
        &self,
        ui: &mut egui::Ui,
        channels: RunChannels,
        selected: Option<&Selection>,
    ) -> Option<Selection> {
        let channels: &[_] = match channels {
            RunChannels::Single(Channel::Ch0) => &[("ch0", Channel::Ch0)],
            RunChannels::Single(Channel::Ch1) => &[("ch1", Channel::Ch1)],
            RunChannels::Pair => &[("ch0", Channel::Ch0), ("ch1", Channel::Ch1)],
        };
        let mut chosen = None;
        for window in &self.windows {
            // Оба канала окна используют одни и те же обороты.
            let speed = window.measurement(Channel::Ch0);
            let change = relative_rpm_change(self.reference, speed.rpm) * 100.0;
            let mut label = format!(
                "{:.3}–{:.3} с · от начальных оборотов {change:+.2} %",
                window.bounds.t_from, window.bounds.t_to
            );
            if let Some(warning) = speed.rpm_range_warning(self.reference) {
                write!(label, "\n{warning}").unwrap();
            }
            for &(channel_label, channel) in channels {
                let run = window.measurement(channel);
                write!(
                    label,
                    "\n{channel_label} · {run} · разброс IQ {:.2} LSB · {}",
                    run.iq_std,
                    run.saturated_revolutions_report(),
                )
                .unwrap();
                if let Some(warning) = run.saturation_warning() {
                    write!(label, " · {warning}").unwrap();
                }
            }
            if ui
                .selectable_label(selected == Some(&window.bounds), label)
                .on_hover_text("Назначить это окно пуску и выделить его на графике. LSB при PGA 1.")
                .clicked()
            {
                chosen = Some(window.bounds.clone());
            }
        }
        chosen
    }
}

fn run_row(
    ui: &mut egui::Ui,
    role: &str,
    slot: &mut RunSlot,
    channels: RunChannels,
    rows: &mut RunRows<'_>,
    reference_rpm: Option<Rpm>,
) -> bool {
    let target = reference_rpm.zip(rows.current).filter(|_| rows.editable);
    if slot.rpm_matches.as_ref().is_some_and(|search| {
        !target.is_some_and(|(rpm, run)| rpm == search.reference && run.filename == search.filename)
    }) {
        slot.rpm_matches = None;
    }

    let mut chosen = None;
    let mut changed = ui
        .horizontal_wrapped(|ui| {
            ui.strong(role);
            ui.label(
                slot.assigned
                    .as_ref()
                    .map_or_else(|| "Выберите запись".into(), RunRef::label),
            );
            let assign = ui
                .add_enabled(
                    rows.editable && rows.current.is_some(),
                    egui::Button::new("Назначить"),
                )
                .on_hover_text("Назначить текущую запись с выделением на графике");
            let mut matched = None;
            if let Some(target) = target {
                ui.menu_button("⋯", |ui| {
                    if ui.button("Подобрать по оборотам").clicked() {
                        matched = Some(target);
                        ui.close();
                    }
                })
                .response
                .on_hover_text("Подбор окна в текущей записи по оборотам начального пуска");
            }
            let clear = ui.add_enabled(
                rows.editable && slot.assigned.is_some(),
                egui::Button::new("Снять"),
            );
            if let Some(run) = &slot.assigned {
                run.chart_links(ui, channels, rows.run_action);
            }
            if assign.clicked() {
                slot.assign(rows.current.cloned())
            } else if let Some((reference, current)) = matched {
                slot.rpm_matches = None;
                match current.match_initial_rpm(&rows.source, reference) {
                    Ok(search) => {
                        let best =
                            SteadyWindow::best_rpm_match(&search.windows, reference, channels.as_slice())
                                .expect("поиск вернул хотя бы одно окно");
                        chosen = Some(best.bounds.clone());
                        slot.rpm_matches = Some(search);
                    }
                    Err(error) => {
                        *rows.run_action = Some(RunAction::SearchFailed(format!(
                            "{role} · Поиск окна · {error:#}"
                        )));
                    }
                }
                false
            } else if clear.clicked() {
                slot.assign(None)
            } else {
                false
            }
        })
        .inner;
    if let Some(search) = &slot.rpm_matches {
        let selected = chosen.as_ref().or_else(|| {
            slot.assigned
                .as_ref()
                .filter(|run| run.filename == search.filename)
                .map(|run| &run.window)
        });
        if let Some(window) = ui
            .indent(("rpm_matches", role), |ui| search.choose(ui, channels, selected))
            .inner
            .or(chosen)
        {
            *rows.run_action = Some(RunAction::ApplyWindow(window.clone()));
            changed |= slot.set_assignment(Some(RunRef {
                filename: search.filename.clone(),
                window,
            }));
        }
    }
    slot.show_check(ui, role, channels, rows, reference_rpm);
    changed
}

fn show_run(ui: &mut egui::Ui, label: &str, run: &RunMeasurement) {
    let intervals = RunIqIntervals::from_measurement(run);
    let speed = run.speed();
    ui.label(format!(
        "{label} · 1× {:.2} LSB · {intervals:#} · {speed:#}",
        run.vector.amplitude
    ))
    .on_hover_text(format!("{intervals}\nРазброс по оборотам · {run}"));
    let saturation = run.saturated_revolutions_report();
    ui.small(format!("Запас ADS1256 · {} LSB АЦП", run.adc_headroom.remaining_lsb()))
        .on_hover_text(format!("{}\n{saturation}", run.adc_headroom));
    if run.saturated_samples != SampleCount::ZERO {
        ui.small(saturation);
    }
}

fn show_run_overlaps<'a>(
    ui: &mut egui::Ui,
    assignments: impl IntoIterator<Item = (&'a str, &'a RunRef, Channel)>,
) {
    for warning in overlapping_run_windows(assignments) {
        ui.colored_label(ui.visuals().warn_fg_color, warning);
    }
}

fn show_iq_warning(ui: &mut egui::Ui, label: &str, run: &RunMeasurement) {
    if let Some(warning) = run.iq_warning() {
        ui.colored_label(ui.visuals().warn_fg_color, format!("{label} · {warning}"));
    }
}

fn show_saturation_warning(
    ui: &mut egui::Ui,
    label: &str,
    assigned: &RunRef,
    channel: Channel,
    run: &RunMeasurement,
) {
    if let Some(warning) = run.saturation_warning() {
        ui.colored_label(
            ui.visuals().warn_fg_color,
            format!("{label} · {} · {warning}", assigned.source_label(channel)),
        );
    }
}

fn show_trial_response(
    ui: &mut egui::Ui,
    role: &str,
    initial: Option<&RunMeasurement>,
    with_trial: Option<&RunMeasurement>,
) {
    let (Some(initial), Some(with_trial)) = (initial, with_trial) else {
        return;
    };
    let response = IqVectorDifference::between(initial, with_trial);
    let mut label = egui::RichText::new(trial_response_text(role, &response));
    if !response.is_distinguishable() {
        label = label.color(ui.visuals().warn_fg_color);
    }
    ui.label(label).on_hover_text(
        "Отклик различим, если модуль разности средних IQ-векторов больше суммы радиусов разброса двух пусков. LSB при PGA 1.",
    );
}

fn show_rpm_warning(ui: &mut egui::Ui, role: &str, reference: Option<Rpm>, run: &RunMeasurement) {
    let Some(reference) = reference else { return };
    let change = relative_rpm_change(reference, run.rpm);
    let warning = if change.abs() > MAX_BALANCE_RPM_CHANGE {
        format!(
            "{role} · обороты отличаются от начальных на {:+.1} % ({:.1} и {:.1} об/мин)",
            change * 100.0,
            run.rpm.as_f64(),
            reference.as_f64()
        )
    } else if let Some(warning) = run.rpm_range_warning(reference) {
        format!("{role} · {warning}")
    } else {
        return;
    };
    ui.colored_label(ui.visuals().warn_fg_color, warning);
}

impl Report {
    fn measure_draft(
        &mut self,
        source: &RunSource<'_>,
        installed: Option<Installed<1>>,
    ) -> anyhow::Result<()> {
        self.control = self
            .setup
            .control
            .as_ref()
            .map(|run| {
                let result = self
                    .measure_control(run, self.setup.channel, source, installed.as_ref())
                    .context("Контрольный пуск")?;
                Ok::<_, anyhow::Error>(DraftControl { result, installed })
            })
            .transpose()?;
        Ok(())
    }

    fn measure_control(
        &self,
        run: &RunRef,
        channel: Channel,
        source: &RunSource<'_>,
        installed: Option<&Installed<1>>,
    ) -> anyhow::Result<ControlResult> {
        let run = run.measure(source.dir, source.shared, channel)?;
        ControlResult::evaluate(&self.calibration, run, installed)
    }

    fn operator_text(
        &self,
        history: &History<RunRef, Installed<1>, ControlResult>,
        sessions: &Picker,
    ) -> String {
        let control = history.report_control(self.setup.control.as_ref().zip(self.control.as_ref()));
        let mut text = one_plane_text(
            &self.setup,
            &self.calibration,
            &sessions.calibration_source(Mode::OnePlane),
            control,
        );
        history.write_report(&mut text, [self.calibration.initial], |run| {
            [(run, self.setup.channel)]
        });
        text
    }

    fn show(
        &mut self,
        ui: &mut egui::Ui,
        history: &History<RunRef, Installed<1>, ControlResult>,
        preview: &mut ResidualPreview,
        fields: &mut InstalledFields<1>,
        result_buttons: impl FnOnce(&mut egui::Ui, &Self),
    ) -> bool {
        ui.separator();
        let selected = history.selected();
        let OnePlaneCalibration {
            initial,
            with_trial,
            balance,
            ..
        } = self.calibration;
        let ratio = if balance.trial_ratio.is_finite() {
            format!("{:.0} % начальной вибрации · ", balance.trial_ratio * 100.0)
        } else {
            String::new()
        };
        ui.label(format!(
            "Отклик пробного груза · {ratio}{}",
            balance.trial_quality
        ));
        ui.horizontal_wrapped(|ui| {
            ui.strong(format!("Корректирующий груз · {}°", balance.correction));
            result_buttons(ui, self);
            ui.toggle_value(&mut preview.open, "Прогноз остатка 1×");
        });
        ui.label(balance.uncertainty.to_string());
        ui.small("Снимите пробный груз и установите корректирующий перед контрольным пуском.");
        let transferred = if preview.open
            && let Some((installed, prediction)) = self.show_residual_preview(ui, preview)
        {
            fields.fill(&installed);
            if let Some(draft) = &mut self.control {
                draft.installed = Some(installed);
                draft.result.expected = Some(prediction);
            }
            true
        } else {
            false
        };
        let draft = self.control.as_ref().map(|draft| &draft.result);
        if let Some(control) = draft {
            ui.strong("Черновик контрольного пуска");
            control.show_residual(ui, &initial);
            control.show_trim(ui);
        }
        ui.collapsing("Векторы пусков 1×", |ui| {
            let calibration = [("Начальный", &initial), ("Пробный", &with_trial)];
            let controls = history.results().chain(draft).map(ControlResult::vectors);
            let control = selected
                .map(|(_, result)| result)
                .or(draft)
                .map(ControlResult::vectors);
            draw_balance_polar(ui, &calibration, control, None, controls);
        });
        history.show_amplitudes(ui, [initial]);
        transferred
    }

    fn show_residual_preview(
        &self,
        ui: &mut egui::Ui,
        preview: &mut ResidualPreview,
    ) -> Option<(Installed<1>, OnePlaneResidualPrediction)> {
        let OnePlaneCalibration {
            initial,
            with_trial,
            trial,
            balance,
        } = &self.calibration;
        show_mounting_setup(
            ui,
            &mut preview.mounting,
            "Привязать подстановку к позициям установки",
            "Привязать подстановку к шагу массы",
        );
        let recommended = recommended_load(balance.correction);
        if let Some(recommended) = recommended {
            match preview.mounting.place(recommended) {
                Ok(recommended) => {
                    if ui.button(PREFILL_PREVIEW_LABEL).clicked() {
                        preview.load = recommended.as_ref().map(LoadFields::from);
                    }
                }
                Err(error) => {
                    ui.add_enabled(false, egui::Button::new(PREFILL_PREVIEW_LABEL));
                    ui.colored_label(ui.visuals().error_fg_color, error.to_string());
                }
            }
        }
        if let Some(fields) = &mut preview.load {
            trial_fields(ui, "Доступный груз", &mut fields.mass, &mut fields.angle);
        } else if ui
            .horizontal_wrapped(|ui| {
                ui.label("Без груза (0 г)");
                ui.small_button("Указать груз").clicked()
            })
            .inner
        {
            preview.load = Some(LoadFields::default());
        }
        ui.small("При оборотах начального пуска и радиусе установки пробного груза.");
        let load = match &preview.load {
            Some(fields) if fields.mass.trim().is_empty() || fields.angle.trim().is_empty() => return None,
            Some(fields) => Load::parse(&fields.mass, &fields.angle).map(Some),
            None => Ok(None),
        };
        let predicted = load.and_then(|load| {
            let weight = load.map(Load::weight).transpose()?;
            let prediction = balance.predict_control(initial, with_trial, *trial, weight.as_slice())?;
            let ideal_weight = recommended.map(Load::weight).transpose()?;
            let ideal = balance.predict_control(initial, with_trial, *trial, ideal_weight.as_slice())?;
            Ok((load, prediction, ideal.residual.vector))
        });
        match predicted {
            Ok((load, prediction, ideal)) => {
                let vector = initial.vector;
                ui.label(format!(
                    "Начальный 1× · {}",
                    residual_vector_text(vector, vector.amplitude)
                ));
                show_prediction_preview(prediction.residual, ui, None, vector.amplitude);
                ui.label(one_plane_prediction_spread_line(prediction));
                show_predicted_relative_reduction(ui, None, initial, prediction.residual);
                let transfer = ui
                    .horizontal_wrapped(|ui| {
                        let transfer = ui
                            .button(TRANSFER_PREVIEW_LABEL)
                            .on_hover_text("Заменить грузы черновика по прогнозу")
                            .clicked();
                        show_ideal_prediction_comparison(
                            ui,
                            None,
                            vector.amplitude,
                            prediction.residual.vector,
                            ideal,
                        );
                        transfer
                    })
                    .inner;
                transfer.then(|| ([load.into_iter().collect()], prediction))
            }
            Err(error) => {
                ui.colored_label(ui.visuals().error_fg_color, error.to_string());
                None
            }
        }
    }
}

trait ShowControlResult {
    fn vectors(&self) -> ControlVectors<'_>;
    fn show_residual(&self, ui: &mut egui::Ui, initial: &RunMeasurement);
    fn show_trim(&self, ui: &mut egui::Ui);
}

impl ShowControlResult for ControlResult {
    fn vectors(&self) -> ControlVectors<'_> {
        ControlVectors {
            measured: &self.run,
            expected: self.expected.map(|prediction| prediction.residual),
        }
    }

    fn show_residual(&self, ui: &mut egui::Ui, initial: &RunMeasurement) {
        show_residual_comparison(
            ui,
            None,
            initial,
            &self.run,
            self.expected.map(|prediction| prediction.residual),
        );
        if let Some(prediction) = self.expected {
            ui.label(one_plane_prediction_spread_line(prediction));
        } else {
            ui.small(PREDICTION_HINT);
        }
    }

    fn show_trim(&self, ui: &mut egui::Ui) {
        ui.strong(format!("Докоррекция · {}°", self.trim));
        ui.label(self.uncertainty.to_string());
        ui.small("Добавьте этот груз к уже установленным грузам выбранного пуска.");
    }
}

#[cfg(test)]
#[path = "../tests/support/balancing_rig.rs"]
mod rig;

#[cfg(test)]
#[path = "../tests/support/one_plane_session_rig.rs"]
mod session_rig;

#[cfg(test)]
#[allow(dead_code)]
#[path = "../tests/support/capture_rig.rs"]
mod capture_rig;

#[cfg(test)]
#[path = "../tests/support/control_history_rig.rs"]
mod control_history_rig;

#[cfg(test)]
#[path = "../tests/support/steady_rig.rs"]
mod steady_rig;

#[cfg(test)]
use vibro_receiver::recording_file;

#[cfg(test)]
#[path = "../tests/support/two_plane_rig.rs"]
mod two_plane_rig;

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;
    use std::fs;
    use std::sync::Arc;

    use eframe::App as _;
    use vibro_analysis::balance::influence::{
        Correction,
        TrialQuality,
        TrialWeight,
    };
    use vibro_analysis::math::complex::VibroVector;
    use vibro_protocol::CaptureEpoch;
    use vibro_receiver::balancing::session::{
        Acquisition,
        ControlIndex,
        Entry,
        OnePlaneSession as Session,
        OnePlaneSetup as Setup,
        RunRefs,
        SavedHistory,
        TwoPlaneSession,
        TwoPlaneSetup,
    };
    use vibro_receiver::balancing::{
        ResidualPrediction,
        TwoPlaneMeasurements,
        report,
        whole_recording,
    };
    use vibro_receiver::recording_file::{
        ReceivedPeriod,
        RecordingCapture,
        SYSTIMER_HZ,
        load_recording,
        write_parquet,
    };
    use vibro_receiver::run_estimate::{
        RunLimits,
        RunRevolution,
        measure_recording,
        measure_recording_with_revolutions,
    };
    use vibro_types::{
        AngleDeg,
        MassGrams,
    };

    use super::capture_rig::{
        BASE,
        BOUNDARY,
        END,
        REV,
        legacy_recording,
        recording_with_gain_change,
        recording_with_gain_change_and_lost_mark,
        recording_with_run_sample_rate,
        recording_with_saturated_plateau,
        window_between,
    };
    use super::control_history_rig::{
        IQ_DISTANCE_PREFIX,
        IQ_RESPONSE_PREFIX,
        ONE_PLANE_PREDICTION_PHASE_ROWS,
        PHASE_ROWS,
        PREDICTION_SPREAD_PREFIX,
        TWO_PLANE_PHASE_ROWS,
        adjacent_control_interval,
        assert_one_plane_adjacent_iq_response,
        assert_one_plane_prediction_spread,
        assert_two_plane_adjacent_iq_response,
        assert_two_plane_prediction_phases,
        one_plane_history_spread_oracle,
        one_plane_iq_response_session,
        two_plane_iq_response_session,
        write_adjacent_control,
        write_one_plane_prediction_history,
        write_one_plane_prediction_spread_history,
        write_phase_history,
        write_relative_control_reduction,
        write_two_plane_phase_history,
        write_two_plane_prediction_history,
        write_two_plane_relative_control_reduction,
    };
    use super::rig::{
        Mass,
        Rig,
    };
    use super::two_plane_rig::{
        INSTALLED,
        TRIALS,
        TwoPlaneRig,
        iq_perturbation,
    };
    use super::*;
    use crate::VibroApp;

    const LEGACY_ONE_PLANE: &str = "balance-session.json";
    const LEGACY_TWO_PLANES: &str = "balance-2planes-session.json";

    struct Harness {
        app:           VibroApp,
        ctx:           egui::Context,
        frame:         eframe::Frame,
        screen_height: f32,
    }

    impl Harness {
        fn new(dir: &Path, shared: Arc<Mutex<Shared>>) -> Self {
            let mut app = VibroApp::from_shared(shared, Default::default(), Default::default(), dir.into());
            // Изменения фазы на графике не должны зеркалить балансировочный угол.
            app.velocity_sensor = true;
            let ctx = egui::Context::default();
            ctx.all_styles_mut(|style| style.animation_time = 0.0);
            Self {
                app,
                ctx,
                frame:         eframe::Frame::_new_kittest(),
                screen_height: 1000.0,
            }
        }

        fn frame(&mut self, events: Vec<egui::Event>) -> egui::FullOutput {
            let mut output = self.ctx.run_ui(
                egui::RawInput {
                    screen_rect: Some(egui::Rect::from_min_size(
                        egui::Pos2::ZERO,
                        egui::vec2(1200.0, self.screen_height),
                    )),
                    events,
                    ..Default::default()
                },
                |ui| self.app.ui(ui, &mut self.frame),
            );
            output.textures_delta.clear();
            output
        }

        fn click(&mut self, text: &str, occurrence: usize) -> egui::FullOutput {
            // Второй кадр размещает окно с уже известными размерами содержимого.
            self.frame(Vec::new());
            let output = self.frame(Vec::new());
            let pos = button_pos(&output, text, occurrence);
            self.click_at(pos)
        }

        fn click_at(&mut self, pos: egui::Pos2) -> egui::FullOutput {
            let mut pointer = |pressed| {
                self.frame(vec![
                    egui::Event::PointerMoved(pos),
                    egui::Event::PointerButton {
                        pos,
                        button: egui::PointerButton::Primary,
                        pressed,
                        modifiers: egui::Modifiers::NONE,
                    },
                ])
            };
            pointer(true);
            pointer(false)
        }

        fn copy_balance_result(&mut self) -> String {
            let output = self.click("Копировать результат", 0);
            let [egui::OutputCommand::CopyText(text)] = output.platform_output.commands.as_slice() else {
                panic!("ожидалась команда копирования текста");
            };
            text.clone()
        }

        fn name_session(&mut self, current: &str, name: &str) {
            self.fill(current, name);
        }

        fn fill(&mut self, field: &str, value: &str) {
            self.click(field, 0);
            self.frame(vec![
                egui::Event::Key {
                    key:          egui::Key::A,
                    physical_key: None,
                    pressed:      true,
                    repeat:       false,
                    modifiers:    egui::Modifiers::COMMAND,
                },
                egui::Event::Text(value.into()),
            ]);
        }

        fn open_session(&mut self, name: &str) {
            self.click("Открыть сеанс", 0);
            self.click(name, 0);
        }

        fn open_legacy(&mut self, filename: &str) {
            self.open_session(&format!("Прежний JSON ({filename})"));
        }

        fn view_run(&mut self, index: usize, selection: Option<Selection>) {
            self.app.view_recording = Some(index);
            self.app.chart.selection = selection;
        }

        fn scroll_down(&mut self, over: &str) -> egui::FullOutput {
            self.scroll(over, -400.0)
        }

        fn scroll(&mut self, over: &str, delta: f32) -> egui::FullOutput {
            let output = self.frame(Vec::new());
            let pos = button_pos(&output, over, 0);
            self.scroll_at(pos, delta)
        }

        fn scroll_at(&mut self, pos: egui::Pos2, delta: f32) -> egui::FullOutput {
            self.frame(vec![
                egui::Event::PointerMoved(pos),
                egui::Event::MouseWheel {
                    unit:      egui::MouseWheelUnit::Point,
                    delta:     egui::vec2(0.0, delta),
                    phase:     egui::TouchPhase::Move,
                    source:    egui::MouseWheelSource::Wheel,
                    modifiers: egui::Modifiers::NONE,
                },
            ]);
            for _ in 0..10 {
                self.frame(Vec::new());
            }
            self.frame(Vec::new())
        }

        fn scroll_to(&mut self, over: egui::Pos2, label: &str) -> egui::FullOutput {
            let mut output = self.frame(Vec::new());
            for _ in 0..12 {
                if text_shapes(&output).any(|shape| shape.galley.text().starts_with(label)) {
                    return output;
                }
                output = self.scroll_at(over, -180.0);
            }
            panic!("прокрутка не показала {label}");
        }
    }

    fn button_pos(output: &egui::FullOutput, text: &str, occurrence: usize) -> egui::Pos2 {
        text_shapes(output)
            .filter(|shape| shape.galley.job.text == text)
            .nth(occurrence)
            .unwrap_or_else(|| panic!("кнопка {text:?} отсутствует"))
            .visual_bounding_rect()
            .center()
    }

    fn text_shapes(output: &egui::FullOutput) -> impl Iterator<Item = &egui::epaint::TextShape> {
        output.shapes.iter().filter_map(|clipped| {
            match &clipped.shape {
                egui::Shape::Text(text) if clipped.clip_rect.intersects(text.visual_bounding_rect()) => {
                    Some(text)
                }
                _ => None,
            }
        })
    }

    fn operator_report_details(text: &str) -> &str {
        text.split(report::CONTROL_HISTORY_TITLE).next().unwrap()
    }

    fn assert_correction(correction: Correction, mass_g: f64, angle_deg: f64) {
        assert!((correction.mass_g.as_f64() - mass_g).abs() < 0.02, "{correction}");
        assert!(
            (correction.angle_deg().as_f64() - angle_deg).abs() < 0.5,
            "{correction}"
        );
    }

    fn assert_shown_amplitudes(output: &egui::FullOutput, prefix: &str, expected: &[f64]) {
        let actual = text_shapes(output)
            .filter_map(|shape| shape.galley.job.text.strip_prefix(prefix))
            .map(|text| text.split_whitespace().next().unwrap().parse::<f64>().unwrap())
            .collect::<Vec<_>>();
        assert_eq!(actual.len(), expected.len(), "{prefix} · {actual:?}");
        for (amplitude, expected) in actual.into_iter().zip(expected) {
            assert!((amplitude - expected).abs() < 0.1, "{prefix} · {amplitude}");
        }
    }

    fn assert_prediction_interval(output: &egui::FullOutput, prefix: &str, amplitude: f64, radius: f64) {
        let interval = text_shapes(output)
            .find_map(|shape| shape.galley.text().strip_prefix(prefix))
            .unwrap_or_else(|| panic!("нет поля {prefix}"));
        let (lower, upper) = interval
            .strip_suffix(" LSB при PGA 1")
            .unwrap()
            .split_once('–')
            .unwrap();
        let lower: f64 = lower.parse().unwrap();
        let upper: f64 = upper.parse().unwrap();
        if amplitude < radius {
            assert_eq!(lower, 0.0);
        } else {
            assert!((lower - (amplitude - radius)).abs() < 0.2, "{interval}");
        }
        assert!((upper - (amplitude + radius)).abs() < 0.2, "{interval}");
    }

    fn assert_prediction_phase(row: &str, phase: f64, amplitude: f64, radius: f64) {
        let (_, shown) = row.rsplit_once(" · фаза ").unwrap();
        if radius >= amplitude {
            assert_eq!(shown, "неопределённа");
            return;
        }

        let (center, width) = shown.split_once(" ±").unwrap();
        let degrees = |text: &str| text.strip_suffix('°').unwrap().parse::<f64>().unwrap();
        // Длина от центра координат до точки касания по теореме Пифагора.
        let tangent = (amplitude.powi(2) - radius.powi(2)).sqrt();
        let expected_width = radius.atan2(tangent).to_degrees();
        assert!((degrees(center) - phase).abs() < 0.1, "{row}");
        assert!((degrees(width) - expected_width).abs() < 0.2, "{row}");
    }

    #[test]
    fn prediction_phase_is_indeterminate_when_disk_touches_zero() {
        use vibro_receiver::balancing::uncertainty::disk_phase_half_width;

        assert!(disk_phase_half_width(20.0, 20.0).is_none());
        assert!(disk_phase_half_width(0.0, 0.0).is_none());
        assert_eq!(disk_phase_half_width(20.0, 0.0).unwrap().as_f64(), 0.0);
    }

    fn assert_residual_history<const N: usize>(
        ui: &Harness,
        output: &egui::FullOutput,
        expected: [[f64; N]; 3],
        selected: usize,
    ) {
        let text = |label: &str| {
            text_shapes(output)
                .find(|shape| shape.galley.job.text == label)
                .unwrap_or_else(|| panic!("не видно {label:?}"))
        };
        text("История остатка 1× · LSB при PGA 1");
        let headers = [
            "Начальный пуск",
            if selected == 1 {
                "Пуск 1 · выбран"
            } else {
                "Пуск 1"
            },
            if selected == 2 {
                "Пуск 2 · выбран"
            } else {
                "Пуск 2"
            },
        ]
        .map(text);
        assert!(headers.windows(2).all(|pair| pair[0].pos.x < pair[1].pos.x));

        let highlight = ui.ctx.global_style().visuals.selection.bg_fill;
        for (column, (header, values)) in headers.into_iter().zip(expected).enumerate() {
            let cells = text_shapes(output)
                .filter(|shape| (shape.pos.x - header.pos.x).abs() < 0.1 && shape.pos.y > header.pos.y)
                .filter_map(|shape| Some((shape, shape.galley.job.text.parse::<f64>().ok()?)))
                .take(N)
                .collect::<Vec<_>>();
            assert_eq!(cells.len(), N, "столбец {column}");
            for (support, ((shape, value), expected)) in cells.into_iter().zip(values).enumerate() {
                assert!(
                    (value - expected).abs() < 0.1,
                    "столбец {column} · {value} вместо {expected}"
                );
                assert_eq!(
                    shape.galley.job.sections[0].format.background == highlight,
                    column == selected
                );
                if N > 1 {
                    let label = format!("Опора {}", support + 1);
                    assert!(text_shapes(output).any(|text| {
                        text.galley.job.text == label && (text.pos.y - shape.pos.y).abs() < 0.1
                    }));
                }
            }
        }
    }

    fn assert_copied_lines(text: &str, expected: &[&str]) {
        for line in expected {
            assert!(
                text.lines().any(|actual| actual == *line),
                "нет строки {line:?} в {text:?}"
            );
        }
    }

    fn assert_copied_installed_loads(text: &str, expected: &[&str]) {
        let rows = text
            .lines()
            .filter(|line| line.starts_with("Установлено"))
            .collect::<Vec<_>>();
        assert_eq!(rows, expected, "{text}");
    }

    fn trial_load_and_source_lines(text: &str) -> Vec<&str> {
        text.lines()
            .filter(|line| {
                line.starts_with("Пробный груз")
                    || (line.starts_with("Пробный") && line.contains(".parquet · "))
            })
            .collect()
    }

    #[test]
    fn copied_trial_loads_one_plane() {
        let temp = tempfile::tempdir().unwrap();
        let dir = temp.path();
        let session = session_rig::write_fixture(dir);
        let mut shared = Shared::new();
        shared.recordings = session
            .setup
            .runs()
            .chain(session.history.runs())
            .map(|run| load_recording(&dir.join(&run.filename), None))
            .collect();
        let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
        ui.click("Балансировка", 0);
        ui.open_session(session_rig::NAME);
        let copied = ui.copy_balance_result();
        assert_eq!(
            trial_load_and_source_lines(&copied),
            [
                "Пробный груз · 3.00 г @ 60.0°",
                "Пробный пуск · 011.parquet · 0.320–0.540 с · ch1",
            ]
        );
    }

    #[test]
    fn copied_trial_loads_two_planes() {
        for acquisition in [Acquisition::Together, Acquisition::MoveSensor(Channel::Ch0)] {
            let temp = tempfile::tempdir().unwrap();
            let dir = temp.path();
            let session = two_plane_rig::session_fixture(dir, acquisition);
            fs::write(dir.join(LEGACY_TWO_PLANES), serde_json::to_vec(&session).unwrap()).unwrap();
            let mut shared = Shared::new();
            shared.recordings = session
                .setup
                .references()
                .chain(session.history.runs().flat_map(RunRefs::refs))
                .map(|run| load_recording(&dir.join(&run.filename), None))
                .collect();
            let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
            ui.click("Балансировка", 0);
            ui.click("Две плоскости", 0);
            ui.open_legacy(LEGACY_TWO_PLANES);
            ui.scroll("Рассчитать", -200.0);
            let copied = ui.copy_balance_result();
            let [trial1_support2, trial2_support2] = match acquisition {
                Acquisition::Together => {
                    [
                        "Пробный 1 · опора 2 · 032.parquet · 0.300–0.560 с · ch1",
                        "Пробный 2 · опора 2 · 034.parquet · 0.300–0.560 с · ch1",
                    ]
                }
                Acquisition::MoveSensor(_) => {
                    [
                        "Пробный 1 · опора 2 · 033.parquet · 0.340–0.560 с · ch0",
                        "Пробный 2 · опора 2 · 035.parquet · 0.340–0.560 с · ch0",
                    ]
                }
            };
            assert_eq!(
                trial_load_and_source_lines(&copied),
                [
                    "Пробный груз в плоскости 1 · 3.00 г @ 60.0°",
                    "Пробный 1 · опора 1 · 032.parquet · 0.300–0.560 с · ch0",
                    trial1_support2,
                    "Пробный груз в плоскости 2 · 3.50 г @ 110.0°",
                    "Пробный 2 · опора 1 · 034.parquet · 0.300–0.560 с · ch0",
                    trial2_support2,
                ]
            );
        }
    }

    fn assert_copied_influence(text: &str, expected: &[(&str, f64, f64)]) {
        let rows: Vec<_> = text
            .lines()
            .filter_map(|line| line.strip_prefix("Коэффициент влияния · "))
            .collect();
        assert_eq!(rows.len(), expected.len(), "{text}");
        for (row, &(label, expected_magnitude, expected_phase)) in rows.into_iter().zip(expected) {
            let values = row
                .strip_prefix(label)
                .unwrap_or_else(|| panic!("{label:?} в {row:?}"));
            let (magnitude, phase) = values.split_once(" LSB при PGA 1 на грамм · фаза ").unwrap();
            let magnitude: f64 = magnitude.parse().unwrap();
            let phase: f64 = phase.strip_suffix('°').unwrap().parse().unwrap();
            assert!((magnitude - expected_magnitude).abs() < 0.2, "{row}");
            assert!((phase - expected_phase).abs() < 0.2, "{row}");
        }
    }

    #[test]
    fn copied_influence_coefficients_one_plane() {
        let temp = tempfile::tempdir().unwrap();
        let dir = temp.path();
        let mut session = session_rig::write_fixture(dir);
        let mut shared = Shared::new();
        shared.recordings = session
            .setup
            .runs()
            .chain(session.history.runs())
            .map(|run| load_recording(&dir.join(&run.filename), None))
            .collect();

        // Тот же пробный отклик при удвоенном грузе, повёрнутом на 90°, задаёт другой α.
        session.setup.trial = Load {
            mass_g:    MassGrams::new(6.0),
            angle_deg: AngleDeg::new(150.0),
        };
        let calibration = session
            .setup
            .calibrate(None, |run| run.measure_parquet(dir, session.setup.channel))
            .unwrap();
        session.influence = calibration.balance.influence.components();
        let other = "Ротор Б";
        let file = SessionFile::Named(SessionName::parse(other).unwrap());
        fs::write(
            dir.join(file.filename(Mode::OnePlane)),
            serde_json::to_vec(&session).unwrap(),
        )
        .unwrap();

        let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
        ui.click("Балансировка", 0);
        // Фаза датчика и системы 70° + 35°, смещение метки в синтетике ещё 9°.
        let first = (session_rig::NAME, 150.0, 114.0);
        for (name, magnitude, phase) in [first, (other, 75.0, 24.0), first] {
            ui.open_session(name);
            assert_copied_influence(&ui.copy_balance_result(), &[("", magnitude, phase)]);
        }
    }

    #[test]
    fn copied_influence_coefficients_two_planes() {
        for acquisition in [Acquisition::Together, Acquisition::MoveSensor(Channel::Ch0)] {
            let temp = tempfile::tempdir().unwrap();
            let dir = temp.path();
            let mut session = two_plane_rig::session_fixture(dir, acquisition);
            let mut shared = Shared::new();
            shared.recordings = session
                .setup
                .references()
                .chain(session.history.runs().flat_map(RunRefs::refs))
                .map(|run| load_recording(&dir.join(&run.filename), None))
                .collect();

            let save = |name, session: &TwoPlaneSession| {
                let file = SessionFile::Named(SessionName::parse(name).unwrap());
                fs::write(
                    dir.join(file.filename(Mode::TwoPlanes)),
                    serde_json::to_vec(session).unwrap(),
                )
                .unwrap();
            };
            let first = "Стенд А";
            save(first, &session);
            // Меняем оба пробных груза. Масштаб и фаза меняются по столбцам матрицы.
            let other = "Стенд Б";
            session.setup.trials = [
                Load {
                    mass_g:    MassGrams::new(6.0),
                    angle_deg: AngleDeg::new(90.0),
                },
                Load {
                    mass_g:    MassGrams::new(1.75),
                    angle_deg: AngleDeg::new(65.0),
                },
            ];
            let calibration = session
                .setup
                .calibrate(None, |run| run.recording_parquet(dir))
                .unwrap();
            session.influence = calibration.balance.influence.components();
            save(other, &session);

            let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
            ui.click("Балансировка", 0);
            ui.click("Две плоскости", 0);
            let labels = [
                "опора 1, плоскость 1 · ",
                "опора 1, плоскость 2 · ",
                "опора 2, плоскость 1 · ",
                "опора 2, плоскость 2 · ",
            ];
            let original = (
                first,
                [(150.0, 114.0), (85.0, -149.0), (55.0, -36.0), (130.0, -87.0)],
            );
            let changed = (
                other,
                [(75.0, 84.0), (170.0, -104.0), (27.5, -66.0), (260.0, -42.0)],
            );
            for (name, values) in [original, changed, original] {
                ui.open_session(name);
                ui.scroll("Рассчитать", -200.0);
                let expected = std::array::from_fn::<_, 4, _>(|i| (labels[i], values[i].0, values[i].1));
                assert_copied_influence(&ui.copy_balance_result(), &expected);
            }
        }
    }

    fn assert_copied_calibration_source(text: &str, expected: &str) {
        let sources: Vec<_> = text
            .lines()
            .filter_map(|line| line.strip_prefix("Источник калибровки · "))
            .collect();
        assert_eq!(sources, [expected], "{text}");
    }

    fn exercise_copied_calibration_source<'a>(
        dir: &Path,
        mode: Mode,
        session: &impl serde::Serialize,
        runs: impl Iterator<Item = &'a RunRef>,
        trial: &RunRef,
    ) {
        let first = "Калибровка А";
        let second = "Калибровка Б";
        let legacy = SessionFile::Legacy.filename(mode);
        let json = serde_json::to_vec(session).unwrap();
        for name in [first, second] {
            let file = SessionFile::Named(SessionName::parse(name).unwrap());
            fs::write(dir.join(file.filename(mode)), &json).unwrap();
        }
        fs::write(dir.join(&legacy), &json).unwrap();

        let replacement = "099.parquet";
        fs::copy(dir.join(&trial.filename), dir.join(replacement)).unwrap();
        let mut shared = Shared::new();
        shared.recordings = runs
            .map(|run| load_recording(&dir.join(&run.filename), None))
            .collect();
        let replacement_index = shared.recordings.len();
        shared
            .recordings
            .push(load_recording(&dir.join(replacement), None));

        let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
        ui.click("Балансировка", 0);
        if matches!(mode, Mode::TwoPlanes) {
            ui.click("Две плоскости", 0);
        }
        ui.open_legacy(&legacy);
        ui.click("Рассчитать", 0);
        assert_copied_calibration_source(&ui.copy_balance_result(), &format!("Прежний JSON ({legacy})"));
        for name in [first, second] {
            ui.open_session(name);
            ui.click("Рассчитать", 0);
            assert_copied_calibration_source(&ui.copy_balance_result(), name);
        }

        ui.name_session(second, "Черновое имя");
        assert_copied_calibration_source(&ui.copy_balance_result(), second);
        ui.view_run(replacement_index, Some(trial.window.clone()));
        ui.click("Назначить", 1);
        ui.click("Рассчитать", 0);
        let copied = ui.copy_balance_result();
        assert_copied_calibration_source(&copied, "расчёт по текущим назначениям пусков");
        assert!(copied.contains(replacement), "{copied}");

        ui.name_session("Черновое имя", second);
        ui.click("Обновить сеанс", 0);
        assert_copied_calibration_source(&ui.copy_balance_result(), second);
    }

    #[test]
    fn copied_calibration_source_one_plane() {
        let temp = tempfile::tempdir().unwrap();
        let dir = temp.path();
        let mut session = session_rig::write_fixture(dir);
        session.history = SavedHistory::default();
        exercise_copied_calibration_source(
            dir,
            Mode::OnePlane,
            &session,
            session.setup.runs(),
            &session.setup.with_trial,
        );
    }

    #[test]
    fn copied_calibration_source_two_planes() {
        let temp = tempfile::tempdir().unwrap();
        let dir = temp.path();
        let mut session = two_plane_rig::session_fixture(dir, Acquisition::Together);
        session.history = SavedHistory::default();
        exercise_copied_calibration_source(
            dir,
            Mode::TwoPlanes,
            &session,
            session.setup.references(),
            &session.setup.calibration[1].first,
        );
    }

    fn assert_copied_run_iq_intervals(text: &str, dir: &Path, role: &str, run: &RunRef, channel: Channel) {
        let measured = run.measure_parquet(dir, channel).unwrap();
        let intervals = RunIqIntervals::from_measurement(&measured);
        let source = format!("{role} · {}", run.source_label(channel));
        let mut lines = text.lines();
        assert!(
            lines.any(|line| line == source),
            "нет строки {source:?} в {text:?}"
        );
        assert_eq!(
            lines.next().unwrap(),
            format!("  {}", measured.capture_report_with_intervals()),
            "{source}"
        );
        assert_eq!(
            lines.next().unwrap(),
            format!("  Обороты · {}", measured.speed_report()),
            "{source}"
        );
        assert_eq!(
            lines.next().unwrap(),
            format!("  {}", measured.evaluated_window_report()),
            "{source}"
        );
        assert_eq!(
            lines.next().unwrap(),
            format!("  {}", measured.partial_edges),
            "{source}"
        );
        assert_eq!(
            lines.next().unwrap(),
            format!("  {}", measured.saturated_revolutions_report()),
            "{source}"
        );
        assert_eq!(lines.next().unwrap(), format!("  {intervals}"), "{source}");
    }

    fn capture_report_recordings<'a>(
        dir: &Path,
        runs: impl IntoIterator<Item = &'a RunRef>,
        legacy: &[&str],
    ) -> Arc<Mutex<Shared>> {
        let mut shared = Shared::new();
        for run in runs {
            let path = dir.join(&run.filename);
            let mut rec = load_recording(&path, None);
            // Каждый пуск получает свою шкалу абсолютных тиков при прежнем времени от начала записи.
            let number = run.filename.trim_end_matches(".parquet").parse::<u64>().unwrap();
            let offset = number * 16_000_000;
            for sample in &mut rec.samples {
                sample.tick += offset;
            }
            for tick in &mut rec.kp_ticks {
                *tick += offset;
            }
            if !legacy.contains(&run.filename.as_str()) {
                let start = rec.samples[0].tick;
                let end = rec.samples.last().unwrap().tick;
                rec.capture = Some(RecordingCapture {
                    periods:             vec![ReceivedPeriod {
                        epoch:       Some(CaptureEpoch(1)),
                        sample_rate: rec.sample_rate,
                        pga:         rec.pga,
                        ticks:       start..=end,
                    }],
                    events:              Vec::new(),
                    frame_gaps:          Some(Vec::new()),
                    journal_coverage:    Some(start..end + 1),
                    ended_by_disconnect: false,
                });
            }
            write_parquet(&path, &rec);
            shared.recordings.push(load_recording(&path, None));
        }
        Arc::new(Mutex::new(shared))
    }

    fn assert_copied_capture_rows<'a>(
        text: &str,
        shared: &Mutex<Shared>,
        runs: impl IntoIterator<Item = (String, &'a RunRef, Channel)>,
        legacy: &[&str],
    ) {
        let shared = shared.lock().unwrap();
        let expected: Vec<_> = runs
            .into_iter()
            .map(|(role, run, channel)| {
                let rec = shared
                    .recordings
                    .iter()
                    .find(|rec| rec.filename == run.filename)
                    .unwrap();
                let base = rec.samples[0].tick;
                let from = base + (run.window.t_from * SYSTIMER_HZ).round() as u64;
                let to = base + (run.window.t_to * SYSTIMER_HZ).round() as u64;
                let (integrity, settings_source) = if legacy.contains(&run.filename.as_str()) {
                    (
                        "Целостность неизвестна (в записи нет журнала захвата)",
                        "параметры записи без журнала захвата",
                    )
                } else {
                    ("Целостность подтверждена", "настройки периода захвата")
                };
                let rate = rec.sample_rate.as_u16();
                let count = rec
                    .samples
                    .iter()
                    .filter(|sample| (from..=to).contains(&sample.tick))
                    .count();
                let interval = SYSTIMER_HZ / f64::from(rate);
                (
                    format!("{role} · {}", run.source_label(channel)),
                    format!(
                        "  {integrity} · тики окна {from}–{to} · принято сэмплов {count} · PGA {} · номинальная частота АЦП {rate} Гц ({settings_source}) · фактическая частота сэмплов {rate}.000 Гц · интервалы между сэмплами · p99 {interval:.0} тиков ({seconds:.9} с) · максимум {interval:.0} тиков ({seconds:.9} с)",
                        rec.pga,
                        seconds = interval / SYSTIMER_HZ,
                    ),
                )
            })
            .collect();
        let lines: Vec<_> = text.lines().collect();
        let actual: Vec<_> = lines
            .windows(2)
            .filter(|pair| pair[1].starts_with("  Целостность"))
            .map(|pair| (pair[0], pair[1]))
            .collect();
        assert_eq!(
            actual,
            expected
                .iter()
                .map(|(source, report)| (source.as_str(), report.as_str()))
                .collect::<Vec<_>>()
        );
    }

    fn run_speed_recordings<'a>(
        dir: &Path,
        runs: impl IntoIterator<Item = &'a RunRef>,
    ) -> Arc<Mutex<Shared>> {
        let mut shared = Shared::new();
        for (i, run) in runs.into_iter().enumerate() {
            let path = dir.join(&run.filename);
            let mut rec = load_recording(&path, None);
            let base = rec.samples[0].tick;
            // Плавное замедление даёт ненулевой CV. Каждый пуск имеет свою среднюю скорость.
            // Сэмплы и метки растягиваются вместе, поэтому сохраняется сигнал 1×.
            let stretch = |tick| {
                let dt = tick - base;
                tick + dt * i as u64 / 1000 + dt * dt / 3_200_000_000
            };
            for sample in &mut rec.samples {
                sample.tick = stretch(sample.tick);
            }
            for tick in &mut rec.kp_ticks {
                *tick = stretch(*tick);
            }
            write_parquet(&path, &rec);
            shared.recordings.push(load_recording(&path, None));
        }
        Arc::new(Mutex::new(shared))
    }

    fn assert_copied_run_speed<'a>(
        ui: &mut Harness,
        rows: impl IntoIterator<Item = (String, &'a RunRef, Channel)>,
    ) {
        let expected: Vec<_> = {
            let shared = ui.app.shared.lock().unwrap();
            rows.into_iter()
                .map(|(role, run, channel)| {
                    let rec = shared
                        .recordings
                        .iter()
                        .find(|rec| rec.filename == run.filename)
                        .unwrap();
                    let (_, bounds, revolutions) = measure_recording_with_revolutions(
                        rec,
                        Some(&run.window),
                        RunLimits::default(),
                        channel,
                    )
                    .unwrap();
                    assert!(run.window.t_from < bounds.t_from && bounds.t_to < run.window.t_to);
                    let full_revolutions = rec.kp_ticks.windows(2).filter(|marks| {
                        let time = |tick| (tick - rec.samples[0].tick) as f64 / SYSTIMER_HZ;
                        run.window.t_from < time(marks[0]) && time(marks[1]) < run.window.t_to
                    });
                    assert_eq!(revolutions.len(), full_revolutions.count());
                    let speed = steady_rig::speed_report_from_revolutions(
                        revolutions.iter().map(|rev| rev.rpm.as_f64()),
                    );
                    assert!(!speed.contains("CV 0.00 %"));
                    (format!("{role} · {}", run.source_label(channel)), speed)
                })
                .collect()
        };
        let panel = ui.frame(Vec::new());
        let shown = text_shapes(&panel)
            .map(|shape| shape.galley.text())
            .filter(|line| line.starts_with("Готов · 1× "))
            .collect::<Vec<_>>();
        assert_eq!(shown.len(), expected.len(), "{shown:?}");
        for (line, (source, speed)) in shown.into_iter().zip(&expected) {
            let (speed, _) = speed.split_once(" · от начала к концу ").unwrap();
            assert!(line.ends_with(speed), "{source} · ожидалось {speed:?} в {line:?}");
        }

        ui.click("Рассчитать", 0);
        if !text_shapes(&ui.frame(Vec::new())).any(|shape| shape.galley.text() == COPY_RESULT_LABEL) {
            ui.scroll("Рассчитать", -200.0);
        }
        let copied = ui.copy_balance_result();
        let lines: Vec<_> = copied.lines().collect();
        let actual: Vec<_> = lines
            .windows(3)
            .filter_map(|block| {
                block[2]
                    .strip_prefix("  Обороты · ")
                    .map(|speed| (block[0], speed))
            })
            .collect();
        assert_eq!(
            actual,
            expected
                .iter()
                .map(|(source, speed)| (source.as_str(), speed.as_str()))
                .collect::<Vec<_>>()
        );
    }

    #[test]
    fn copied_run_speed_one_plane_matches_panel() {
        let temp = tempfile::tempdir().unwrap();
        let dir = temp.path();
        let mut session = session_rig::write_fixture(dir);
        let history = std::mem::take(&mut session.history);
        session.setup.control = Some(history.entries.into_iter().next().unwrap().runs);
        let shared = run_speed_recordings(dir, session.setup.runs());
        let calibration = session
            .setup
            .calibrate(None, |run| run.measure_parquet(dir, session.setup.channel))
            .unwrap();
        session.influence = calibration.balance.influence.components();
        session_rig::write_session(dir, &session);
        let mut ui = Harness::new(dir, shared);
        ui.click("Балансировка", 0);
        ui.open_session(session_rig::NAME);
        assert!(matches!(&ui.app.balance.status, Some(Ok(_))), "{:?}", ui.app.balance.status);
        let roles = ["Начальный пуск", "Пробный пуск", "Контрольный пуск"];
        let rows = roles
            .into_iter()
            .zip(session.setup.runs())
            .map(|(role, run)| (role.into(), run, session.setup.channel));
        assert_copied_run_speed(&mut ui, rows);
    }

    #[test]
    fn copied_run_speed_with_moved_sensor_matches_both_supports() {
        let temp = tempfile::tempdir().unwrap();
        let dir = temp.path();
        let acquisition = Acquisition::MoveSensor(Channel::Ch0);
        let mut session = two_plane_rig::session_fixture(dir, acquisition);
        let history = std::mem::take(&mut session.history);
        session.setup.control = Some(history.entries.into_iter().next().unwrap().runs);
        let shared = run_speed_recordings(dir, session.setup.references());
        let calibration = session.setup.calibrate(None, |run| run.recording_parquet(dir)).unwrap();
        session.influence = calibration.balance.influence.components();
        fs::write(dir.join(LEGACY_TWO_PLANES), serde_json::to_vec(&session).unwrap()).unwrap();
        let mut ui = Harness::new(dir, shared);
        ui.click("Балансировка", 0);
        ui.click("Две плоскости", 0);
        ui.open_legacy(LEGACY_TWO_PLANES);
        let status = &ui.app.balance.two_planes.status;
        assert!(matches!(status, Some(Ok(_))), "{status:?}");
        let roles = ["Начальный", "Пробный 1", "Пробный 2", "Контрольный пуск"];
        let runs = session.setup.calibration.iter().chain(&session.setup.control);
        let rows = roles.into_iter().zip(runs).flat_map(|(role, refs)| {
            refs.sources(acquisition)
                .into_iter()
                .enumerate()
                .map(move |(i, (run, channel))| (format!("{role} · опора {}", i + 1), run, channel))
        });
        assert_copied_run_speed(&mut ui, rows);
    }

    fn assert_copied_comparisons<'a>(
        text: &'a str,
        output: &egui::FullOutput,
        supports: usize,
    ) -> Vec<&'a str> {
        let prefix = "Изменение 1× · ";
        let shown: Vec<_> = text_shapes(output)
            .map(|shape| shape.galley.text())
            .filter(|line| line.starts_with(prefix))
            .collect();
        let copied: Vec<_> = text.lines().filter(|line| line.starts_with(prefix)).collect();
        assert_eq!(copied.len(), supports, "{copied:?}");
        for (i, line) in copied.iter().enumerate() {
            if supports > 1 {
                assert!(line.starts_with(&format!("{prefix}опора {} · ", i + 1)), "{line}");
            }
            assert!(shown.contains(line), "нет строки {line:?} среди {shown:?}");
        }
        copied
    }

    fn assert_copied_residual(text: &str, prefix: &str, expected: f64) {
        let line = text.lines().find_map(|line| line.strip_prefix(prefix)).unwrap();
        let (amplitude, _) = line.split_once(" LSB при PGA 1").unwrap();
        assert!(
            (amplitude.parse::<f64>().unwrap() - expected).abs() < 0.1,
            "{line}"
        );
    }

    const CONTROL_PREDICTION_PREFIXES: [&str; 3] =
        ["Ожидаемый 1× · ", "Расхождение 1× · ", "Фазы остатка 1× · "];

    fn assert_copied_control_prediction(text: &str, output: &egui::FullOutput, supports: usize) {
        for prefix in CONTROL_PREDICTION_PREFIXES {
            let copied: Vec<_> = text.lines().filter(|line| line.starts_with(prefix)).collect();
            assert_eq!(copied.len(), supports, "{prefix}: {text}");
            for (i, line) in copied.into_iter().enumerate() {
                if supports == 2 {
                    assert!(line.starts_with(&format!("{prefix}опора {} · ", i + 1)), "{line}");
                }
                assert!(
                    text_shapes(output).any(|shape| shape.galley.text() == line),
                    "{line}"
                );
            }
        }
    }

    fn assert_copied_two_plane_calibration(text: &str, moved_sensor: bool) {
        assert_copied_lines(
            text,
            &[
                "Двухплоскостная балансировка",
                "Углы грузов отсчитываются от метки оборота против вращения.",
                "Корректирующий груз в плоскости 1 · 4.00 г @ 20.0°",
                "Корректирующий груз в плоскости 2 · 2.50 г @ 135.0°",
            ],
        );
        for (role, first) in [("Начальный", 30), ("Пробный 1", 32), ("Пробный 2", 34)]
        {
            let (second, second_start, channel) = if moved_sensor {
                (first + 1, "0.340", "ch0")
            } else {
                (first, "0.300", "ch1")
            };
            assert_copied_lines(
                text,
                &[
                    &format!("{role} · опора 1 · {first:03}.parquet · 0.300–0.560 с · ch0"),
                    &format!("{role} · опора 2 · {second:03}.parquet · {second_start}–0.560 с · {channel}"),
                ],
            );
        }
    }

    fn assert_copied_two_plane_trim(text: &str, masses: [f64; 2]) {
        for (i, (mass, angle)) in masses.into_iter().zip([20.0, 135.0]).enumerate() {
            let prefix = format!("Докоррекция в плоскости {} · ", i + 1);
            let weight = text.lines().find_map(|line| line.strip_prefix(&prefix)).unwrap();
            assert_weight(weight, mass, angle);
        }
    }

    fn assert_trial_response<'a>(
        output: &'a egui::FullOutput,
        role: &str,
        magnitude: f64,
        spread: f64,
        verdict: &str,
    ) -> &'a str {
        let prefix = format!("{role} · отклик 1× ");
        let line = text_shapes(output)
            .map(|shape| shape.galley.text())
            .find(|line| line.starts_with(&prefix))
            .unwrap_or_else(|| panic!("нет строки {prefix}"));
        let text = line.strip_prefix(&prefix).unwrap();
        let (shown_magnitude, rest) = text.split_once(" LSB · сумма радиусов IQ ").unwrap();
        let (shown_spread, shown_verdict) = rest.split_once(" LSB · ").unwrap();
        assert!(
            (shown_magnitude.parse::<f64>().unwrap() - magnitude).abs() < 0.1,
            "{text}"
        );
        assert!(
            (shown_spread.parse::<f64>().unwrap() - spread).abs() < 0.3,
            "{text}"
        );
        assert_eq!(shown_verdict, verdict, "{role}");
        line
    }

    fn assert_amplitude_comparison(
        output: &egui::FullOutput,
        prefix: &str,
        verdict: &str,
        expected: [[f64; 2]; 2],
        warning: egui::Color32,
    ) {
        let (shape, text) = text_shapes(output)
            .find_map(|shape| {
                shape
                    .galley
                    .job
                    .text
                    .strip_prefix(prefix)
                    .map(|text| (shape, text))
            })
            .unwrap_or_else(|| panic!("нет строки {prefix}"));
        let (shown_verdict, intervals) = text.split_once(" · ").unwrap();
        assert_eq!(shown_verdict, verdict, "{prefix}");
        let intervals = intervals.strip_suffix(" LSB при PGA 1").unwrap();
        let (initial, control) = intervals.split_once(" → ").unwrap();
        for (shown, expected) in [initial, control].into_iter().zip(expected) {
            let (lo, hi) = shown.split_once('–').unwrap();
            for (bound, expected) in [lo, hi].into_iter().zip(expected) {
                assert!((bound.parse::<f64>().unwrap() - expected).abs() < 0.3, "{text}");
            }
        }
        assert_eq!(
            shape.galley.job.sections[0].format.color == warning,
            verdict != "снижение различимо",
            "{text}"
        );
    }

    fn assert_run_on_chart(ui: &mut Harness, run: &RunRef, channel: Channel, expected: RunMeasurement) {
        let output = ui.frame(Vec::new());
        assert!(!ui.app.balance.open);
        let viewed = ui.app.view_recording.unwrap();
        assert_eq!(
            ui.app.shared.lock().unwrap().recordings[viewed].filename,
            run.filename
        );
        assert_eq!(ui.app.chart.visible_selection(), Some(&run.window));
        let estimate = ui.app.run_estimate.as_ref().unwrap();
        assert_eq!(estimate.recording, viewed);
        assert_eq!(estimate.window, run.window);
        assert_eq!(estimate.channel, channel);
        let (measured, _) = estimate.result.as_ref().unwrap();
        assert_eq!(measured.vector, expected.vector);
        assert_eq!(measured.revolutions, expected.revolutions);
        let vector_label = expected.to_string();
        assert!(text_shapes(&output).any(|shape| shape.galley.job.text == vector_label));
        assert!(text_shapes(&output).any(|shape| shape.galley.job.text.starts_with("Окно пуска")));
    }

    #[test]
    fn balance_run_actual_sample_rate_in_open_session_and_trial_chart_link() {
        let temp = tempfile::tempdir().unwrap();
        let dir = temp.path();
        let (mut trial, late) = recording_with_run_sample_rate();
        let mut initial = legacy_recording(&trial);
        initial.filename = "010.parquet".into();
        initial.ticks_reconstructed = true;
        for sample in &mut initial.samples {
            sample.ch1.0 /= 2;
        }
        trial.filename = "011.parquet".into();
        // Выделение записи относится к первому периоду, а назначение — ко второму.
        let original = window_between(BASE + REV, BOUNDARY - 8000);
        trial.selection = Some(original.clone());
        let run = RunRef::capture(&trial, Some(&late)).unwrap();
        let initial_run = RunRef::capture(&initial, None).unwrap();
        let weight = Load::parse("3", "60").unwrap();
        let channel = Channel::Ch1;
        let influence = InfluenceCoefficient::from_trial(
            measure_run(&initial, &initial_run.window, channel)
                .unwrap()
                .vector,
            measure_run(&trial, &run.window, channel).unwrap().vector,
            weight.weight().unwrap(),
        )
        .unwrap();
        let session = Session {
            setup:     Setup {
                initial: initial_run,
                with_trial: run.clone(),
                control: None,
                channel,
                trial: weight,
            },
            influence: influence.components(),
            history:   Default::default(),
            mounting:  Default::default(),
        };
        fs::write(
            dir.join("balance-session--Ротор А.json"),
            serde_json::to_vec(&session).unwrap(),
        )
        .unwrap();

        let mut shared = Shared::new();
        for rec in [trial, initial] {
            let path = dir.join(&rec.filename);
            write_parquet(&path, &rec);
            shared.recordings.push(load_recording(&path, None));
        }
        let path = dir.join(&run.filename);
        let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
        ui.app
            .rec_comments
            .insert(run.filename.clone(), "Пробный груз".into());
        ui.click("Балансировка", 0);
        ui.open_session("Ротор А");
        ui.view_run(0, Some(original.clone()));
        let panel = ui.frame(Vec::new());
        let settings: Vec<_> = text_shapes(&panel)
            .map(|shape| shape.galley.text())
            .filter(|text| text.contains("номинальная частота АЦП"))
            .collect();
        for summary in [
            "PGA 2 · номинальная частота АЦП 2000 Гц (параметры записи без журнала захвата) · шкала времени восстановлена по номиналу",
            "PGA 8 · номинальная частота АЦП 1000 Гц (настройки периода захвата) · фактическая частота сэмплов 998.764 Гц",
        ] {
            assert_eq!(settings.iter().filter(|text| text.ends_with(summary)).count(), 1, "{settings:?}");
        }
        let expected = run.measure(dir, &ui.app.shared, Channel::Ch1).unwrap();
        assert!((expected.vector.amplitude - 600.0).abs() < 0.1);
        assert!((expected.vector.phase_deg() - 0.6_f64.to_degrees()).abs() < 0.1);
        ui.click("На графике", 1);
        assert_run_on_chart(&mut ui, &run, Channel::Ch1, expected);
        assert_eq!(ui.app.editing_comment, "Пробный груз");
        ui.app.flush_selection();
        assert_eq!(load_recording(&path, None).selection.as_ref(), Some(&original));
        let select_recording = |ui: &mut Harness, number: &str| {
            let output = ui.frame(Vec::new());
            let label = format!("{number} · ");
            let row = text_shapes(&output)
                .find(|shape| shape.galley.text().starts_with(&label))
                .unwrap_or_else(|| panic!("запись {number} отсутствует"));
            ui.click_at(row.visual_bounding_rect().center());
        };
        select_recording(&mut ui, "010");
        assert_eq!(ui.app.view_recording, Some(1));
        assert_eq!(load_recording(&path, None).selection.as_ref(), Some(&original));
        select_recording(&mut ui, "011");
        ui.frame(Vec::new());
        assert_eq!(ui.app.chart.visible_selection(), Some(&original));
        assert_eq!(ui.app.run_estimate.as_ref().unwrap().channel, Channel::Ch0);
    }

    #[test]
    fn steady_window_search_selects_cli_window_for_balancing() {
        let dir = tempfile::tempdir().unwrap();
        let dir = dir.path();
        let rec = recording_with_gain_change_and_lost_mark();
        let mut too_short = rec.clone();
        too_short.filename = "short.parquet".into();
        too_short.capture.as_mut().unwrap().journal_coverage = Some(BOUNDARY..BOUNDARY + 4 * REV);
        let mut shared = Shared::new();
        for rec in [rec, too_short] {
            let path = dir.join(&rec.filename);
            write_parquet(&path, &rec);
            shared.recordings.push(load_recording(&path, None));
        }
        let ([auto], bounds) =
            measure_recording(&shared.recordings[0], None, RunLimits::default(), [Channel::Ch0]).unwrap();
        assert_eq!(bounds, window_between(BOUNDARY + REV, END));
        let shared = Arc::new(Mutex::new(shared));
        let mut ui = Harness::new(dir, shared.clone());
        ui.view_run(0, Some(window_between(BASE, END)));
        ui.click("Найти стационарное окно", 0);
        assert_eq!(ui.app.chart.selection.as_ref(), Some(&bounds));

        ui.click("Балансировка", 0);
        ui.click("Назначить", 0);
        let assigned = ui.app.balance.initial.assigned.as_ref().unwrap();
        assert_eq!(assigned.window, bounds);
        let run = assigned.measure(dir, &shared, Channel::Ch0).unwrap();
        assert_eq!(run.revolutions, auto.revolutions);
        assert_eq!(run.rpm, auto.rpm);
        assert_eq!(run.vector, auto.vector);

        ui.app.balance.open = false;
        let previous = window_between(BOUNDARY, BOUNDARY + 3 * REV);
        ui.view_run(1, Some(previous.clone()));
        ui.click("Найти стационарное окно", 0);
        assert_eq!(ui.app.chart.selection, Some(previous));
        assert!(text_shapes(&ui.frame(Vec::new())).any(|shape| {
            shape
                .galley
                .job
                .text
                .contains("Поиск окна · нет стационарного участка")
        }));
    }

    #[test]
    fn chart_shows_rejected_segments_with_and_without_a_steady_window() {
        let dir = tempfile::tempdir().unwrap();
        let dir = dir.path();
        let mut rec = super::steady_rig::recording_with_rejected_segments();
        let mut shared = Shared::new();
        let path = dir.join(&rec.filename);
        write_parquet(&path, &rec);
        shared.recordings.push(load_recording(&path, None));

        rec.filename = "without-plateau.parquet".into();
        let capture = rec.capture.as_mut().unwrap();
        capture.journal_coverage.as_mut().unwrap().end = *capture.periods[2].ticks.start();
        let path = dir.join(&rec.filename);
        write_parquet(&path, &rec);
        shared.recordings.push(load_recording(&path, None));

        let ([automatic], plateau) =
            measure_recording(&shared.recordings[0], None, RunLimits::default(), [Channel::Ch0]).unwrap();
        let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
        let previous = Selection {
            t_from: 0.02,
            t_to:   0.06,
        };
        for (idx, expected) in [(0, &plateau), (1, &previous)] {
            ui.view_run(idx, Some(previous.clone()));
            ui.click("Найти стационарное окно", 0);
            let output = ui.frame(Vec::new());
            let visible = text_shapes(&output)
                .map(|shape| shape.galley.job.text.as_str())
                .collect::<Vec<_>>();
            for label in [
                "Подтверждённый участок 0.000000–0.079500 с · нет пригодного окна · полных оборотов подряд — 2, нужно 5",
                "Подтверждённый участок 0.080000–0.435500 с · нет пригодного окна · разброс скорости превышает CV 1.00 % во всех окнах от 5 оборотов",
            ] {
                assert!(visible.contains(&label), "{visible:?}");
            }
            assert_eq!(ui.app.chart.selection.as_ref(), Some(expected));
            if idx == 0 {
                let (estimate, _) = ui.app.run_estimate.as_ref().unwrap().result.as_ref().unwrap();
                assert_eq!(estimate.vector, automatic.vector);
            }
        }
    }

    #[test]
    fn second_steady_window_can_be_assigned_to_balance_run() {
        let dir = tempfile::tempdir().unwrap();
        let dir = dir.path();
        let rec = super::steady_rig::recording_with_two_plateaus();
        let path = dir.join(&rec.filename);
        write_parquet(&path, &rec);
        let rec = load_recording(&path, None);
        let [first, second] = super::steady_rig::plateau_windows();
        let expected = measure_run(&rec, &second, Channel::Ch0).unwrap();
        let mut shared = Shared::new();
        shared.recordings.push(rec);
        let shared = Arc::new(Mutex::new(shared));
        let mut ui = Harness::new(dir, shared.clone());

        ui.click("Найти стационарное окно", 0);
        assert_eq!(ui.app.chart.selection, Some(first));
        ui.click(
            &format!(
                "0.280–0.520 с · CH0\n{expected}\nРадиус разброса IQ {:.2} LSB при PGA 1",
                expected.iq_std
            ),
            0,
        );
        assert_eq!(ui.app.chart.selection.as_ref(), Some(&second));

        ui.click("Балансировка", 0);
        ui.click("Назначить", 0);
        let assigned = ui.app.balance.initial.assigned.as_ref().unwrap();
        assert_eq!(assigned.window, second);
        let run = assigned.measure(dir, &shared, Channel::Ch0).unwrap();
        assert_eq!(run.revolutions, 6);
        assert_eq!(run.vector, expected.vector);
        assert!((run.vector.amplitude - 700.0).abs() < 0.2);
        assert!((run.vector.phase - (-0.4)).abs() < 0.001);
    }

    #[test]
    fn chart_lists_revolutions_for_the_viewed_window_and_channel() {
        const HEADER: &str = "Обороты в оценке 1×";
        let dir = tempfile::tempdir().unwrap();
        let rec = super::steady_rig::recording_with_two_channel_plateaus();
        let path = dir.path().join(&rec.filename);
        write_parquet(&path, &rec);
        let rec = load_recording(&path, None);
        let [first, second] = super::steady_rig::plateau_windows();
        let expected = |window: &Selection, channel| {
            measure_recording_with_revolutions(&rec, Some(window), RunLimits::default(), channel).unwrap()
        };
        let (first_ch0, _, first_ch0_rows) = expected(&first, Channel::Ch0);
        let (second_ch0, _, second_ch0_rows) = expected(&second, Channel::Ch0);
        let (second_ch1, _, second_ch1_rows) = expected(&second, Channel::Ch1);
        let (_, _, first_ch1_rows) = expected(&first, Channel::Ch1);
        assert!((second_ch0.vector.phase + 0.4).abs() < 0.001);
        assert!((second_ch1.vector.phase - 1.1).abs() < 0.001);

        let mut shared = Shared::new();
        shared.recordings.push(rec);
        let mut ui = Harness::new(dir.path(), Arc::new(Mutex::new(shared)));
        ui.view_run(0, Some(first.clone()));
        let assert_rows = |output: &egui::FullOutput, channel, rows: &[RunRevolution]| {
            let labels = text_shapes(output)
                .map(|shape| shape.galley.text())
                .collect::<Vec<_>>();
            assert!(labels.contains(&format!("{HEADER} · {channel} · {}", rows.len()).as_str()));
            assert!(labels.contains(&"Амплитуда в LSB при PGA 1"));
            let displayed = labels
                .into_iter()
                .filter(|text| text.starts_with("оборот "))
                .collect::<Vec<_>>();
            let expected = rows.iter().map(ToString::to_string).collect::<Vec<_>>();
            assert_eq!(displayed, expected);
        };
        assert_eq!(
            (
                first_ch0.revolutions,
                second_ch0.revolutions,
                second_ch1.revolutions
            ),
            (10, 6, 6)
        );
        ui.click(&format!("{HEADER} · CH0 · 10"), 0);
        assert_rows(&ui.frame(Vec::new()), "CH0", &first_ch0_rows);

        ui.click("Найти стационарное окно", 0);
        ui.click(
            &format!(
                "0.280–0.520 с · CH0\n{second_ch0}\nРадиус разброса IQ {:.2} LSB при PGA 1",
                second_ch0.iq_std,
            ),
            0,
        );
        assert_rows(&ui.frame(Vec::new()), "CH0", &second_ch0_rows);

        ui.app.open_balance_run(ChartRun {
            filename:        "two-plateaus.parquet".into(),
            preview:         crate::strip::RunPreview {
                window:  second,
                channel: Channel::Ch1,
            },
            sample_interval: None,
        });
        assert_rows(&ui.frame(Vec::new()), "CH1", &second_ch1_rows);

        ui.click("Найти стационарное окно", 0);
        assert_rows(&ui.frame(Vec::new()), "CH1", &first_ch1_rows);

        ui.click("Clear selection", 0);
        let output = ui.frame(Vec::new());
        assert!(text_shapes(&output).all(|shape| !shape.galley.text().starts_with(HEADER)));
    }

    #[test]
    fn chart_run_iq_intervals_follow_the_selected_window_and_channel() {
        let dir = tempfile::tempdir().unwrap();
        let rec = steady_rig::recording_with_run_iq_intervals();
        let path = dir.path().join(&rec.filename);
        write_parquet(&path, &rec);
        let mut shared = Shared::new();
        shared.recordings.push(load_recording(&path, None));
        let mut ui = Harness::new(dir.path(), Arc::new(Mutex::new(shared)));
        ui.app.switch_recording(Some(0));
        let [ch0, ch1] = steady_rig::RUN_IQ_INTERVAL_LABELS;
        let assert_interval = |output: &egui::FullOutput, expected| {
            let intervals = text_shapes(output)
                .map(|shape| shape.galley.text())
                .filter(|text| text.starts_with("Интервалы 1× по диску IQ"))
                .collect::<Vec<_>>();
            assert_eq!(intervals, [expected]);
        };
        assert_interval(&ui.frame(Vec::new()), ch0);

        let [fast, slow] = steady_rig::plateau_windows();
        for (window, expected) in [
            (fast, ch1),
            (
                slow,
                "Интервалы 1× по диску IQ · 600.01–600.01 LSB при PGA 1 · 65.0° ± 0.0°",
            ),
        ] {
            ui.app.open_balance_run(ChartRun {
                filename:        rec.filename.clone(),
                preview:         crate::strip::RunPreview {
                    window,
                    channel: Channel::Ch1,
                },
                sample_interval: None,
            });
            assert_interval(&ui.frame(Vec::new()), expected);
        }
    }

    #[test]
    fn run_window_speed_change_panel_uses_only_complete_revolutions() {
        let dir = tempfile::tempdir().unwrap();
        let rec = steady_rig::recording_with_rpm_range();
        let path = dir.path().join(&rec.filename);
        write_parquet(&path, &rec);
        let rec = load_recording(&path, None);
        let window = rec.selection.clone().unwrap();
        let limits = RunLimits::default();
        let channel = Channel::Ch0;
        let (run, bounds, revolutions) =
            measure_recording_with_revolutions(&rec, Some(&window), limits, channel).unwrap();
        let (_, _, all_revolutions) =
            measure_recording_with_revolutions(&rec, None, limits, channel).unwrap();

        let rpms = || revolutions.iter().map(|rev| rev.rpm.as_f64());
        let min = rpms().min_by(f64::total_cmp).unwrap();
        let max = rpms().max_by(f64::total_cmp).unwrap();
        let mean = rpms().sum::<f64>() / revolutions.len() as f64;
        let cv =
            (rpms().map(|rpm| (rpm - mean).powi(2)).sum::<f64>() / revolutions.len() as f64).sqrt() / mean;
        assert!(min < mean && mean < max);
        assert_eq!((run.rpm_min.as_f64(), run.rpm_max.as_f64()), (min, max));
        assert!((run.rpm.as_f64() - mean).abs() < 1e-9);
        assert!((run.rpm_cv - cv).abs() < 1e-12);
        let change = revolutions.last().unwrap().rpm.as_f64() - revolutions[0].rpm.as_f64();
        assert_eq!(run.rpm_change.as_f64(), change);
        assert!(change < 0.0);
        let edge = |time| {
            all_revolutions
                .iter()
                .find(|rev| rev.bounds.t_from < time && time < rev.bounds.t_to)
                .unwrap()
        };
        let left = edge(window.t_from);
        let right = edge(window.t_to);
        assert_eq!(left.bounds.t_to, bounds.t_from);
        assert_eq!(right.bounds.t_from, bounds.t_to);
        assert!(left.rpm.as_f64() > max && right.rpm.as_f64() < min);

        let speed = format!(
            "{mean:.1} ({min:.1}–{max:.1}) об/мин · {} обор. · CV {:.2} %",
            revolutions.len(),
            cv * 100.0,
        );
        let mut shared = Shared::new();
        shared.recordings.push(rec);
        let mut ui = Harness::new(dir.path(), Arc::new(Mutex::new(shared)));
        ui.view_run(0, Some(window));
        let chart = ui.frame(Vec::new());
        let chart_speed = format!("{speed} · от начала к концу {change:+.1} об/мин");
        assert!(text_shapes(&chart).any(|shape| {
            let text = shape.galley.text();
            text.starts_with("1× ") && text.ends_with(&chart_speed)
        }));

        ui.click("Балансировка", 0);
        ui.click("Назначить", 0);
        let panel = ui.frame(Vec::new());
        assert!(text_shapes(&panel).any(|shape| {
            let text = shape.galley.text();
            text.starts_with("Готов · 1× ") && text.ends_with(&speed)
        }));
    }

    #[test]
    fn rejected_window_speed_report_on_chart_and_balance_panel() {
        let dir = tempfile::tempdir().unwrap();
        let rec = steady_rig::recording_with_selected_acceleration();
        let path = dir.path().join(&rec.filename);
        write_parquet(&path, &rec);
        let rec = load_recording(&path, None);
        let window = rec.selection.clone().unwrap();
        let (_, bounds, revolutions) = measure_recording_with_revolutions(
            &rec,
            Some(&window),
            RunLimits::new(0.5, 5).unwrap(),
            Channel::Ch0,
        )
        .unwrap();
        assert!(bounds.t_from > window.t_from && bounds.t_to < window.t_to);
        let speed = steady_rig::speed_report_from_revolutions(revolutions.iter().map(|rev| rev.rpm.as_f64()));
        let expected = format!("нестационарное окно · {speed} при пределе 1.00 %");

        let mut shared = Shared::new();
        shared.recordings.push(rec);
        let mut ui = Harness::new(dir.path(), Arc::new(Mutex::new(shared)));
        ui.view_run(0, Some(window));
        let chart = ui.frame(Vec::new());
        let chart_label = format!("Оценка 1× · {expected}");
        assert!(text_shapes(&chart).any(|shape| shape.galley.text() == chart_label));

        ui.click("Балансировка", 0);
        ui.click("Назначить", 0);
        let panel = ui.frame(Vec::new());
        let panel_label = format!("Пуск отклонён · запись 001.parquet: {expected}");
        assert!(text_shapes(&panel).any(|shape| shape.galley.text() == panel_label));
    }

    #[test]
    fn run_amplitude_extrema_links_focus_complete_revolutions() {
        let dir = tempfile::tempdir().unwrap();
        let rec = steady_rig::recording_with_run_amplitude_extrema();
        let path = dir.path().join(&rec.filename);
        write_parquet(&path, &rec);
        let rec = load_recording(&path, None);
        let window = rec.selection.clone().unwrap();
        let (_, _, rows) =
            measure_recording_with_revolutions(&rec, Some(&window), RunLimits::default(), Channel::Ch0)
                .unwrap();
        let mut shared = Shared::new();
        shared.recordings.push(rec);
        let mut ui = Harness::new(dir.path(), Arc::new(Mutex::new(shared)));
        ui.view_run(0, Some(window.clone()));
        ui.click(&format!("Обороты в оценке 1× · CH0 · {}", rows.len()), 0);

        for (label, row, from, to) in [
            ("Минимум", &rows[1], 0.06, 0.08),
            ("Максимум", &rows[2], 0.08, 0.10),
        ] {
            ui.click(&format!("{label} амплитуды 1× · {}", row.amplitude_label()), 0);
            let output = ui.frame(Vec::new());
            let estimate = ui.app.run_estimate.as_ref().unwrap();
            let focused = estimate.focused_run_range.as_ref().unwrap();
            assert_eq!((focused.t_from, focused.t_to), (from, to));
            assert_eq!(ui.app.chart.locked_cursor_t, Some(from.midpoint(to)));
            assert_eq!(estimate.window, window);
            assert_eq!(ui.app.chart.visible_selection(), Some(&window));
            assert_eq!(
                output
                    .shapes
                    .iter()
                    .filter(|shape| {
                        matches!(&shape.shape, egui::Shape::LineSegment { stroke, .. }
                            if stroke.color == egui::Color32::from_rgb(106, 220, 181))
                    })
                    .count(),
                2
            );
        }
    }

    #[test]
    fn run_largest_rpm_step_link_marks_pair_in_the_original_window() {
        let dir = tempfile::tempdir().unwrap();
        let rec = steady_rig::recording_with_largest_rpm_step();
        let path = dir.path().join(&rec.filename);
        write_parquet(&path, &rec);
        let rec = load_recording(&path, None);
        let window = rec.selection.clone().unwrap();
        let (_, bounds, rows) =
            measure_recording_with_revolutions(&rec, Some(&window), RunLimits::default(), Channel::Ch0)
                .unwrap();
        assert!(bounds.t_from > window.t_from && bounds.t_to < window.t_to);
        let (pair, change) = rows
            .array_windows::<2>()
            .map(|pair @ [first, second]| (pair, second.rpm.as_f64() - first.rpm.as_f64()))
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .unwrap();
        let from = pair[0].bounds.t_from;
        let to = pair[1].bounds.t_to;

        let mut shared = Shared::new();
        shared.recordings.push(rec);
        let mut ui = Harness::new(dir.path(), Arc::new(Mutex::new(shared)));
        ui.view_run(0, Some(window.clone()));
        ui.click(&format!("Обороты в оценке 1× · CH0 · {}", rows.len()), 0);
        ui.click(
            &format!(
                "Наибольшее изменение между соседними оборотами · {change:+.3} об/мин · {from:.6}–{to:.6} с"
            ),
            0,
        );

        let output = ui.frame(Vec::new());
        let estimate = ui.app.run_estimate.as_ref().unwrap();
        let focused = estimate.focused_run_range.as_ref().unwrap();
        assert_eq!((focused.t_from, focused.t_to), (from, to));
        assert_eq!(ui.app.chart.locked_cursor_t, Some(from.midpoint(to)));
        assert_eq!(estimate.window, window);
        assert_eq!(ui.app.chart.visible_selection(), Some(&window));
        assert_eq!(
            output
                .shapes
                .iter()
                .filter(|shape| {
                    matches!(&shape.shape, egui::Shape::LineSegment { stroke, .. }
                        if stroke.color == egui::Color32::from_rgb(106, 220, 181))
                })
                .count(),
            2
        );
    }

    #[test]
    fn run_largest_amplitude_step_link_marks_pair_in_the_original_window() {
        let dir = tempfile::tempdir().unwrap();
        let rec = steady_rig::recording_with_largest_amplitude_step();
        let path = dir.path().join(&rec.filename);
        write_parquet(&path, &rec);
        let mut shared = Shared::new();
        shared.recordings.push(load_recording(&path, None));
        let mut ui = Harness::new(dir.path(), Arc::new(Mutex::new(shared)));
        let window = rec.selection.unwrap();
        let channel = Channel::Ch1;
        ui.app.open_balance_run(ChartRun {
            filename:        rec.filename,
            preview:         crate::strip::RunPreview {
                window: window.clone(),
                channel,
            },
            sample_interval: None,
        });
        ui.click("Обороты в оценке 1× · CH1 · 8", 0);
        let output = ui.frame(Vec::new());
        let prefix = "Наибольшее изменение амплитуды 1× между соседними оборотами · ";
        let label = text_shapes(&output)
            .map(|shape| shape.galley.text())
            .find(|label| label.starts_with(prefix))
            .unwrap();
        let (change, bounds) = label
            .strip_prefix(prefix)
            .unwrap()
            .split_once(" LSB при PGA 1 · ")
            .unwrap();
        assert_eq!(bounds, "0.100000–0.140000 с");
        assert!(change.starts_with('-') && (change.parse::<f64>().unwrap() + 2400.0).abs() < 1.0);
        ui.click(label, 0);

        let output = ui.frame(Vec::new());
        let expected = Selection {
            t_from: 0.10,
            t_to:   0.14,
        };
        let estimate = ui.app.run_estimate.as_ref().unwrap();
        assert_eq!(estimate.focused_run_range.as_ref(), Some(&expected));
        assert_eq!(
            ui.app.chart.locked_cursor_t,
            Some(expected.t_from.midpoint(expected.t_to))
        );
        assert_eq!(estimate.window, window);
        assert_eq!(estimate.channel, channel);
        assert_eq!(ui.app.chart.visible_selection(), Some(&window));
        assert_eq!(load_recording(&path, None).selection.as_ref(), Some(&window));
        assert_eq!(
            output
                .shapes
                .iter()
                .filter(|shape| {
                    matches!(&shape.shape, egui::Shape::LineSegment { stroke, .. }
                        if stroke.color == egui::Color32::from_rgb(106, 220, 181))
                })
                .count(),
            2
        );
    }

    #[test]
    fn run_largest_phase_step_link_marks_the_pair_crossing_zero() {
        let dir = tempfile::tempdir().unwrap();
        let rec = steady_rig::recording_with_largest_phase_step();
        let path = dir.path().join(&rec.filename);
        write_parquet(&path, &rec);
        let rec = load_recording(&path, None);
        let window = rec.selection.clone().unwrap();
        let mut shared = Shared::new();
        shared.recordings.push(rec);
        let mut ui = Harness::new(dir.path(), Arc::new(Mutex::new(shared)));
        ui.view_run(0, Some(window.clone()));
        ui.click("Обороты в оценке 1× · CH0 · 8", 0);
        let output = ui.frame(Vec::new());
        let prefix = "Наибольший скачок фазы 1× между соседними оборотами · ";
        let label = text_shapes(&output)
            .map(|shape| shape.galley.text())
            .find(|label| label.starts_with(prefix))
            .unwrap();
        let output = ui.click(label, 0);

        let estimate = ui.app.run_estimate.as_ref().unwrap();
        let focused = estimate.focused_run_range.as_ref().unwrap();
        assert_eq!((focused.t_from, focused.t_to), (0.04, 0.08));
        assert_eq!(ui.app.chart.locked_cursor_t, Some(0.06));
        assert_eq!(estimate.window, window);
        assert_eq!(ui.app.chart.visible_selection(), Some(&window));
        assert_eq!(
            output
                .shapes
                .iter()
                .filter(|shape| {
                    matches!(&shape.shape, egui::Shape::LineSegment { stroke, .. }
                        if stroke.color == egui::Color32::from_rgb(106, 220, 181))
                })
                .count(),
            2
        );
    }

    #[test]
    fn run_largest_iq_step_link_marks_earlier_pair_without_changing_window() {
        let dir = tempfile::tempdir().unwrap();
        let rec = steady_rig::recording_with_largest_iq_step();
        let path = dir.path().join(&rec.filename);
        write_parquet(&path, &rec);
        let mut shared = Shared::new();
        shared.recordings.push(load_recording(&path, None));
        let mut ui = Harness::new(dir.path(), Arc::new(Mutex::new(shared)));
        let window = rec.selection.unwrap();
        let channel = Channel::Ch1;
        ui.app.open_balance_run(ChartRun {
            filename:        rec.filename,
            preview:         crate::strip::RunPreview {
                window: window.clone(),
                channel,
            },
            sample_interval: None,
        });
        ui.click("Обороты в оценке 1× · CH1 · 8", 0);
        let output = ui.frame(Vec::new());
        let prefix = "Наибольшее изменение IQ-вектора 1× между соседними оборотами · ";
        let label = text_shapes(&output)
            .map(|shape| shape.galley.text())
            .find(|label| label.starts_with(prefix))
            .unwrap();
        let (distance, bounds) = label
            .strip_prefix(prefix)
            .unwrap()
            .split_once(" LSB при PGA 1 · ")
            .unwrap();
        assert!((distance.parse::<f64>().unwrap() - 1200.0).abs() < 1.0);
        assert_eq!(bounds, "0.060000–0.100000 с");
        let output = ui.click(label, 0);

        let expected = Selection {
            t_from: 0.06,
            t_to:   0.10,
        };
        let estimate = ui.app.run_estimate.as_ref().unwrap();
        assert_eq!(estimate.focused_run_range.as_ref(), Some(&expected));
        assert_eq!(
            ui.app.chart.locked_cursor_t,
            Some(expected.t_from.midpoint(expected.t_to))
        );
        assert_eq!(estimate.window, window);
        assert_eq!(estimate.channel, channel);
        assert_eq!(ui.app.chart.visible_selection(), Some(&window));
        assert_eq!(load_recording(&path, None).selection.as_ref(), Some(&window));
        assert_eq!(
            output
                .shapes
                .iter()
                .filter(|shape| {
                    matches!(&shape.shape, egui::Shape::LineSegment { stroke, .. }
                        if stroke.color == egui::Color32::from_rgb(106, 220, 181))
                })
                .count(),
            2
        );
    }

    #[test]
    fn evaluated_window_navigation_preserves_the_assigned_window_and_channel() {
        let dir = tempfile::tempdir().unwrap();
        let mut rec = steady_rig::recording_with_partial_window_edges();
        let stored = Selection {
            t_from: 0.02,
            t_to:   0.04,
        };
        rec.selection = Some(stored.clone());
        for sample in &mut rec.samples {
            sample.ch1 = sample.ch0;
        }
        let path = dir.path().join(&rec.filename);
        write_parquet(&path, &rec);
        let mut shared = Shared::new();
        shared.recordings.push(load_recording(&path, None));
        let mut ui = Harness::new(dir.path(), Arc::new(Mutex::new(shared)));
        let window = steady_rig::PARTIAL_WINDOW_CASES[0].0.clone();
        let channel = Channel::Ch1;
        ui.app.open_balance_run(ChartRun {
            filename:        rec.filename,
            preview:         crate::strip::RunPreview {
                window: window.clone(),
                channel,
            },
            sample_interval: None,
        });
        ui.click("В оценке 1× · 0.160000 с · 85.11 % окна", 0);
        let output = ui.frame(Vec::new());

        let expected = Selection {
            t_from: 0.04,
            t_to:   0.20,
        };
        let estimate = ui.app.run_estimate.as_ref().unwrap();
        assert_eq!(estimate.focused_run_range.as_ref(), Some(&expected));
        assert_eq!(ui.app.chart.locked_cursor_t, Some(expected.t_from.midpoint(expected.t_to)));
        assert_eq!(estimate.window, window);
        assert_eq!(estimate.channel, channel);
        assert_eq!(ui.app.chart.visible_selection(), Some(&window));
        assert_eq!(ui.app.chart.selection.as_ref(), Some(&stored));
        assert_eq!(load_recording(&path, None).selection, Some(stored));

        let bounds: Vec<_> = output
            .shapes
            .iter()
            .filter_map(|shape| {
                let egui::Shape::LineSegment { points, stroke } = &shape.shape else {
                    return None;
                };
                (stroke.color == egui::Color32::from_rgb(106, 220, 181)).then(|| {
                    let rect = shape.clip_rect;
                    (points[0].x - rect.left()) / rect.width()
                })
            })
            .collect();
        assert_eq!(bounds.len(), 2);
        assert!((bounds[0] - 1.0 / 12.0).abs() < 0.01, "{bounds:?}");
        assert!((bounds[1] - 11.0 / 12.0).abs() < 0.01, "{bounds:?}");
    }

    #[test]
    fn chart_jumps_to_run_revolution_without_changing_the_estimate() {
        let dir = tempfile::tempdir().unwrap();
        let mut rec = recording_with_saturated_plateau();
        let stored = window_between(BASE + REV, BOUNDARY - REV);
        rec.selection = Some(stored.clone());
        let path = dir.path().join(&rec.filename);
        write_parquet(&path, &rec);
        let rec = load_recording(&path, None);
        let window = window_between(BOUNDARY, BOUNDARY + 7 * REV);
        let channel = Channel::Ch1;
        let (expected, _, rows) =
            measure_recording_with_revolutions(&rec, Some(&window), RunLimits::default(), channel).unwrap();
        let target = window_between(BOUNDARY + REV, BOUNDARY + 2 * REV);
        let saturated = rows
            .iter()
            .find(|row| {
                (row.bounds.t_from - target.t_from).abs() < 1e-6
                    && (row.bounds.t_to - target.t_to).abs() < 1e-6
            })
            .expect("ожидался оборот с насыщением");
        let label = saturated.to_string();
        assert!(label.ends_with("число предельных отсчётов 2"), "{label}");

        let filename = rec.filename.clone();
        let mut shared = Shared::new();
        shared.recordings.push(rec);
        let mut ui = Harness::new(dir.path(), Arc::new(Mutex::new(shared)));
        ui.app.open_balance_run(ChartRun {
            filename,
            preview:         crate::strip::RunPreview {
                window: window.clone(),
                channel,
            },
            sample_interval: None,
        });
        ui.click(&format!("Обороты в оценке 1× · CH1 · {}", rows.len()), 0);
        ui.click(&label, 0);
        let output = ui.frame(Vec::new());

        let estimate = ui.app.run_estimate.as_ref().unwrap();
        assert_eq!(estimate.window, window);
        assert_eq!(estimate.channel, channel);
        assert_eq!(estimate.result.as_ref().unwrap().0.vector, expected.vector);
        assert_eq!(estimate.focused_run_range.as_ref(), Some(&saturated.bounds));
        assert_eq!(ui.app.chart.visible_selection(), Some(&window));
        assert_eq!(ui.app.chart.selection.as_ref(), Some(&stored));
        assert_eq!(
            ui.app.chart.locked_cursor_t,
            Some(saturated.bounds.t_from.midpoint(saturated.bounds.t_to))
        );
        assert_eq!(load_recording(&path, None).selection, Some(stored));

        let boundaries: Vec<_> = output
            .shapes
            .iter()
            .filter_map(|shape| {
                match &shape.shape {
                    egui::Shape::LineSegment { points, stroke }
                        if stroke.color == egui::Color32::from_rgb(106, 220, 181) =>
                    {
                        let rect = shape.clip_rect;
                        Some((points[0].x - rect.left()) / rect.width())
                    }
                    _ => None,
                }
            })
            .collect();
        assert_eq!(boundaries.len(), 2);
        assert!((boundaries[0] - 1.0 / 12.0).abs() < 0.01, "{boundaries:?}");
        assert!((boundaries[1] - 11.0 / 12.0).abs() < 0.01, "{boundaries:?}");
    }

    #[test]
    fn steady_window_list_shows_iq_spread_on_chart_channel() {
        let dir = tempfile::tempdir().unwrap();
        let mut rec = recording_with_gain_change();
        for sample in &mut rec.samples {
            if sample.tick >= BOUNDARY && ((sample.tick - BOUNDARY) / REV) % 2 == 1 {
                sample.ch1.0 = -sample.ch1.0;
            }
        }
        let path = dir.path().join(&rec.filename);
        write_parquet(&path, &rec);
        let rec = load_recording(&path, None);
        let bounds = [
            window_between(BASE + REV, BOUNDARY - REV),
            window_between(BOUNDARY + REV, END),
        ];
        let [steady, alternating] = bounds
            .each_ref()
            .map(|w| measure_run(&rec, w, Channel::Ch1).unwrap());
        for run in [steady, alternating] {
            assert!((run.rpm.as_f64() - 3000.0).abs() < 0.01);
        }
        assert!((steady.vector.amplitude - 600.0).abs() < 0.2);
        assert!(steady.iq_std < 0.01);
        assert!((alternating.vector.amplitude - 600.0 / 11.0).abs() < 0.2);
        assert!((alternating.iq_std - 600.0 * (12.0_f64 / 11.0).sqrt()).abs() < 0.2);

        let mut shared = Shared::new();
        shared.recordings.push(rec);
        let mut ui = Harness::new(dir.path(), Arc::new(Mutex::new(shared)));
        ui.view_run(0, None);
        ui.app.chart.open_run(
            crate::strip::RunPreview {
                window:  bounds[0].clone(),
                channel: Channel::Ch1,
            },
            bounds[1].t_to,
        );
        ui.click("Найти стационарное окно", 0);
        let output = ui.frame(Vec::new());
        let labels = bounds
            .each_ref()
            .into_iter()
            .zip([steady, alternating])
            .map(|(bounds, run)| {
                format!(
                    "{:.3}–{:.3} с · CH1\n{run}\nРадиус разброса IQ {:.2} LSB при PGA 1",
                    bounds.t_from, bounds.t_to, run.iq_std
                )
            })
            .collect::<Vec<_>>();
        let visible = text_shapes(&output)
            .map(|shape| shape.galley.job.text.as_str())
            .collect::<Vec<_>>();
        assert!(
            labels.iter().all(|label| visible.contains(&label.as_str())),
            "{visible:?}"
        );
        assert_eq!(
            visible
                .iter()
                .filter(|text| **text == "Фаза 1× ненадёжна")
                .count(),
            1
        );
        for (index, label) in labels.iter().enumerate() {
            ui.click(label, 0);
            ui.frame(Vec::new());
            let estimate = ui.app.run_estimate.as_ref().unwrap();
            assert_eq!(estimate.channel, Channel::Ch1);
            assert_eq!(estimate.window, bounds[index]);
            let (run, _) = estimate.result.as_ref().unwrap();
            let expected = [steady, alternating][index];
            assert_eq!(run.vector, expected.vector);
            assert_eq!(run.iq_std, expected.iq_std);
        }
    }

    #[test]
    fn balance_panel_matches_initial_rpm_for_trial_and_control() {
        let dir = tempfile::tempdir().unwrap();
        let dir = dir.path();
        let initial = super::steady_rig::recording_with_two_plateaus();
        let mut trial = super::steady_rig::recording_with_continuous_plateaus();
        trial.filename = "trial.parquet".into();
        let mut control = super::steady_rig::recording_with_two_plateaus();
        control.filename = "control.parquet".into();
        let mut shared = Shared::new();
        for rec in [initial, trial, control, recording_with_gain_change()] {
            let path = dir.join(&rec.filename);
            write_parquet(&path, &rec);
            shared.recordings.push(load_recording(&path, None));
        }
        let reference = Rpm::new(1500.0);
        let expected = [1, 2].map(|index| {
            measure_recording(
                &shared.recordings[index],
                None,
                RunLimits::default().with_reference_rpm(reference),
                [Channel::Ch0],
            )
            .unwrap()
        });
        let shared = Arc::new(Mutex::new(shared));
        let mut ui = Harness::new(dir, shared.clone());
        let [_, initial_window] = super::steady_rig::plateau_windows();
        ui.view_run(0, Some(initial_window.clone()));
        ui.click("Балансировка", 0);
        ui.click("Назначить", 0);

        let manual = Selection {
            t_from: 0.020,
            t_to:   2.500,
        };
        ui.view_run(1, Some(manual.clone()));
        ui.click("Назначить", 1);
        assert_eq!(
            ui.app.balance.with_trial.assigned.as_ref().unwrap().window,
            manual
        );

        for ((index, filename), ([expected], bounds)) in [(1, "trial.parquet"), (2, "control.parquet")]
            .into_iter()
            .zip(expected)
        {
            ui.view_run(index, Some(manual.clone()));
            ui.click("⋯", index - 1);
            ui.click("Подобрать по оборотам", 0);
            assert_eq!(ui.app.chart.selection.as_ref(), Some(&bounds));
            let slot = if index == 1 {
                &ui.app.balance.with_trial
            } else {
                &ui.app.balance.control
            };
            let assigned = slot.assigned.as_ref().unwrap();
            assert_eq!(assigned.filename, filename);
            assert_eq!(assigned.window, bounds);
            let run = slot.measurement(Channel::Ch0).unwrap();
            assert_eq!(run.rpm, expected.rpm);
            assert_eq!(run.vector, expected.vector);
            assert!((run.rpm.as_f64() - reference.as_f64()).abs() <= 15.0, "{run}");
        }
        let control = &ui.app.balance.control;
        assert_eq!(control.assigned.as_ref().unwrap().window, initial_window);
        let run = control.measurement(Channel::Ch0).unwrap();
        assert!((run.vector.amplitude - 700.0).abs() < 0.2, "{run}");
        assert!((run.vector.phase + 0.4).abs() < 0.001, "{run}");

        let previous_control = ui.app.balance.control.assigned.clone();
        let previous_selection = window_between(BASE + REV, BOUNDARY - REV);
        ui.view_run(3, Some(previous_selection.clone()));
        ui.click("⋯", 1);
        ui.click("Подобрать по оборотам", 0);
        assert_eq!(ui.app.chart.selection, Some(previous_selection));
        assert_eq!(ui.app.balance.control.assigned, previous_control);
        assert!(text_shapes(&ui.frame(Vec::new())).any(|shape| {
            let text = &shape.galley.job.text;
            text.contains("Контрольный · Поиск окна")
                && text.contains("±1.0 % от 1500.0 об/мин")
                && text.contains("ближайшее стационарное плато 3000.0 об/мин (+100.00 %)")
        }));
    }

    #[test]
    fn chart_reports_saturation_in_the_viewed_channel_and_plateau() {
        const WARNING: &str = "Насыщение ADS1256 · число предельных отсчётов 2";
        let dir = tempfile::tempdir().unwrap();
        let rec = recording_with_saturated_plateau();
        let path = dir.path().join(&rec.filename);
        write_parquet(&path, &rec);
        let rec = load_recording(&path, None);
        let clean = window_between(BASE + REV, BOUNDARY - REV);
        let saturated = window_between(BOUNDARY + REV, END);
        let clean_run = measure_run(&rec, &clean, Channel::Ch1).unwrap();
        let mut shared = Shared::new();
        shared.recordings.push(rec);
        let mut ui = Harness::new(dir.path(), Arc::new(Mutex::new(shared)));

        ui.click("Найти стационарное окно", 0);
        assert_eq!(ui.app.chart.selection.as_ref(), Some(&saturated));
        let output = ui.frame(Vec::new());
        assert!(text_shapes(&output).all(|shape| !shape.galley.job.text.contains("Насыщение ADS1256")));

        ui.app.chart.open_run(
            crate::strip::RunPreview {
                window:  saturated.clone(),
                channel: Channel::Ch1,
            },
            saturated.t_to,
        );
        let output = ui.scroll("Найти стационарное окно", -240.0);
        let labels = text_shapes(&output)
            .map(|shape| shape.galley.job.text.as_str())
            .collect::<Vec<_>>();
        let listed_window = labels
            .iter()
            .position(|text| text.starts_with("0.260–0.480 с · CH1"))
            .unwrap();
        let current_warning = format!("Оценка 1× · {WARNING}");
        assert_eq!(
            labels
                .iter()
                .filter(|text| text.contains("Насыщение ADS1256"))
                .copied()
                .collect::<Vec<_>>(),
            [current_warning.as_str(), WARNING]
        );
        assert!(labels[listed_window + 1..].contains(&WARNING));

        ui.click(
            &format!(
                "{:.3}–{:.3} с · CH1\n{clean_run}\nРадиус разброса IQ {:.2} LSB при PGA 1",
                clean.t_from, clean.t_to, clean_run.iq_std
            ),
            0,
        );
        let output = ui.frame(Vec::new());
        let estimate = ui.app.run_estimate.as_ref().unwrap();
        assert_eq!(estimate.window, clean);
        assert_eq!(estimate.channel, Channel::Ch1);
        assert_eq!(
            text_shapes(&output)
                .map(|shape| shape.galley.job.text.as_str())
                .filter(|text| text.contains("Насыщение ADS1256"))
                .collect::<Vec<_>>(),
            [WARNING]
        );
    }

    #[test]
    fn chart_run_quality_readable_at_small_height() {
        let dir = tempfile::tempdir().unwrap();
        let saturated = recording_with_saturated_plateau();
        let partial = steady_rig::recording_with_partial_window_edges();
        let mut shared = Shared::new();
        for rec in [&saturated, &partial] {
            let path = dir.path().join(&rec.filename);
            write_parquet(&path, rec);
            shared.recordings.push(load_recording(&path, None));
        }
        let mut ui = Harness::new(dir.path(), Arc::new(Mutex::new(shared)));
        ui.screen_height = 850.0;
        let open_run = |ui: &mut Harness, rec: &Recording, window, channel| {
            ui.app.open_balance_run(ChartRun {
                filename:        rec.filename.clone(),
                preview:         crate::strip::RunPreview { window, channel },
                sample_interval: None,
            });
        };
        let assert_fully_visible = |output: &egui::FullOutput, expected| {
            assert!(
                output.shapes.iter().any(|clipped| {
                    matches!(&clipped.shape, egui::Shape::Text(text) if text.galley.text() == expected
                        && clipped.clip_rect.contains_rect(text.visual_bounding_rect()))
                }),
                "строка целиком не видна после прокрутки: {expected}"
            );
        };

        let window = window_between(BOUNDARY + REV, END);
        open_run(&mut ui, &saturated, window.clone(), Channel::Ch1);
        let search = "Найти стационарное окно";
        ui.click(search, 0);
        let before = button_pos(&ui.frame(Vec::new()), search, 0);
        let output = ui.scroll_at(before, -160.0);
        assert!(button_pos(&output, search, 0).y < before.y);
        assert_eq!(ui.app.chart.visible_selection(), Some(&window));
        assert_fully_visible(
            &output,
            "Оценка 1× · Насыщение ADS1256 · число предельных отсчётов 2",
        );

        let (window, edges) = steady_rig::PARTIAL_WINDOW_CASES[0].clone();
        open_run(&mut ui, &partial, window.clone(), Channel::Ch0);
        let at_top = ui.scroll_at(before, 850.0);
        let before = button_pos(&at_top, search, 0);
        let output = ui.scroll_at(before, -120.0);
        assert!(button_pos(&output, search, 0).y < before.y);
        assert_eq!(ui.app.chart.visible_selection(), Some(&window));
        assert_fully_visible(&output, edges);
        assert!(text_shapes(&output).all(|shape| {
            !shape.galley.text().starts_with("Оценка 1× · Насыщение")
        }));
    }

    #[test]
    fn rpm_matches_show_range_warning() {
        let dir = tempfile::tempdir().unwrap();
        let mut initial = steady_rig::recording_with_two_plateaus();
        let trial = steady_rig::recording_with_speed_excursion_and_short_plateau();
        initial.filename = "initial.parquet".into();
        let [initial_window, _] = steady_rig::plateau_windows();
        let mut shared = Shared::new();
        for rec in [initial, trial] {
            let path = dir.path().join(&rec.filename);
            write_parquet(&path, &rec);
            shared.recordings.push(load_recording(&path, None));
        }
        let reference = measure_run(&shared.recordings[0], &initial_window, Channel::Ch0)
            .unwrap()
            .rpm;
        let windows = find_steady_windows(
            &shared.recordings[1],
            RunLimits::default().with_reference_rpm(reference),
        )
        .unwrap();
        let [excursion, steady] = windows.as_slice() else {
            panic!("ожидались два плато, найдено {}", windows.len());
        };
        let speed = excursion.measurement(Channel::Ch0);
        let clean_speed = steady.measurement(Channel::Ch0);
        assert!(speed.rpm.as_f64() < clean_speed.rpm.as_f64());
        assert!(speed.rpm.as_f64() > 2970.0);
        assert!(speed.rpm_min.as_f64() < 2970.0);
        assert!((2970.0..=3030.0).contains(&clean_speed.rpm_min.as_f64()));
        assert!((2970.0..=3030.0).contains(&clean_speed.rpm_max.as_f64()));

        let mut ui = Harness::new(dir.path(), Arc::new(Mutex::new(shared)));
        ui.view_run(0, Some(initial_window));
        ui.click("Балансировка", 0);
        ui.click("Назначить", 0);
        ui.view_run(1, None);
        ui.click("⋯", 0);
        ui.click("Подобрать по оборотам", 0);
        assert_eq!(ui.app.chart.visible_selection(), Some(&steady.bounds));
        let output = ui.frame(Vec::new());
        let rows = text_shapes(&output)
            .map(|shape| shape.galley.text())
            .filter(|text| text.contains(" · от начальных оборотов "))
            .collect::<Vec<_>>();
        let [excursion_label, steady_label] = rows.as_slice() else {
            panic!("ожидались две строки подбора, показаны {rows:?}");
        };
        let delta = (speed.rpm.as_f64() / reference.as_f64() - 1.0) * 100.0;
        assert!(excursion_label.starts_with(&format!(
            "{:.3}–{:.3} с · от начальных оборотов {delta:+.2} %\nчасть оборотов вне допуска ±1.0 % от 3000.0 об/мин · диапазон {:.1}–{:.1} об/мин\n",
            excursion.bounds.t_from,
            excursion.bounds.t_to,
            speed.rpm_min.as_f64(),
            speed.rpm_max.as_f64(),
        )));
        assert!(steady_label.starts_with(&format!(
            "{:.3}–{:.3} с · от начальных оборотов +0.00 %\nch0 · ",
            steady.bounds.t_from, steady.bounds.t_to,
        )));
        assert!(!steady_label.contains("вне допуска"));
        ui.click(excursion_label, 0);
        assert_eq!(ui.app.chart.visible_selection(), Some(&excursion.bounds));
        assert_eq!(
            ui.app.balance.with_trial.assigned.unwrap().window,
            excursion.bounds
        );
    }

    #[test]
    fn prefer_unsaturated_rpm_match_in_balance_panel() {
        let dir = tempfile::tempdir().unwrap();
        let initial = steady_rig::recording_with_two_plateaus();
        let trial = steady_rig::recording_with_saturated_long_rpm_match();
        let [long, _] = steady_rig::plateau_windows();
        let short = Selection {
            t_from: 0.560,
            t_to:   0.680,
        };
        let mut shared = Shared::new();
        for rec in [initial, trial] {
            let path = dir.path().join(&rec.filename);
            write_parquet(&path, &rec);
            shared.recordings.push(load_recording(&path, None));
        }
        let mut ui = Harness::new(dir.path(), Arc::new(Mutex::new(shared)));
        ui.view_run(0, Some(long.clone()));
        ui.click("Балансировка", 0);
        ui.click("Назначить", 0);
        ui.view_run(1, None);
        for (channel, expected) in [("ch0", &long), ("ch1", &short)] {
            if channel == "ch1" {
                ui.click(channel, 0);
            }
            ui.click("⋯", 0);
            ui.click("Подобрать по оборотам", 0);
            let slot = &ui.app.balance.with_trial;
            assert_eq!(&slot.assigned.as_ref().unwrap().window, expected);
            assert_eq!(ui.app.chart.visible_selection(), Some(expected));
        }
    }

    #[test]
    fn rpm_match_saturated_revolution_count_in_balance_panel() {
        let dir = tempfile::tempdir().unwrap();
        let initial = steady_rig::recording_with_two_plateaus();
        let trial = steady_rig::recording_with_rpm_match_saturated_revolutions();
        let [long, _] = steady_rig::plateau_windows();
        let short = Selection {
            t_from: 0.560,
            t_to:   0.680,
        };
        let mut shared = Shared::new();
        for rec in [initial, trial] {
            let path = dir.path().join(&rec.filename);
            write_parquet(&path, &rec);
            shared.recordings.push(load_recording(&path, None));
        }
        let mut ui = Harness::new(dir.path(), Arc::new(Mutex::new(shared)));
        ui.view_run(0, Some(long.clone()));
        ui.click("Балансировка", 0);
        ui.click("Назначить", 0);
        ui.view_run(1, None);

        for (channel, expected, counts) in [
            (
                "ch0",
                &short,
                [
                    "1 из 10 · Насыщение ADS1256 · число предельных отсчётов 1",
                    "0 из 6",
                ],
            ),
            (
                "ch1",
                &long,
                [
                    "2 из 10 · Насыщение ADS1256 · число предельных отсчётов 2",
                    "0 из 6 · Насыщение ADS1256 · число предельных отсчётов 1",
                ],
            ),
        ] {
            if channel == "ch1" {
                ui.click(channel, 0);
            }
            ui.click("⋯", 0);
            ui.click("Подобрать по оборотам", 0);
            assert_eq!(ui.app.chart.visible_selection(), Some(expected));
            let output = ui.frame(Vec::new());
            let rows: Vec<_> = text_shapes(&output)
                .map(|shape| shape.galley.text())
                .filter(|text| text.contains(" · от начальных оборотов "))
                .collect();
            assert_eq!(rows.len(), 2, "{rows:?}");
            for (row, (bounds, count)) in rows.iter().zip([&long, &short].into_iter().zip(counts)) {
                assert!(
                    row.starts_with(&format!("{:.3}–{:.3} с", bounds.t_from, bounds.t_to)),
                    "{row}"
                );
                assert!(row.contains(&format!("\n{channel} · ")), "{row}");
                assert!(
                    row.ends_with(&format!("Полные обороты с насыщением ADS1256 · {count}")),
                    "{row}"
                );
            }
        }
    }

    #[test]
    fn balance_panel_assigns_shorter_matching_plateau() {
        const WARNING: &str = "Насыщение ADS1256 · число предельных отсчётов 2";
        let dir = tempfile::tempdir().unwrap();
        let initial = super::steady_rig::recording_with_two_plateaus();
        let trial = super::steady_rig::recording_with_matching_plateaus();
        let filename = trial.filename.clone();
        let [long, off_speed] = super::steady_rig::plateau_windows();
        let short = Selection {
            t_from: 0.560,
            t_to:   0.680,
        };
        let mut shared = Shared::new();
        for rec in [initial, trial] {
            let path = dir.path().join(&rec.filename);
            write_parquet(&path, &rec);
            shared.recordings.push(load_recording(&path, None));
        }
        let [long_run, short_run] =
            [&long, &short].map(|window| measure_run(&shared.recordings[1], window, Channel::Ch0).unwrap());
        let [long_label, short_label] = [(&long, long_run), (&short, short_run)].map(|(bounds, run)| {
            format!(
                "{:.3}–{:.3} с · от начальных оборотов +0.00 %\nch0 · {run} · разброс IQ {:.2} LSB · Полные обороты с насыщением ADS1256 · 0 из {}",
                bounds.t_from, bounds.t_to, run.iq_std, run.revolutions
            )
        });
        let [long_ch1_label, short_ch1_label] = [(&long, 0), (&short, 1)].map(|(bounds, saturated)| {
            let run = measure_run(&shared.recordings[1], bounds, Channel::Ch1).unwrap();
            format!(
                "{:.3}–{:.3} с · от начальных оборотов +0.00 %\nch1 · {run} · разброс IQ {:.2} LSB · Полные обороты с насыщением ADS1256 · {saturated} из {}",
                bounds.t_from, bounds.t_to, run.iq_std, run.revolutions
            )
        });
        let short_ch1_label = format!("{short_ch1_label} · {WARNING}");
        assert_eq!(long_run.revolutions, 10);
        assert_eq!(short_run.revolutions, 6);
        assert!((short_run.rpm.as_f64() - 3000.0).abs() < 0.01);
        assert!((short_run.vector.amplitude - 900.0).abs() < 0.5);
        assert!((short_run.iq_std - 300.0 * (6.0_f64 / 5.0).sqrt()).abs() < 0.5);

        let mut ui = Harness::new(dir.path(), Arc::new(Mutex::new(shared)));
        ui.view_run(0, Some(long.clone()));
        ui.click("Балансировка", 0);
        ui.click("Назначить", 0);
        ui.view_run(1, None);
        ui.click("⋯", 0);
        ui.click("Подобрать по оборотам", 0);
        assert_eq!(ui.app.chart.selection.as_ref(), Some(&long));
        let output = ui.frame(Vec::new());
        let visible = text_shapes(&output)
            .map(|shape| shape.galley.job.text.as_str())
            .collect::<Vec<_>>();
        assert!(visible.contains(&long_label.as_str()), "{visible:?}");
        assert!(visible.contains(&short_label.as_str()), "{visible:?}");
        assert!(visible.iter().all(|label| !label.contains("Насыщение ADS1256")));
        let off_speed_label = format!("{:.3}–{:.3} с", off_speed.t_from, off_speed.t_to);
        assert!(
            !visible.iter().any(|label| label.starts_with(&off_speed_label)),
            "{visible:?}"
        );

        let warnings = |output: &egui::FullOutput| {
            text_shapes(output)
                .map(|shape| &shape.galley.job.text)
                .filter(|text| text.contains("Насыщение ADS1256"))
                .cloned()
                .collect::<Vec<_>>()
        };
        ui.click("ch1", 0);
        assert_eq!(ui.app.balance.with_trial.assigned.as_ref().unwrap().window, long);
        assert_eq!(warnings(&ui.frame(Vec::new())), [short_ch1_label.clone()]);
        ui.click(&short_ch1_label, 0);
        assert_eq!(ui.app.balance.with_trial.assigned.as_ref().unwrap().window, short);
        let output = ui.frame(Vec::new());
        assert!(
            warnings(&output).contains(&format!("Пробный · {filename} · 0.560–0.680 с · ch1 · {WARNING}"))
        );
        ui.click(&long_ch1_label, 0);
        assert_eq!(ui.app.chart.visible_selection(), Some(&long));
        assert_eq!(warnings(&ui.frame(Vec::new())), [short_ch1_label]);

        ui.click("ch0", 0);
        ui.click(&short_label, 0);
        ui.frame(Vec::new());
        let slot = &ui.app.balance.with_trial;
        let assigned = slot.assigned.as_ref().unwrap();
        assert_eq!(assigned.filename, filename);
        assert_eq!(assigned.window, short);
        assert_eq!(slot.measurement(Channel::Ch0).unwrap().vector, short_run.vector);
        assert_eq!(ui.app.chart.visible_selection(), Some(&short));
        let estimate = ui.app.run_estimate.as_ref().unwrap();
        assert_eq!(estimate.recording, 1);
        assert_eq!(estimate.window, short);
        let (measured, _) = estimate.result.as_ref().unwrap();
        assert_eq!(measured.vector, short_run.vector);

        ui.view_run(0, Some(long));
        let output = ui.frame(Vec::new());
        assert!(!text_shapes(&output).any(|shape| shape.galley.job.text == short_label));
        assert_eq!(ui.app.balance.with_trial.assigned.as_ref().unwrap().window, short);
    }

    #[test]
    fn balance_overlapping_run_windows_in_panel() {
        let temp = tempfile::tempdir().unwrap();
        let dir = temp.path();
        let rec = rig::recording(2, "010.parquet", 5, |phase| [900.0 * phase.cos(), 600.0 * phase.sin()]);
        let path = dir.join(&rec.filename);
        write_parquet(&path, &rec);
        let mut shared = Shared::new();
        shared.recordings.push(load_recording(&path, None));
        let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
        let window = |t_from, t_to| Some(Selection { t_from, t_to });
        let warnings = |output: &egui::FullOutput| {
            text_shapes(output)
                .map(|shape| shape.galley.text())
                .filter(|line| line.starts_with("Пересечение окон пусков"))
                .map(str::to_owned)
                .collect::<Vec<_>>()
        };

        ui.click("Балансировка", 0);
        ui.view_run(0, window(0.04, 0.26));
        ui.click("Назначить", 0);
        ui.view_run(0, window(0.20, 0.44));
        ui.click("Назначить", 1);
        ui.view_run(0, window(0.40, 0.58));
        ui.click("Назначить", 2);
        let rows = warnings(&ui.frame(Vec::new()));
        assert_eq!(rows.len(), 2, "{rows:?}");
        assert!(rows[0].ends_with("0.200000–0.260000 с"));
        assert!(rows[1].ends_with("0.400000–0.440000 с"));
        ui.view_run(0, window(0.26, 0.40));
        ui.click("Назначить", 1);
        assert!(warnings(&ui.frame(Vec::new())).is_empty());

        ui.click("Две плоскости", 0);
        ui.view_run(0, window(0.04, 0.26));
        ui.click("Назначить", 0);
        let output = ui.frame(Vec::new());
        assert!(warnings(&output).is_empty());
        for support in ["Опора 1 · ch0 · 1×", "Опора 2 · ch1 · 1×"] {
            assert!(text_shapes(&output).any(|shape| shape.galley.text().starts_with(support)));
        }
        ui.view_run(0, window(0.20, 0.44));
        ui.click("Назначить", 1);
        let rows = warnings(&ui.frame(Vec::new()));
        assert_eq!(rows.len(), 2, "{rows:?}");
        assert!(rows[0].contains("ch0") && rows[1].contains("ch1"), "{rows:?}");
    }

    #[test]
    fn chart_and_balance_show_capture_integrity() {
        let dir = tempfile::tempdir().unwrap();
        let dir = dir.path();
        let mut rec = recording_with_gain_change();
        let start = BASE + REV;
        let end = BOUNDARY - 8000;
        let valid = window_between(start, end);
        let crossing = window_between(start, BOUNDARY);
        rec.filename = "010.parquet".into();
        rec.selection = Some(crossing.clone());
        let mut legacy = legacy_recording(&rec);
        legacy.filename = "011.parquet".into();
        legacy.selection = Some(valid.clone());
        for sample in &mut legacy.samples {
            sample.ch0.0 *= 2;
        }
        let mut shared = Shared::new();
        for recording in [rec, legacy] {
            let path = dir.join(&recording.filename);
            write_parquet(&path, &recording);
            shared.recordings.push(load_recording(&path, None));
        }

        let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
        let contains = |output: &egui::FullOutput, text: &str| {
            text_shapes(output).any(|shape| shape.galley.job.text.contains(text))
        };
        let verified_ticks = format!("тики окна {start}–{end}");
        let refused_ticks = format!("тики окна {start}–{BOUNDARY}");
        let hint = "не позднее 0.239500 с или начните с 0.240000 с";

        ui.view_run(0, Some(crossing.clone()));
        let chart = ui.frame(Vec::new());
        assert!(contains(&chart, "Окно отклонено проверкой целостности"));
        assert!(contains(&chart, &refused_ticks));
        assert!(contains(&chart, hint));
        assert!(!ui.app.rec_mean_1x.contains_key(&0));

        ui.click("Балансировка", 0);
        ui.click("Назначить", 0);
        ui.view_run(1, Some(valid.clone()));
        let panel = ui.frame(Vec::new());
        assert!(contains(&panel, "Целостность неизвестна"));
        assert!(contains(&panel, "Пуск отклонён"));
        assert!(contains(&panel, "смена эпохи или настроек"));
        assert!(contains(&panel, &refused_ticks));
        assert!(contains(&panel, hint));
        assert!(ui.app.balance.report.is_none());
        ui.click("Назначить", 1);
        ui.app.balance.mass = "3".into();
        ui.app.balance.angle = "60".into();
        ui.click("Рассчитать", 0);
        let panel = ui.frame(Vec::new());
        assert!(contains(&panel, "Начальный пуск"));
        assert!(contains(&panel, "назначьте пуск заново"));
        assert!(contains(&panel, &refused_ticks));
        assert!(contains(&panel, hint));
        assert!(ui.app.balance.report.is_none());

        ui.view_run(0, Some(valid));
        assert!(contains(
            &ui.frame(Vec::new()),
            &format!("Целостность подтверждена · {verified_ticks}")
        ));
        ui.click("Назначить", 0);
        let panel = ui.frame(Vec::new());
        assert_shown_amplitudes(&panel, "Готов · 1× ", &[1200.0, 2400.0]);
        assert!(contains(&panel, "34.4°"));
        assert!(contains(&panel, "3000.0 (3000.0–3000.0) об/мин · 10 обор."));
        assert!(!contains(&panel, "Пуск отклонён"));
        ui.click("ch1", 0);
        let panel = ui.frame(Vec::new());
        assert_shown_amplitudes(&panel, "Готов · 1× ", &[600.0, 600.0]);
        ui.click("ch0", 0);
        ui.click("Рассчитать", 0);
        let panel = ui.frame(Vec::new());
        assert!(contains(&panel, "Целостность неизвестна"));
        assert!(contains(&panel, "Корректирующий груз"));
        assert!(ui.app.balance.report.is_some());

        ui.name_session("Имя сеанса", "Рабочий");
        ui.click("Сохранить сеанс", 0);
        let mut session: Session =
            serde_json::from_slice(&fs::read(dir.join("balance-session--Рабочий.json")).unwrap()).unwrap();
        session.setup.initial.window = crossing;
        fs::write(dir.join(LEGACY_ONE_PLANE), serde_json::to_vec(&session).unwrap()).unwrap();
        ui.open_legacy(LEGACY_ONE_PLANE);
        let panel = ui.frame(Vec::new());
        assert!(contains(&panel, "Не удалось открыть сеанс"));
        assert!(contains(&panel, "Начальный пуск"));
        assert!(contains(&panel, &refused_ticks));
        assert_shown_amplitudes(&panel, "Готов · 1× ", &[1200.0, 2400.0]);
        assert!(ui.app.balance.report.is_some());
    }

    #[test]
    fn two_plane_panel_checks_each_support_before_calculation() {
        let dir = tempfile::tempdir().unwrap();
        let rec = recording_with_gain_change();
        let path = dir.path().join(&rec.filename);
        write_parquet(&path, &rec);
        let mut shared = Shared::new();
        shared.recordings.push(load_recording(&path, None));
        let mut ui = Harness::new(dir.path(), Arc::new(Mutex::new(shared)));
        ui.click("Балансировка", 0);
        ui.click("Две плоскости", 0);
        let valid = window_between(BOUNDARY + REV, END);
        ui.view_run(0, Some(valid));
        ui.click("Назначить", 0);
        let output = ui.frame(Vec::new());
        let contains = |output: &egui::FullOutput, text: &str| {
            text_shapes(output).any(|shape| shape.galley.job.text.contains(text))
        };
        assert_shown_amplitudes(&output, "Опора 1 · ch0 · 1× ", &[1200.0]);
        assert_shown_amplitudes(&output, "Опора 2 · ch1 · 1× ", &[600.0]);
        assert!(contains(&output, "3000.0 (3000.0–3000.0) об/мин · 11 обор."));

        ui.click("Перестановка датчика", 0);
        ui.view_run(0, Some(window_between(BASE + REV, BOUNDARY)));
        ui.click("Назначить", 1);
        ui.click("ch1", 0);
        let output = ui.frame(Vec::new());
        assert!(contains(&output, "Начальный · опора 2"));
        assert_shown_amplitudes(&output, "Готов · 1× ", &[600.0]);
        assert!(contains(&output, "Пуск отклонён"));
        assert!(contains(&output, "смена эпохи или настроек"));
        assert!(!contains(&output, "Корректирующий груз"));
    }

    #[test]
    fn assigned_run_iq_intervals_follow_channel_and_assignment() {
        let dir = tempfile::tempdir().unwrap();
        let rec = steady_rig::recording_with_run_iq_intervals();
        let path = dir.path().join(&rec.filename);
        write_parquet(&path, &rec);
        let mut shared = Shared::new();
        shared.recordings.push(load_recording(&path, None));
        let mut ui = Harness::new(dir.path(), Arc::new(Mutex::new(shared)));
        let [fast, slow] = steady_rig::plateau_windows();
        let assert_intervals = |output: &egui::FullOutput, expected: &[(&str, &str)]| {
            let intervals = text_shapes(output)
                .map(|shape| shape.galley.text())
                .filter(|text| text.contains(" · IQ ") && text.contains(" · 1× "))
                .collect::<Vec<_>>();
            assert_eq!(intervals.len(), expected.len(), "{intervals:?}");
            for (text, &(prefix, interval)) in intervals.into_iter().zip(expected) {
                assert!(text.starts_with(prefix) && text.contains(interval), "{text}");
            }
            assert!(text_shapes(output).any(|shape| shape.galley.text() == "Начальный"));
            assert!(text_shapes(output).all(|shape| !shape.galley.text().contains("Корректирующий груз")));
        };
        let ch0 = "IQ 883.80–1516.25 · 350.0° ± 15.3°";
        let ch1 = "IQ 0.00–1254.07 · фаза не определена";

        ui.view_run(0, Some(fast.clone()));
        ui.click("Балансировка", 0);
        ui.click("Назначить", 0);
        assert_intervals(&ui.frame(Vec::new()), &[("Готов · 1× 1200.02 LSB", ch0)]);
        ui.click("ch1", 0);
        assert_intervals(&ui.frame(Vec::new()), &[("Готов · 1× 199.98 LSB", ch1)]);

        ui.view_run(0, Some(slow));
        ui.click("Назначить", 0);
        assert_intervals(
            &ui.frame(Vec::new()),
            &[("Готов · 1× 600.01 LSB", "IQ 600.01–600.01 · 65.0° ± 0.0°")],
        );

        ui.click("Две плоскости", 0);
        ui.view_run(0, Some(fast));
        ui.click("Назначить", 0);
        assert_intervals(
            &ui.frame(Vec::new()),
            &[("Опора 1 · ch0 · 1×", ch0), ("Опора 2 · ch1 · 1×", ch1)],
        );
    }

    #[test]
    fn balance_run_saturated_revolution_count_panel() {
        let dir = tempfile::tempdir().unwrap();
        let rec = steady_rig::recording_with_run_saturated_revolutions();
        let path = dir.path().join(&rec.filename);
        write_parquet(&path, &rec);
        let mut shared = Shared::new();
        shared.recordings.push(load_recording(&path, None));
        let mut ui = Harness::new(dir.path(), Arc::new(Mutex::new(shared)));
        ui.app.sections.chart = false;
        ui.click("Балансировка", 0);
        ui.click("Две плоскости", 0);
        ui.view_run(0, rec.selection);
        ui.click("Назначить", 0);
        let output = ui.frame(Vec::new());
        let rows: Vec<_> = text_shapes(&output)
            .map(|shape| shape.galley.text())
            .filter(|text| text.starts_with("Полные обороты с насыщением ADS1256"))
            .collect();
        assert_eq!(
            rows,
            [
                "Полные обороты с насыщением ADS1256 · 1 из 8",
                "Полные обороты с насыщением ADS1256 · 2 из 8",
            ]
        );
    }

    #[test]
    fn run_window_evaluated_fraction_follows_balance_assignment() {
        let dir = tempfile::tempdir().unwrap();
        let rec = steady_rig::recording_with_partial_window_edges();
        let path = dir.path().join(&rec.filename);
        write_parquet(&path, &rec);
        let mut shared = Shared::new();
        shared.recordings.push(load_recording(&path, None));
        let mut ui = Harness::new(dir.path(), Arc::new(Mutex::new(shared)));
        let [(partial, partial_label), _, (exact, exact_label)] = steady_rig::PARTIAL_WINDOW_CASES;
        ui.app.sections.chart = false;
        let check = |output: &egui::FullOutput, edges, evaluated| {
            let rows: Vec<_> = text_shapes(output)
                .map(|shape| shape.galley.text())
                .filter(|text| text.starts_with("Вне оценки 1×") || text.starts_with("В оценке 1×"))
                .collect();
            assert_eq!(rows, [evaluated, edges]);
        };
        // В обоих случаях полные обороты занимают участок 0,040–0,200 с.
        let partial_duration = "В оценке 1× · 0.160000 с · 85.11 % окна";
        let exact_duration = "В оценке 1× · 0.160000 с · 100.00 % окна";
        ui.click("Балансировка", 0);
        ui.click("Две плоскости", 0);
        ui.view_run(0, Some(partial));
        ui.click("Назначить", 0);
        check(&ui.frame(Vec::new()), partial_label, partial_duration);
        ui.view_run(0, Some(exact));
        check(&ui.frame(Vec::new()), partial_label, partial_duration);
        ui.click("Назначить", 0);
        check(&ui.frame(Vec::new()), exact_label, exact_duration);
    }

    #[test]
    fn run_revolution_sample_count_range_in_panel() {
        let dir = tempfile::tempdir().unwrap();
        let rec = steady_rig::recording_with_revolution_sample_count_range();
        let path = dir.path().join(&rec.filename);
        write_parquet(&path, &rec);
        let rec = load_recording(&path, None);
        let window = rec.selection.clone();
        let counts = steady_rig::complete_revolution_sample_counts(&rec);
        assert_eq!(counts, [40, 41, 39, 38, 40, 40, 40, 40]);
        let mut shared = Shared::new();
        shared.recordings.push(rec);
        let mut ui = Harness::new(dir.path(), Arc::new(Mutex::new(shared)));
        ui.view_run(0, window);
        let output = ui.click("Обороты в оценке 1× · CH0 · 8", 0);
        let estimate = ui.app.run_estimate.as_ref().unwrap();
        let (_, revolutions) = estimate.result.as_ref().unwrap();
        assert!(
            revolutions
                .iter()
                .map(|rev| rev.iq_sample_count.as_usize())
                .eq(counts)
        );
        for label in [
            "Сэмплов в оценке 1× на полный оборот",
            "минимум 38",
            "максимум 41",
        ] {
            assert!(
                text_shapes(&output).any(|shape| shape.galley.text() == label),
                "{label}"
            );
        }
    }

    #[test]
    fn run_iq_sample_count_follows_balance_assignment() {
        let dir = tempfile::tempdir().unwrap();
        let rec = steady_rig::recording_with_partial_window_edges();
        let path = dir.path().join(&rec.filename);
        write_parquet(&path, &rec);
        let mut shared = Shared::new();
        shared.recordings.push(load_recording(&path, None));
        let mut ui = Harness::new(dir.path(), Arc::new(Mutex::new(shared)));
        ui.app.sections.chart = false;
        ui.click("Балансировка", 0);
        for (index, count) in [(0, 377), (2, 321)] {
            ui.view_run(0, Some(steady_rig::PARTIAL_WINDOW_CASES[index].0.clone()));
            ui.click("Назначить", 0);
            let expected = format!("принято сэмплов {count} · из них в оценке 1× 320 ·");
            let output = ui.frame(Vec::new());
            assert!(
                text_shapes(&output).any(|shape| shape.galley.text().contains(&expected)),
                "{expected}"
            );
        }
    }

    #[test]
    fn balance_run_sample_count_in_assigned_panel() {
        let dir = tempfile::tempdir().unwrap();
        let dir = dir.path();
        let session = two_plane_rig::sample_count_session(dir);
        fs::write(dir.join(LEGACY_TWO_PLANES), serde_json::to_vec(&session).unwrap()).unwrap();
        let mut shared = Shared::new();
        shared.recordings = session
            .setup
            .references()
            .map(|run| load_recording(&dir.join(&run.filename), None))
            .collect();
        let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
        ui.app.sections.chart = false;
        ui.screen_height = 1400.0;
        ui.click("Балансировка", 0);
        ui.click("Две плоскости", 0);
        ui.open_legacy(LEGACY_TWO_PLANES);

        let output = ui.frame(Vec::new());
        let rows: Vec<_> = text_shapes(&output)
            .map(|shape| shape.galley.text())
            .filter(|row| row.contains("· принято сэмплов "))
            .collect();
        let [first, second, _, legacy, ..] = rows.as_slice() else {
            panic!("нет сводок по обеим опорам начального и пробного пусков: {rows:?}");
        };
        assert!(first.contains("· принято сэмплов 520 ·"), "{first}");
        assert!(second.contains("· принято сэмплов 441 ·"), "{second}");
        assert!(second.starts_with("Целостность подтверждена"), "{second}");
        assert!(legacy.contains("· принято сэмплов 441 ·"), "{legacy}");
        assert!(legacy.ends_with("шкала времени восстановлена по номиналу"), "{legacy}");
    }

    #[test]
    fn run_window_sample_intervals_use_assigned_parquet_ticks() {
        let dir = tempfile::tempdir().unwrap();
        let (mut rec, assigned) = recording_with_run_sample_rate();
        // Три интервала по 17000 тиков среди 202 интервалов задают p99.
        // Максимум 20000 на неполном обороте справа уже заложен в стенде.
        for rev in 2..=4 {
            let tick = BOUNDARY + rev * REV + 16_000;
            let index = rec
                .samples
                .binary_search_by_key(&tick, |sample| sample.tick)
                .unwrap();
            rec.samples[index].tick += 1000;
        }
        let outside = BOUNDARY + 11 * REV + 48_000;
        let index = rec
            .samples
            .binary_search_by_key(&outside, |sample| sample.tick)
            .unwrap();
        rec.samples[index].tick += 7000;
        let mut legacy = legacy_recording(&rec);
        legacy.filename = "legacy.parquet".into();
        legacy.ticks_reconstructed = true;
        rec.selection = Some(window_between(BASE + REV, BOUNDARY - 8000));
        let mut shared = Shared::new();
        for recording in [rec, legacy] {
            let path = dir.path().join(&recording.filename);
            write_parquet(&path, &recording);
            shared.recordings.push(load_recording(&path, None));
        }
        let mut ui = Harness::new(dir.path(), Arc::new(Mutex::new(shared)));
        ui.app.sections.chart = false;
        let check = |output: &egui::FullOutput, expected: &[&str]| {
            let rows: Vec<_> = text_shapes(output)
                .map(|shape| shape.galley.text())
                .filter(|text| text.starts_with("Интервалы · мин."))
                .collect();
            assert_eq!(rows, expected);
        };
        ui.click("Балансировка", 0);
        ui.view_run(0, Some(assigned.clone()));
        ui.click("Назначить", 0);
        let assigned_summary = "Интервалы · мин. 15000 · p99 17000 · макс. 20000 тиков";
        check(&ui.frame(Vec::new()), &[assigned_summary]);

        // Выделение на графике влияет на назначение после нажатия кнопки.
        let extended = Selection {
            t_to: window_between(BASE, outside + 7000).t_to,
            ..assigned
        };
        ui.view_run(0, Some(extended));
        check(&ui.frame(Vec::new()), &[assigned_summary]);
        ui.click("Назначить", 0);
        check(
            &ui.frame(Vec::new()),
            &["Интервалы · мин. 12000 · p99 17000 · макс. 23000 тиков"],
        );
        ui.view_run(1, None);
        ui.click("Назначить", 0);
        let panel = ui.frame(Vec::new());
        check(&panel, &[]);
        assert!(text_shapes(&panel).any(|shape| {
            shape
                .galley
                .text()
                .contains("шкала времени восстановлена по номиналу")
        }));
    }

    #[test]
    fn assigned_run_shortest_sample_interval() {
        let dir = tempfile::tempdir().unwrap();
        let (rec, assigned) = recording_with_run_sample_rate();
        let mut legacy = legacy_recording(&rec);
        legacy.filename = "legacy.parquet".into();
        legacy.ticks_reconstructed = true;
        let mut shared = Shared::new();
        for recording in [rec, legacy] {
            let path = dir.path().join(&recording.filename);
            write_parquet(&path, &recording);
            shared.recordings.push(load_recording(&path, None));
        }
        let mut ui = Harness::new(dir.path(), Arc::new(Mutex::new(shared)));
        ui.app.sections.chart = false;
        let check = |output: &egui::FullOutput, expected: &[&str]| {
            let rows: Vec<_> = text_shapes(output)
                .map(|shape| shape.galley.text())
                .filter(|text| text.starts_with("Интервалы · мин."))
                .collect();
            assert_eq!(rows, expected);
        };
        ui.click("Балансировка", 0);
        ui.view_run(0, Some(assigned.clone()));
        ui.click("Назначить", 0);
        let first_row = "Интервалы · мин. 16000 · p99 16000 · макс. 20000 тиков";
        check(&ui.frame(Vec::new()), &[first_row]);

        let next = BOUNDARY + 11 * REV + 32_000;
        let extended = Selection {
            t_to: window_between(BASE, next).t_to,
            ..assigned
        };
        ui.view_run(0, Some(extended));
        check(&ui.frame(Vec::new()), &[first_row]);
        ui.click("Назначить", 0);
        check(
            &ui.frame(Vec::new()),
            &["Интервалы · мин. 12000 · p99 16000 · макс. 20000 тиков"],
        );

        ui.view_run(1, None);
        ui.click("Назначить", 0);
        let panel = ui.frame(Vec::new());
        check(&panel, &[]);
        assert!(text_shapes(&panel).any(|shape| {
            shape
                .galley
                .text()
                .contains("шкала времени восстановлена по номиналу")
        }));
    }

    #[test]
    fn assigned_run_longest_interval_navigation_uses_the_selected_support() {
        let dir = tempfile::tempdir().unwrap();
        let (mut first, first_window) = recording_with_run_sample_rate();
        let stored = window_between(BASE + REV, BOUNDARY - 8000);
        first.selection = Some(stored.clone());
        let mut second = first.clone();
        second.filename = "support-2.parquet".into();
        let second_window = Selection {
            t_from: first_window.t_from + 0.000025,
            ..first_window
        };
        // У опоры 2 самый длинный интервал находится у левого края окна.
        let gap_start = BOUNDARY + REV - 16_000;
        let gap_end = BOUNDARY + REV + 6000;
        let index = second
            .samples
            .binary_search_by_key(&(BOUNDARY + REV), |s| s.tick)
            .unwrap();
        second.samples[index].tick = gap_end;
        let mut legacy = legacy_recording(&first);
        legacy.filename = "legacy.parquet".into();
        legacy.ticks_reconstructed = true;
        let second_path = dir.path().join(&second.filename);
        let mut shared = Shared::new();
        for rec in [first, second, legacy] {
            let path = dir.path().join(&rec.filename);
            write_parquet(&path, &rec);
            shared.recordings.push(load_recording(&path, None));
        }

        let mut ui = Harness::new(dir.path(), Arc::new(Mutex::new(shared)));
        ui.app.sections.chart = false;
        ui.click("Балансировка", 0);
        ui.click("Две плоскости", 0);
        ui.click("Перестановка датчика", 0);
        ui.click("ch1", 0);
        ui.view_run(0, Some(first_window));
        ui.click("Назначить", 0);
        ui.view_run(1, Some(second_window.clone()));
        ui.click("Назначить", 1);
        ui.view_run(0, Some(stored.clone()));
        let second_link = "Интервалы · мин. 10000 · p99 16000 · макс. 22000 тиков";
        let panel = ui.frame(Vec::new());
        let link = text_shapes(&panel)
            .find(|shape| shape.galley.text() == second_link)
            .expect("ожидалась ссылка интервала опоры 2");
        // В строке с переносом нажимаем текст максимума в последней строке.
        let row = link.galley.rows.last().unwrap();
        ui.click_at(link.pos + row.rect().center().to_vec2());
        let output = ui.frame(Vec::new());

        let gap = window_between(gap_start, gap_end);
        assert_eq!(ui.app.view_recording, Some(1));
        assert!(!ui.app.balance.open);
        let preview = ui.app.chart.run_preview.as_ref().unwrap();
        assert_eq!(preview.channel, Channel::Ch1);
        assert_eq!(preview.window, second_window);
        assert_eq!(ui.app.chart.locked_cursor_t, Some(gap.t_from.midpoint(gap.t_to)));
        let mark = ui.app.chart.capture_focus.as_ref().unwrap();
        assert_eq!((mark.from, mark.to), (gap.t_from, gap.t_to));
        assert!(mark.label.ends_with(&format!("{gap_start}–{gap_end}")));
        let (points, rect) = output
            .shapes
            .iter()
            .find_map(|shape| {
                match &shape.shape {
                    egui::Shape::LineSegment { points, stroke }
                        if stroke.width == 5.0 && stroke.color == egui::Color32::from_rgb(105, 170, 235) =>
                    {
                        Some((points, shape.clip_rect))
                    }
                    _ => None,
                }
            })
            .expect("ожидалась отметка на шкале «Захват»");
        let x = |time| {
            rect.left()
                + (rect.width() as f64 * (time - second_window.t_from)
                    / (second_window.t_to - second_window.t_from)) as f32
        };
        assert!((points[0].x + 1.5 - x(gap.t_from)).abs() < 1.0);
        assert!((points[1].x - 1.5 - x(gap.t_to)).abs() < 1.0);
        assert_eq!(ui.app.chart.selection.as_ref(), Some(&stored));
        assert_eq!(load_recording(&second_path, None).selection, Some(stored));

        ui.click("Балансировка", 0);
        ui.app.switch_recording(Some(2));
        ui.click("Назначить", 1);
        let panel = ui.frame(Vec::new());
        let rows: Vec<_> = text_shapes(&panel).map(|shape| shape.galley.text()).collect();
        assert!(
            rows.iter()
                .any(|text| text.contains("шкала времени восстановлена по номиналу"))
        );
        assert_eq!(
            rows.iter()
                .filter(|text| text.starts_with("Интервалы · мин."))
                .count(),
            1
        );
    }

    #[test]
    fn balance_run_adc_headroom_follows_assigned_windows_and_supports() {
        let dir = tempfile::tempdir().unwrap();
        let original = Selection {
            t_from: 0.025,
            t_to:   0.225,
        };
        let replacement = Selection {
            t_from: 0.325,
            t_to:   0.525,
        };
        let mut shared = Shared::new();
        for i in 0..4 {
            let filename = format!("{:03}.parquet", i + 1);
            let mut rec =
                super::rig::recording(8, &filename, 5, |psi| [1000.0 * psi.cos(), 600.0 * psi.sin()]);
            // Противоположные пределы и разные запасы у опор, окон и записей.
            for (sample, offset) in [(50, 0), (650, 2)] {
                rec.samples[sample].ch0.0 = 8_388_607 - (10 * i + offset);
                rec.samples[sample].ch1.0 = -8_388_608 + (10 * i + offset + 1);
            }
            let path = dir.path().join(filename);
            write_parquet(&path, &rec);
            shared.recordings.push(load_recording(&path, None));
        }
        let shared = Arc::new(Mutex::new(shared));
        let assert_headroom = |output: &egui::FullOutput, expected: &[(&str, u32)]| {
            let mut support = None;
            let mut rows = Vec::new();
            for text in text_shapes(output).map(|shape| shape.galley.text()) {
                if let Some((label, _)) = text.split_once(" · 1× ") {
                    support = Some(label);
                }
                if let Some(lsb) = text
                    .strip_prefix("Запас ADS1256 · ")
                    .and_then(|text| text.strip_suffix(" LSB АЦП"))
                {
                    rows.push((support.take().unwrap(), lsb.parse::<u32>().unwrap()));
                }
            }
            assert_eq!(rows, expected);
        };
        for two_planes in [false, true] {
            let mut ui = Harness::new(dir.path(), shared.clone());
            ui.click("Балансировка", 0);
            if two_planes {
                ui.click("Две плоскости", 0);
            }
            let slots = if two_planes { 4 } else { 3 };
            for slot in 0..slots {
                ui.view_run(slot, Some(original.clone()));
                ui.click("Назначить", slot);
            }
            let mut expected = Vec::new();
            for slot in 0..slots as u32 {
                if two_planes {
                    expected.extend([("Опора 1 · ch0", 10 * slot), ("Опора 2 · ch1", 10 * slot + 1)]);
                } else {
                    expected.push(("Готов", 10 * slot));
                }
            }
            assert_headroom(&ui.frame(Vec::new()), &expected);

            // Просмотр другого окна сам по себе сохраняет измерение назначенного пуска.
            ui.view_run(1, Some(replacement.clone()));
            assert_headroom(&ui.frame(Vec::new()), &expected);
            ui.click("Назначить", 1);
            if two_planes {
                expected[2].1 = 12;
                expected[3].1 = 13;
            } else {
                expected[1].1 = 12;
            }
            assert_headroom(&ui.frame(Vec::new()), &expected);
        }

        let mut ui = Harness::new(dir.path(), shared);
        ui.click("Балансировка", 0);
        ui.click("Две плоскости", 0);
        ui.click("Перестановка датчика", 0);
        for support in 0..2 {
            ui.view_run(support, Some(original.clone()));
            ui.click("Назначить", support);
        }
        assert_headroom(&ui.frame(Vec::new()), &[("Готов", 0), ("Готов", 10)]);
    }

    #[test]
    fn two_plane_panel_warns_about_saturation_in_the_assigned_trial_window() {
        let dir = tempfile::tempdir().unwrap();
        let rec = recording_with_saturated_plateau();
        let path = dir.path().join(&rec.filename);
        write_parquet(&path, &rec);
        let mut shared = Shared::new();
        shared.recordings.push(load_recording(&path, None));
        let mut ui = Harness::new(dir.path(), Arc::new(Mutex::new(shared)));
        ui.click("Балансировка", 0);
        ui.click("Две плоскости", 0);
        ui.view_run(0, Some(window_between(BOUNDARY + REV, END)));
        ui.click("Назначить", 1);
        let output = ui.frame(Vec::new());
        let warnings = text_shapes(&output)
            .map(|shape| shape.galley.job.text.as_str())
            .filter(|label| label.contains("Насыщение ADS1256"))
            .collect::<Vec<_>>();
        assert_eq!(
            warnings,
            ["Опора 2 · 032.parquet · 0.260–0.480 с · ch1 · Насыщение ADS1256 · число предельных отсчётов 2"]
        );

        ui.view_run(0, Some(window_between(BASE + REV, BOUNDARY - 8000)));
        ui.click("Назначить", 1);
        let output = ui.frame(Vec::new());
        assert_shown_amplitudes(&output, "Опора 2 · ch1 · 1× ", &[600.0]);
        assert!(text_shapes(&output).all(|shape| !shape.galley.job.text.contains("Насыщение ADS1256")));
    }

    #[test]
    fn copied_run_saturation_follows_selected_one_plane_control() {
        let dir = tempfile::tempdir().unwrap();
        let dir = dir.path();
        let clean = Selection {
            t_from: 0.30,
            t_to:   0.50,
        };
        let saturated = Selection {
            t_from: 0.35,
            t_to:   0.55,
        };
        let mut shared = Shared::new();
        for (filename, amplitude) in [
            ("010.parquet", 800.0),
            ("011.parquet", 1200.0),
            ("012.parquet", 150.0),
            ("013.parquet", 300.0),
        ] {
            let mut rec = super::rig::recording(8, filename, 5, |psi| [0.0, amplitude * psi.cos()]);
            if filename == "012.parquet" {
                rec.samples[800].ch0.0 = 8_388_607;
                rec.samples[200].ch1.0 = -8_388_608;
            }
            if filename == "013.parquet" {
                rec.samples[700].ch1.0 = 8_388_607;
                rec.samples[900].ch1.0 = -8_388_608;
                rec.samples[1100].ch1.0 = 8_388_607;
                rec.samples[1120].ch1.0 = -8_388_608;
            }
            let path = dir.join(filename);
            write_parquet(&path, &rec);
            shared.recordings.push(load_recording(&path, None));
        }
        let shared = Arc::new(Mutex::new(shared));
        let mut ui = Harness::new(dir, shared.clone());
        ui.click("Балансировка", 0);
        ui.click("ch1", 0);
        for index in 0..2 {
            ui.view_run(index, Some(clean.clone()));
            ui.click("Назначить", index);
        }
        ui.fill("Масса", "2");
        ui.fill("Угол", "0");
        for (index, window) in [(2, clean), (3, saturated)] {
            ui.view_run(index, Some(window));
            ui.click("Назначить", 2);
            ui.fill("Масса", "1");
            ui.fill("Угол", "180");
            ui.click("Добавить контрольный пуск", 0);
        }
        let name = "Ротор CH1";
        ui.name_session("Имя сеанса", name);
        ui.click("Сохранить сеанс", 0);

        let mut ui = Harness::new(dir, shared);
        ui.click("Балансировка", 0);
        ui.open_session(name);
        let check = |output: &egui::FullOutput| {
            assert!(text_shapes(output).any(|shape| shape.galley.job.text == "012.parquet · 0.300–0.500 с"));
            assert_eq!(
                history_saturation_warnings(output),
                [
                    "Контрольный пуск · 013.parquet · 0.350–0.550 с · ch1 · Насыщение ADS1256 · число предельных отсчётов 3"
                ]
            );
        };
        check(&ui.scroll_down("Рассчитать"));
        ui.click("Контрольный пуск 1", 0);
        check(&ui.frame(Vec::new()));
        ui.scroll("Контрольный пуск 1", 400.0);
        let copied = ui.copy_balance_result();
        assert_copied_lines(&copied, &["Контрольный пуск · 012.parquet · 0.300–0.500 с · ch1"]);
        assert_copied_run_saturation(&copied, &[]);
        ui.scroll_down("Рассчитать");
        ui.click("Контрольный пуск 2", 0);
        check(&ui.frame(Vec::new()));
        ui.scroll("Контрольный пуск 2", 400.0);
        assert_copied_run_saturation(
            &ui.copy_balance_result(),
            &[("Контрольный пуск · 013.parquet · 0.350–0.550 с · ch1", 3)],
        );
    }

    fn assert_copied_run_saturation(copied: &str, expected: &[(&str, u32)]) {
        let lines: Vec<_> = copied.lines().collect();
        let actual: Vec<_> = lines
            .windows(2)
            .filter(|pair| pair[1].contains("Насыщение ADS1256"))
            .map(|pair| (pair[0], pair[1].to_owned()))
            .collect();
        let expected: Vec<_> = expected
            .iter()
            .map(|&(source, count)| {
                (
                    source,
                    format!("  Насыщение ADS1256 · число предельных отсчётов {count}"),
                )
            })
            .collect();
        assert_eq!(actual, expected);
    }

    fn history_saturation_warnings(output: &egui::FullOutput) -> Vec<&str> {
        text_shapes(output)
            .map(|shape| shape.galley.job.text.as_str())
            .filter(|label| {
                (label.starts_with("Контрольный пуск · ") || label.starts_with("Опора "))
                    && label.contains("Насыщение ADS1256")
            })
            .collect()
    }

    #[test]
    fn chart_and_balance_warn_about_iq_spread_at_constant_speed() {
        let dir = tempfile::tempdir().unwrap();
        let rec = super::rig::recording(1, "010.parquet", 5, |psi| {
            let stable = 1200.0 * (psi - 0.6).cos();
            let sign = if psi.div_euclid(TAU) as i64 % 2 == 0 {
                1.0
            } else {
                -1.0
            };
            [sign * stable, stable]
        });
        let path = dir.path().join(&rec.filename);
        write_parquet(&path, &rec);
        let mut shared = Shared::new();
        shared.recordings.push(load_recording(&path, None));
        let mut ui = Harness::new(dir.path(), Arc::new(Mutex::new(shared)));
        ui.view_run(0, Some(whole_recording(&rec)));
        let output = ui.frame(Vec::new());
        let warning = "Фаза 1× ненадёжна";
        assert!(text_shapes(&output).any(|shape| shape.galley.job.text.starts_with(warning)));

        ui.click("Балансировка", 0);
        ui.click("Назначить", 0);
        let output = ui.frame(Vec::new());
        assert!(
            text_shapes(&output)
                .any(|shape| shape.galley.job.text.starts_with("Начальный · Фаза 1× ненадёжна"))
        );
        ui.click("ch1", 0);
        let output = ui.frame(Vec::new());
        assert!(
            text_shapes(&output)
                .all(|shape| !shape.galley.job.text.starts_with("Начальный · Фаза 1× ненадёжна"))
        );

        ui.click("Две плоскости", 0);
        ui.click("Назначить", 0);
        let output = ui.frame(Vec::new());
        assert!(text_shapes(&output).any(|shape| {
            shape
                .galley
                .job
                .text
                .starts_with("Опора 1 · ch0 · Фаза 1× ненадёжна")
        }));
        assert!(text_shapes(&output).all(|shape| {
            !shape
                .galley
                .job
                .text
                .starts_with("Опора 2 · ch1 · Фаза 1× ненадёжна")
        }));
    }

    #[test]
    fn copied_run_iq_warning_matches_one_plane_panel() {
        let dir = tempfile::tempdir().unwrap();
        let mut shared = Shared::new();
        let window = Selection {
            t_from: 0.30,
            t_to:   0.56,
        };
        for (filename, mean, scatter) in [("010.parquet", 800.0, 0.0), ("011.parquet", 1200.0, 4000.0)] {
            let rec = super::rig::recording(8, filename, 5, |psi| {
                [mean * psi.cos() + iq_perturbation(psi, scatter), 0.0]
            });
            let path = dir.path().join(filename);
            write_parquet(&path, &rec);
            shared.recordings.push(load_recording(&path, None));
        }
        let mut ui = Harness::new(dir.path(), Arc::new(Mutex::new(shared)));
        ui.click("Балансировка", 0);
        for index in 0..2 {
            ui.view_run(index, Some(window.clone()));
            ui.click("Назначить", index);
        }
        let panel = ui.frame(Vec::new());
        let warning = text_shapes(&panel)
            .filter_map(|shape| shape.galley.text().strip_prefix("Пробный · "))
            .find(|line| line.starts_with("Фаза 1× ненадёжна"))
            .expect("предупреждение о фазе пробного пуска");
        ui.fill("Масса", "2");
        ui.fill("Угол", "0");
        ui.click("Рассчитать", 0);
        let copied = ui.copy_balance_result();
        assert_copied_lines(&copied, &["Начальный пуск · 010.parquet · 0.300–0.560 с · ch0"]);
        assert_eq!(
            assert_copied_run_iq_warning(&copied, "Пробный пуск · 011.parquet · 0.300–0.560 с · ch0"),
            warning
        );
    }

    fn assert_copied_run_iq_warning<'a>(copied: &'a str, source: &str) -> &'a str {
        const WARNING: &str = "  Фаза 1× ненадёжна";
        assert_eq!(copied.lines().filter(|line| line.starts_with(WARNING)).count(), 1, "{copied}");
        let mut lines = copied.lines();
        assert!(lines.any(|line| line == source), "нет источника {source}");
        lines
            .take_while(|line| line.starts_with("  "))
            .find(|line| line.starts_with(WARNING))
            .unwrap_or_else(|| panic!("нет предупреждения у источника {source}"))
            .trim_start()
    }

    #[test]
    fn balance_warns_about_rpm_mismatch_before_entering_trial_mass() {
        let dir = tempfile::tempdir().unwrap();
        let names = ["010.parquet", "011.parquet", "012.parquet", "013.parquet"];
        let mut shared = Shared::new();
        for (name, sample_rate) in names.into_iter().zip([2000, 2040, 2000, 2000]) {
            let mut rec = super::rig::recording(1, name, 5, |psi| {
                [1200.0 * (psi - 0.6).cos(), 600.0 * (psi - 0.9).cos()]
            });
            // Сохраняем 40 отсчётов на оборот при 3000 и 3060 об/мин.
            let start = rec.samples[0].tick;
            let scale = |tick| start + ((tick - start) * 2000 + sample_rate / 2) / sample_rate;
            for tick in &mut rec.kp_ticks {
                *tick = scale(*tick);
            }
            for sample in &mut rec.samples {
                sample.tick = scale(sample.tick);
            }
            rec.sample_rate = vibro_types::SampleRateHz(u16::try_from(sample_rate).unwrap());
            let path = dir.path().join(name);
            write_parquet(&path, &rec);
            shared.recordings.push(load_recording(&path, None));
        }
        let mut ui = Harness::new(dir.path(), Arc::new(Mutex::new(shared)));
        ui.click("Балансировка", 0);
        for (recording, slot) in [(0, 0), (1, 1), (2, 2)] {
            ui.view_run(recording, None);
            ui.click("Назначить", slot);
        }
        let prefix = "обороты отличаются от начальных";
        let output = ui.frame(Vec::new());
        let warnings = text_shapes(&output)
            .filter_map(|shape| {
                shape
                    .galley
                    .job
                    .text
                    .contains(prefix)
                    .then_some(shape.galley.job.text.as_str())
            })
            .collect::<Vec<_>>();
        assert_eq!(
            warnings,
            ["Пробный · обороты отличаются от начальных на +2.0 % (3060.0 и 3000.0 об/мин)"]
        );
        assert!(ui.app.balance.report.is_none());
        ui.view_run(2, None);
        ui.click("Назначить", 1);
        let output = ui.frame(Vec::new());
        assert!(text_shapes(&output).all(|shape| !shape.galley.job.text.contains(prefix)));

        ui.click("Две плоскости", 0);
        ui.click("Перестановка датчика", 0);
        for (recording, slot) in [(0, 0), (3, 1), (2, 2), (1, 3)] {
            ui.view_run(recording, None);
            ui.click("Назначить", slot);
        }
        let output = ui.frame(Vec::new());
        let warnings = text_shapes(&output)
            .filter_map(|shape| {
                shape
                    .galley
                    .job
                    .text
                    .contains(prefix)
                    .then_some(shape.galley.job.text.as_str())
            })
            .collect::<Vec<_>>();
        assert_eq!(
            warnings,
            ["Пробный 1 · опора 2 · обороты отличаются от начальных на +2.0 % (3060.0 и 3000.0 об/мин)"]
        );
    }

    #[test]
    fn run_speed_range_warning_before_entering_trial_mass() {
        let dir = tempfile::tempdir().unwrap();
        let mut shared = Shared::new();
        let mut runs = Vec::new();
        let mut steady = steady_rig::recording_with_continuous_plateaus();
        let [window, _] = steady_rig::plateau_windows();
        steady.selection = Some(window);
        for (i, mut rec) in [
            steady.clone(),
            steady_rig::recording_with_rpm_range(),
            steady,
            steady_rig::recording_with_speed_excursion(),
        ]
        .into_iter()
        .enumerate()
        {
            rec.filename = format!("{i:03}.parquet");
            if rec.selection.is_none() {
                rec.selection = Some(whole_recording(&rec));
            }
            let path = dir.path().join(&rec.filename);
            write_parquet(&path, &rec);
            let rec = load_recording(&path, None);
            let ([run], _) =
                measure_recording(&rec, rec.selection.as_ref(), RunLimits::default(), [Channel::Ch0])
                    .unwrap();
            runs.push(run);
            shared.recordings.push(rec);
        }
        let [initial, second_initial, clean, excursion] = <[_; 4]>::try_from(runs).unwrap();
        assert_ne!(initial.rpm, second_initial.rpm);
        for reference in [initial.rpm, second_initial.rpm] {
            assert!(relative_rpm_change(reference, excursion.rpm).abs() < MAX_BALANCE_RPM_CHANGE);
            assert!(relative_rpm_change(reference, excursion.rpm_min) < -MAX_BALANCE_RPM_CHANGE);
        }
        assert!(relative_rpm_change(initial.rpm, clean.rpm_min).abs() < MAX_BALANCE_RPM_CHANGE);
        assert!(relative_rpm_change(initial.rpm, clean.rpm_max).abs() < MAX_BALANCE_RPM_CHANGE);

        let mut ui = Harness::new(dir.path(), Arc::new(Mutex::new(shared)));
        ui.click("Балансировка", 0);
        let assign = |ui: &mut Harness, recording: usize, slot| {
            let window = ui.app.shared.lock().unwrap().recordings[recording]
                .selection
                .clone();
            ui.view_run(recording, window);
            ui.click("Назначить", slot);
        };
        let assert_warnings = |ui: &mut Harness, roles: &[&str], reference: Rpm| {
            let output = ui.frame(Vec::new());
            let warnings = text_shapes(&output)
                .map(|shape| shape.galley.text())
                .filter(|text| text.contains("часть оборотов вне допуска"))
                .collect::<Vec<_>>();
            let expected = roles
                .iter()
                .map(|role| {
                    format!(
                        "{role} · часть оборотов вне допуска ±1.0 % от {:.1} об/мин · диапазон {:.1}–{:.1} об/мин",
                        reference.as_f64(), excursion.rpm_min.as_f64(), excursion.rpm_max.as_f64(),
                    )
                })
                .collect::<Vec<_>>();
            assert_eq!(warnings, expected);
            assert!(
                text_shapes(&output).all(|shape| !shape.galley.text().starts_with("Корректирующий груз"))
            );
        };
        assign(&mut ui, 0, 0);
        assign(&mut ui, 3, 1);
        assert_warnings(&mut ui, &["Пробный"], initial.rpm);
        assign(&mut ui, 2, 1);
        assign(&mut ui, 3, 2);
        assert_warnings(&mut ui, &["Контрольный"], initial.rpm);

        ui.click("Две плоскости", 0);
        ui.click("Перестановка датчика", 0);
        for (recording, slot) in [(0, 0), (1, 1), (2, 2), (3, 3)] {
            assign(&mut ui, recording, slot);
        }
        assert_warnings(&mut ui, &["Пробный 1 · опора 2"], second_initial.rpm);
    }

    #[test]
    fn balance_shows_and_copies_trial_response() {
        let dir = tempfile::tempdir().unwrap();
        let mut shared = Shared::new();
        let window = Selection {
            t_from: 0.30,
            t_to:   0.56,
        };
        for (name, response, scatter) in [
            ("010.parquet", 0.0, 140.0),
            ("011.parquet", 100.0, 25.0),
            ("012.parquet", 100.0, 140.0),
        ] {
            let mut rec = super::rig::recording(8, name, 5, |psi| {
                // Квадратурный отклик меняет фазу при малом изменении амплитуды.
                [
                    800.0 * psi.cos() + response * psi.sin() + iq_perturbation(psi, scatter),
                    0.0,
                ]
            });
            rec.selection = Some(window.clone());
            let path = dir.path().join(name);
            write_parquet(&path, &rec);
            shared.recordings.push(load_recording(&path, None));
        }

        let mut ui = Harness::new(dir.path(), Arc::new(Mutex::new(shared)));
        ui.click("Балансировка", 0);
        ui.view_run(0, Some(window.clone()));
        ui.click("Назначить", 0);
        assert!(ui.app.balance.mass.is_empty());
        // В окне 12 полных оборотов. Сумма двух СКО для рассеянного пуска
        // превышает 100 LSB, хотя каждое СКО по отдельности меньше отклика.
        let sample_factor = (2.0_f64 / 11.0).sqrt();
        for (index, trial_scatter, verdict) in [(1, 25.0, "различим"), (2, 140.0, "неразличим")]
        {
            ui.view_run(index, Some(window.clone()));
            ui.click("Назначить", 1);
            let output = ui.frame(Vec::new());
            let shown = assert_trial_response(
                &output,
                "Пробный",
                100.0,
                (140.0 + trial_scatter) * sample_factor,
                verdict,
            );
            let trial = ui.app.balance.with_trial.measurement(Channel::Ch0).unwrap();
            assert!((trial.rpm.as_f64() - 3000.0).abs() < 0.1);
            assert!(ui.app.balance.report.is_none());
            if index == 1 {
                ui.click("Масса", 0);
                ui.frame(vec![egui::Event::Text("1".into())]);
                ui.click("Угол", 0);
                ui.frame(vec![egui::Event::Text("90".into())]);
            }
            ui.click("Рассчитать", 0);
            let copied = ui.copy_balance_result();
            assert_copied_lines(&copied, &[shown]);
            assert_eq!(
                copied
                    .lines()
                    .filter(|line| line.contains(" · отклик 1× "))
                    .count(),
                1
            );
        }

        ui.click("Снять", 1);
        let output = ui.frame(Vec::new());
        assert!(text_shapes(&output).all(|shape| !shape.galley.job.text.starts_with("Пробный · отклик 1×")));
    }

    #[test]
    fn one_plane_compares_control_amplitude_intervals() {
        let dir = tempfile::tempdir().unwrap();
        let mut shared = Shared::new();
        let rig = Rig {
            gain:       200.0,
            sensor_deg: 0.0,
            lag_deg:    0.0,
        };
        let initial = Mass {
            grams:     4.0,
            angle_deg: 0.0,
        };
        for (number, grams, angle_deg, scatter, pga) in [
            (10, 0.0, 0.0, 140.0, 8),
            (11, 1.5, 90.0, 0.0, 8),
            (12, 3.875, 180.0, 100.0, 4),
            (13, 0.5, 180.0, 140.0, 4),
            (14, 1.0, 0.0, 40.0, 4),
        ] {
            let name = format!("{number:03}.parquet");
            let loads = [initial, Mass { grams, angle_deg }];
            let rec = super::rig::recording(pga, &name, 5, |psi| {
                [rig.displacement(&loads, psi) + iq_perturbation(psi, scatter), 0.0]
            });
            let path = dir.path().join(name);
            write_parquet(&path, &rec);
            shared.recordings.push(load_recording(&path, None));
        }

        let window = Selection {
            t_from: 0.30,
            t_to:   0.56,
        };
        let mut ui = Harness::new(dir.path(), Arc::new(Mutex::new(shared)));
        ui.click("Балансировка", 0);
        for index in 0..2 {
            ui.view_run(index, Some(window.clone()));
            ui.click("Назначить", index);
        }
        ui.fill("Масса", "1,5");
        ui.fill("Угол", "90");

        // Два возмущённых оборота из 12 дают выборочное СКО A·√(2/11).
        // При 700 LSB средние отстоят дальше каждого радиуса, но ближе их суммы.
        let factor = (2.0_f64 / 11.0).sqrt();
        let initial = [800.0 - 140.0 * factor, 800.0 + 140.0 * factor];
        let growth = [1000.0 - 40.0 * factor, 1000.0 + 40.0 * factor];
        let warning = ui.ctx.global_style().visuals.warn_fg_color;
        let prefix = "Изменение 1× · ";
        for (index, interval, verdict) in [
            (2, [0.0, 25.0 + 100.0 * factor], "снижение различимо"),
            (
                3,
                [700.0 - 140.0 * factor, 700.0 + 140.0 * factor],
                "интервалы перекрываются",
            ),
            (4, growth, "рост различим"),
        ] {
            ui.view_run(index, Some(window.clone()));
            ui.click("Назначить", 2);
            ui.click("Рассчитать", 0);
            let output = ui.frame(Vec::new());
            assert_amplitude_comparison(&output, prefix, verdict, [initial, interval], warning);
            let copied = ui.copy_balance_result();
            assert_copied_comparisons(&copied, &output, 1);
            assert!(text_shapes(&output).all(|shape| !shape.galley.job.text.starts_with("Ожидаемый 1×")));
        }

        ui.fill("Масса", "1");
        ui.fill("Угол", "0");
        ui.click("Добавить контрольный пуск", 0);
        let output = ui.frame(Vec::new());
        assert_amplitude_comparison(&output, prefix, "рост различим", [initial, growth], warning);
        assert_shown_amplitudes(&output, "Ожидаемый 1× · ", &[1000.0]);
    }

    const PREVIEW_RIG: Rig = Rig {
        gain:       150.0,
        sensor_deg: 70.0,
        lag_deg:    35.0,
    };
    const PREVIEW_UNBALANCE: Mass = Mass {
        grams:     4.0,
        angle_deg: 200.0,
    };
    const PREVIEW_TRIAL: Mass = Mass {
        grams:     3.0,
        angle_deg: 60.0,
    };

    fn one_plane_preview_panel(dir: &Path, initial_scatter: f64) -> Harness {
        let mut shared = Shared::new();
        for (name, masses, iq_amplitude) in [
            ("010.parquet", &[PREVIEW_UNBALANCE][..], initial_scatter),
            ("011.parquet", &[PREVIEW_UNBALANCE, PREVIEW_TRIAL][..], 12.0),
        ] {
            let path = dir.join(name);
            let recording = phase_aligned_recording(8, name, 5, |psi| {
                // Цикл отклонений −A, 0, +A повторяется каждые три оборота.
                let turn = psi.div_euclid(TAU) as i64;
                let delta = (turn.rem_euclid(3) - 1) as f64 * iq_amplitude;
                [PREVIEW_RIG.displacement(masses, psi) + delta * psi.sin(), 0.0]
            });
            write_parquet(&path, &recording);
            shared.recordings.push(load_recording(&path, None));
        }

        let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
        ui.click("Балансировка", 0);
        let window = Selection {
            t_from: 0.1,
            t_to:   0.3,
        };
        ui.view_run(0, Some(window.clone()));
        ui.click("Назначить", 0);
        ui.view_run(1, Some(window));
        ui.click("Назначить", 1);
        ui.fill("Масса", "3");
        ui.fill("Угол", "60");
        ui.click("Рассчитать", 0);
        ui
    }

    #[test]
    fn one_plane_prediction_spread_contributions_preview() {
        let dir = tempfile::tempdir().unwrap();
        let mut ui = one_plane_preview_panel(dir.path(), 24.0);
        let report = ui.app.balance.report.as_ref().unwrap();
        assert_correction(report.calibration.balance.correction, 4.0, 20.0);
        assert!(report.control.is_none());
        // В девяти полных оборотах два ненулевых отклонения в каждой тройке.
        let sample_factor = (6.0_f64 / 8.0).sqrt();
        let initial_iq = 24.0 * sample_factor;
        let trial_iq = 12.0 * sample_factor;
        assert_eq!(report.calibration.initial.revolutions, 9);
        assert_eq!(report.calibration.with_trial.revolutions, 9);
        assert!((report.calibration.initial.iq_std - initial_iq).abs() < 0.1);
        assert!((report.calibration.with_trial.iq_std - trial_iq).abs() < 0.1);

        ui.click("Прогноз остатка 1×", 0);
        ui.fill("Масса", "3,5");
        let interval_prefix = "Интервал амплитуды · ";
        for (field, value, grams, angle_deg) in [
            ("Угол", "20", 3.5, 20.0),
            ("20", "40", 3.5, 40.0),
            ("3,5", "4", 4.0, 40.0),
            ("40", "20", 4.0, 20.0),
            ("20", "60,0", 4.0, 60.0),
            ("4", "3,0", 3.0, 60.0),
        ] {
            ui.fill(field, value);
            let output = ui.frame(Vec::new());
            let masses = [PREVIEW_UNBALANCE, Mass { grams, angle_deg }];
            let x = PREVIEW_RIG.displacement(&masses, 0.0);
            let y = PREVIEW_RIG.displacement(&masses, TAU / 4.0);
            let amplitude = x.hypot(y);
            assert_shown_amplitudes(&output, "Начальный 1× · ", &[600.0]);
            assert_shown_amplitudes(&output, "Прогноз 1× · ", &[amplitude]);
            // Модуль коэффициента начального пуска — расстояние от 1 до r.
            let ratio = grams / PREVIEW_TRIAL.grams;
            let angle = (angle_deg - PREVIEW_TRIAL.angle_deg).to_radians();
            let contributions = [
                initial_iq * (1.0 - ratio * angle.cos()).hypot(ratio * angle.sin()),
                trial_iq * ratio,
            ];
            let radius = contributions.into_iter().sum();
            assert_one_plane_prediction_spread(
                text_shapes(&output).map(|shape| shape.galley.text()),
                contributions,
            );
            assert_prediction_interval(&output, interval_prefix, amplitude, radius);
            let row = text_shapes(&output)
                .find_map(|shape| shape.galley.text().strip_prefix("Прогноз 1× · "))
                .unwrap();
            assert_prediction_phase(row, y.atan2(x).to_degrees(), amplitude, radius);
            assert!(
                row.contains(&format!("({:.2} % начальной)", amplitude / 6.0)),
                "{row}"
            );
        }
        ui.fill("3,0", "0");
        let output = ui.frame(Vec::new());
        assert_shown_amplitudes(&output, "Прогноз 1× · ", &[]);
        assert!(text_shapes(&output).all(|shape| !shape.galley.text().starts_with(interval_prefix)));
        assert!(text_shapes(&output).all(|shape| !shape.galley.text().starts_with(PREDICTION_SPREAD_PREFIX)));
        assert!(text_shapes(&output).any(|shape| {
            shape.galley.text() == "масса груза должна быть конечной и больше нуля"
        }));
        assert!(ui.app.balance.control.assigned.is_none());
        assert!(ui.app.balance.history.is_empty());
    }

    #[test]
    fn one_plane_predicted_relative_reduction() {
        let prefix = "Ожидаемое относительное снижение 1× · ";
        for initial_scatter in [24.0, 800.0] {
            let dir = tempfile::tempdir().unwrap();
            let mut ui = one_plane_preview_panel(dir.path(), initial_scatter);
            ui.click("Прогноз остатка 1×", 0);
            ui.fill("Масса", "3.5");
            // При угле 20° остаток равен 150 LSB на грамм отклонения от 4 г.
            for (field, value, mass, angle, amplitude) in [
                ("Угол", "20", 3.5, 20.0_f64, 75.0),
                ("3.5", "4", 4.0, 20.0, 0.0),
                ("4", "9", 9.0, 20.0, 750.0),
                ("20", "200", 9.0, 200.0, 1950.0),
            ] {
                ui.fill(field, value);
                let output = ui.frame(Vec::new());
                let row = text_shapes(&output)
                    .find_map(|shape| shape.galley.text().strip_prefix(prefix))
                    .expect("диапазон ожидаемого снижения виден в прогнозе");
                // В девяти полных оборотах шесть ненулевых отклонений от среднего.
                let factor = (6.0_f64 / 8.0).sqrt();
                let initial_radius = initial_scatter * factor;
                if initial_radius >= 600.0 {
                    assert_eq!(
                        row,
                        "диапазон не определён (нижняя граница начальной амплитуды равна нулю)"
                    );
                } else {
                    let ratio = mass / 3.0;
                    let angle = (angle - 60.0).to_radians();
                    let radius = initial_radius * (1.0 + ratio * ratio - 2.0 * ratio * angle.cos()).sqrt()
                        + 12.0 * factor * ratio;
                    let low = 100.0 * (1.0 - (amplitude + radius) / (600.0 - initial_radius));
                    let high = 100.0 * (1.0 - (amplitude - radius).max(0.0) / (600.0 + initial_radius));
                    let (shown_low, shown_high) = row.strip_suffix(" %").unwrap().split_once('–').unwrap();
                    let shown_low: f64 = shown_low.parse().unwrap();
                    let shown_high: f64 = shown_high.parse().unwrap();
                    assert!(
                        (shown_low - low).abs() < 0.05 && (shown_high - high).abs() < 0.05,
                        "{row}"
                    );
                    assert_eq!(shown_high < 0.0, mass == 9.0, "{row}");
                }
            }
            ui.fill("9", "0");
            assert!(text_shapes(&ui.frame(Vec::new())).all(|shape| !shape.galley.text().starts_with(prefix)));
            assert!(ui.app.balance.control.assigned.is_none());
        }
    }

    fn previewed_residuals(output: &egui::FullOutput) -> Vec<String> {
        text_shapes(output)
            .filter_map(|shape| shape.galley.text().strip_prefix("Прогноз 1× · "))
            .map(|row| row.split_once(" ±").unwrap().0.to_owned())
            .collect()
    }

    fn preview_prediction_rows(output: &egui::FullOutput) -> Vec<String> {
        text_shapes(output)
            .map(|shape| shape.galley.text())
            .filter(|text| text.starts_with("Прогноз 1× · ") || text.starts_with("Интервал амплитуды · "))
            .map(str::to_owned)
            .collect()
    }

    fn write_legacy_without_mounting(dir: &Path, file: &SessionFile, mode: Mode) {
        let mut json: serde_json::Value = file.read(dir, mode).unwrap();
        assert!(json.as_object_mut().unwrap().remove("mounting").is_some());
        fs::write(
            dir.join(SessionFile::Legacy.filename(mode)),
            serde_json::to_vec(&json).unwrap(),
        )
        .unwrap();
    }

    fn assert_preview_fields(output: &egui::FullOutput, expected: &[(f64, f64)]) {
        let values = text_shapes(output)
            .filter_map(|shape| shape.galley.text().parse::<f64>().ok())
            .collect::<Vec<_>>();
        let mut fields = values.iter().copied();
        for &(mass, angle) in expected {
            assert!(fields.any(|value| (value - mass).abs() < 0.02), "{values:?}");
            assert!(fields.any(|value| (value - angle).abs() < 0.5), "{values:?}");
        }
    }

    #[test]
    fn prefill_recommended_load_preview_one_plane() {
        let dir = tempfile::tempdir().unwrap();
        let dir = dir.path();
        let mut session = session_rig::write_fixture(dir);
        let draft = session.history.entries.pop().unwrap().runs;
        session.history = SavedHistory::default();
        session_rig::write_session(dir, &session);
        let mut shared = Shared::new();
        shared.recordings = session
            .setup
            .runs()
            .chain([&draft])
            .map(|run| load_recording(&dir.join(&run.filename), None))
            .collect();
        let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
        ui.click("Балансировка", 0);
        ui.open_session(session_rig::NAME);
        ui.view_run(2, Some(draft.window));
        ui.click("Назначить", 2);
        let installed = [vec![Load::parse("3.5", "25").unwrap()]];
        ui.app.balance.installed.fill(&installed);
        ui.click("Рассчитать", 0);
        let draft_before = ui.copy_balance_result();
        assert!(
            draft_before.contains("Установлено · 3.50 г @ 25.0°"),
            "{draft_before}"
        );

        ui.click("Прогноз остатка 1×", 0);
        let output = ui.click(PREFILL_PREVIEW_LABEL, 0);
        assert_shown_amplitudes(&output, "Прогноз 1× · ", &[0.0]);
        assert_preview_fields(&output, &[(4.0, 20.0)]);
        assert_eq!(ui.copy_balance_result(), draft_before);
        assert_eq!(
            serde_json::to_value(ui.app.balance.installed.parse().unwrap()).unwrap(),
            serde_json::to_value(installed).unwrap(),
        );
    }

    fn one_plane_panel_with_preview_draft(dir: &Path, control_load: Mass) -> Harness {
        let mut ui = one_plane_preview_panel(dir, 24.0);
        ui.screen_height = 1200.0;
        let masses = [PREVIEW_UNBALANCE, control_load];
        let path = dir.join("012.parquet");
        let control = phase_aligned_recording(8, "012.parquet", 5, |psi| {
            [PREVIEW_RIG.displacement(&masses, psi), 0.0]
        });
        write_parquet(&path, &control);
        ui.app
            .shared
            .lock()
            .unwrap()
            .recordings
            .push(load_recording(&path, None));
        ui.view_run(
            2,
            Some(Selection {
                t_from: 0.1,
                t_to:   0.3,
            }),
        );
        ui.click("Назначить", 2);
        ui.app
            .balance
            .installed
            .fill(&[vec![Load::parse("3.5", "25").unwrap()]]);
        ui.click("Рассчитать", 0);
        ui
    }

    #[test]
    fn correction_preview_vs_ideal_one_plane() {
        let dir = tempfile::tempdir().unwrap();
        let mut ui = one_plane_preview_panel(dir.path(), 24.0);
        let calibration = &ui.app.balance.report.as_ref().unwrap().calibration;
        let initial = calibration.initial.vector.to_complex();
        let alpha = (calibration.with_trial.vector.to_complex() - initial) / calibration.trial.to_complex();
        let correction = calibration.balance.correction;
        let ideal_weight = VibroVector::new(correction.mass_g.as_f64(), correction.angle_rad.as_f64());
        let ideal_residual = initial + alpha * ideal_weight.to_complex();
        assert!(ideal_residual.norm() < 0.005);

        let compare = |output: &egui::FullOutput, trial: VibroVector| {
            let weight = trial.to_complex();
            let residual = initial + alpha * weight;
            assert_shown_amplitudes(output, "Прогноз 1× · ", &[residual.norm()]);
            const IDEAL: &str = "Прогноз 1× для расчётного груза · ";
            assert_shown_amplitudes(output, IDEAL, &[ideal_residual.norm()]);
            let difference = text_shapes(output)
                .find_map(|shape| shape.galley.text().strip_prefix(IDEAL))
                .and_then(|text| text.split_once(" · |ΔIQ| "))
                .and_then(|(_, value)| value.strip_suffix(" LSB при PGA 1"))
                .unwrap()
                .parse::<f64>()
                .unwrap();
            let expected = (alpha * (weight - ideal_weight.to_complex())).norm();
            assert!(
                (difference - expected).abs() <= 0.005,
                "{difference} против {expected}"
            );
            difference
        };
        ui.click("Прогноз остатка 1×", 0);
        let output = ui.click(PREFILL_PREVIEW_LABEL, 0);
        assert_eq!(compare(&output, ideal_weight), 0.0);

        ui.click("Привязать подстановку к позициям установки", 0);
        ui.fill("Число", "4");
        ui.fill("Первый угол", "-10,5");
        ui.click("Привязать подстановку к шагу массы", 0);
        ui.fill("Шаг массы", "1,5");
        let output = ui.click(PREFILL_PREVIEW_LABEL, 0);
        assert_preview_fields(&output, &[(4.5, 349.5)]);
        let prepared_weight = VibroVector::new(4.5, 349.5_f64.to_radians());
        assert!((compare(&output, prepared_weight) - 343.08).abs() < 0.1);
    }

    #[test]
    fn correction_preview_mounting_angles_one_plane() {
        let dir = tempfile::tempdir().unwrap();
        let load = Mass {
            grams:     4.0,
            angle_deg: 349.5,
        };
        let mut ui = one_plane_panel_with_preview_draft(dir.path(), load);
        let before = ui.copy_balance_result();

        ui.click("Прогноз остатка 1×", 0);
        ui.click("Привязать подстановку к позициям установки", 0);
        ui.fill("Число", "0");
        let output = ui.click(PREFILL_PREVIEW_LABEL, 0);
        assert_shown_amplitudes(&output, "Прогноз 1× · ", &[]);
        assert!(
            text_shapes(&output)
                .any(|shape| shape.galley.text() == "Введите целое число позиций больше нуля")
        );
        ui.fill("0", "4");

        let [_, (load, amplitude, radius)] =
            [("Первый угол", "290", 20.0_f64), ("290", "-10,5", 349.5)].map(|(field, input, angle)| {
                ui.fill(field, input);
                let output = ui.click(PREFILL_PREVIEW_LABEL, 0);
                let load = ui.app.balance.preview.load.as_ref().unwrap();
                let load = Load::parse(&load.mass, &load.angle).unwrap();
                assert_eq!(load.angle_deg, AngleDeg::new(angle));
                let report = ui.app.balance.report.as_ref().unwrap();
                assert_eq!(load.mass_g, report.calibration.balance.correction.mass_g);
                // При расчётной массе остаток — хорда между идеальным и фактическим грузом.
                let amplitude = 1200.0 * ((angle - 20.0) / 2.0).to_radians().sin().abs();
                // Из девяти полных оборотов шесть дают ненулевое отклонение от среднего.
                let sample_factor = (6.0_f64 / 8.0).sqrt();
                let ratio = 4.0 / 3.0;
                let relative = (angle - PREVIEW_TRIAL.angle_deg).to_radians();
                let radius = sample_factor
                    * (24.0 * (1.0 - ratio * relative.cos()).hypot(ratio * relative.sin()) + 12.0 * ratio);
                assert_shown_amplitudes(&output, "Прогноз 1× · ", &[amplitude]);
                assert_prediction_interval(&output, "Интервал амплитуды · ", amplitude, radius);
                (load, amplitude, radius)
            });
        assert_eq!(ui.copy_balance_result(), before);
        ui.click(TRANSFER_PREVIEW_LABEL, 0);
        let report = ui.app.balance.report.as_ref().unwrap();
        let draft = report.control.as_ref().unwrap();
        let installed = ui.app.balance.installed.parse().unwrap();
        for loads in [&installed, draft.installed.as_ref().unwrap()] {
            assert_eq!(loads[0].len(), 1);
            assert_eq!(loads[0][0].angle_deg, load.angle_deg);
            assert_eq!(loads[0][0].mass_g, load.mass_g);
        }
        let prediction = draft.result.expected.unwrap().residual;
        assert!((prediction.vector.amplitude - amplitude).abs() < 0.1);
        assert!((prediction.spread - radius).abs() < 0.1);
        assert!((draft.result.run.vector.amplitude - amplitude).abs() < 0.1);
    }

    #[test]
    fn correction_preview_mass_step_one_plane() {
        let dir = tempfile::tempdir().unwrap();
        let snapped = Mass {
            grams:     4.5,
            angle_deg: 349.5,
        };
        let mut ui = one_plane_panel_with_preview_draft(dir.path(), snapped);
        let before = ui.copy_balance_result();
        ui.click("Прогноз остатка 1×", 0);
        ui.click("Привязать подстановку к позициям установки", 0);
        ui.fill("Число", "4");
        ui.fill("Первый угол", "-10,5");
        ui.click("Привязать подстановку к шагу массы", 0);
        ui.fill("Шаг массы", "1,5");

        let check_preview = |output: &egui::FullOutput, grams| {
            let masses = [PREVIEW_UNBALANCE, Mass { grams, ..snapped }];
            let x = PREVIEW_RIG.displacement(&masses, 0.0);
            let y = PREVIEW_RIG.displacement(&masses, TAU / 4.0);
            let amplitude = x.hypot(y);
            assert_shown_amplitudes(output, "Прогноз 1× · ", &[amplitude]);
            if grams > 0.0 {
                assert_preview_fields(output, &[(grams, snapped.angle_deg)]);
            }
            (x, y)
        };

        let output = ui.click(PREFILL_PREVIEW_LABEL, 0);
        let (x, y) = check_preview(&output, snapped.grams);
        ui.fill("1,5", "0");
        let output = ui.click(PREFILL_PREVIEW_LABEL, 0);
        assert!(text_shapes(&output).any(|s| s.galley.text() == "Введите конечный шаг массы больше нуля"));
        check_preview(&output, snapped.grams);
        assert_eq!(ui.copy_balance_result(), before);
        ui.scroll("Прогноз остатка 1×", -120.0);
        ui.click(TRANSFER_PREVIEW_LABEL, 0);
        let draft = ui.app.balance.report.as_ref().unwrap().control.as_ref().unwrap();
        let installed = ui.app.balance.installed.parse().unwrap();
        for loads in [&installed, draft.installed.as_ref().unwrap()] {
            let [load] = loads[0].as_slice() else {
                panic!("ожидался один груз")
            };
            assert_eq!(load.mass_g, MassGrams::new(snapped.grams));
            assert_eq!(load.angle_deg, AngleDeg::new(snapped.angle_deg));
        }
        for vector in [
            draft.result.expected.unwrap().residual.vector,
            draft.result.run.vector,
        ] {
            assert!((vector.amplitude - x.hypot(y)).abs() < 0.1);
            assert!((vector.phase_deg() - y.atan2(x).to_degrees()).abs() < 0.1);
        }

        ui.click("Привязать подстановку к шагу массы", 0);
        check_preview(&ui.click(PREFILL_PREVIEW_LABEL, 0), 4.0);
        ui.click("Привязать подстановку к шагу массы", 0);
        ui.fill("0", "10");
        let output = ui.click(PREFILL_PREVIEW_LABEL, 0);
        assert!(text_shapes(&output).any(|s| s.galley.text() == "Без груза (0 г)"));
        check_preview(&output, 0.0);
        ui.click(TRANSFER_PREVIEW_LABEL, 0);
        assert!(ui.app.balance.installed.parse().unwrap()[0].is_empty());
        let draft = ui.app.balance.report.as_ref().unwrap().control.as_ref().unwrap();
        assert!(draft.installed.as_ref().unwrap()[0].is_empty());
        assert!((draft.result.expected.unwrap().residual.vector.amplitude - 600.0).abs() < 0.1);
    }

    #[test]
    fn correction_preview_mounting_setup_one_plane() {
        let dir = tempfile::tempdir().unwrap();
        let dir = dir.path();
        let mut ui = one_plane_preview_panel(dir, 24.0);
        ui.click("Прогноз остатка 1×", 0);
        ui.click("Привязать подстановку к позициям установки", 0);
        ui.fill("Число", "4");
        ui.fill("Первый угол", "-10,5");
        ui.click("Привязать подстановку к шагу массы", 0);
        ui.fill("Шаг массы", "1,5");
        let output = ui.click(PREFILL_PREVIEW_LABEL, 0);
        let before = preview_prediction_rows(&output);
        assert_eq!(before.len(), 2);
        assert_preview_fields(&output, &[(4.5, 349.5)]);
        assert_shown_amplitudes(&output, "Прогноз 1× · ", &[343.08]);

        let name = "Крепление ротора";
        ui.name_session("Имя сеанса", name);
        ui.click("Сохранить сеанс", 0);
        let file = SessionFile::Named(SessionName::parse(name).unwrap());
        write_legacy_without_mounting(dir, &file, Mode::OnePlane);

        let mut ui = Harness::new(dir, Arc::new(Mutex::new(Shared::new())));
        ui.click("Балансировка", 0);
        ui.open_session(name);
        ui.click("Рассчитать", 0);
        ui.click("Прогноз остатка 1×", 0);
        let output = ui.click(PREFILL_PREVIEW_LABEL, 0);
        assert_preview_fields(&output, &[(4.5, 349.5)]);
        assert_eq!(preview_prediction_rows(&output), before);

        ui.open_legacy(LEGACY_ONE_PLANE);
        ui.click("Рассчитать", 0);
        ui.click("Прогноз остатка 1×", 0);
        let output = ui.click(PREFILL_PREVIEW_LABEL, 0);
        assert_eq!(ui.app.balance.preview.mounting, MountingSetup::default());
        assert_preview_fields(&output, &[(4.0, 20.0)]);
        assert_shown_amplitudes(&output, "Прогноз 1× · ", &[0.0]);
    }

    #[test]
    fn transfer_preview_load_one_plane() {
        let dir = tempfile::tempdir().unwrap();
        let dir = dir.path();
        let mass = Mass {
            grams:     3.5,
            angle_deg: 20.0,
        };
        let mut session = session_rig::write_fixture_with_second_load(dir, Some(mass));
        let next = session.history.entries.pop().unwrap().runs;
        session_rig::write_session(dir, &session);
        let mut shared = Shared::new();
        shared.recordings = session
            .setup
            .runs()
            .chain(session.history.runs())
            .chain([&next])
            .map(|run| load_recording(&dir.join(&run.filename), None))
            .collect();
        let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
        ui.click("Балансировка", 0);
        ui.open_session(session_rig::NAME);
        ui.click("Прогноз остатка 1×", 0);
        ui.fill("Масса", "0");
        ui.fill("Угол", "20,0");
        assert!(text_shapes(&ui.frame(Vec::new())).all(|s| s.galley.text() != TRANSFER_PREVIEW_LABEL));
        ui.fill("0", "3,5");
        let output = ui.frame(Vec::new());
        assert_shown_amplitudes(&output, "Прогноз 1× · ", &[75.0]);
        let preview = previewed_residuals(&output);
        assert!(ui.app.balance.installed.parse().is_err());
        ui.click(TRANSFER_PREVIEW_LABEL, 0);
        assert!(ui.app.balance.control.assigned.is_none());
        assert_eq!(ui.app.balance.history.results().count(), 1);
        ui.click("Прогноз остатка 1×", 0);

        ui.view_run(3, Some(next.window));
        ui.click("Назначить", 2);
        ui.click("Рассчитать", 0);
        let check_draft = |ui: &Harness| {
            let report = ui.app.balance.report.as_ref().unwrap();
            let draft = report.control.as_ref().unwrap();
            let expected = draft.result.expected.unwrap();
            assert_eq!(
                [residual_vector_text(
                    expected.residual.vector,
                    report.calibration.initial.vector.amplitude
                )],
                preview.as_slice(),
            );
        };
        check_draft(&ui);
        ui.fill("3.5", "3.25");
        let report = ui.app.balance.report.as_ref().unwrap();
        assert!(report.control.as_ref().unwrap().result.expected.is_none());
        ui.click("Прогноз остатка 1×", 0);
        ui.scroll("Прогноз остатка 1×", -220.0);
        ui.click(TRANSFER_PREVIEW_LABEL, 0);
        check_draft(&ui);
        ui.scroll(TRANSFER_PREVIEW_LABEL, 600.0);
        ui.click("Добавить контрольный пуск", 0);
        ui.click("Обновить сеанс", 0);
        let copied = ui.copy_balance_result();
        assert!(
            copied
                .lines()
                .any(|line| line.strip_prefix("Ожидаемый 1× · ") == Some(&preview[0]))
        );
        let saved: Session = serde_json::from_slice(&fs::read(dir.join(session_rig::FILE)).unwrap()).unwrap();
        let [first, added] = saved.history.entries.as_slice() else {
            panic!("ожидались прежний и новый контрольные пуски");
        };
        assert_eq!(
            serde_json::to_value(first).unwrap(),
            serde_json::to_value(&session.history.entries[0]).unwrap()
        );
        assert_eq!(added.runs.filename, next.filename);
        assert_eq!(
            serde_json::to_value(&added.installed).unwrap(),
            serde_json::json!([[{
                "mass_g": 3.5, "angle_deg": 20.0,
            }]])
        );
    }

    #[test]
    fn copied_control_prediction_comparison_and_run_iq_intervals_one_plane() {
        let dir = tempfile::tempdir().unwrap();
        let dir = dir.path();
        let rig = Rig {
            gain:       150.0,
            sensor_deg: 70.0,
            lag_deg:    35.0,
        };
        let unbalance = Mass {
            grams:     4.0,
            angle_deg: 200.0,
        };
        let trial = Mass {
            grams:     3.0,
            angle_deg: 60.0,
        };
        let installed = Mass {
            grams:     3.5,
            angle_deg: 20.0,
        };
        let partial = Mass {
            grams:     0.3,
            angle_deg: 20.0,
        };
        let window = Selection {
            t_from: 0.3,
            t_to:   0.5,
        };
        let mut shared = Shared::new();
        let second_rig = Rig {
            gain: 210.0,
            lag_deg: 65.0,
            ..rig
        };
        let control_bias = Mass {
            grams: 0.08,
            ..unbalance
        };
        for (rig, name, masses, iq_amplitude) in [
            (rig, "010.parquet", vec![unbalance], 12.0),
            (rig, "011.parquet", vec![unbalance, trial], 8.0),
            (rig, "012.parquet", vec![unbalance, installed], 0.0),
            (second_rig, "014.parquet", vec![unbalance], 0.0),
            (second_rig, "015.parquet", vec![unbalance, trial], 0.0),
            (rig, "016.parquet", vec![unbalance, installed, partial], 0.0),
            (rig, "017.parquet", vec![unbalance, installed, control_bias], 20.0),
        ] {
            let mut recording = super::rig::recording(8, name, 5, |psi| {
                // Три последовательных оборота дают отклонения −A, 0 и +A
                // вдоль начального вектора при неизменных оборотах ротора.
                let rev = psi.div_euclid(TAU) as i64;
                let delta = (rev.rem_euclid(3) - 1) as f64 * iq_amplitude;
                let direction = rig.displacement(&[unbalance], psi) / (rig.gain * unbalance.grams);
                [rig.displacement(&masses, psi) + delta * direction, 0.0]
            });
            recording.selection = Some(window.clone());
            let path = dir.join(name);
            write_parquet(&path, &recording);
            shared.recordings.push(load_recording(&path, None));
        }
        let shared = Arc::new(Mutex::new(shared));

        let mut ui = Harness::new(dir, shared.clone());
        ui.click("Балансировка", 0);
        assert!(ui.app.balance.open);
        // Текущее окно графика ещё не сохранено в Parquet.
        let initial_window = Selection {
            t_from: 0.32,
            t_to:   0.52,
        };
        ui.view_run(0, Some(initial_window.clone()));
        ui.app.use_spline = true;
        ui.app.smooth_1x = 15;
        ui.app.invert_ch0 = true;
        ui.click("Назначить", 0);
        let (selected_run, _) = ui
            .app
            .run_estimate
            .as_ref()
            .unwrap()
            .result
            .as_ref()
            .unwrap();
        let selected = selected_run.vector;
        ui.view_run(1, Some(window.clone()));
        ui.click("Назначить", 1);
        ui.click("Рассчитать", 0);
        assert!(matches!(&ui.app.balance.status, Some(Err(error)) if error.contains("Введите массу")));
        ui.click("Масса", 0);
        ui.frame(vec![egui::Event::Text("3,0".into())]);
        ui.click("Угол", 0);
        ui.frame(vec![egui::Event::Text("60".into())]);
        ui.click("Рассчитать", 0);
        let report = ui.app.balance.report.as_ref().unwrap();
        assert_correction(report.calibration.balance.correction, 4.0, 20.0);
        assert_eq!(report.calibration.balance.trial_quality, TrialQuality::Good);
        assert!((report.calibration.balance.trial_ratio - 0.75).abs() < 0.002);
        assert!(report.control.is_none());
        // Выделение пересекает два оборота по краям, в расчёте остаются девять полных.
        assert_eq!(report.calibration.initial.revolutions, 9);
        assert_eq!(report.calibration.initial.vector, selected);
        let initial_spread = report.calibration.initial.iq_std;
        let trial_spread = report.calibration.with_trial.iq_std;
        // Девять полных оборотов дают выборочное СКО A·√(6/8).
        let sample_factor = (6.0_f64 / 8.0).sqrt();
        assert!(
            (initial_spread - 12.0 * sample_factor).abs() < 0.6,
            "{initial_spread}"
        );
        assert!((trial_spread - 8.0 * sample_factor).abs() < 0.6, "{trial_spread}");
        let spread_from_geometry = |grams: f64, angle_deg: f64, control_spread: f64| {
            let ratio = grams / trial.grams;
            let angle = (angle_deg - trial.angle_deg).to_radians();
            let initial_factor = (1.0 + ratio * ratio - 2.0 * ratio * angle.cos()).sqrt();
            initial_factor * initial_spread + ratio * trial_spread + control_spread
        };
        let assert_spreads = |output: &egui::FullOutput, expected: &[(f64, &str)]| {
            let comparisons = text_shapes(output)
                .filter_map(|shape| shape.galley.job.text.split_once(" · разброс по оборотам "))
                .map(|(_, spread)| spread.split_once(" LSB при PGA 1 · ").unwrap())
                .collect::<Vec<_>>();
            assert_eq!(comparisons.len(), expected.len(), "{comparisons:?}");
            for ((spread, status), &(expected_spread, expected_status)) in
                comparisons.into_iter().zip(expected)
            {
                let spread: f64 = spread.parse().unwrap();
                assert!(
                    (spread - expected_spread).abs() < 0.01,
                    "{spread} ≠ {expected_spread}"
                );
                assert_eq!(status, expected_status);
            }
        };
        let output = ui.frame(Vec::new());
        assert!(text_shapes(&output).any(|s| s.galley.job.text.contains("Оценка погрешности по оборотам")));
        let calibration_text = ui.copy_balance_result();
        assert_copied_lines(
            &calibration_text,
            &[
                "Одноплоскостная балансировка",
                "Углы грузов отсчитываются от метки оборота против вращения.",
                "Корректирующий груз · 4.00 г @ 20.0°",
                "Начальный пуск · 010.parquet · 0.320–0.520 с · ch0",
                "Пробный пуск · 011.parquet · 0.300–0.500 с · ch0",
            ],
        );
        assert!(!calibration_text.contains("Контрольный пуск"));
        assert!(!calibration_text.contains("Докоррекция"));
        let first = "Ротор А";
        let second = "Ротор Б";
        ui.name_session("Имя сеанса", first);
        ui.click("Сохранить сеанс", 0);
        let path = dir.join("balance-session--Ротор А.json");
        let original = fs::read(&path).unwrap();
        let session: Session = serde_json::from_slice(&original).unwrap();
        assert_eq!(session.setup.initial.window, initial_window);
        for (role, run) in [
            ("Начальный пуск", &session.setup.initial),
            ("Пробный пуск", &session.setup.with_trial),
        ] {
            assert_copied_run_iq_intervals(&calibration_text, dir, role, run, Channel::Ch0);
        }
        assert_eq!(calibration_text.matches("Интервалы 1× по диску IQ").count(), 2);
        let saved_calibration_text = ui.copy_balance_result();
        assert_copied_calibration_source(&saved_calibration_text, first);
        for (recording, slot) in [(3, 0), (4, 1)] {
            ui.view_run(recording, None);
            ui.click("Назначить", slot);
        }
        ui.click("Рассчитать", 0);
        ui.name_session(first, second);
        ui.click("Сохранить сеанс", 0);
        let other: Session =
            serde_json::from_slice(&fs::read(dir.join("balance-session--Ротор Б.json")).unwrap()).unwrap();
        assert_eq!(other.setup.initial.filename, "014.parquet");
        assert_eq!(other.setup.with_trial.filename, "015.parquet");
        assert_ne!(other.influence, session.influence);
        ui.name_session(second, first);
        ui.click("Сохранить сеанс", 0);
        assert!(
            matches!(&ui.app.balance.status, Some(Err(error)) if error.contains("с таким именем уже есть"))
        );
        assert_eq!(fs::read(&path).unwrap(), original);

        // Открываем сохранённую калибровку в новом экземпляре приёмника.
        let mut ui = Harness::new(dir, shared);
        ui.click("Балансировка", 0);
        for (name, saved) in [(first, &session), (second, &other), (first, &session)] {
            ui.open_session(name);
            let balance = &ui.app.balance;
            assert_eq!(balance.initial.assigned.as_ref(), Some(&saved.setup.initial));
            assert_eq!(
                balance.with_trial.assigned.as_ref(),
                Some(&saved.setup.with_trial)
            );
            for (restored, saved) in balance
                .influence
                .unwrap()
                .components()
                .into_iter()
                .zip(saved.influence)
            {
                assert!((restored - saved).abs() < 1e-12);
            }
        }
        let output = ui.frame(Vec::new());
        assert_eq!(
            text_shapes(&output)
                .filter(|s| s.galley.job.text.starts_with("Готов · 1×"))
                .count(),
            2
        );
        assert!(ui.app.balance.report.is_none());
        ui.view_run(2, None);
        ui.click("Назначить", 2);
        assert_eq!(
            ui.app.balance.control.assigned.as_ref().unwrap().window.t_from,
            0.0
        );
        ui.click("Рассчитать", 0);
        let report = ui.app.balance.report.as_ref().unwrap();
        for (restored, saved) in report
            .calibration
            .balance
            .influence
            .components()
            .into_iter()
            .zip(session.influence)
        {
            assert!((restored - saved).abs() < 1e-12);
        }
        let control = &report.control.as_ref().unwrap().result;
        assert!(
            (control.run.vector.amplitude / report.calibration.initial.vector.amplitude - 0.125).abs()
                < 0.002
        );
        assert_correction(control.trim, 0.5, 20.0);
        let trimmed = Mass {
            grams:     control.trim.mass_g.as_f64(),
            angle_deg: control.trim.angle_deg().as_f64(),
        };
        let after = rig.recording(&[unbalance, installed, trimmed], 8, "013.parquet");
        let path_after = dir.join(&after.filename);
        write_parquet(&path_after, &after);
        let after = load_recording(&path_after, None);
        let after = measure_run(&after, &whole_recording(&after), Channel::Ch0).unwrap();
        assert!(after.vector.amplitude < 0.01 * report.calibration.initial.vector.amplitude);
        let output = ui.frame(Vec::new());
        for label in [
            "Отклик пробного груза",
            "Корректирующий груз",
            "Остаток",
            "Докоррекция",
        ] {
            assert!(
                text_shapes(&output).any(|shape| shape.galley.job.text.starts_with(label)),
                "нет поля {label}"
            );
        }
        assert!(text_shapes(&output).all(|shape| !shape.galley.job.text.starts_with("Ожидаемый 1×")));
        let draft = ui.copy_balance_result();
        assert!(draft.starts_with(&saved_calibration_text));
        assert_copied_lines(&draft, &["Докоррекция · 0.50 г @ 20.0°"]);
        assert_copied_residual(&draft, "Остаток 1× · ", 75.0);
        assert_copied_control_prediction(&draft, &output, 0);
        assert_copied_lines(&draft, &[PREDICTION_HINT]);
        assert_copied_installed_loads(&draft, &["Установлено · нет сведений о грузах"]);

        ui.click("Обновить сеанс", 0);
        let legacy = fs::read(&path).unwrap();
        let session: Session = serde_json::from_slice(&legacy).unwrap();
        assert!(session.history.is_empty());
        fs::write(dir.join(LEGACY_ONE_PLANE), legacy).unwrap();
        let changed_selection = Selection {
            t_from: 0.42,
            t_to:   0.44,
        };
        // Одного оборота не хватит для калибровки, но окно в JSON остаётся прежним.
        for run in [&session.setup.initial, &session.setup.with_trial] {
            let path = dir.join(&run.filename);
            let mut recording = load_recording(&path, None);
            recording.selection = Some(changed_selection.clone());
            write_parquet(&path, &recording);
            assert_eq!(load_recording(&path, None).selection, recording.selection);
        }
        ui.open_legacy(LEGACY_ONE_PLANE);
        assert!(matches!(&ui.app.balance.status, Some(Ok(message)) if message.contains("Сеанс загружен")));
        assert_eq!(
            ui.app.balance.initial.assigned.as_ref(),
            Some(&session.setup.initial)
        );
        assert_eq!(
            ui.app.balance.with_trial.assigned.as_ref(),
            Some(&session.setup.with_trial)
        );
        ui.fill("Масса", "3,5");
        ui.fill("Угол", "20");
        ui.click("Рассчитать", 0);
        let trim = ui
            .app
            .balance
            .report
            .as_ref()
            .unwrap()
            .control
            .as_ref()
            .unwrap()
            .result
            .trim;
        assert_correction(trim, 0.5, 20.0);
        let output = ui.frame(Vec::new());
        assert_shown_amplitudes(&output, "Ожидаемый 1× · ", &[75.0]);
        assert_shown_amplitudes(&output, "Расхождение 1× · ", &[0.0]);
        assert_copied_installed_loads(&ui.copy_balance_result(), &["Установлено · 3.50 г @ 20.0°"]);

        ui.open_session(first);
        ui.view_run(6, Some(window));
        ui.click("Назначить", 2);
        ui.fill("Масса", "3,5");
        ui.fill("Угол", "20");
        ui.click("Рассчитать", 0);
        let output = ui.frame(Vec::new());
        assert_shown_amplitudes(&output, "Ожидаемый 1× · ", &[75.0]);
        let bias = rig.gain * control_bias.grams;
        assert_shown_amplitudes(&output, "Расхождение 1× · ", &[bias]);
        let predicted = text_shapes(&output)
            .find(|shape| shape.galley.job.text.starts_with("Ожидаемый 1× · "))
            .unwrap();
        // Нуль сигнала стенда отстаёт от метки на один из 40 сэмплов оборота (+9°).
        assert!(
            predicted.galley.job.text.ends_with("фаза -46.0°"),
            "{}",
            predicted.galley.job.text
        );
        let run = ui
            .app
            .balance
            .report
            .as_ref()
            .unwrap()
            .control
            .as_ref()
            .unwrap()
            .result
            .run;
        let control_spread = run.iq_std;
        assert!(
            (control_spread - 20.0 * sample_factor).abs() < 0.6,
            "{control_spread}"
        );
        let right_spread = spread_from_geometry(3.5, 20.0, control_spread);
        assert_spreads(&output, &[(right_spread, "в пределах разброса")]);

        ui.fill("20", "50");
        let output = ui.frame(Vec::new());
        assert!(text_shapes(&output).all(|shape| !shape.galley.job.text.starts_with("Ожидаемый 1×")));
        assert_spreads(&output, &[]);
        assert_copied_installed_loads(
            &ui.copy_balance_result(),
            &["Установлено · нет сведений о грузах"],
        );
        ui.click("Рассчитать", 0);
        let output = ui.frame(Vec::new());
        let report = ui.app.balance.report.as_ref().unwrap();
        let control = &report.control.as_ref().unwrap().result;
        assert_eq!(control.run.vector, run.vector);
        // Модель датчика даёт компоненты вектора при поворотах на 0° и 90°.
        let wrong_load = Mass {
            angle_deg: 50.0,
            ..installed
        };
        let reference = |psi| rig.displacement(&[unbalance, wrong_load], psi);
        let expected = reference(0.0).hypot(reference(TAU / 4.0));
        let error = |psi| reference(psi) - rig.displacement(&[unbalance, installed, control_bias], psi);
        let difference = error(0.0).hypot(error(TAU / 4.0));
        assert_shown_amplitudes(&output, "Остаток · ", &[75.0 + bias]);
        assert_shown_amplitudes(&output, "Ожидаемый 1× · ", &[expected]);
        assert_shown_amplitudes(&output, "Расхождение 1× · ", &[difference]);
        assert_spreads(
            &output,
            &[(spread_from_geometry(3.5, 50.0, control_spread), "выше разброса")],
        );

        ui.fill("50", "20");
        ui.click("Добавить контрольный пуск", 0);
        let second_control_window = Selection {
            t_from: 0.35,
            t_to:   0.55,
        };
        ui.view_run(5, Some(second_control_window.clone()));
        ui.click("Назначить", 2);
        ui.fill("Масса", "3,5");
        ui.fill("Угол", "20");
        ui.click("Ещё груз", 0);
        ui.fill("Масса", "0,3");
        ui.fill("Угол", "20");
        ui.click("Добавить контрольный пуск", 0);
        ui.click("Обновить сеанс", 0);
        let json: serde_json::Value = serde_json::from_slice(&fs::read(&path).unwrap()).unwrap();
        let entries = json["history"]["entries"].as_array().unwrap();
        assert_eq!(entries.len(), 2);
        assert_eq!(entries[0]["runs"]["filename"], "017.parquet");
        assert_eq!(entries[1]["runs"]["filename"], "016.parquet");
        assert_eq!(
            entries[1]["runs"]["window"],
            serde_json::to_value(second_control_window).unwrap()
        );

        let mut ui = Harness::new(dir, ui.app.shared.clone());
        ui.click("Балансировка", 0);
        ui.open_session(first);
        let copied = ui.copy_balance_result();
        assert!(copied.starts_with(&saved_calibration_text));
        let assert_control_intervals = |text: &str, index: ControlIndex| {
            let run: RunRef = serde_json::from_value(entries[index.0]["runs"].clone()).unwrap();
            assert_copied_run_iq_intervals(text, dir, "Контрольный пуск", &run, Channel::Ch0);
            assert_eq!(text.matches("Интервалы 1× по диску IQ").count(), 3);
        };
        assert_control_intervals(&copied, ControlIndex(1));
        assert_copied_lines(
            &copied,
            &[
                "Контрольный пуск · 016.parquet · 0.350–0.550 с · ch0",
                "Докоррекция · 0.20 г @ 20.0°",
            ],
        );
        assert_copied_residual(&copied, "Остаток 1× · ", 30.0);
        assert!(!operator_report_details(&copied).contains("017.parquet"));
        let output = ui.scroll_down("Рассчитать");
        let comparisons = assert_copied_comparisons(&copied, &output, 1);
        assert_copied_control_prediction(&copied, &output, 1);
        assert_copied_residual(&copied, "Ожидаемый 1× · ", 30.0);
        assert_copied_residual(&copied, "Расхождение 1× · ", 0.0);
        assert_shown_amplitudes(&output, "Остаток · ", &[75.0 + bias, 30.0]);
        assert_shown_amplitudes(&output, "Ожидаемый 1× · ", &[75.0, 30.0]);
        assert_shown_amplitudes(&output, "Расхождение 1× · ", &[bias, 0.0]);
        assert_spreads(
            &output,
            &[
                (right_spread, "в пределах разброса"),
                (spread_from_geometry(3.8, 20.0, 0.0), "в пределах разброса"),
            ],
        );
        let installed = text_shapes(&output)
            .filter_map(|text| text.galley.job.text.strip_prefix("Установлено · "))
            .collect::<Vec<_>>();
        assert_eq!(installed, ["3.50 г @ 20.0°", "3.50 г @ 20.0° + 0.30 г @ 20.0°"]);
        assert_rendered_weight(&output, "Докоррекция", 0.2, 20.0);
        ui.click("Контрольный пуск 1", 0);
        let output = ui.frame(Vec::new());
        assert_rendered_weight(&output, "Докоррекция", 0.58, 20.0);
        ui.scroll("Контрольный пуск 1", 400.0);
        let copied = ui.copy_balance_result();
        assert!(copied.starts_with(&saved_calibration_text));
        assert_control_intervals(&copied, ControlIndex(0));
        assert_copied_lines(
            &copied,
            &[
                "Контрольный пуск · 017.parquet · 0.300–0.500 с · ch0",
                "Докоррекция · 0.58 г @ 20.0°",
            ],
        );
        assert_copied_residual(&copied, "Остаток 1× · ", 75.0 + bias);
        assert_ne!(assert_copied_comparisons(&copied, &output, 1), comparisons);
        assert_copied_control_prediction(&copied, &output, 1);
        assert_copied_residual(&copied, "Ожидаемый 1× · ", 75.0);
        assert_copied_residual(&copied, "Расхождение 1× · ", bias);
        assert!(!operator_report_details(&copied).contains("016.parquet"));

        fs::remove_file(dir.join("012.parquet")).unwrap();
        ui.open_legacy(LEGACY_ONE_PLANE);
        assert!(
            matches!(&ui.app.balance.status, Some(Err(error)) if error.contains("012.parquet") && error.contains("недоступна"))
        );
    }

    fn phase_aligned_recording(
        pga: u8,
        name: &str,
        offset: usize,
        signal: impl Fn(f64) -> [f64; 2],
    ) -> Recording {
        let mut rec = super::rig::recording(pga, name, offset, signal);
        // Совмещаем метку с нулём фазы синтетического сигнала.
        let sample_step = rec.samples[1].tick - rec.samples[0].tick;
        for tick in &mut rec.kp_ticks {
            *tick += sample_step;
        }
        rec
    }

    #[test]
    fn compare_adjacent_controls_one_plane() {
        let temp = tempfile::tempdir().unwrap();
        let dir = temp.path();
        let mut session = session_rig::write_fixture(dir);
        // Сеанс использует ch1. Порядок добавления отличается от порядка имён файлов.
        session.history.entries = [
            (24, [600.0, 40.0], false),
            (23, [250.0, 60.0], false),
            (21, [215.0, 50.0], false),
            (22, [20.0, 0.0], true),
        ]
        .map(|(number, signal, half_speed)| {
            Entry {
                runs:      write_adjacent_control(dir, number, [[50.0, 0.0], signal], half_speed),
                installed: [Vec::new()],
            }
        })
        .into();
        let file = SessionFile::Named(SessionName::parse(session_rig::NAME).unwrap());
        let mut shared = Shared::new();
        shared.recordings = session
            .setup
            .runs()
            .chain(session.history.runs())
            .map(|run| load_recording(&dir.join(&run.filename), None))
            .collect();
        let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
        ui.app.balance.open = true;
        let warning = ui.ctx.global_style().visuals.warn_fg_color;
        let mut select = |index| {
            session.history.selected = Some(ControlIndex(index));
            session_rig::write_session(dir, &session);
            ui.app.balance.load(&file, &ui.app.shared).unwrap();
            ui.frame(Vec::new());
            ui.frame(Vec::new())
        };
        let first = select(0);
        let comparisons: Vec<_> = text_shapes(&first)
            .map(|shape| shape.galley.text())
            .filter(|label| label.starts_with("Сравнение 1×"))
            .collect();
        assert_eq!(
            comparisons,
            ["Сравнение 1× · у первого контрольного пуска нет предыдущего"]
        );

        let second_interval = adjacent_control_interval(250.0, 60.0);
        assert_amplitude_comparison(
            &select(1),
            "Сравнение 1× · пуск 1 → 2 · ",
            "снижение различимо",
            [adjacent_control_interval(600.0, 40.0), second_interval],
            warning,
        );
        assert_amplitude_comparison(
            &select(2),
            "Сравнение 1× · пуск 2 → 3 · ",
            "интервалы перекрываются",
            [second_interval, adjacent_control_interval(215.0, 50.0)],
            warning,
        );
        assert_adjacent_rpm_mismatch(&select(3), "Сравнение 1× · пуск 3 → 4 · ", warning);
    }

    #[test]
    fn adjacent_control_iq_distance_panel_one_plane() {
        let temp = tempfile::tempdir().unwrap();
        let dir = temp.path();
        let mut session = write_phase_history(dir);
        let file = SessionFile::Named(SessionName::parse(session_rig::NAME).unwrap());
        let mut shared = Shared::new();
        shared.recordings = session
            .setup
            .runs()
            .chain(session.history.runs())
            .map(|run| load_recording(&dir.join(&run.filename), None))
            .collect();
        let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
        ui.app.balance.open = true;
        let warning = ui.ctx.global_style().visuals.warn_fg_color;

        for (index, expected) in [
            None,
            Some(PHASE_ROWS[0]),
            Some(PHASE_ROWS[1]),
            Some(PHASE_ROWS[2]),
            None,
        ]
        .into_iter()
        .enumerate()
        {
            session.history.selected = Some(ControlIndex(index));
            session_rig::write_session(dir, &session);
            ui.app.balance.load(&file, &ui.app.shared).unwrap();
            ui.frame(Vec::new());
            let output = ui.frame(Vec::new());
            assert_copied_adjacent_control(&ui.copy_balance_result(), &output);
            let phases: Vec<_> = text_shapes(&output)
                .map(|shape| shape.galley.text())
                .filter(|row| row.starts_with("Сравнение фаз 1×"))
                .collect();
            assert_eq!(phases, expected.as_slice());
            assert_eq!(shown_iq_distances(&output), phases.len());
            if index == 4 {
                assert_adjacent_rpm_mismatch(&output, "Сравнение 1× · пуск 4 → 5 · ", warning);
            }
        }

        ui.scroll_down("Рассчитать");
        ui.click("Контрольный пуск 2", 0);
        let output = ui.scroll("Контрольный пуск 2", 400.0);
        assert!(text_shapes(&output).any(|shape| shape.galley.text() == PHASE_ROWS[0]));
        assert_copied_adjacent_control(&ui.copy_balance_result(), &output);
    }

    #[test]
    fn compare_control_prediction_phase_one_plane_panel() {
        let temp = tempfile::tempdir().unwrap();
        let dir = temp.path();
        let session = write_one_plane_prediction_history(dir);
        let mut shared = Shared::new();
        shared.recordings = session
            .setup
            .runs()
            .chain(session.history.runs())
            .map(|run| load_recording(&dir.join(&run.filename), None))
            .collect();
        let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
        ui.click("Балансировка", 0);
        ui.open_session(session_rig::NAME);
        let output = ui.scroll("Рассчитать", -680.0);
        let phases: Vec<_> = text_shapes(&output)
            .map(|shape| shape.galley.text())
            .filter(|row| row.starts_with("Фазы остатка 1×"))
            .collect();
        assert_eq!(phases, ONE_PLANE_PREDICTION_PHASE_ROWS);
    }

    fn assert_adjacent_rpm_mismatch(output: &egui::FullOutput, prefix: &str, warning: egui::Color32) {
        let mut lines = text_shapes(output)
            .filter_map(|shape| shape.galley.text().strip_prefix(prefix).map(|text| (shape, text)));
        let (shape, text) = lines.next().unwrap_or_else(|| panic!("нет строки {prefix}"));
        assert_eq!(
            text,
            "пуски несопоставимы · обороты 3000.0 → 1500.0 об/мин (-50.00 %, превышен допуск ±1.0 %)"
        );
        assert_eq!(shape.galley.job.sections[0].format.color, warning);
        assert!(lines.next().is_none(), "{prefix}");
    }

    fn assert_copied_adjacent_control(copied: &str, output: &egui::FullOutput) {
        let is_comparison = |line: &&str| {
            line.starts_with("Сравнение 1× · ")
                || line.starts_with("Сравнение фаз 1× · ")
                || line.starts_with(IQ_DISTANCE_PREFIX)
        };
        let shown: Vec<_> = text_shapes(output)
            .map(|shape| shape.galley.text())
            .filter(is_comparison)
            .collect();
        assert!(!shown.is_empty());
        assert_eq!(copied.lines().filter(is_comparison).collect::<Vec<_>>(), shown);
    }

    fn shown_iq_distances(output: &egui::FullOutput) -> usize {
        text_shapes(output)
            .filter(|shape| shape.galley.text().starts_with(IQ_DISTANCE_PREFIX))
            .count()
    }

    fn assert_adjacent_iq_response_panel(ui: &mut Harness, report: &str, rows: &[&str]) {
        let over = button_pos(&ui.frame(Vec::new()), "Рассчитать", 0);
        ui.scroll_to(over, COPY_RESULT_LABEL);
        assert_eq!(ui.copy_balance_result(), report);
        // Строки расположены рядом с остальными показателями выбранной пары.
        let anchor = rows.first().copied().unwrap_or("Сравнение 1× · ");
        let output = ui.scroll_to(over, anchor);
        let shown: Vec<_> = text_shapes(&output)
            .map(|shape| shape.galley.text())
            .filter(|line| line.starts_with(IQ_RESPONSE_PREFIX))
            .collect();
        assert_eq!(shown, rows);
    }

    #[test]
    fn one_plane_adjacent_control_iq_response_panel() {
        let temp = tempfile::tempdir().unwrap();
        let dir = temp.path();
        let mut session = one_plane_iq_response_session(dir);
        let name = session_rig::NAME;
        let file = SessionFile::Named(SessionName::parse(name).unwrap());
        for index in 0..session.history.entries.len() {
            session.history.selected = Some(ControlIndex(index));
            session_rig::write_session(dir, &session);
            let mut shared = Shared::new();
            shared.recordings = session
                .setup
                .runs()
                .chain(session.history.runs())
                .map(|run| load_recording(&dir.join(&run.filename), None))
                .collect();
            let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
            ui.screen_height = 1500.0;
            ui.click("Балансировка", 0);
            ui.open_session(name);
            let report = report::replay(dir, &file, Mode::OnePlane).unwrap();
            assert_adjacent_iq_response_panel(
                &mut ui,
                &report,
                &assert_one_plane_adjacent_iq_response(&report, index),
            );
        }
    }

    #[test]
    fn two_plane_adjacent_control_iq_response_panel() {
        let temp = tempfile::tempdir().unwrap();
        let dir = temp.path();
        let mut session = two_plane_iq_response_session(dir);
        let name = "Ротор Б";
        let file = SessionFile::Named(SessionName::parse(name).unwrap());
        for index in 0..session.history.entries.len() {
            session.history.selected = Some(ControlIndex(index));
            fs::write(
                dir.join(file.filename(Mode::TwoPlanes)),
                serde_json::to_vec(&session).unwrap(),
            )
            .unwrap();
            let mut shared = Shared::new();
            shared.recordings = session
                .setup
                .references()
                .chain(session.history.runs().flat_map(RunRefs::refs))
                .map(|run| load_recording(&dir.join(&run.filename), None))
                .collect();
            let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
            ui.screen_height = 1500.0;
            ui.click("Балансировка", 0);
            ui.click("Две плоскости", 0);
            ui.open_session(name);
            let report = report::replay(dir, &file, Mode::TwoPlanes).unwrap();
            assert_adjacent_iq_response_panel(
                &mut ui,
                &report,
                &assert_two_plane_adjacent_iq_response(&report, index),
            );
        }
    }

    #[test]
    fn adjacent_control_iq_distance_panel_two_planes() {
        for acquisition in [Acquisition::Together, Acquisition::MoveSensor(Channel::Ch1)] {
            let temp = tempfile::tempdir().unwrap();
            let dir = temp.path();
            let mut session = write_two_plane_phase_history(dir, acquisition);
            let mut shared = Shared::new();
            shared.recordings = session
                .setup
                .references()
                .chain(session.history.runs().flat_map(RunRefs::refs))
                .map(|run| load_recording(&dir.join(&run.filename), None))
                .collect();
            let shared = Arc::new(Mutex::new(shared));
            let moved = matches!(acquisition, Acquisition::MoveSensor(_));
            for (index, rows) in std::iter::once(&[][..])
                .chain(TWO_PLANE_PHASE_ROWS.iter().map(|rows| rows.as_slice()))
                .enumerate()
            {
                session.history.selected = Some(ControlIndex(index));
                fs::write(dir.join(LEGACY_TWO_PLANES), serde_json::to_vec(&session).unwrap()).unwrap();
                let mut ui = Harness::new(dir, shared.clone());
                ui.click("Балансировка", 0);
                ui.click("Две плоскости", 0);
                ui.open_legacy(LEGACY_TWO_PLANES);
                let output = ui.scroll("Рассчитать", -550.0);
                let copied = ui.copy_balance_result();
                assert_copied_adjacent_control(&copied, &output);
                let phases: Vec<_> = text_shapes(&output)
                    .map(|shape| shape.galley.text())
                    .filter(|row| row.starts_with("Сравнение фаз 1×"))
                    .collect();
                if moved && index == 2 {
                    let warning = ui.ctx.global_style().visuals.warn_fg_color;
                    assert_adjacent_rpm_mismatch(&output, "Сравнение 1× · пуск 2 → 3 · опора 2 · ", warning);
                    assert_eq!(phases, &rows[..1]);
                } else {
                    assert_eq!(phases, rows);
                }
                assert_eq!(shown_iq_distances(&output), phases.len());
            }
        }
    }

    #[test]
    fn compare_control_prediction_phase_two_plane_panel() {
        for acquisition in [Acquisition::Together, Acquisition::MoveSensor(Channel::Ch1)] {
            let temp = tempfile::tempdir().unwrap();
            let dir = temp.path();
            let session = write_two_plane_prediction_history(dir, acquisition);
            fs::write(dir.join(LEGACY_TWO_PLANES), serde_json::to_vec(&session).unwrap()).unwrap();
            let mut shared = Shared::new();
            shared.recordings = session
                .setup
                .references()
                .chain(session.history.runs().flat_map(RunRefs::refs))
                .map(|run| load_recording(&dir.join(&run.filename), None))
                .collect();
            let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
            ui.click("Балансировка", 0);
            ui.click("Две плоскости", 0);
            ui.open_legacy(LEGACY_TWO_PLANES);
            let output = ui.scroll("Рассчитать", -750.0);
            let phases: Vec<_> = text_shapes(&output)
                .map(|shape| shape.galley.text())
                .filter(|row| row.starts_with("Фазы остатка 1×"))
                .collect();
            assert_two_plane_prediction_phases(&phases, acquisition);
        }
    }

    #[test]
    fn one_plane_install_loads_from_history() {
        let dir = tempfile::tempdir().unwrap();
        let dir = dir.path();
        let session = session_rig::write_fixture(dir);
        let next = RunRef {
            filename: "014.parquet".into(),
            ..session.history.entries[0].runs.clone()
        };
        fs::copy(dir.join("012.parquet"), dir.join(&next.filename)).unwrap();
        let mut shared = Shared::new();
        shared.recordings = session
            .setup
            .runs()
            .chain(session.history.runs())
            .chain([&next])
            .map(|run| load_recording(&dir.join(&run.filename), None))
            .collect();
        let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
        ui.screen_height = 1450.0;
        ui.click("Балансировка", 0);
        ui.open_session(session_rig::NAME);
        ui.view_run(4, Some(next.window.clone()));
        ui.click("Назначить", 2);

        let old_loads = [vec![Load::parse("3", "25").unwrap()]];
        ui.app.balance.installed.fill(&old_loads);
        ui.click("Рассчитать", 0);
        let draft = |ui: &Harness| {
            let report = ui.app.balance.report.as_ref().unwrap();
            report.control.as_ref().unwrap().result.expected
        };
        assert!(draft(&ui).is_some());
        let saved_file = dir.join(session_rig::FILE);
        let saved_before = fs::read(&saved_file).unwrap();
        let entries_before = serde_json::to_value(&session.history.entries).unwrap();
        let over = button_pos(&ui.frame(Vec::new()), COPY_HISTORY_LOADS_LABEL, 0);

        for (index, expected) in [(0, &[(2.0, -10.0), (2.0, 50.0)][..]), (1, &[][..])] {
            if index == 1 {
                ui.scroll_to(over, "Контрольный пуск 2");
                ui.click("Контрольный пуск 2", 0);
                ui.scroll_at(over, 800.0);
            }
            let output = ui.click(COPY_HISTORY_LOADS_LABEL, 0);
            let panel = &ui.app.balance;
            let [loads] = panel.installed.parse().unwrap();
            let loads: Vec<_> = loads
                .iter()
                .map(|load| (load.mass_g.as_f64(), load.angle_deg.as_f64()))
                .collect();
            assert_eq!(loads, expected);
            if expected.is_empty() {
                assert!(text_shapes(&output).any(|shape| shape.galley.text() == "Без груза"));
            }
            assert!(draft(&ui).is_none());
            assert_eq!(panel.control.assigned.as_ref(), Some(&next));
            let history = panel.history.snapshot();
            assert_eq!(history.selected.unwrap().0, index);
            assert_eq!(serde_json::to_value(history.entries).unwrap(), entries_before);
            assert_eq!(fs::read(&saved_file).unwrap(), saved_before);
        }

        ui.click("Добавить контрольный пуск", 0);
        let history = ui.app.balance.history.snapshot();
        let [first, second, added] = history.entries.as_slice() else {
            panic!("ожидались два прежних и один новый пуск");
        };
        assert_eq!(serde_json::to_value([first, second]).unwrap(), entries_before);
        assert_eq!(added.runs, next);
        assert!(added.installed[0].is_empty());
    }

    #[test]
    fn copy_one_plane_control_history() {
        let temp = tempfile::tempdir().unwrap();
        let dir = temp.path();
        let session = session_rig::write_fixture(dir);
        let mut shared = Shared::new();
        shared.recordings = session
            .setup
            .runs()
            .chain(session.history.runs())
            .map(|run| load_recording(&dir.join(&run.filename), None))
            .collect();
        let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
        ui.click("Балансировка", 0);
        ui.open_session(session_rig::NAME);
        ui.scroll_down("Рассчитать");
        ui.click("Контрольный пуск 2", 0);
        ui.scroll("Контрольный пуск 2", 500.0);

        let file = dir.join(session_rig::FILE);
        let saved_before = fs::read(&file).unwrap();
        let copied = ui.copy_balance_result();
        assert_control_history_summary(
            &copied,
            &[
                ("Контрольный пуск 1", None),
                ("012.parquet · 0.340–0.560 с · ch1 · остаток 1× ", Some(92.38)),
                ("Установлено · 2.00 г @ -10.0° + 2.00 г @ 50.0°", None),
                ("Контрольный пуск 2 · выбран", None),
                ("013.parquet · 0.360–0.580 с · ch1 · остаток 1× ", Some(600.0)),
                ("Установлено · без груза", None),
            ],
        );
        assert_eq!(ui.app.balance.history.snapshot().selected.map(|index| index.0), Some(1));
        assert_eq!(fs::read(&file).unwrap(), saved_before);
        ui.click("Обновить сеанс", 0);
        ui.open_session(session_rig::NAME);
        assert_eq!(ui.copy_balance_result(), copied);
    }

    #[test]
    fn control_prediction_spread_contributions_panel() {
        use vibro_analysis::balance::influence::InfluenceMatrix;

        let temp = tempfile::tempdir().unwrap();
        let dir = temp.path();
        let acquisition = Acquisition::MoveSensor(Channel::Ch1);
        let mut session = two_plane_rig::session_fixture(dir, acquisition);
        // Два груза по 3,5 г под углами ±60° от 20° дают тот же суммарный вектор 3,5 г при 20°.
        session.history.entries[1].installed[0] = vec![
            Load::parse("3.5", "-40").unwrap(),
            Load::parse("3.5", "80").unwrap(),
        ];
        let name = "Вклады грузов";
        let file = dir.join(format!("balance-2planes-session--{name}.json"));
        fs::write(file, serde_json::to_vec(&session).unwrap()).unwrap();

        let recording = |run: &RunRef| run.recording_parquet(dir);
        let matrix = InfluenceMatrix::from_components(session.influence).unwrap();
        let calibration = session.setup.calibrate(Some(matrix), recording).unwrap();
        let mut shared = Shared::new();
        shared.recordings = session
            .setup
            .references()
            .chain(session.history.runs().flat_map(RunRefs::refs))
            .map(|run| recording(run).unwrap())
            .collect();
        let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
        ui.screen_height = 1600.0;
        ui.click("Балансировка", 0);
        ui.click("Две плоскости", 0);
        ui.open_session(name);
        let output = ui.frame(Vec::new());
        let over = button_pos(&output, "Две плоскости", 0) + egui::vec2(200.0, 340.0);
        ui.scroll_to(over, "Контрольный пуск 2");

        // Амплитуды и фазы путей модели с учётом сдвига метки на 9°.
        let oracle = [
            [(525.0, 134.0_f64), (170.0, -14.0)],
            [(192.5, -16.0), (260.0, 48.0)],
        ];
        for (index, entry) in session.history.entries.iter().enumerate() {
            if index == 1 {
                ui.scroll_at(over, 300.0);
                ui.scroll_to(over, "Контрольный пуск 2");
                ui.click("Контрольный пуск 2", 0);
            }
            let runs = entry.runs.measure(acquisition, recording).unwrap();
            let result =
                report::TwoPlaneControlResult::evaluate(&calibration, runs, Some(&entry.installed)).unwrap();
            let output = ui.scroll_to(over, "Докоррекция в плоскости 2");
            let shown: Vec<_> = text_shapes(&output)
                .map(|shape| shape.galley.text())
                .filter(|line| line.starts_with("Вклад плоскости "))
                .collect();
            let text = ui.copy_balance_result();
            two_plane_rig::assert_control_prediction_spread_contributions(text.lines(), index == 1);
            for row in text.lines().filter(|line| line.starts_with("Разброс прогноза 1× · ")) {
                assert!(text_shapes(&output).any(|shape| shape.galley.text() == row), "{row}");
            }
            let predictions = result.expected.unwrap();
            for (support, ((prediction, run), expected)) in
                predictions.into_iter().zip(runs).zip(oracle).enumerate()
            {
                let initial = calibration.measurements.initial[support].vector;
                let [first, second] = prediction.contributions.map(VibroVector::to_complex);
                let sum = initial.to_complex() + first + second;
                assert!((sum - prediction.residual.vector.to_complex()).norm() < 1e-9);
                assert!((sum - run.vector.to_complex()).norm() < 0.1);
                for (plane, (contribution, (amplitude, phase))) in
                    prediction.contributions.into_iter().zip(expected).enumerate()
                {
                    let empty = entry.installed[plane].is_empty();
                    let prefix = format!("Вклад плоскости {} в 1× · опора {} · ", plane + 1, support + 1);
                    let line = text.lines().find(|line| line.starts_with(&prefix)).unwrap();
                    assert!(shown.contains(&line), "{line} · показано {shown:?}");
                    if empty {
                        assert_eq!(contribution.amplitude, 0.0);
                        assert!(!line.contains("фаза"), "{line}");
                    } else {
                        let expected = VibroVector::new(amplitude, phase.to_radians());
                        assert!((contribution - expected).amplitude < 0.1, "{line}");
                        assert!(line.ends_with(&format!("фаза {phase:.1}°")), "{line}");
                    }
                    assert_copied_residual(&text, &prefix, if empty { 0.0 } else { amplitude });
                }
            }
        }
    }

    #[test]
    fn copy_two_plane_control_loads_to_draft() {
        let temp = tempfile::tempdir().unwrap();
        let dir = temp.path();
        let mut session = two_plane_rig::session_fixture(dir, Acquisition::MoveSensor(Channel::Ch1));
        session.history.selected = Some(ControlIndex(1));
        session.history.entries[0].installed[1] = vec![Load::parse("1.5", "75").unwrap()];
        let mut draft = session.history.entries[1].runs.clone();
        for (number, run) in [40, 41]
            .into_iter()
            .zip(std::iter::once(&mut draft.first).chain(&mut draft.second))
        {
            let filename = format!("{number:03}.parquet");
            fs::copy(dir.join(&run.filename), dir.join(&filename)).unwrap();
            run.filename = filename;
        }
        let name = "Перенос из истории";
        let file = dir.join(format!("balance-2planes-session--{name}.json"));
        let saved_before = serde_json::to_vec(&session).unwrap();
        fs::write(&file, &saved_before).unwrap();
        let mut shared = Shared::new();
        shared.recordings = session
            .setup
            .references()
            .chain(session.history.runs().flat_map(RunRefs::refs))
            .chain(draft.refs())
            .map(|run| load_recording(&dir.join(&run.filename), None))
            .collect();
        let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
        ui.screen_height = 1800.0;
        ui.click("Балансировка", 0);
        ui.click("Две плоскости", 0);
        ui.open_session(name);
        let output = ui.frame(Vec::new());
        let over = button_pos(&output, "Две плоскости", 0) + egui::vec2(200.0, 340.0);
        for (support, run) in draft.refs().enumerate() {
            ui.view_run(10 + support, Some(run.window.clone()));
            ui.click("Назначить", 6 + support);
        }

        let check_fields = |output: &egui::FullOutput, expected: [&[f64]; 2]| {
            let labels: Vec<_> = text_shapes(output).map(|shape| shape.galley.text()).collect();
            for (i, expected) in expected.into_iter().enumerate() {
                let title = format!("Фактически установленные грузы · плоскость {}", i + 1);
                let fields: Vec<_> = labels
                    .iter()
                    .copied()
                    .skip_while(|label| *label != title)
                    .skip(1)
                    .take_while(|label| *label != "Ещё груз")
                    .collect();
                let values: Vec<_> = fields.iter().filter_map(|label| label.parse::<f64>().ok()).collect();
                assert_eq!(values, expected, "{fields:?}");
                assert_eq!(fields.contains(&"Без груза"), expected.is_empty(), "{fields:?}");
            }
        };
        ui.scroll_to(over, COPY_HISTORY_LOADS_LABEL);
        ui.click(COPY_HISTORY_LOADS_LABEL, 0);
        let output = ui.scroll_at(over, -160.0);
        check_fields(&output, [&[3.5, 20.0], &[2.0, 135.0]]);
        ui.click("Рассчитать", 0);
        ui.scroll_to(over, "Черновик контрольного пуска");
        let output = ui.scroll_at(over, -140.0);
        assert!(text_shapes(&output).any(|shape| shape.galley.text().starts_with("Ожидаемый 1×")));

        ui.scroll_to(over, "Контрольный пуск 1");
        ui.click("Контрольный пуск 1", 0);
        ui.scroll_at(over, 2000.0);
        ui.scroll_to(over, COPY_HISTORY_LOADS_LABEL);
        ui.click(COPY_HISTORY_LOADS_LABEL, 0);
        let output = ui.scroll_at(over, -160.0);
        check_fields(&output, [&[], &[1.5, 75.0]]);
        let output = ui.scroll_to(over, PREDICTION_HINT);
        assert!(text_shapes(&output).any(|shape| shape.galley.text() == "Черновик контрольного пуска"));
        assert_eq!(fs::read(&file).unwrap(), saved_before);

        ui.scroll_at(over, 2000.0);
        ui.scroll_to(over, "Добавить контрольный пуск");
        ui.click("Добавить контрольный пуск", 0);
        ui.scroll_at(over, 2000.0);
        ui.scroll_to(over, "Обновить сеанс");
        ui.click("Обновить сеанс", 0);
        let saved: TwoPlaneSession = serde_json::from_slice(&fs::read(&file).unwrap()).unwrap();
        let [first, second, added] = saved.history.entries.as_slice() else {
            panic!("ожидались два прежних и один новый контрольный пуск");
        };
        assert_eq!(
            serde_json::to_value([first, second]).unwrap(),
            serde_json::to_value(session.history.entries).unwrap()
        );
        assert_eq!(
            serde_json::to_value(&added.runs).unwrap(),
            serde_json::to_value(&draft).unwrap()
        );
        assert_eq!(
            serde_json::to_value(&added.installed).unwrap(),
            serde_json::to_value(&first.installed).unwrap()
        );
    }

    #[test]
    fn copy_two_plane_control_history() {
        let temp = tempfile::tempdir().unwrap();
        let dir = temp.path();
        let mut session = two_plane_rig::session_fixture(dir, Acquisition::MoveSensor(Channel::Ch1));
        // Порядок добавления отличается от порядка имён файлов.
        session.history.entries.swap(0, 1);
        let name = "Ротор Б";
        let file = dir.join(format!("balance-2planes-session--{name}.json"));
        let saved_before = serde_json::to_vec(&session).unwrap();
        fs::write(&file, &saved_before).unwrap();
        let mut shared = Shared::new();
        shared.recordings = session
            .setup
            .references()
            .chain(session.history.runs().flat_map(RunRefs::refs))
            .map(|run| load_recording(&dir.join(&run.filename), None))
            .collect();
        let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
        ui.screen_height = 850.0;
        ui.click("Балансировка", 0);
        ui.click("Две плоскости", 0);
        ui.open_session(name);
        let output = ui.frame(Vec::new());
        let over = button_pos(&output, "Две плоскости", 0) + egui::vec2(200.0, 340.0);
        ui.scroll_to(over, "Контрольный пуск 2");
        ui.click("Контрольный пуск 2", 0);
        ui.scroll_to(over, "Докоррекция в плоскости 2");

        let copied = ui.copy_balance_result();
        assert_control_history_summary(
            &copied,
            &[
                ("Контрольный пуск 1", None),
                (
                    "Опора 1 · 038.parquet · 0.300–0.560 с · ch1 · остаток 1× ",
                    Some(45.0),
                ),
                (
                    "Опора 2 · 039.parquet · 0.340–0.560 с · ch1 · остаток 1× ",
                    Some(80.92),
                ),
                ("Установлено в плоскости 1 · 3.50 г @ 20.0°", None),
                ("Установлено в плоскости 2 · 2.00 г @ 135.0°", None),
                ("Контрольный пуск 2 · выбран", None),
                (
                    "Опора 1 · 036.parquet · 0.300–0.560 с · ch1 · остаток 1× ",
                    Some(564.42),
                ),
                (
                    "Опора 2 · 037.parquet · 0.340–0.560 с · ch1 · остаток 1× ",
                    Some(255.27),
                ),
                ("Установлено в плоскости 1 · без груза", None),
                ("Установлено в плоскости 2 · 2.00 г @ 135.0°", None),
            ],
        );
        assert_eq!(fs::read(&file).unwrap(), saved_before);
        assert_copied_lines(
            &copied,
            &["Контрольный пуск · опора 1 · 036.parquet · 0.300–0.560 с · ch1"],
        );
        assert_eq!(ui.copy_balance_result(), copied);
    }

    fn assert_control_history_summary(text: &str, expected: &[(&str, Option<f64>)]) {
        let (_, history) = text
            .split_once(&format!("\n\n{}\n", report::CONTROL_HISTORY_TITLE))
            .expect("в отчёте есть история контрольных пусков");
        assert_eq!(history.lines().count(), expected.len(), "{history}");
        for (line, &(prefix, amplitude)) in history.lines().map(str::trim_start).zip(expected) {
            if let Some(amplitude) = amplitude {
                let (value, _) = line
                    .strip_prefix(prefix)
                    .unwrap()
                    .split_once(" LSB при PGA 1")
                    .unwrap();
                let value: f64 = value.parse().unwrap();
                assert!((value - amplitude).abs() < 0.1, "{line}");
            } else {
                assert_eq!(line, prefix);
            }
        }
    }

    #[test]
    fn one_plane_result_scroll_navigation() {
        let temp = tempfile::tempdir().unwrap();
        let dir = temp.path();
        let session = session_rig::write_fixture(dir);
        let mut shared = Shared::new();
        shared.recordings = session
            .setup
            .runs()
            .chain(session.history.runs())
            .map(|run| load_recording(&dir.join(&run.filename), None))
            .collect();
        let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
        ui.screen_height = 850.0;
        ui.click("Балансировка", 0);
        let output = ui.frame(Vec::new());
        let over = button_pos(&output, "Две плоскости", 0) + egui::vec2(200.0, 340.0);
        ui.scroll_to(over, "Открыть сеанс");
        ui.open_session(session_rig::NAME);
        ui.scroll_to(over, "Векторы пусков 1×");
        ui.click("Векторы пусков 1×", 0);
        ui.scroll_to(over, "Контрольный пуск 2");
        ui.click("Контрольный пуск 2", 0);
        let output = ui.scroll_to(over, "Докоррекция · ");
        assert_shown_amplitudes(
            &output,
            "Остаток · ",
            &[session_rig::EXPECTED_AMPLITUDE + 12.0, 600.0],
        );
        let output = ui.scroll_at(over, -400.0);

        // Во втором пуске грузов нет. Остаток определяется дисбалансом 4 г на 200°.
        assert_rendered_weight(&output, "Докоррекция", 4.0, 20.0);
        assert!(text_shapes(&output).all(|shape| shape.galley.text() != EXPORT_RESULT_LABEL));
        let copied = ui.copy_balance_result();
        assert_copied_lines(
            &copied,
            &[
                "Контрольный пуск · 013.parquet · 0.360–0.580 с · ch1",
                "Докоррекция · 4.00 г @ 20.0°",
            ],
        );
        assert_copied_residual(&copied, "Остаток 1× · ", 600.0);
        assert!(
            !operator_report_details(&copied).contains("012.parquet"),
            "{copied}"
        );
    }

    #[test]
    fn two_plane_result_scroll_navigation() {
        let dir = tempfile::tempdir().unwrap();
        let dir = dir.path();
        let session = two_plane_rig::session_fixture(dir, Acquisition::MoveSensor(Channel::Ch1));
        fs::write(dir.join(LEGACY_TWO_PLANES), serde_json::to_vec(&session).unwrap()).unwrap();
        let mut shared = Shared::new();
        shared.recordings = session
            .setup
            .references()
            .chain(session.history.runs().flat_map(RunRefs::refs))
            .map(|run| load_recording(&dir.join(&run.filename), None))
            .collect();
        let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
        ui.screen_height = 850.0;
        ui.click("Балансировка", 0);
        ui.click("Две плоскости", 0);
        let output = ui.frame(Vec::new());
        let over = button_pos(&output, "Две плоскости", 0) + egui::vec2(200.0, 340.0);
        ui.scroll_to(over, "Открыть сеанс");
        ui.open_legacy(LEGACY_TWO_PLANES);
        ui.scroll_to(over, "Контрольный пуск 2");
        ui.click("Контрольный пуск 2", 0);
        let output = ui.scroll_to(over, "Докоррекция в плоскости 2");
        assert_shown_amplitudes(&output, "Остаток · опора 1 · ", &[564.42, 45.0]);
        assert_shown_amplitudes(&output, "Остаток · опора 2 · ", &[255.27, 80.92]);
        let copied = ui.copy_balance_result();
        assert_copied_lines(
            &copied,
            &[
                "Контрольный пуск · опора 1 · 038.parquet · 0.300–0.560 с · ch1",
                "Контрольный пуск · опора 2 · 039.parquet · 0.340–0.560 с · ch1",
            ],
        );
        assert_copied_residual(&copied, "Остаток 1× · опора 1 · ", 45.0);
        assert_copied_residual(&copied, "Остаток 1× · опора 2 · ", 80.92);
    }

    #[test]
    fn compare_adjacent_controls_two_plane() {
        let rig = TwoPlaneRig::new();
        for moved_sensor in [false, true] {
            let temp = tempfile::tempdir().unwrap();
            let dir = temp.path();
            let acquisition = if moved_sensor {
                Acquisition::MoveSensor(Channel::Ch0)
            } else {
                Acquisition::Together
            };
            let setup = TwoPlaneSetup {
                acquisition,
                calibration: [
                    ([None, None], 30),
                    ([Some(TRIALS[0]), None], 32),
                    ([None, Some(TRIALS[1])], 34),
                ]
                .map(|(load, number)| {
                    let mut runs = rig
                        .run(load, moved_sensor, number, [0.0; 2])
                        .into_iter()
                        .map(|rec| {
                            write_parquet(&dir.join(&rec.filename), &rec);
                            RunRef::capture(&rec, rec.selection.as_ref()).unwrap()
                        });
                    RunRefs {
                        first:  runs.next().unwrap(),
                        second: runs.next(),
                    }
                }),
                control: None,
                trials: TRIALS.map(|mass| {
                    Load {
                        mass_g:    MassGrams::new(mass.grams),
                        angle_deg: AngleDeg::new(mass.angle_deg),
                    }
                }),
            };
            let calibration = setup.calibrate(None, |run| run.recording_parquet(dir)).unwrap();
            let controls = [
                ([600.0, 40.0], [250.0, 60.0]),
                ([250.0, 60.0], [215.0, 50.0]),
                ([120.0, 0.0], [80.0, 0.0]),
            ];
            let mut session = TwoPlaneSession {
                setup,
                influence: calibration.balance.influence.components(),
                mounting: Default::default(),
                history: SavedHistory {
                    entries:  controls
                        .into_iter()
                        .zip([40, 42, 44])
                        .map(|((first, second), number)| {
                            let runs = if moved_sensor {
                                RunRefs {
                                    first:  write_adjacent_control(dir, number, [first, [0.0; 2]], false),
                                    second: Some(write_adjacent_control(
                                        dir,
                                        number + 1,
                                        [second, [0.0; 2]],
                                        number == 44,
                                    )),
                                }
                            } else {
                                RunRefs {
                                    first:  write_adjacent_control(dir, number, [first, second], false),
                                    second: None,
                                }
                            };
                            Entry {
                                runs,
                                installed: [Vec::new(), Vec::new()],
                            }
                        })
                        .collect(),
                    selected: Some(ControlIndex(1)),
                },
            };
            let mut shared = Shared::new();
            shared.recordings = session
                .setup
                .references()
                .chain(session.history.runs().flat_map(RunRefs::refs))
                .map(|run| load_recording(&dir.join(&run.filename), None))
                .collect();
            let shared = Arc::new(Mutex::new(shared));
            for index in 1..=1 + usize::from(moved_sensor) {
                session.history.selected = Some(ControlIndex(index));
                fs::write(dir.join(LEGACY_TWO_PLANES), serde_json::to_vec(&session).unwrap()).unwrap();
                let mut ui = Harness::new(dir, shared.clone());
                ui.click("Балансировка", 0);
                ui.click("Две плоскости", 0);
                ui.open_legacy(LEGACY_TWO_PLANES);
                let warning = ui.ctx.global_style().visuals.warn_fg_color;
                let output = ui.scroll_down("Рассчитать");
                let common_interval = adjacent_control_interval(250.0, 60.0);
                if index == 1 {
                    assert_amplitude_comparison(
                        &output,
                        "Сравнение 1× · пуск 1 → 2 · опора 1 · ",
                        "снижение различимо",
                        [adjacent_control_interval(600.0, 40.0), common_interval],
                        warning,
                    );
                    assert_amplitude_comparison(
                        &output,
                        "Сравнение 1× · пуск 1 → 2 · опора 2 · ",
                        "интервалы перекрываются",
                        [common_interval, adjacent_control_interval(215.0, 50.0)],
                        warning,
                    );
                } else {
                    assert_amplitude_comparison(
                        &output,
                        "Сравнение 1× · пуск 2 → 3 · опора 1 · ",
                        "снижение различимо",
                        [common_interval, [120.0; 2]],
                        warning,
                    );
                    assert_adjacent_rpm_mismatch(&output, "Сравнение 1× · пуск 2 → 3 · опора 2 · ", warning);
                }
            }
        }
    }

    fn vector_with_response(initial: VibroVector, re: f64, im: f64) -> VibroVector {
        let x = initial.amplitude * initial.phase.cos() + re;
        let y = initial.amplitude * initial.phase.sin() + im;
        VibroVector::new(x.hypot(y), y.atan2(x))
    }

    #[test]
    fn copied_run_capture_integrity_one_plane() {
        use super::session_rig;

        let temp = tempfile::tempdir().unwrap();
        let dir = temp.path();
        let mut session = session_rig::write_fixture(dir);
        let legacy = ["011.parquet", "013.parquet"];
        let shared =
            capture_report_recordings(dir, session.setup.runs().chain(session.history.runs()), &legacy);
        let mut history = std::mem::take(&mut session.history);
        let selected = history.entries.pop().unwrap();
        session.setup.control = Some(history.entries.pop().unwrap().runs);
        let open = |session: &Session| {
            session_rig::write_session(dir, session);
            let mut ui = Harness::new(dir, shared.clone());
            ui.click("Балансировка", 0);
            ui.open_session(session_rig::NAME);
            ui
        };
        let check = |copied: &str, control| {
            let runs = [
                ("Начальный пуск", &session.setup.initial),
                ("Пробный пуск", &session.setup.with_trial),
                ("Контрольный пуск", control),
            ];
            assert_copied_capture_rows(
                copied,
                &shared,
                runs.map(|(role, run)| (role.into(), run, Channel::Ch1)),
                &legacy,
            );
        };
        let mut draft = open(&session);
        draft.click("Рассчитать", 0);
        check(&draft.copy_balance_result(), session.setup.control.as_ref().unwrap());

        session.history = SavedHistory {
            entries:  vec![selected.clone()],
            selected: Some(ControlIndex(0)),
        };
        check(&open(&session).copy_balance_result(), &selected.runs);
    }

    #[test]
    fn balance_run_evaluated_fraction_report_copied_result() {
        let temp = tempfile::tempdir().unwrap();
        let dir = temp.path();
        let session = session_rig::write_partial_window_fixture(dir);
        let mut shared = Shared::new();
        shared.recordings = session
            .setup
            .runs()
            .chain(session.history.runs())
            .map(|run| load_recording(&dir.join(&run.filename), None))
            .collect();
        let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
        ui.click("Балансировка", 0);
        ui.open_session(session_rig::NAME);
        let copied = ui.copy_balance_result();
        let runs = [
            ("Начальный пуск", &session.setup.initial),
            ("Пробный пуск", &session.setup.with_trial),
            ("Контрольный пуск", &session.history.entries[1].runs),
        ];
        for (((role, run), edges), evaluated) in runs
            .into_iter()
            .zip(session_rig::PARTIAL_WINDOW_REPORT_EDGES)
            .zip(session_rig::EVALUATED_WINDOW_REPORTS)
        {
            let source = format!("{role} · {}", run.source_label(session.setup.channel));
            let mut rows = copied.lines();
            assert!(rows.any(|row| row == source), "{copied}");
            let block: Vec<_> = rows
                .take_while(|row| row.starts_with("  "))
                .map(str::trim_start)
                .collect();
            assert!(
                block.windows(2).any(|pair| pair == [evaluated, edges]),
                "{source} · ожидались {evaluated} и {edges}\n{copied}"
            );
        }
        assert_eq!(copied.matches("Вне оценки 1×").count(), 3, "{copied}");
        assert_eq!(copied.matches("В оценке 1×").count(), 3, "{copied}");
        assert!(
            !operator_report_details(&copied).contains(&session.history.entries[0].runs.filename),
            "{copied}"
        );
    }

    fn export_and_compare_with_clipboard(ui: &mut Harness, path: &Path) -> String {
        let copied = ui.copy_balance_result();
        ui.click(EXPORT_RESULT_LABEL, 0);
        assert_eq!(fs::read(path).unwrap(), copied.as_bytes());
        copied
    }

    #[test]
    fn one_plane_control_load_change_clipboard() {
        let temp = tempfile::tempdir().unwrap();
        let dir = temp.path();
        let session = session_rig::write_control_load_change_fixture(dir);
        let mut shared = Shared::new();
        shared.recordings = session
            .setup
            .runs()
            .chain(session.history.runs())
            .map(|run| load_recording(&dir.join(&run.filename), None))
            .collect();
        let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
        ui.click("Балансировка", 0);
        ui.open_session(session_rig::NAME);
        session_rig::assert_control_load_changes(&ui.copy_balance_result());
    }

    #[test]
    fn replay_operator_report_matches_panel_txt_one_plane() {
        let temp = tempfile::tempdir().unwrap();
        let dir = temp.path();
        let session = session_rig::write_fixture(dir);
        let name = session_rig::NAME;
        let json = dir.join(format!("balance-session--{name}.json"));
        let saved = fs::read(&json).unwrap();
        let path = dir.join(format!("balance-session--{name}.txt"));
        let file = SessionFile::Named(SessionName::parse(name).unwrap());
        let replay = || report::replay(dir, &file, Mode::OnePlane).unwrap();
        let mut shared = Shared::new();
        shared.recordings = session
            .setup
            .runs()
            .chain(session.history.runs())
            .map(|run| load_recording(&dir.join(&run.filename), None))
            .collect();
        let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
        ui.click("Балансировка", 0);
        ui.open_session(name);
        assert!(!path.exists());
        let first = export_and_compare_with_clipboard(&mut ui, &path);
        assert_copied_lines(&first, &["Контрольный пуск · 012.parquet · 0.340–0.560 с · ch1"]);
        assert_eq!(replay().as_bytes(), fs::read(&path).unwrap());

        ui.scroll(COPY_RESULT_LABEL, -750.0);
        ui.click("Контрольный пуск 2", 0);
        ui.scroll("Контрольный пуск 2", 750.0);
        let second = export_and_compare_with_clipboard(&mut ui, &path);
        assert_copied_lines(&second, &["Контрольный пуск · 013.parquet · 0.360–0.580 с · ch1"]);
        assert_ne!(first, second);
        assert_eq!(fs::read(&json).unwrap(), saved);
        assert_eq!(replay(), first);
        ui.click("Обновить сеанс", 0);
        let updated: Session = file.read(dir, Mode::OnePlane).unwrap();
        let (index, _) = updated.history.selected_entry().unwrap().unwrap();
        assert_eq!(index.0, 1);
        let exported = export_and_compare_with_clipboard(&mut ui, &path);
        assert_eq!(replay(), exported);
        assert_eq!(exported, second);
    }

    #[test]
    fn one_plane_prediction_spread_contributions_panel_matches_report() {
        let temp = tempfile::tempdir().unwrap();
        let dir = temp.path();
        let mut session = write_one_plane_prediction_spread_history(dir);
        let file = SessionFile::Named(SessionName::parse(session_rig::NAME).unwrap());
        for (index, expected) in one_plane_history_spread_oracle().into_iter().enumerate() {
            session.history.selected = Some(ControlIndex(index));
            session_rig::write_session(dir, &session);

            let mut shared = Shared::new();
            shared.recordings = session
                .setup
                .runs()
                .chain(session.history.runs())
                .map(|run| load_recording(&dir.join(&run.filename), None))
                .collect();
            let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
            ui.click("Балансировка", 0);
            ui.open_session(session_rig::NAME);

            let replay = report::replay(dir, &file, Mode::OnePlane).unwrap();
            let row = assert_one_plane_prediction_spread(replay.lines(), expected);
            assert_eq!(ui.copy_balance_result(), replay);
            let calculate = button_pos(&ui.frame(Vec::new()), "Рассчитать", 0);
            let output = ui.scroll_to(calculate, row);
            assert!(
                text_shapes(&output).any(|shape| shape.galley.text() == row),
                "{row}"
            );
        }
    }

    fn assert_residual_comparison_spread_sources_panel(ui: &mut Harness, report: &str, supports: usize) {
        assert_eq!(ui.copy_balance_result(), report);
        let rows: Vec<_> = report
            .lines()
            .filter(|row| row.starts_with("Слагаемые порога расхождения 1× · "))
            .collect();
        assert_eq!(rows.len(), supports, "{report}");
        let calculate = button_pos(&ui.frame(Vec::new()), "Рассчитать", 0);
        for row in rows {
            let output = ui.scroll_to(calculate, row);
            assert!(
                text_shapes(&output).any(|shape| shape.galley.text() == row),
                "{row}"
            );
        }
    }

    #[test]
    fn residual_comparison_spread_sources_one_plane_panel_matches_report() {
        let temp = tempfile::tempdir().unwrap();
        let dir = temp.path();
        let session = write_one_plane_prediction_spread_history(dir);
        let file = SessionFile::Named(SessionName::parse(session_rig::NAME).unwrap());
        let mut shared = Shared::new();
        shared.recordings = session
            .setup
            .runs()
            .chain(session.history.runs())
            .map(|run| load_recording(&dir.join(&run.filename), None))
            .collect();
        let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
        ui.click("Балансировка", 0);
        ui.open_session(session_rig::NAME);
        let report = report::replay(dir, &file, Mode::OnePlane).unwrap();
        assert_residual_comparison_spread_sources_panel(&mut ui, &report, 1);
    }

    #[test]
    fn residual_comparison_spread_sources_two_plane_panel_matches_report() {
        let temp = tempfile::tempdir().unwrap();
        let dir = temp.path();
        let session = write_two_plane_prediction_history(dir, Acquisition::Together);
        let file = SessionFile::Legacy;
        fs::write(dir.join(LEGACY_TWO_PLANES), serde_json::to_vec(&session).unwrap()).unwrap();
        let mut shared = Shared::new();
        shared.recordings = session
            .setup
            .references()
            .chain(session.history.runs().flat_map(RunRefs::refs))
            .map(|run| load_recording(&dir.join(&run.filename), None))
            .collect();
        let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
        ui.click("Балансировка", 0);
        ui.click("Две плоскости", 0);
        ui.open_legacy(LEGACY_TWO_PLANES);
        let report = report::replay(dir, &file, Mode::TwoPlanes).unwrap();
        assert_residual_comparison_spread_sources_panel(&mut ui, &report, 2);
    }

    #[test]
    fn relative_control_reduction_panel_matches_report() {
        let temp = tempfile::tempdir().unwrap();
        let dir = temp.path();
        let session = write_relative_control_reduction(dir, [600.0, 140.0], [575.0, 100.0]);
        let name = session_rig::NAME;
        let file = SessionFile::Named(SessionName::parse(name).unwrap());
        let mut shared = Shared::new();
        shared.recordings = session
            .setup
            .runs()
            .chain(session.history.runs())
            .map(|run| load_recording(&dir.join(&run.filename), None))
            .collect();
        let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
        ui.click("Балансировка", 0);
        ui.open_session(name);

        let replay = report::replay(dir, &file, Mode::OnePlane).unwrap();
        let prefix = "Относительное снижение 1× · -";
        let expected = replay.lines().find(|row| row.starts_with(prefix)).unwrap();
        let calculate = button_pos(&ui.frame(Vec::new()), "Рассчитать", 0);
        let output = ui.scroll_to(calculate, prefix);
        assert!(text_shapes(&output).any(|shape| shape.galley.text() == expected));
        assert!(ui.copy_balance_result().lines().any(|row| row == expected));
    }

    #[test]
    fn two_plane_relative_control_reduction_panel_matches_report() {
        let name = "Ротор Б. Две опоры";
        let file = SessionFile::Named(SessionName::parse(name).unwrap());
        for acquisition in [Acquisition::Together, Acquisition::MoveSensor(Channel::Ch1)] {
            let temp = tempfile::tempdir().unwrap();
            let dir = temp.path();
            let session = write_two_plane_relative_control_reduction(dir, acquisition, [25.0, 100.0]);
            fs::write(
                dir.join(file.filename(Mode::TwoPlanes)),
                serde_json::to_vec(&session).unwrap(),
            )
            .unwrap();
            let mut shared = Shared::new();
            shared.recordings = session
                .setup
                .references()
                .chain(session.history.runs().flat_map(RunRefs::refs))
                .map(|run| load_recording(&dir.join(&run.filename), None))
                .collect();
            let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
            ui.click("Балансировка", 0);
            ui.click("Две плоскости", 0);
            ui.open_session(name);

            let replay = report::replay(dir, &file, Mode::TwoPlanes).unwrap();
            let calculate = button_pos(&ui.frame(Vec::new()), "Рассчитать", 0);
            for support in 1..=2 {
                let prefix = format!("Относительное снижение 1× · опора {support} · ");
                let expected = replay.lines().find(|row| row.starts_with(&prefix)).unwrap();
                let output = ui.scroll_to(calculate, &prefix);
                assert!(text_shapes(&output).any(|shape| shape.galley.text() == expected));
            }
            assert_eq!(ui.copy_balance_result(), replay);
        }
    }

    #[test]
    fn replay_operator_report_matches_panel_txt_two_planes() {
        for acquisition in [Acquisition::Together, Acquisition::MoveSensor(Channel::Ch0)] {
            let temp = tempfile::tempdir().unwrap();
            let dir = temp.path();
            let session = super::two_plane_rig::session_fixture(dir, acquisition);
            let name = "Ротор Б. Две опоры";
            let json = dir.join(format!("balance-2planes-session--{name}.json"));
            let saved = serde_json::to_vec(&session).unwrap();
            fs::write(&json, &saved).unwrap();
            let path = dir.join(format!("balance-2planes-session--{name}.txt"));
            let file = SessionFile::Named(SessionName::parse(name).unwrap());
            let replay = || report::replay(dir, &file, Mode::TwoPlanes).unwrap();
            let mut shared = Shared::new();
            shared.recordings = session
                .setup
                .references()
                .chain(session.history.runs().flat_map(RunRefs::refs))
                .map(|run| load_recording(&dir.join(&run.filename), None))
                .collect();
            let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
            ui.click("Балансировка", 0);
            ui.click("Две плоскости", 0);
            ui.open_session(name);
            ui.scroll("Рассчитать", -200.0);
            assert!(!path.exists());
            let first = export_and_compare_with_clipboard(&mut ui, &path);
            assert_eq!(replay().as_bytes(), fs::read(&path).unwrap());

            ui.scroll(COPY_RESULT_LABEL, -750.0);
            ui.click("Контрольный пуск 2", 0);
            ui.scroll("Контрольный пуск 2", 750.0);
            let second = export_and_compare_with_clipboard(&mut ui, &path);
            assert_ne!(first, second);
            for (text, entry) in [&first, &second].into_iter().zip(&session.history.entries) {
                for (index, (run, channel)) in entry.runs.sources(acquisition).into_iter().enumerate() {
                    assert_copied_lines(
                        text,
                        &[&format!(
                            "Контрольный пуск · опора {} · {}",
                            index + 1,
                            run.source_label(channel)
                        )],
                    );
                }
            }
            assert_eq!(fs::read(&json).unwrap(), saved);
            assert_eq!(replay(), first);
            ui.click("Обновить сеанс", 0);
            let updated: TwoPlaneSession = file.read(dir, Mode::TwoPlanes).unwrap();
            let (index, _) = updated.history.selected_entry().unwrap().unwrap();
            assert_eq!(index.0, 1);
            let exported = export_and_compare_with_clipboard(&mut ui, &path);
            assert_eq!(replay(), exported);
            assert_eq!(exported, second);
        }
    }

    #[test]
    fn copied_control_installed_loads_one_plane() {
        let dir = tempfile::tempdir().unwrap();
        let dir = dir.path();
        let session = super::session_rig::write_fixture(dir);
        let mut shared = Shared::new();
        shared.recordings = session
            .setup
            .runs()
            .chain(session.history.runs())
            .map(|run| load_recording(&dir.join(&run.filename), None))
            .collect();
        let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
        ui.click("Балансировка", 0);
        ui.open_session(super::session_rig::NAME);
        let copied = ui.copy_balance_result();
        assert_copied_lines(&copied, &["Контрольный пуск · 012.parquet · 0.340–0.560 с · ch1"]);
        assert_copied_installed_loads(&copied, &["Установлено · 2.00 г @ -10.0° + 2.00 г @ 50.0°"]);

        ui.scroll_down("Рассчитать");
        ui.click("Контрольный пуск 2", 0);
        ui.scroll("Контрольный пуск 2", 500.0);
        let copied = ui.copy_balance_result();
        assert_copied_lines(&copied, &["Контрольный пуск · 013.parquet · 0.360–0.580 с · ch1"]);
        assert_copied_installed_loads(&copied, &["Установлено · без груза"]);
    }

    #[test]
    fn replay_one_plane_session_matches_panel() {
        use super::session_rig;

        let dir = tempfile::tempdir().unwrap();
        let dir = dir.path();
        session_rig::write_fixture(dir);
        let mut shared = Shared::new();
        for name in ["010.parquet", "011.parquet", "012.parquet", "013.parquet"] {
            let rec = load_recording(&dir.join(name), None);
            assert_eq!(rec.selection.as_ref().unwrap().t_from, 0.04);
            shared.recordings.push(rec);
        }
        let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
        ui.click("Балансировка", 0);
        ui.open_session(session_rig::NAME);
        let (entry, selected) = ui.app.balance.history.selected().unwrap();
        assert_eq!(entry.runs.filename, "012.parquet");
        assert_eq!(entry.runs.window.t_from, 0.34);
        let expected = selected.expected.unwrap().residual.vector;
        assert!((expected.amplitude - session_rig::EXPECTED_AMPLITUDE).abs() < 0.1);
        assert!((expected.phase_deg().rem_euclid(360.0) - session_rig::EXPECTED_PHASE).abs() < 0.1);
        assert_correction(selected.trim, session_rig::TRIM, 20.0);

        session_rig::replace_trial(dir);
        let mut fresh = Harness::new(dir, ui.app.shared.clone());
        fresh.click("Балансировка", 0);
        fresh.open_session(session_rig::NAME);
        assert!(
            matches!(&fresh.app.balance.status, Some(Err(error)) if error.contains("коэффициент влияния расходится")),
            "{:?}",
            fresh.app.balance.status,
        );
    }

    #[test]
    fn refuses_saved_influence_when_trial_phase_changes_on_disk() {
        let temp = tempfile::tempdir().unwrap();
        let dir = temp.path();
        let window = Selection {
            t_from: 0.30,
            t_to:   0.56,
        };
        let trial_recording = |direction: f64| {
            phase_aligned_recording(1, "011.parquet", 5, |psi| {
                // Округляем вклады отдельно, чтобы смена фазы меняла знак только отклика.
                [
                    (600.0 * psi.cos()).round() + direction * (450.0 * psi.sin()).round(),
                    0.0,
                ]
            })
        };
        let initial = phase_aligned_recording(1, "010.parquet", 5, |psi| [(600.0 * psi.cos()).round(), 0.0]);
        let with_trial = trial_recording(1.0);
        let mut shared = Shared::new();
        for rec in [&initial, &with_trial] {
            let path = dir.join(&rec.filename);
            write_parquet(&path, rec);
            shared.recordings.push(load_recording(&path, None));
        }
        let channel = Channel::Ch0;
        let trial = Load::parse("3", "60").unwrap();
        let measure = |rec| measure_run(rec, &window, channel).unwrap().vector;
        let influence_for = |rec| {
            InfluenceCoefficient::from_trial(measure(&initial), measure(rec), trial.weight().unwrap())
                .unwrap()
                .components()
        };
        let influence = influence_for(&with_trial);
        let session = Session {
            setup: Setup {
                initial: RunRef::capture(&initial, Some(&window)).unwrap(),
                with_trial: RunRef::capture(&with_trial, Some(&window)).unwrap(),
                control: None,
                channel,
                trial,
            },
            influence,
            history: Default::default(),
            mounting: Default::default(),
        };
        let session_path = dir.join(LEGACY_ONE_PLANE);
        let json = serde_json::to_vec(&session).unwrap();
        fs::write(&session_path, &json).unwrap();

        let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
        ui.click("Балансировка", 0);
        ui.open_legacy(LEGACY_ONE_PLANE);
        assert!(matches!(&ui.app.balance.status, Some(Ok(_))));

        let replacement = trial_recording(-1.0);
        let [re, im] = influence;
        let [new_re, new_im] = influence_for(&replacement);
        // Модуль α совпадает, а фаза меняется на 180°.
        assert!((re + new_re).hypot(im + new_im) < 1e-9 * re.hypot(im));
        let trial_path = dir.join(&replacement.filename);
        write_parquet(&trial_path, &replacement);

        // Та же запущенная панель всё ещё держит исходную запись в памяти.
        ui.click("Рассчитать", 0);
        assert!(
            matches!(&ui.app.balance.status, Some(Err(error)) if error.contains("коэффициент влияния расходится"))
        );
        assert!(ui.app.balance.report.is_none());

        let mut fresh = Harness::new(dir, ui.app.shared.clone());
        fresh.click("Балансировка", 0);
        fresh.open_legacy(LEGACY_ONE_PLANE);
        let output = fresh.frame(Vec::new());
        assert!(text_shapes(&output).any(|shape| {
            let text = &shape.galley.job.text;
            text.contains("Не удалось открыть сеанс")
                && text.contains("коэффициент влияния расходится")
                && text.contains("011.parquet")
        }));
        assert!(fresh.app.balance.report.is_none());
        assert!(fresh.app.balance.influence.is_none());
        assert_eq!(fs::read(session_path).unwrap(), json);
    }

    fn balance_ray(
        output: &egui::FullOutput,
        color: egui::Color32,
        width: f32,
        support: usize,
    ) -> ([egui::Pos2; 2], f32) {
        let points = output
            .shapes
            .iter()
            .filter_map(|clipped| {
                match clipped.shape {
                    egui::Shape::LineSegment { points, stroke }
                        if stroke.color == color && stroke.width == width =>
                    {
                        Some(points)
                    }
                    _ => None,
                }
            })
            .nth(support)
            .unwrap();
        let radius = output
            .shapes
            .iter()
            .find_map(|clipped| {
                match &clipped.shape {
                    egui::Shape::Circle(circle)
                        if circle.center == points[0] && circle.stroke.width == 1.5 =>
                    {
                        Some(circle.radius)
                    }
                    _ => None,
                }
            })
            .unwrap();
        (points, radius)
    }

    fn assert_balance_rays<const N: usize>(
        output: &egui::FullOutput,
        scales: [f64; N],
        vectors: &[(&str, [VibroVector; N], f32)],
    ) {
        assert_shown_amplitudes(output, "Шкала до ", &scales);
        let direction = |phase: f64| egui::vec2(phase.sin() as f32, -phase.cos() as f32);
        for &(role, runs, width) in vectors {
            let prefix = format!("{role} · ");
            let legends = text_shapes(output)
                .filter(|shape| {
                    let text = &shape.galley.job.text;
                    text.starts_with(&prefix) && text.contains(" LSB · фаза ")
                })
                .collect::<Vec<_>>();
            assert_eq!(legends.len(), N, "{role}");
            for (support, (run, legend)) in runs.into_iter().zip(legends).enumerate() {
                let label = &legend.galley.job.text;
                let (amplitude, phase) = label
                    .strip_prefix(&prefix)
                    .unwrap()
                    .split_once(" LSB · фаза ")
                    .unwrap();
                assert!(
                    (amplitude.parse::<f64>().unwrap() - run.amplitude).abs() < 0.15,
                    "{label}"
                );
                let phase = phase.trim_end_matches('°').parse::<f64>().unwrap().to_radians();
                let expected = direction(run.phase);
                assert!((direction(phase) - expected).length() < 0.002, "{label}");

                // Цвет легенды связывает подпись с лучом. У каждой опоры своё внешнее кольцо.
                let color = legend.galley.job.sections[0].format.color;
                let (points, radius) = balance_ray(output, color, width, support);
                let relative_ray = (points[1] - points[0]) / radius;
                let expected_ray = expected * (run.amplitude / scales[support]) as f32;
                assert!((relative_ray - expected_ray).length() < 0.001, "{label}");
            }
        }
    }

    fn assert_balance_iq_disks<const N: usize>(
        output: &egui::FullOutput,
        scales: [f64; N],
        runs: &[(&str, [RunMeasurement; N], [bool; N])],
    ) {
        let rays = runs
            .iter()
            .map(|&(role, runs, _)| (role, runs.map(|run| run.vector), 3.0))
            .collect::<Vec<_>>();
        assert_balance_rays(output, scales, &rays);
        for &(role, runs, contains_zero) in runs {
            let prefix = format!("{role} · ");
            let color = text_shapes(output)
                .find(|shape| shape.galley.text().starts_with(&prefix))
                .unwrap()
                .galley
                .job
                .sections[0]
                .format
                .color;
            let disks = output
                .shapes
                .iter()
                .filter_map(|clipped| {
                    match &clipped.shape {
                        egui::Shape::Circle(circle)
                            if circle.stroke.color == color && circle.fill != egui::Color32::TRANSPARENT =>
                        {
                            Some(circle)
                        }
                        _ => None,
                    }
                })
                .collect::<Vec<_>>();
            assert_eq!(disks.len(), N, "{role}");
            for (support, disk) in disks.into_iter().enumerate() {
                let ([origin, tip], radius) = balance_ray(output, color, 3.0, support);
                let expected = (runs[support].iq_std / scales[support]) as f32;
                assert_eq!(disk.center, tip, "{role}, опора {}", support + 1);
                assert!((disk.radius / radius - expected).abs() < 0.001, "{role}");
                assert_eq!(
                    origin.distance(disk.center) <= disk.radius,
                    contains_zero[support],
                    "{role}, опора {}",
                    support + 1
                );
            }
        }
    }

    fn assert_balance_prediction_disks<const N: usize>(
        output: &egui::FullOutput,
        scales: [f64; N],
        predictions: [ResidualPrediction; N],
        contains_zero: [bool; N],
    ) {
        assert_shown_amplitudes(output, "Шкала до ", &scales);
        let color = text_shapes(output)
            .find(|shape| shape.galley.text().starts_with("Контрольный · прогноз · "))
            .unwrap()
            .galley
            .job
            .sections[0]
            .format
            .color;
        let circles = output.shapes.iter().filter_map(|clipped| {
            match &clipped.shape {
                egui::Shape::Circle(circle) => Some(circle),
                _ => None,
            }
        });
        let rings = circles
            .clone()
            .filter(|circle| circle.stroke == egui::Stroke::new(1.5, egui::Color32::from_gray(90)))
            .collect::<Vec<_>>();
        let disks = circles
            .filter(|circle| circle.stroke.color == color && circle.stroke.width == 2.0)
            .collect::<Vec<_>>();
        assert_eq!(rings.len(), N);
        assert_eq!(disks.len(), N);
        for (support, (ring, disk)) in rings.into_iter().zip(disks).enumerate() {
            let prediction = predictions[support];
            let vector = prediction.vector;
            let scale = scales[support];
            let expected_center = egui::vec2(vector.phase.sin() as f32, -vector.phase.cos() as f32)
                * (vector.amplitude / scale) as f32;
            assert_eq!(disk.fill, egui::Color32::TRANSPARENT);
            assert!(((disk.center - ring.center) / ring.radius - expected_center).length() < 0.001);
            if vector.amplitude == 0.0 {
                assert_eq!(disk.center, ring.center);
            }
            assert!(disk.radius > 0.0);
            assert!((disk.radius / ring.radius - (prediction.spread / scale) as f32).abs() < 0.001);
            assert_eq!(
                ring.center.distance(disk.center) <= disk.radius,
                contains_zero[support]
            );
        }
    }

    #[test]
    fn balance_polar_prediction_iq_disk_one_plane() {
        let temp = tempfile::tempdir().unwrap();
        let dir = temp.path();
        let mut session = write_one_plane_prediction_history(dir);
        let write = |number, signal| write_adjacent_control(dir, number, [[50.0, 0.0], signal], false);
        session.setup.initial = write(20, [250.0, 80.0]);
        session.setup.with_trial = write(21, [-250.0, -80.0]);
        let measure = |run: &RunRef| run.measure_parquet(dir, session.setup.channel).unwrap();
        let initial = measure(&session.setup.initial);
        let trial = measure(&session.setup.with_trial);
        let baseline = initial.vector.to_complex();
        // При пробном грузе 2 г коэффициент равен −V₀, поскольку Vпроб = −V₀.
        session.influence = [-baseline.re, -baseline.im];
        session.history.entries.truncate(2);
        for (entry, grams) in session.history.entries.iter_mut().zip([1.0, 4.0]) {
            entry.installed[0][0].mass_g = MassGrams::new(grams);
        }
        session_rig::write_session(dir, &session);
        let first = ResidualPrediction {
            vector: VibroVector::ZERO,
            spread: 0.5 * (initial.iq_std + trial.iq_std),
        };
        let second = ResidualPrediction {
            vector: VibroVector::from_complex(-3.0 * baseline),
            spread: initial.iq_std + 2.0 * trial.iq_std,
        };
        // Край второго прогноза должен задавать масштаб и при показе первого.
        let scale = [second.vector.amplitude + second.spread];
        let mut shared = Shared::new();
        shared.recordings = session
            .setup
            .runs()
            .chain(session.history.runs())
            .map(|run| load_recording(&dir.join(&run.filename), None))
            .collect();
        let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
        ui.click("Балансировка", 0);
        ui.open_session(session_rig::NAME);
        ui.scroll_down("Рассчитать");
        ui.click("Векторы пусков 1×", 0);
        let output = ui.scroll_down("Векторы пусков 1×");
        assert_balance_prediction_disks(&output, scale, [first], [true]);
        let control = measure(&session.history.entries[0].runs);
        assert_balance_iq_disks(&output, scale, &[("Контрольный · измерение", [control], [false])]);
        ui.click("Контрольный пуск 2", 0);
        assert_balance_prediction_disks(&ui.frame(Vec::new()), scale, [second], [false]);
    }

    #[test]
    fn balance_polar_prediction_iq_disk_two_plane() {
        let temp = tempfile::tempdir().unwrap();
        let dir = temp.path();
        let write = |number, signals| {
            RunRefs {
                first:  write_adjacent_control(dir, number, signals, false),
                second: None,
            }
        };
        let load = |grams| {
            Load {
                mass_g:    MassGrams::new(grams),
                angle_deg: AngleDeg::new(0.0),
            }
        };
        let setup = TwoPlaneSetup {
            acquisition: Acquisition::Together,
            calibration: [
                write(30, [[100.0, 30.0], [300.0, 20.0]]),
                write(31, [[-100.0, -50.0], [400.0, 30.0]]),
                write(32, [[160.0, 35.0], [100.0, 40.0]]),
            ],
            control:     None,
            trials:      [load(2.0), load(1.0)],
        };
        let calibration = setup.calibrate(None, |run| run.recording_parquet(dir)).unwrap();
        let initial = calibration.measurements.initial;
        let [trial1, trial2] = calibration.measurements.trials;
        // Для сонаправленных грузов r₁ и r₂ вещественны. Прогноз использует веса
        // 1 − r₁ − r₂, r₁, r₂; его радиус складывается с модулями этих весов.
        let forecast = |weights: [f64; 3]| {
            std::array::from_fn::<_, 2, _>(|support| {
                let [a, b, c] = [initial[support], trial1[support], trial2[support]];
                let [w0, w1, w2] = weights;
                ResidualPrediction {
                    vector: VibroVector::from_complex(
                        a.vector.to_complex() * w0 + b.vector.to_complex() * w1 + c.vector.to_complex() * w2,
                    ),
                    spread: w0.abs() * a.iq_std + w1.abs() * b.iq_std + w2.abs() * c.iq_std,
                }
            })
        };
        let first = forecast([0.5, 0.5, 0.0]);
        let second = forecast([-4.0, 3.0, 2.0]);
        let third = forecast([-3.0, 0.0, 4.0]);
        assert!((first[0].spread - first[1].spread).abs() > 5.0);
        let scales = [second[0], third[1]].map(|prediction| prediction.vector.amplitude + prediction.spread);
        let session = TwoPlaneSession {
            setup,
            influence: calibration.balance.influence.components(),
            mounting: Default::default(),
            history: SavedHistory {
                entries:  [
                    [vec![load(1.0)], vec![]],
                    [vec![load(6.0)], vec![load(2.0)]],
                    [vec![], vec![load(4.0)]],
                ]
                .into_iter()
                .enumerate()
                .map(|(i, installed)| {
                    Entry {
                        runs: write(33 + i as u32, [[60.0, 20.0], [120.0, 50.0]]),
                        installed,
                    }
                })
                .collect(),
                selected: Some(ControlIndex(1)),
            },
        };
        fs::write(dir.join(LEGACY_TWO_PLANES), serde_json::to_vec(&session).unwrap()).unwrap();
        let mut shared = Shared::new();
        shared.recordings = session
            .setup
            .references()
            .chain(session.history.runs().flat_map(RunRefs::refs))
            .map(|run| load_recording(&dir.join(&run.filename), None))
            .collect();
        let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
        ui.click("Балансировка", 0);
        ui.click("Две плоскости", 0);
        ui.open_legacy(LEGACY_TWO_PLANES);
        ui.scroll_down("Рассчитать");
        ui.click("Векторы пусков 1×", 0);
        let output = ui.scroll_down("Векторы пусков 1×");
        assert_balance_prediction_disks(&output, scales, second, [false; 2]);
        ui.scroll("История остатка 1× · LSB при PGA 1", -100.0);
        ui.click("Контрольный пуск 1", 0);
        let output = ui.scroll("Контрольный пуск 1", 100.0);
        assert_balance_prediction_disks(&output, scales, first, [true, false]);
    }

    #[test]
    fn balance_polar_iq_disks_one_plane() {
        let temp = tempfile::tempdir().unwrap();
        let dir = temp.path();
        let mut session = write_one_plane_prediction_history(dir);
        session.history.entries.truncate(2);
        for (i, (entry, signal)) in session
            .history
            .entries
            .iter_mut()
            .zip([[20.0, 1200.0], [400.0, 500.0]])
            .enumerate()
        {
            entry.runs = write_adjacent_control(dir, 20 + i as u32, [[50.0, 0.0], signal], false);
        }
        session_rig::write_session(dir, &session);
        let measure = |run: &RunRef| run.measure_parquet(dir, session.setup.channel).unwrap();
        let initial = measure(&session.setup.initial);
        let trial = measure(&session.setup.with_trial);
        let first = measure(&session.history.entries[0].runs);
        let second = measure(&session.history.entries[1].runs);
        // Край второго диска задаёт масштаб даже при выбранном первом пуске.
        let scale = [second.vector.amplitude + second.iq_std];
        let mut shared = Shared::new();
        shared.recordings = [&session.setup.initial, &session.setup.with_trial]
            .into_iter()
            .chain(session.history.runs())
            .map(|run| load_recording(&dir.join(&run.filename), None))
            .collect();
        let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
        ui.click("Балансировка", 0);
        ui.open_session(session_rig::NAME);
        ui.scroll_down("Рассчитать");
        ui.click("Векторы пусков 1×", 0);
        let check = |output: &egui::FullOutput, control, contains_zero| {
            assert_balance_iq_disks(
                output,
                scale,
                &[
                    ("Начальный", [initial], [false]),
                    ("Пробный", [trial], [false]),
                    ("Контрольный · измерение", [control], [contains_zero]),
                ],
            );
        };
        check(&ui.scroll_down("Векторы пусков 1×"), first, true);
        ui.click("Контрольный пуск 2", 0);
        check(&ui.frame(Vec::new()), second, false);
    }

    #[test]
    fn balance_polar_iq_disks_two_plane() {
        for acquisition in [Acquisition::Together, Acquisition::MoveSensor(Channel::Ch0)] {
            let temp = tempfile::tempdir().unwrap();
            let dir = temp.path();
            let mut session = two_plane_rig::session_fixture(dir, acquisition);
            session.history.selected = Some(ControlIndex(1));
            for (i, (entry, [first, second])) in session
                .history
                .entries
                .iter_mut()
                .zip([[[120.0, 80.0], [20.0, 1800.0]], [[1100.0, 300.0], [500.0, 120.0]]])
                .enumerate()
            {
                let name = 40 + 2 * i as u32;
                entry.runs = if acquisition == Acquisition::Together {
                    RunRefs {
                        first:  write_adjacent_control(dir, name, [first, second], false),
                        second: None,
                    }
                } else {
                    let spare = [50.0, 0.0];
                    RunRefs {
                        first:  write_adjacent_control(dir, name, [first, spare], false),
                        second: Some(write_adjacent_control(dir, name + 1, [second, spare], false)),
                    }
                };
            }
            fs::write(dir.join(LEGACY_TWO_PLANES), serde_json::to_vec(&session).unwrap()).unwrap();
            let measure = |runs: &RunRefs| {
                runs.sources(acquisition)
                    .map(|(run, channel)| run.measure_parquet(dir, channel).unwrap())
            };
            let [initial, trial1, trial2] = session.setup.calibration.each_ref().map(measure);
            let first = measure(&session.history.entries[0].runs);
            let second = measure(&session.history.entries[1].runs);
            // На разных опорах край шкалы задают разные пуски.
            let scales = [second[0], first[1]].map(|run| run.vector.amplitude + run.iq_std);
            let mut shared = Shared::new();
            shared.recordings = session
                .setup
                .references()
                .chain(session.history.runs().flat_map(RunRefs::refs))
                .map(|run| load_recording(&dir.join(&run.filename), None))
                .collect();
            let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
            ui.click("Балансировка", 0);
            ui.click("Две плоскости", 0);
            ui.open_legacy(LEGACY_TWO_PLANES);
            ui.scroll_down("Рассчитать");
            ui.click("Векторы пусков 1×", 0);
            let check = |output: &egui::FullOutput, control, contains_zero| {
                assert_balance_iq_disks(
                    output,
                    scales,
                    &[
                        ("Начальный", initial, [false; 2]),
                        ("Пробный 1", trial1, [false; 2]),
                        ("Пробный 2", trial2, [false, true]),
                        ("Контрольный · измерение", control, contains_zero),
                    ],
                );
            };
            check(&ui.scroll_down("Векторы пусков 1×"), second, [false; 2]);
            ui.scroll("История остатка 1× · LSB при PGA 1", -100.0);
            ui.click("Контрольный пуск 1", 0);
            check(&ui.scroll("Контрольный пуск 1", 100.0), first, [false, true]);
        }
    }

    #[test]
    fn balance_polar_compares_selected_control_with_prediction() {
        let dir = tempfile::tempdir().unwrap();
        let dir = dir.path();
        let window = Selection {
            t_from: 0.30,
            t_to:   0.56,
        };
        let mut shared = Shared::new();
        let vectors = [(600.0, 0.5), (700.0, 1.4), (120.0, -0.8), (1100.0, 2.2)]
            .map(|(amplitude, phase)| VibroVector::new(amplitude, phase));
        // Порядок контрольных пусков в сеансе отличается от порядка имён файлов.
        // Грузы усиливают погрешность квантизации калибровочных векторов в прогнозе.
        let mut sources = [
            ("010.parquet", 32),
            ("011.parquet", 64),
            ("013.parquet", 4),
            ("012.parquet", 16),
        ]
        .into_iter();
        let [initial, with_trial, first, second] = vectors.map(|vector| {
            let (name, pga) = sources.next().unwrap();
            let rec = phase_aligned_recording(pga, name, 5, |psi| {
                [vector.amplitude * (psi - vector.phase).cos(), 0.0]
            });
            let path = dir.join(name);
            write_parquet(&path, &rec);
            shared.recordings.push(load_recording(&path, None));
            RunRef::capture(&rec, Some(&window)).unwrap()
        });
        let trial = TrialWeight::new(3.0, AngleDeg(60.0).to_radians());
        let measure = |rec| measure_run(rec, &window, Channel::Ch0).unwrap().vector;
        let influence = InfluenceCoefficient::from_trial(
            measure(&shared.recordings[0]),
            measure(&shared.recordings[1]),
            trial,
        )
        .unwrap();
        let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
        let session = serde_json::json!({
            "setup": {
                "initial": initial,
                "with_trial": with_trial,
                "channel": Channel::Ch0,
                "trial": { "mass_g": 3.0, "angle_deg": 60.0 },
            },
            "influence": influence.components(),
            "history": {
                "entries": [
                    { "runs": first, "installed": [[{ "mass_g": 2.0, "angle_deg": 90.0 }]] },
                    { "runs": second, "installed": [[{ "mass_g": 9.0, "angle_deg": 0.0 }]] },
                ],
                "selected": 1,
            },
        });
        let name = "Ротор";
        fs::write(
            dir.join(format!("balance-session--{name}.json")),
            serde_json::to_vec(&session).unwrap(),
        )
        .unwrap();
        ui.click("Балансировка", 0);
        ui.open_session(name);
        let amplitudes = [[600.0], [120.0], [1100.0]];
        let output = ui.frame(Vec::new());
        assert_residual_history(&ui, &output, amplitudes, 2);
        ui.click("Контрольный пуск 1", 0);
        let output = ui.frame(Vec::new());
        assert_residual_history(&ui, &output, amplitudes, 1);
        ui.click("Обновить сеанс", 0);

        let mut ui = Harness::new(dir, ui.app.shared.clone());
        ui.click("Балансировка", 0);
        ui.open_session(name);
        let output = ui.frame(Vec::new());
        assert_residual_history(&ui, &output, amplitudes, 1);
        ui.scroll("Векторы пусков 1×", -100.0);
        ui.click("Контрольный пуск 2", 0);
        ui.click("Векторы пусков 1×", 0);

        // Грузы направлены вдоль мнимой и действительной осей соответственно.
        let alpha = (vectors[1].to_complex() - vectors[0].to_complex()) / trial.to_complex();
        let first_expected = vector_with_response(vectors[0], -2.0 * alpha.im, 2.0 * alpha.re);
        let second_expected = vector_with_response(vectors[0], 9.0 * alpha.re, 9.0 * alpha.im);
        let check = |output: &egui::FullOutput, measured, expected| {
            assert_balance_rays(
                output,
                [second_expected.amplitude],
                &[
                    ("Начальный", [vectors[0]], 3.0),
                    ("Пробный", [vectors[1]], 3.0),
                    ("Контрольный · измерение", [measured], 3.0),
                    ("Контрольный · прогноз", [expected], 6.0),
                ],
            );
        };
        check(&ui.scroll_down("Векторы пусков 1×"), vectors[3], second_expected);
        ui.click("Контрольный пуск 1", 0);
        check(&ui.frame(Vec::new()), vectors[2], first_expected);
    }

    #[test]
    fn adjacent_control_polar_change() {
        let temp = tempfile::tempdir().unwrap();
        let dir = temp.path();
        let acquisition = Acquisition::MoveSensor(Channel::Ch0);
        let mut session = two_plane_rig::session_fixture(dir, acquisition);
        for (number, half_speed) in [(40, [true, true]), (42, [true, false])] {
            session.history.entries.push(Entry {
                runs:      RunRefs {
                    first:  write_adjacent_control(
                        dir,
                        number,
                        [[380.0 + f64::from(number), 0.0]; 2],
                        half_speed[0],
                    ),
                    second: Some(write_adjacent_control(
                        dir,
                        number + 1,
                        [[300.0, 0.0]; 2],
                        half_speed[1],
                    )),
                },
                installed: [Vec::new(), Vec::new()],
            });
        }
        fs::write(dir.join(LEGACY_TWO_PLANES), serde_json::to_vec(&session).unwrap()).unwrap();
        let controls: Vec<_> = session
            .history
            .runs()
            .map(|runs| {
                runs.sources(acquisition)
                    .map(|(run, channel)| run.measure_parquet(dir, channel).unwrap())
            })
            .collect();
        let mut shared = Shared::new();
        shared.recordings = session
            .setup
            .references()
            .chain(session.history.runs().flat_map(RunRefs::refs))
            .map(|run| load_recording(&dir.join(&run.filename), None))
            .collect();
        let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
        ui.click("Балансировка", 0);
        ui.click("Две плоскости", 0);
        ui.open_legacy(LEGACY_TWO_PLANES);
        assert!(
            matches!(ui.app.balance.two_planes.status, Some(Ok(_))),
            "{:?}",
            ui.app.balance.two_planes.status
        );
        let stroke = egui::Stroke::new(2.0, ui.ctx.global_style().visuals.strong_text_color());
        // Рисуем содержимое панели целиком, чтобы проверить обе шкалы и переключатели в одном кадре.
        let mut frame = |events| {
            let mut output = ui.ctx.run_ui(
                egui::RawInput {
                    screen_rect: Some(egui::Rect::from_min_size(
                        egui::Pos2::ZERO,
                        egui::vec2(1100.0, 4500.0),
                    )),
                    events,
                    ..Default::default()
                },
                |egui_ui| {
                    ui.app
                        .balance
                        .two_planes
                        .ui(egui_ui, None, dir, &ui.app.shared, &mut None)
                },
            );
            output.textures_delta.clear();
            output
        };
        let mut click = |text: &str| {
            let pos = button_pos(&frame(Vec::new()), text, 0);
            for pressed in [true, false] {
                frame(vec![
                    egui::Event::PointerMoved(pos),
                    egui::Event::PointerButton {
                        pos,
                        button: egui::PointerButton::Primary,
                        pressed,
                        modifiers: egui::Modifiers::NONE,
                    },
                ]);
            }
            frame(Vec::new())
        };
        let check = |output: &egui::FullOutput, selected: usize, supports: &[usize]| {
            let arrows: Vec<_> = output
                .shapes
                .iter()
                .filter_map(|clipped| {
                    match clipped.shape {
                        egui::Shape::LineSegment {
                            points,
                            stroke: line_stroke,
                        } if line_stroke == stroke => Some(points),
                        _ => None,
                    }
                })
                .collect();
            assert_eq!(arrows.len(), 3 * supports.len(), "пуск {}", selected + 1);
            assert_eq!(
                text_shapes(output)
                    .filter(|shape| {
                        shape.galley.text() == "Изменение 1× · предыдущий → выбранный"
                    })
                    .count(),
                supports.len()
            );
            let rings: Vec<_> = output
                .shapes
                .iter()
                .filter_map(|clipped| {
                    match &clipped.shape {
                        egui::Shape::Circle(circle)
                            if circle.stroke == egui::Stroke::new(1.5, egui::Color32::from_gray(90)) =>
                        {
                            Some(circle)
                        }
                        _ => None,
                    }
                })
                .collect();
            assert_eq!(rings.len(), 2);
            let scales: Vec<f64> = text_shapes(output)
                .filter_map(|shape| shape.galley.text().strip_prefix("Шкала до "))
                .map(|label| label.split_whitespace().next().unwrap().parse().unwrap())
                .collect();
            assert_eq!(scales.len(), 2);
            for (segments, &support) in arrows.chunks_exact(3).zip(supports) {
                let ring = rings[support];
                let [from, to] = segments[0];
                let endpoint = |run: RunMeasurement| {
                    let vector = run.vector;
                    ring.center
                        + egui::vec2(vector.phase.sin() as f32, -vector.phase.cos() as f32)
                            * (ring.radius * (vector.amplitude / scales[support]) as f32)
                };
                assert!(from.distance(endpoint(controls[selected - 1][support])) < 0.01);
                assert!(to.distance(endpoint(controls[selected][support])) < 0.01);
                for [tip, base] in &segments[1..] {
                    assert_eq!(*tip, to);
                    assert!((*base - to).dot(to - from) < 0.0);
                }
            }
        };
        check(&click("Векторы пусков 1×"), 0, &[]);
        for (selected, supports) in [(1, &[0, 1][..]), (2, &[][..]), (3, &[0][..])] {
            check(
                &click(&format!("Контрольный пуск {}", selected + 1)),
                selected,
                supports,
            );
        }
    }

    #[test]
    fn two_plane_polar_compares_selected_control_with_each_support_prediction() {
        let vectors = [
            [(600.0, 0.5), (350.0, -1.0)],
            [(1200.0, -0.8), (220.0, 0.3)],
            [(160.0, 2.2), (1700.0, 2.7)],
        ]
        .map(|pair| pair.map(|(amplitude, phase)| VibroVector::new(amplitude, phase)));
        let [initial, first, second] = vectors;
        let coefficients = [[(150.0, 20.0), (85.0, -15.0)], [(55.0, -30.0), (130.0, 40.0)]];
        let weights = TRIALS.map(|load| TrialWeight::new(load.grams, load.angle_deg.to_radians()));
        let trial = |plane: usize| {
            let load = weights[plane].to_complex();
            std::array::from_fn(|support| {
                let (re, im) = coefficients[support][plane];
                vector_with_response(
                    initial[support],
                    load.re * re - load.im * im,
                    load.re * im + load.im * re,
                )
            })
        };
        let vectors = [initial, trial(0), trial(1), first, second];
        let signal = |vector: VibroVector, psi: f64| vector.amplitude * (psi - vector.phase).cos();
        let [initial_first, initial_second] = vectors[0];
        // Суммы вкладов от обеих плоскостей по действительной и мнимой осям.
        let first_expected = [
            vector_with_response(initial_first, 1522.5, 327.5),
            vector_with_response(initial_second, 490.0, -105.0),
        ];
        let second_expected = [
            vector_with_response(initial_first, 340.0, 1400.0),
            vector_with_response(initial_second, -860.0, 2490.0),
        ];
        let scales = [first_expected[0].amplitude, second_expected[1].amplitude];

        for moved_sensor in [false, true] {
            let dir = tempfile::tempdir().unwrap();
            let dir = dir.path();
            let mut shared = Shared::new();
            let mut measurements = Vec::new();
            let [initial, trial1, trial2, first, second] = vectors
                .into_iter()
                .zip([30, 32, 34, 38, 36])
                .map(|([first, second], number)| {
                    let mut save = |rec: Recording, t_from| {
                        let window = Selection { t_from, t_to: 0.56 };
                        let path = dir.join(&rec.filename);
                        write_parquet(&path, &rec);
                        shared.recordings.push(load_recording(&path, None));
                        (RunRef::capture(&rec, Some(&window)).unwrap(), rec)
                    };
                    let rec = phase_aligned_recording(64, &format!("{number:03}.parquet"), 5, |psi| {
                        [
                            signal(first, psi),
                            if moved_sensor { 0.0 } else { signal(second, psi) },
                        ]
                    });
                    let (first, rec) = save(rec, 0.30);
                    let (second, measured) = if moved_sensor {
                        let name = format!("{:03}.parquet", number + 1);
                        let second_rec =
                            phase_aligned_recording(32, &name, 16, |psi| [signal(second, psi), 0.0]);
                        let (second, second_rec) = save(second_rec, 0.34);
                        let measured = [
                            measure_run(&rec, &first.window, Channel::Ch0).unwrap(),
                            measure_run(&second_rec, &second.window, Channel::Ch0).unwrap(),
                        ];
                        (Some(second), measured)
                    } else {
                        (None, measure_run_pair(&rec, &first.window).unwrap())
                    };
                    measurements.push(measured);
                    serde_json::json!({ "first": first, "second": second })
                })
                .collect::<Vec<_>>()
                .try_into()
                .unwrap();
            let acquisition = if moved_sensor {
                serde_json::json!({ "move_sensor": Channel::Ch0 })
            } else {
                serde_json::json!("together")
            };
            let session = serde_json::json!({
                "setup": {
                    "acquisition": acquisition,
                    "calibration": [initial, trial1, trial2],
                    "trials": [{ "mass_g": 3.0, "angle_deg": 60.0 }, { "mass_g": 3.5, "angle_deg": 110.0 }],
                },
                "influence": TwoPlaneMeasurements {
                    initial: measurements[0],
                    trials: [measurements[1], measurements[2]],
                    control: None,
                }.runs(weights).influence_components(),
                "history": {
                    "entries": [
                        { "runs": first, "installed": [
                            [{ "mass_g": 10.0, "angle_deg": 0.0 }],
                            [{ "mass_g": 1.5, "angle_deg": 90.0 }],
                        ] },
                        { "runs": second, "installed": [
                            [{ "mass_g": 2.0, "angle_deg": 270.0 }],
                            [{ "mass_g": 20.0, "angle_deg": 90.0 }],
                        ] },
                    ],
                    "selected": 1,
                },
            });
            fs::write(dir.join(LEGACY_TWO_PLANES), serde_json::to_vec(&session).unwrap()).unwrap();
            let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
            ui.click("Балансировка", 0);
            ui.click("Две плоскости", 0);
            ui.open_legacy(LEGACY_TWO_PLANES);
            let amplitudes = [[600.0, 350.0], [1200.0, 220.0], [160.0, 1700.0]];
            let output = ui.scroll_down("Рассчитать");
            assert_residual_history(&ui, &output, amplitudes, 2);
            ui.click("Векторы пусков 1×", 0);

            let check = |output: &egui::FullOutput, measured, expected| {
                assert_balance_rays(
                    output,
                    scales,
                    &[
                        ("Начальный", vectors[0], 3.0),
                        ("Пробный 1", vectors[1], 3.0),
                        ("Пробный 2", vectors[2], 3.0),
                        ("Контрольный · измерение", measured, 3.0),
                        ("Контрольный · прогноз", expected, 6.0),
                    ],
                );
            };
            check(&ui.scroll_down("Векторы пусков 1×"), vectors[4], second_expected);
            ui.scroll("История остатка 1× · LSB при PGA 1", -100.0);
            ui.click("Контрольный пуск 1", 0);
            let output = ui.scroll("Контрольный пуск 1", 100.0);
            check(&output, vectors[3], first_expected);
            assert_residual_history(&ui, &output, amplitudes, 1);
        }
    }

    const TWO_PLANE_SCATTER: [[f64; 2]; 4] = [[12.0, 36.0], [18.0, 50.0], [30.0, 65.0], [24.0, 50.0]];

    fn two_plane_panel_with_runs(
        dir: &Path,
        rig: &TwoPlaneRig,
        moved_sensor: bool,
        iq_scatter: [[f64; 2]; 4],
    ) -> Harness {
        let mut shared = Shared::new();
        shared.recordings = rig
            .write_runs(dir, moved_sensor, iq_scatter)
            .iter()
            .map(|rec| load_recording(&dir.join(&rec.filename), None))
            .collect();
        let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
        ui.click("Балансировка", 0);
        ui.click("Две плоскости", 0);
        assert!(ui.app.balance.show_two_planes);
        if moved_sensor {
            ui.click("Перестановка датчика", 0);
        }
        let run_count = if moved_sensor { 6 } else { 3 };
        for i in 0..run_count {
            let selection = ui.app.shared.lock().unwrap().recordings[i].selection.clone();
            ui.view_run(i, selection);
            ui.click("Назначить", i);
        }
        ui
    }

    fn two_plane_panel(
        dir: &Path,
        rig: &TwoPlaneRig,
        moved_sensor: bool,
        iq_scatter: [[f64; 2]; 4],
    ) -> Harness {
        let mut ui = two_plane_panel_with_runs(dir, rig, moved_sensor, iq_scatter);
        calculate_two_planes(&mut ui);
        ui
    }

    fn calculate_two_planes(ui: &mut Harness) {
        for (field, value) in [("Масса", "3"), ("Угол", "60"), ("Масса", "3,5"), ("Угол", "110")]
        {
            ui.click(field, 0);
            ui.frame(vec![egui::Event::Text(value.into())]);
        }
        ui.click("Рассчитать", 0);
    }

    #[test]
    fn refuses_saved_matrix_when_cross_response_phase_changes_on_disk() {
        for moved_sensor in [false, true] {
            let dir = tempfile::tempdir().unwrap();
            let dir = dir.path();
            let mut ui = two_plane_panel(dir, &TwoPlaneRig::new(), moved_sensor, [[0.0; 2]; 4]);
            let calibration_count = if moved_sensor { 6 } else { 3 };
            let shared = ui.app.shared.clone();
            let recordings = shared.lock().unwrap().recordings.clone();
            for (i, rec) in recordings.iter().enumerate().skip(calibration_count) {
                ui.view_run(i, rec.selection.clone());
                ui.click("Назначить", i);
            }
            ui.click("Рассчитать", 0);
            let name = "Ротор";
            ui.name_session("Имя сеанса", name);
            ui.click("Сохранить сеанс", 0);
            let json = fs::read(dir.join(format!("balance-2planes-session--{name}.json"))).unwrap();
            let session: serde_json::Value = serde_json::from_slice(&json).unwrap();
            assert!(session.get("history").is_none());
            assert!(session["setup"]["control"].is_object());
            let session_path = dir.join(LEGACY_TWO_PLANES);
            fs::write(&session_path, &json).unwrap();

            for rec in &mut shared.lock().unwrap().recordings[..calibration_count] {
                // Одного оборота в новом выделении недостаточно для калибровки.
                rec.selection = Some(Selection {
                    t_from: 0.42,
                    t_to:   0.44,
                });
                let path = dir.join(&rec.filename);
                write_parquet(&path, rec);
                assert_eq!(load_recording(&path, None).selection, rec.selection);
            }
            let open = || {
                let mut ui = Harness::new(dir, shared.clone());
                ui.click("Балансировка", 0);
                ui.click("Две плоскости", 0);
                ui.open_legacy(LEGACY_TWO_PLANES);
                ui
            };
            let mut ui = open();
            assert!(matches!(&ui.app.balance.two_planes.status, Some(Ok(_))));
            ui.click("Рассчитать", 0);
            ui.scroll_down("Рассчитать");
            assert_copied_two_plane_trim(&ui.copy_balance_result(), [0.5, 0.5]);

            let (initial, trial, mismatch) = if moved_sensor {
                (&recordings[1], &recordings[3], "опора 2, плоскость 1")
            } else {
                (&recordings[0], &recordings[2], "опора 1, плоскость 2")
            };
            let trial_path = dir.join(&trial.filename);
            let mut replacement = load_recording(&trial_path, None);
            // Меняем знак только у вклада груза на одной опоре, сохраняя модуль отклика.
            for (measured, baseline) in replacement.samples.iter_mut().zip(&initial.samples) {
                measured.ch0.0 = 2 * baseline.ch0.0 - measured.ch0.0;
            }
            let vector = |rec: &Recording| {
                measure_run(rec, trial.selection.as_ref().unwrap(), Channel::Ch0)
                    .unwrap()
                    .vector
            };
            let baseline = vector(initial);
            let old_response = (vector(trial) - baseline).to_complex();
            let new_response = (vector(&replacement) - baseline).to_complex();
            assert!((old_response + new_response).norm() < 1e-9 * old_response.norm());
            write_parquet(&trial_path, &replacement);

            ui.click("Рассчитать", 0);
            let assert_mismatch = |ui: &Harness| {
                assert!(
                    matches!(
                        &ui.app.balance.two_planes.status,
                        Some(Err(error)) if error.contains("коэффициент влияния расходится")
                            && error.contains(mismatch) && error.contains(&trial.filename)
                    ),
                    "{:?}",
                    ui.app.balance.two_planes.status
                );
            };
            assert_mismatch(&ui);
            assert!(
                text_shapes(&ui.frame(Vec::new())).all(|shape| shape.galley.text() != COPY_RESULT_LABEL)
            );
            assert_mismatch(&open());
            assert_eq!(fs::read(session_path).unwrap(), json);
        }
    }

    #[test]
    fn two_plane_panel_predicts_candidate_weights_before_a_control_run() {
        let rig = TwoPlaneRig::new();
        let check = |output: &egui::FullOutput, predicted: [(f64, f64); 2], spreads: [f64; 2]| {
            for (i, ((amplitude, phase), (initial, spread))) in predicted
                .into_iter()
                .zip([434.63, 465.52].into_iter().zip(spreads))
                .enumerate()
            {
                let prefix = format!("Прогноз 1× · опора {} · ", i + 1);
                assert_shown_amplitudes(output, &prefix, &[amplitude]);
                let prefix_interval = format!("Интервал амплитуды · опора {} · ", i + 1);
                assert_prediction_interval(output, &prefix_interval, amplitude, spread);
                let row = text_shapes(output)
                    .find_map(|shape| shape.galley.text().strip_prefix(&prefix))
                    .unwrap();
                let (_, ratio) = row.split_once(" LSB при PGA 1 (").unwrap();
                let (ratio, _) = ratio.split_once(" % начальной) · фаза ").unwrap();
                assert_prediction_phase(row, phase, amplitude, spread);
                assert!(
                    (ratio.parse::<f64>().unwrap() - amplitude / initial * 100.0).abs() < 0.02,
                    "{row}"
                );
            }
            assert!(
                text_shapes(output).all(|shape| !shape.galley.text().starts_with("Черновик контрольного"))
            );
        };

        for moved_sensor in [false, true] {
            let dir = tempfile::tempdir().unwrap();
            let scatter = [[50.0, 60.0], [60.0, 50.0], [80.0, 70.0], [0.0; 2]];
            let mut ui = two_plane_panel(dir.path(), &rig, moved_sensor, scatter);
            // Два оборота с отклонениями ±A среди 12 или 10 полных оборотов.
            let first_factor = (2.0_f64 / 11.0).sqrt();
            let second_factor = if moved_sensor {
                (2.0_f64 / 9.0).sqrt()
            } else {
                first_factor
            };
            let iq_spreads = scatter.map(|[first, second]| [first * first_factor, second * second_factor]);
            let spreads = |loads| two_plane_spreads(loads, iq_spreads);
            ui.scroll_down("Рассчитать");
            ui.click("Прогноз остатка 1×", 0);
            let output = ui.scroll_down("Прогноз остатка 1×");
            assert_shown_amplitudes(&output, "Прогноз 1× · ", &[]);
            for (mass, angle) in [("3.5", "20"), ("2", "135")] {
                ui.fill("Масса", mass);
                ui.fill("Угол", angle);
            }
            // Сумма проекций сил стенда по каждой опоре. Фазы включают сдвиг метки на 9°.
            check(
                &ui.frame(Vec::new()),
                [(45.00, -76.0), (80.92, -149.8)],
                spreads(INSTALLED),
            );
            ui.fill("2", "3");
            ui.fill("135", "150");
            let [first, _] = INSTALLED;
            let second = Mass {
                grams:     3.0,
                angle_deg: 150.0,
            };
            check(
                &ui.frame(Vec::new()),
                [(100.89, 1.1), (131.77, 120.5)],
                spreads([first, second]),
            );
            ui.click("Убрать груз", 0);
            check(
                &ui.frame(Vec::new()),
                [(598.28, -38.9), (302.01, 146.5)],
                spreads([Mass { grams: 0.0, ..first }, second]),
            );
            ui.click("Ещё груз", 0);
            ui.fill("Масса", "3.5");
            ui.fill("Угол", "20");
            ui.click("Убрать груз", 1);
            check(
                &ui.frame(Vec::new()),
                [(154.11, -179.1), (337.96, -136.2)],
                spreads([first, Mass { grams: 0.0, ..second }]),
            );
            // Сдвиг груза на один градус переносит центр фазы через ±180°.
            ui.fill("20", "19");
            check(
                &ui.frame(Vec::new()),
                [(147.49, 178.5), (340.88, -135.9)],
                spreads([
                    Mass {
                        angle_deg: 19.0,
                        ..first
                    },
                    Mass { grams: 0.0, ..second },
                ]),
            );
            ui.fill("3.5", "0");
            let output = ui.frame(Vec::new());
            assert_shown_amplitudes(&output, "Прогноз 1× · ", &[]);
            assert!(text_shapes(&output).all(|shape| !shape.galley.text().starts_with("Интервал амплитуды")));
            assert!(text_shapes(&output).any(|shape| {
                shape
                    .galley
                    .text()
                    .contains("масса груза должна быть конечной и больше нуля")
            }));
        }
    }

    #[test]
    fn two_plane_predicted_relative_reduction() {
        let rig = TwoPlaneRig::new();
        let second = Mass {
            grams:     3.0,
            angle_deg: 150.0,
        };
        let first = Mass { grams: 0.0, ..INSTALLED[0] };
        for second_scatter in [60.0, 1200.0] {
            let dir = tempfile::tempdir().unwrap();
            let scatter = [[50.0, second_scatter], [60.0, 50.0], [80.0, 70.0], [0.0; 2]];
            let mut ui = two_plane_panel(dir.path(), &rig, false, scatter);
            ui.scroll_down("Рассчитать");
            ui.click("Прогноз остатка 1×", 0);
            ui.scroll_down("Прогноз остатка 1×");
            ui.click("Убрать груз", 0);
            ui.fill("Масса", "3");
            ui.fill("Угол", "150");
            let output = ui.scroll("Убрать груз", -145.0);
            assert!(text_shapes(&output).all(|shape| {
                !shape.galley.text().starts_with("Черновик контрольного пуска")
            }));

            // Два оборота с отклонениями ±A среди 12 полных оборотов на каждой опоре.
            let iq = scatter.map(|row| row.map(|a| a * (2.0_f64 / 11.0).sqrt()));
            let spreads = two_plane_spreads([first, second], iq);
            for (i, (initial, predicted)) in [(434.63, 598.28), (465.52, 302.01)].into_iter().enumerate() {
                let prefix = format!("Ожидаемое относительное снижение 1× · опора {} · ", i + 1);
                let actual = text_shapes(&output)
                    .find_map(|shape| shape.galley.text().strip_prefix(&prefix))
                    .unwrap_or_else(|| panic!("нет поля {prefix}"));
                let initial_spread = iq[0][i];
                assert_eq!(initial_spread >= initial, i == 1 && second_scatter == 1200.0);
                if initial_spread >= initial {
                    assert_eq!(
                        actual,
                        "диапазон не определён (нижняя граница начальной амплитуды равна нулю)"
                    );
                    continue;
                }
                let (lower, upper) = actual.strip_suffix(" %").unwrap().split_once('–').unwrap();
                let lower: f64 = lower.parse().unwrap();
                let upper: f64 = upper.parse().unwrap();
                let expected_min = 100.0 * (1.0 - (predicted + spreads[i]) / (initial - initial_spread));
                let expected_max = 100.0 * (1.0 - (predicted - spreads[i]) / (initial + initial_spread));
                assert!((lower - expected_min).abs() < 0.05, "{actual}");
                assert!((upper - expected_max).abs() < 0.05, "{actual}");
                assert!(lower < upper, "{actual}");
                assert_eq!(upper < 0.0, i == 0, "{actual}");
                assert_eq!(lower > 0.0, i == 1, "{actual}");
            }
        }
    }

    #[test]
    fn prefill_recommended_load_preview_two_planes() {
        for moved_sensor in [false, true] {
            let dir = tempfile::tempdir().unwrap();
            let rig = TwoPlaneRig::new();
            let mut ui = two_plane_panel(dir.path(), &rig, moved_sensor, [[0.0; 2]; 4]);
            let first_control = if moved_sensor { 6 } else { 3 };
            for i in first_control..first_control + if moved_sensor { 2 } else { 1 } {
                let selection = ui.app.shared.lock().unwrap().recordings[i].selection.clone();
                ui.view_run(i, selection);
                ui.click("Назначить", i);
            }
            let output = ui.frame(Vec::new());
            let over = button_pos(&output, "Две плоскости", 0) + egui::vec2(200.0, 340.0);
            ui.scroll_to(over, "Рассчитать");
            ui.scroll_down("Рассчитать");
            for (mass, angle) in [("3.5", "25"), ("2", "140")] {
                ui.fill("Масса", mass);
                ui.fill("Угол", angle);
            }
            ui.click("Рассчитать", 0);
            let draft_before = ui.copy_balance_result();
            assert!(
                draft_before.contains("Установлено в плоскости 1 · 3.50 г @ 25.0°"),
                "{draft_before}"
            );
            assert!(
                draft_before.contains("Установлено в плоскости 2 · 2.00 г @ 140.0°"),
                "{draft_before}"
            );

            ui.click("Прогноз остатка 1×", 0);
            ui.scroll_down("Прогноз остатка 1×");
            let output = ui.click(PREFILL_PREVIEW_LABEL, 0);
            assert_shown_amplitudes(&output, "Прогноз 1× · опора 1 · ", &[0.0]);
            assert_shown_amplitudes(&output, "Прогноз 1× · опора 2 · ", &[0.0]);
            assert_preview_fields(&output, &[(4.0, 20.0), (2.5, 135.0)]);
            assert_eq!(ui.copy_balance_result(), draft_before);
        }
    }

    fn two_plane_panel_with_preview_draft(dir: &Path, rig: &TwoPlaneRig, installed: [Mass; 2]) -> Harness {
        let mut ui = two_plane_panel(dir, rig, false, TWO_PLANE_SCATTER);
        ui.screen_height = 1600.0;
        let control = rig.run(installed.map(Some), false, 36, TWO_PLANE_SCATTER[3]);
        let control = &control[0];
        let path = dir.join(&control.filename);
        write_parquet(&path, control);
        ui.app.shared.lock().unwrap().recordings[3] = load_recording(&path, None);
        ui.view_run(3, control.selection.clone());
        ui.click("Назначить", 3);
        ui.click("Рассчитать", 0);
        assert!(ui.app.balance.two_planes.status.is_none());
        ui.scroll_down("Рассчитать");
        ui
    }

    #[test]
    fn compare_single_plane_corrections_in_two_plane_preview() {
        for (moved_sensor, phase) in [(false, 0.0), (true, 90.0)] {
            let dir = tempfile::tempdir().unwrap();
            let rig = TwoPlaneRig::single_plane_comparison(phase);
            let mut ui = two_plane_panel(dir.path(), &rig, moved_sensor, [[0.0; 2]; 4]);
            ui.screen_height = 1600.0;
            ui.click("Прогноз остатка 1×", 0);
            ui.scroll_down("Прогноз остатка 1×");
            let header = "Сравнение с коррекцией в одной плоскости";
            ui.click(header, 0);
            let output = ui.scroll_down(header);
            let mut rows = text_shapes(&output).map(|shape| shape.galley.text());
            for (title, mass, expected) in [
                ("Обе плоскости", None, [0.0, 0.0]),
                ("Только плоскость 1", Some(5.6), [1.2, 2.4]),
                ("Только плоскость 2", Some(5.2), [4.8, 2.4]),
            ] {
                let row = rows
                    .find(|row| row.starts_with(title))
                    .unwrap_or_else(|| panic!("нет {title} при перестановке датчика = {moved_sensor}"));
                if let Some(mass) = mass {
                    let load = row.strip_prefix(title).unwrap().strip_prefix(" · ").unwrap();
                    let (weight, angle) = load.split_once(" г @ ").unwrap();
                    let weight = weight.parse::<f64>().unwrap();
                    let angle = angle.strip_suffix('°').unwrap().parse::<f64>().unwrap();
                    assert!((weight - mass).abs() < 0.03 && (angle - 180.0).abs() < 0.2, "{row}");
                }
                for (i, expected) in expected.into_iter().enumerate() {
                    let row = rows.next().unwrap();
                    let prefix = format!("Опора {} · ", i + 1);
                    let (amplitude, _) = row
                        .strip_prefix(&prefix)
                        .unwrap()
                        .split_once(" LSB при PGA 1")
                        .unwrap();
                    assert!((amplitude.parse::<f64>().unwrap() - expected).abs() < 0.04, "{row}");
                }
            }
        }
    }

    #[test]
    fn correction_preview_vs_ideal_two_planes() {
        let dir = tempfile::tempdir().unwrap();
        let rig = TwoPlaneRig::new();
        let mut ui = two_plane_panel(dir.path(), &rig, false, TWO_PLANE_SCATTER);
        ui.screen_height = 1600.0;
        ui.click("Прогноз остатка 1×", 0);
        ui.scroll_down("Прогноз остатка 1×");

        let compare = |output: &egui::FullOutput, expected: [f64; 2]| {
            for (i, expected) in expected.into_iter().enumerate() {
                let support = i + 1;
                let ideal = format!("Прогноз 1× для расчётных грузов · опора {support} · ");
                assert_shown_amplitudes(output, &ideal, &[0.0]);
                assert_shown_amplitudes(output, &format!("Прогноз 1× · опора {support} · "), &[expected]);
                let difference = text_shapes(output)
                    .find_map(|shape| shape.galley.text().strip_prefix(&ideal))
                    .and_then(|text| text.split_once(" · |ΔIQ| "))
                    .and_then(|(_, text)| text.strip_suffix(" LSB при PGA 1"))
                    .unwrap()
                    .parse::<f64>()
                    .unwrap();
                if expected == 0.0 {
                    assert_eq!(difference, 0.0);
                } else {
                    assert!(
                        (difference - expected).abs() < 0.02,
                        "опора {support} · {difference} против {expected}"
                    );
                }
            }
        };

        let output = ui.click(PREFILL_PREVIEW_LABEL, 0);
        assert_preview_fields(&output, &[(4.0, 20.0), (2.5, 135.0)]);
        compare(&ui.scroll(PREFILL_PREVIEW_LABEL, -180.0), [0.0; 2]);

        ui.click("Привязать подстановку к позициям · плоскость 1", 0);
        ui.fill("Число", "4");
        ui.fill("Первый угол", "-10");
        let output = ui.click(PREFILL_PREVIEW_LABEL, 0);
        assert_preview_fields(&output, &[(4.0, 350.0), (2.5, 135.0)]);
        // Поворот на 30° даёт хорду вектора груза, затем каждый датчик
        // умножает её длину на свой коэффициент влияния первой плоскости.
        let chord = 2.0 * 4.0 * 15.0_f64.to_radians().sin();
        compare(&ui.scroll(PREFILL_PREVIEW_LABEL, -180.0), [150.0 * chord, 55.0 * chord]);
    }

    #[test]
    fn correction_preview_mounting_angles_two_planes() {
        let dir = tempfile::tempdir().unwrap();
        let rig = TwoPlaneRig::new();
        let installed = [
            Mass {
                grams:     4.0,
                angle_deg: 350.0,
            },
            Mass {
                grams:     2.5,
                angle_deg: 160.0,
            },
        ];
        let mut ui = two_plane_panel_with_preview_draft(dir.path(), &rig, installed);
        let before = ui.copy_balance_result();

        let check_preview = |output: &egui::FullOutput, loads: [Mass; 2], vectors: [(f64, f64); 2]| {
            assert_preview_fields(output, &loads.map(|load| (load.grams, load.angle_deg)));
            // Два возмущённых оборота из 12 полных. Разброс контроля не входит в прогноз.
            let iq = TWO_PLANE_SCATTER.map(|row| row.map(|a| a * (2.0_f64 / 11.0).sqrt()));
            let spreads = two_plane_spreads(loads, [iq[0], iq[1], iq[2], [0.0; 2]]);
            for (i, ((amplitude, phase), spread)) in vectors.into_iter().zip(spreads).enumerate() {
                let support = i + 1;
                let prefix = format!("Прогноз 1× · опора {support} · ");
                assert_shown_amplitudes(output, &prefix, &[amplitude]);
                let row = text_shapes(output)
                    .find_map(|shape| shape.galley.text().strip_prefix(&prefix))
                    .unwrap();
                assert_prediction_phase(row, phase, amplitude, spread);
                assert_prediction_interval(
                    output,
                    &format!("Интервал амплитуды · опора {support} · "),
                    amplitude,
                    spread,
                );
            }
        };

        ui.click("Прогноз остатка 1×", 0);
        ui.scroll("Прогноз остатка 1×", -230.0);
        ui.click("Привязать подстановку к позициям · плоскость 1", 0);
        ui.fill("Число", "4");
        ui.fill("Первый угол", "-10");
        let first_only = [
            installed[0],
            Mass {
                angle_deg: 135.0,
                ..installed[1]
            },
        ];
        // Суммы откликов стенда от обеих плоскостей с учётом сдвига метки на 9°.
        let first_vectors = [(310.58, 29.0), (113.88, -121.0)];
        check_preview(&ui.click(PREFILL_PREVIEW_LABEL, 0), first_only, first_vectors);

        ui.click("Привязать подстановку к позициям · плоскость 2", 0);
        ui.fill("Число", "0");
        let output = ui.click(PREFILL_PREVIEW_LABEL, 0);
        assert!(text_shapes(&output).any(|shape| {
            shape.galley.text() == "Плоскость 2 · Введите целое число позиций больше нуля"
        }));
        check_preview(&output, first_only, first_vectors);
        ui.fill("0", "6");
        ui.fill("Первый угол", "40");
        let output = ui.click(PREFILL_PREVIEW_LABEL, 0);
        check_preview(&output, installed, [(365.96, 41.5), (183.30, -171.1)]);
        let preview = previewed_residuals(&output);
        assert_eq!(ui.copy_balance_result(), before);

        ui.click(TRANSFER_PREVIEW_LABEL, 0);
        let after = ui.copy_balance_result();
        for (plane, mass, angle) in [(1, "4.00", "350.0"), (2, "2.50", "160.0")] {
            let line = format!("Установлено в плоскости {plane} · {mass} г @ {angle}°");
            assert!(after.lines().any(|actual| actual == line), "{after}");
        }
        let expected: Vec<_> = after
            .lines()
            .filter_map(|line| line.strip_prefix("Ожидаемый 1× · "))
            .collect();
        assert_eq!(expected, preview);
    }

    #[test]
    fn correction_preview_mass_step_two_planes() {
        let dir = tempfile::tempdir().unwrap();
        let rig = TwoPlaneRig::new();
        let snapped = [
            Mass {
                grams:     4.5,
                angle_deg: 350.0,
            },
            Mass {
                grams:     2.0,
                angle_deg: 160.0,
            },
        ];
        let mut ui = two_plane_panel_with_preview_draft(dir.path(), &rig, snapped);
        let before = ui.copy_balance_result();
        ui.click("Прогноз остатка 1×", 0);
        ui.scroll("Прогноз остатка 1×", -300.0);
        ui.click("Привязать подстановку к позициям · плоскость 1", 0);
        ui.fill("Число", "4");
        ui.fill("Первый угол", "-10");
        ui.click("Привязать подстановку к позициям · плоскость 2", 0);
        ui.fill("Число", "6");
        ui.fill("Первый угол", "40");
        ui.click("Привязать подстановку к шагу массы · плоскость 1", 0);
        ui.fill("Шаг массы", "1,5");

        let check_preview = |output: &egui::FullOutput, loads: [Mass; 2]| {
            assert_preview_fields(output, &loads.map(|load| (load.grams, load.angle_deg)));
            // Синтезируем сигнал с обоими грузами и измеряем его независимо от матрицы прогноза.
            let recordings = rig.run(loads.map(Some), false, 36, [0.0; 2]);
            let recording = &recordings[0];
            let measured = measure_run_pair(recording, recording.selection.as_ref().unwrap()).unwrap();
            let iq = TWO_PLANE_SCATTER.map(|row| row.map(|a| a * (2.0_f64 / 11.0).sqrt()));
            let spreads = two_plane_spreads(loads, [iq[0], iq[1], iq[2], [0.0; 2]]);
            for (i, (measured, spread)) in measured.into_iter().zip(spreads).enumerate() {
                let support = i + 1;
                let prefix = format!("Прогноз 1× · опора {support} · ");
                let vector = measured.vector;
                assert_shown_amplitudes(output, &prefix, &[vector.amplitude]);
                let row = text_shapes(output)
                    .find_map(|s| s.galley.text().strip_prefix(&prefix))
                    .unwrap();
                assert_prediction_phase(row, vector.phase_deg(), vector.amplitude, spread);
            }
        };

        let mixed = [
            snapped[0],
            Mass {
                grams: 2.5,
                ..snapped[1]
            },
        ];
        check_preview(&ui.click(PREFILL_PREVIEW_LABEL, 0), mixed);
        ui.click("Привязать подстановку к шагу массы · плоскость 2", 0);
        ui.fill("Шаг массы", "0");
        let output = ui.click(PREFILL_PREVIEW_LABEL, 0);
        assert!(text_shapes(&output).any(|s| {
            s.galley.text() == "Плоскость 2 · Введите конечный шаг массы больше нуля"
        }));
        check_preview(&output, mixed);
        ui.fill("0", "2");
        let output = ui.click(PREFILL_PREVIEW_LABEL, 0);
        check_preview(&output, snapped);
        let preview = previewed_residuals(&output);
        assert_eq!(ui.copy_balance_result(), before);

        ui.click(TRANSFER_PREVIEW_LABEL, 0);
        let after = ui.copy_balance_result();
        assert!(
            after.contains("Установлено в плоскости 1 · 4.50 г @ 350.0°"),
            "{after}"
        );
        assert!(
            after.contains("Установлено в плоскости 2 · 2.00 г @ 160.0°"),
            "{after}"
        );
        let expected: Vec<_> = after
            .lines()
            .filter_map(|line| line.strip_prefix("Ожидаемый 1× · "))
            .collect();
        assert_eq!(expected, preview);
    }

    #[test]
    fn correction_preview_mounting_setup_two_planes() {
        let dir = tempfile::tempdir().unwrap();
        let dir = dir.path();
        let rig = TwoPlaneRig::new();
        let mut ui = two_plane_panel(dir, &rig, false, TWO_PLANE_SCATTER);
        ui.screen_height = 1600.0;
        ui.click("Прогноз остатка 1×", 0);
        ui.scroll("Прогноз остатка 1×", -250.0);
        ui.click("Привязать подстановку к позициям · плоскость 1", 0);
        ui.fill("Число", "4");
        ui.fill("Первый угол", "-10");
        ui.click("Привязать подстановку к шагу массы · плоскость 1", 0);
        ui.fill("Шаг массы", "1,5");
        ui.click("Привязать подстановку к позициям · плоскость 2", 0);
        ui.fill("Число", "6");
        ui.fill("Первый угол", "40");
        let second_mass_step = "Привязать подстановку к шагу массы · плоскость 2";
        ui.click(second_mass_step, 0);
        ui.fill("Шаг массы", "2");
        ui.click(second_mass_step, 0);

        let mixed = [(4.5, 350.0), (2.5, 160.0)];
        let output = ui.click(PREFILL_PREVIEW_LABEL, 0);
        assert_preview_fields(&output, &mixed);
        let before = preview_prediction_rows(&ui.scroll(PREFILL_PREVIEW_LABEL, -175.0));
        assert_eq!(before.len(), 4);
        let name = "Две плоскости ротора";
        ui.scroll(PREFILL_PREVIEW_LABEL, 400.0);
        ui.name_session("Имя сеанса", name);
        ui.click("Сохранить сеанс", 0);
        let file = SessionFile::Named(SessionName::parse(name).unwrap());
        write_legacy_without_mounting(dir, &file, Mode::TwoPlanes);

        let mut ui = Harness::new(dir, Arc::new(Mutex::new(Shared::new())));
        ui.screen_height = 1600.0;
        ui.click("Балансировка", 0);
        ui.click("Две плоскости", 0);
        ui.open_session(name);
        ui.click("Рассчитать", 0);
        ui.click("Прогноз остатка 1×", 0);
        ui.scroll("Прогноз остатка 1×", -250.0);
        let output = ui.click(PREFILL_PREVIEW_LABEL, 0);
        assert_preview_fields(&output, &mixed);
        assert_eq!(
            preview_prediction_rows(&ui.scroll(PREFILL_PREVIEW_LABEL, -175.0)),
            before
        );

        // Во второй плоскости шаг сохранился даже при выключенной привязке.
        ui.click(second_mass_step, 0);
        let output = ui.click(PREFILL_PREVIEW_LABEL, 0);
        assert_preview_fields(&output, &[(4.5, 350.0), (2.0, 160.0)]);
        assert_shown_amplitudes(&output, "Прогноз 1× · опора 1 · ", &[374.49]);
        assert_shown_amplitudes(&output, "Прогноз 1× · опора 2 · ", &[211.95]);

        ui.scroll(PREFILL_PREVIEW_LABEL, 400.0);
        ui.open_legacy(LEGACY_TWO_PLANES);
        ui.click("Рассчитать", 0);
        ui.click("Прогноз остатка 1×", 0);
        ui.scroll("Прогноз остатка 1×", -250.0);
        let output = ui.click(PREFILL_PREVIEW_LABEL, 0);
        assert_preview_fields(&output, &[(4.0, 20.0), (2.5, 135.0)]);
        let output = ui.scroll(PREFILL_PREVIEW_LABEL, -175.0);
        assert_shown_amplitudes(&output, "Прогноз 1× · опора 1 · ", &[0.0]);
        assert_shown_amplitudes(&output, "Прогноз 1× · опора 2 · ", &[0.0]);
    }

    #[test]
    fn transfer_preview_loads_two_planes() {
        for moved_sensor in [false, true] {
            let dir = tempfile::tempdir().unwrap();
            let dir = dir.path();
            let rig = TwoPlaneRig::new();
            let mut ui = two_plane_panel(dir, &rig, moved_sensor, TWO_PLANE_SCATTER);
            let first_control = if moved_sensor { 6 } else { 3 };
            let controls = rig.run([Some(INSTALLED[0]), None], moved_sensor, 36, TWO_PLANE_SCATTER[3]);
            for (i, rec) in controls.iter().enumerate() {
                let path = dir.join(&rec.filename);
                write_parquet(&path, rec);
                ui.app.shared.lock().unwrap().recordings[first_control + i] = load_recording(&path, None);
            }

            ui.scroll_down("Рассчитать");
            ui.click("Прогноз остатка 1×", 0);
            ui.scroll_down("Прогноз остатка 1×");
            ui.fill("Масса", "1,25");
            ui.fill("Угол", "20");
            ui.click("Убрать груз", 1);
            ui.click("Ещё груз", 0);
            ui.fill("Масса", "2,25");
            ui.fill("Угол", "20");
            let output = ui.scroll("Ещё груз", -165.0);
            assert_shown_amplitudes(&output, "Прогноз 1× · опора 1 · ", &[154.11]);
            assert_shown_amplitudes(&output, "Прогноз 1× · опора 2 · ", &[337.96]);
            let preview = previewed_residuals(&output);
            let contributions: Vec<_> = text_shapes(&output)
                .map(|shape| shape.galley.text())
                .filter(|line| line.starts_with("Вклад плоскости "))
                .collect();
            assert_eq!(contributions.len(), 4);
            ui.click(TRANSFER_PREVIEW_LABEL, 0);
            ui.scroll(TRANSFER_PREVIEW_LABEL, 200.0);
            ui.click("Прогноз остатка 1×", 0);
            ui.scroll("Прогноз остатка 1×", 650.0);

            for (i, rec) in controls.iter().enumerate() {
                ui.view_run(first_control + i, rec.selection.clone());
                ui.click("Назначить", first_control + i);
            }
            let output = ui.frame(Vec::new());
            let over = button_pos(&output, "Две плоскости", 0) + egui::vec2(200.0, 340.0);
            ui.scroll_to(over, "Рассчитать");
            ui.click("Рассчитать", 0);
            let check_prediction = |text: &str| {
                let expected: Vec<_> = text
                    .lines()
                    .filter_map(|line| line.strip_prefix("Ожидаемый 1× · "))
                    .collect();
                assert_eq!(expected, preview);
                assert_copied_lines(text, &contributions);
            };
            ui.scroll("Рассчитать", -250.0);
            check_prediction(&ui.copy_balance_result());
            ui.click("Добавить контрольный пуск", 0);
            let name = "Перенос грузов";
            ui.name_session("Имя сеанса", name);
            ui.click("Сохранить сеанс", 0);
            ui.scroll("Рассчитать", -250.0);
            check_prediction(&ui.copy_balance_result());

            let path = dir.join(format!("balance-2planes-session--{name}.json"));
            let saved: TwoPlaneSession = serde_json::from_slice(&fs::read(path).unwrap()).unwrap();
            let [added] = saved.history.entries.as_slice() else {
                panic!("ожидался один контрольный пуск");
            };
            assert_eq!(
                added.runs.refs().map(|run| &run.filename).collect::<Vec<_>>(),
                controls.iter().map(|rec| &rec.filename).collect::<Vec<_>>()
            );
            assert_eq!(
                serde_json::to_value(&added.installed).unwrap(),
                serde_json::json!([
                    [{ "mass_g": 1.25, "angle_deg": 20.0 }, { "mass_g": 2.25, "angle_deg": 20.0 }],
                    [],
                ])
            );
        }
    }

    #[test]
    fn two_plane_panel_shows_and_copies_each_trial_response() {
        let rig = TwoPlaneRig::new();
        let scatter = [[40.0, 30.0], [15.0, 420.0], [760.0, 20.0], [0.0, 0.0]];
        for moved_sensor in [false, true] {
            let dir = tempfile::tempdir().unwrap();
            let mut ui = two_plane_panel_with_runs(dir.path(), &rig, moved_sensor, scatter);
            let output = ui.frame(Vec::new());
            let first_factor = (2.0_f64 / 11.0).sqrt();
            let second_factor = if moved_sensor {
                (2.0_f64 / 9.0).sqrt()
            } else {
                first_factor
            };
            let shown = [
                ("Пробный 1 · опора 1", 450.0, 55.0 * first_factor, "различим"),
                ("Пробный 1 · опора 2", 165.0, 450.0 * second_factor, "неразличим"),
                ("Пробный 2 · опора 1", 297.5, 800.0 * first_factor, "неразличим"),
                ("Пробный 2 · опора 2", 455.0, 50.0 * second_factor, "различим"),
            ]
            .map(|(role, response, spread, verdict)| {
                assert_trial_response(&output, role, response, spread, verdict)
            });
            assert!(
                text_shapes(&output).all(|shape| !shape.galley.job.text.starts_with("Корректирующий груз"))
            );
            calculate_two_planes(&mut ui);
            let copied = ui.copy_balance_result();
            assert_copied_lines(&copied, &shown);
            assert_eq!(
                copied
                    .lines()
                    .filter(|line| line.contains(" · отклик 1× "))
                    .count(),
                4
            );
        }
    }

    #[test]
    fn two_planes_compare_control_amplitude_intervals_per_support() {
        let rig = TwoPlaneRig::new();
        let scatter = [[40.0, 60.0], [0.0; 2], [0.0; 2], [30.0, 1000.0]];
        for moved_sensor in [false, true] {
            let dir = tempfile::tempdir().unwrap();
            let mut ui = two_plane_panel(dir.path(), &rig, moved_sensor, scatter);
            let controls = if moved_sensor { 6..8 } else { 3..4 };
            for index in controls {
                let selection = ui.app.shared.lock().unwrap().recordings[index].selection.clone();
                ui.view_run(index, selection);
                ui.click("Назначить", index);
            }
            if moved_sensor {
                ui.scroll_down("Контрольный · опора 2");
            }
            ui.click("Рассчитать", 0);
            let output = ui.scroll_down("Рассчитать");
            let warning = ui.ctx.global_style().visuals.warn_fg_color;

            // Модули сумм откликов грузов по геометрии стенда. На второй опоре
            // широкий разброс контрольного пуска достаёт до начальной амплитуды.
            let first_factor = (2.0_f64 / 11.0).sqrt();
            let second_factor = if moved_sensor {
                (2.0_f64 / 9.0).sqrt()
            } else {
                first_factor
            };
            assert_amplitude_comparison(
                &output,
                "Изменение 1× · опора 1 · ",
                "снижение различимо",
                [
                    [434.63 - 40.0 * first_factor, 434.63 + 40.0 * first_factor],
                    [45.0 - 30.0 * first_factor, 45.0 + 30.0 * first_factor],
                ],
                warning,
            );
            assert_amplitude_comparison(
                &output,
                "Изменение 1× · опора 2 · ",
                "интервалы перекрываются",
                [
                    [465.52 - 60.0 * second_factor, 465.52 + 60.0 * second_factor],
                    [0.0, 80.92 + 1000.0 * second_factor],
                ],
                warning,
            );
        }
    }

    fn two_plane_iq_spreads(ui: &Harness, moved_sensor: bool) -> [[f64; 2]; 4] {
        let shared = ui.app.shared.lock().unwrap();
        let spreads = std::array::from_fn(|i| {
            if moved_sensor {
                [0, 1].map(|offset| {
                    let rec = &shared.recordings[2 * i + offset];
                    measure_run(rec, rec.selection.as_ref().unwrap(), Channel::Ch0)
                        .unwrap()
                        .iq_std
                })
            } else {
                let rec = &shared.recordings[i];
                measure_run_pair(rec, rec.selection.as_ref().unwrap())
                    .unwrap()
                    .map(|run| run.iq_std)
            }
        });
        assert!(
            spreads
                .iter()
                .all(|&[first, second]| first > 2.0 && second > 2.0 * first)
        );
        spreads
    }

    fn two_plane_spreads(
        [first, second]: [Mass; 2],
        [initial, trial1, trial2, control]: [[f64; 2]; 4],
    ) -> [f64; 2] {
        let r1 = first.grams / TRIALS[0].grams;
        let r2 = second.grams / TRIALS[1].grams;
        let phase1 = (first.angle_deg - TRIALS[0].angle_deg).to_radians();
        let phase2 = (second.angle_deg - TRIALS[1].angle_deg).to_radians();
        let initial_factor =
            (1.0 - r1 * phase1.cos() - r2 * phase2.cos()).hypot(r1 * phase1.sin() + r2 * phase2.sin());
        std::array::from_fn(|i| initial_factor * initial[i] + r1 * trial1[i] + r2 * trial2[i] + control[i])
    }

    fn assert_support_spreads(
        output: &egui::FullOutput,
        [first, second]: [f64; 2],
        exceeds: [bool; 2],
        warning: egui::Color32,
    ) {
        for (i, (expected, exceeds)) in [first, second].into_iter().zip(exceeds).enumerate() {
            let prefix = format!("Расхождение 1× · опора {} · ", i + 1);
            let shape = text_shapes(output)
                .find(|shape| shape.galley.job.text.starts_with(&prefix))
                .unwrap_or_else(|| panic!("нет поля {prefix}"));
            let text = &shape.galley.job.text;
            let (_, spread) = text.split_once(" · разброс по оборотам ").unwrap();
            let (spread, verdict) = spread.split_once(" LSB при PGA 1 · ").unwrap();
            let spread: f64 = spread.parse().unwrap();
            assert!(
                (spread - expected).abs() < 0.01,
                "{text} · ожидалось {expected:.2}"
            );
            assert_eq!(
                verdict,
                if exceeds {
                    "выше разброса"
                } else {
                    "в пределах разброса"
                }
            );
            assert_eq!(
                shape.galley.job.sections[0].format.color == warning,
                exceeds,
                "{text}"
            );
        }
    }

    fn assert_rendered_weight(output: &egui::FullOutput, label: &str, mass_g: f64, angle_deg: f64) {
        let prefix = format!("{label} · ");
        let weight = text_shapes(output)
            .find_map(|shape| shape.galley.job.text.strip_prefix(&prefix))
            .unwrap_or_else(|| panic!("нет поля {label}"));
        assert_weight(weight, mass_g, angle_deg);
    }

    fn assert_weight(weight: &str, mass_g: f64, angle_deg: f64) {
        let (mass, angle) = weight.strip_suffix('°').unwrap().split_once(" г @ ").unwrap();
        assert!((mass.parse::<f64>().unwrap() - mass_g).abs() < 0.02, "{weight}");
        assert!(
            (angle.parse::<f64>().unwrap() - angle_deg).abs() < 0.5,
            "{weight}"
        );
    }

    #[test]
    fn balance_panel_moves_sensor_and_reuses_saved_matrix_for_trim() {
        let dir = tempfile::tempdir().unwrap();
        let dir = dir.path();
        let mut ui = two_plane_panel(dir, &TwoPlaneRig::new(), true, TWO_PLANE_SCATTER);
        let iq_spreads = two_plane_iq_spreads(&ui, true);
        let output = ui.scroll_down("Рассчитать");
        assert_rendered_weight(&output, "Корректирующий груз в плоскости 1", 4.0, 20.0);
        assert_rendered_weight(&output, "Корректирующий груз в плоскости 2", 2.5, 135.0);
        ui.name_session("Имя сеанса", "Ротор В");
        ui.click("Сохранить сеанс", 0);
        let path = dir.join("balance-2planes-session--Ротор В.json");
        let mut session: serde_json::Value = serde_json::from_slice(&fs::read(&path).unwrap()).unwrap();
        let initial = &session["setup"]["calibration"][0];
        assert_eq!(initial["first"]["filename"], "030.parquet");
        assert_eq!(initial["second"]["filename"], "031.parquet");
        assert_eq!(initial["second"]["window"]["t_from"], 0.34);

        let shared = ui.app.shared.clone();
        let mut ui = Harness::new(dir, shared);
        ui.click("Балансировка", 0);
        ui.click("Две плоскости", 0);
        ui.open_session("Ротор В");
        let warning = ui.ctx.global_style().visuals.warn_fg_color;
        let output = ui.frame(Vec::new());
        assert_eq!(
            text_shapes(&output)
                .filter(|s| s.galley.job.text.starts_with("Готов · 1×"))
                .count(),
            6
        );
        for i in 6..8 {
            let selection = ui.app.shared.lock().unwrap().recordings[i].selection.clone();
            ui.view_run(i, selection);
            ui.click("Назначить", i);
        }
        ui.scroll_down("Контрольный · опора 2");
        ui.click("Рассчитать", 0);
        let output = ui.scroll_down("Рассчитать");
        assert!(text_shapes(&output).any(|shape| shape.galley.job.text.starts_with("Остаток")));
        assert_rendered_weight(&output, "Докоррекция в плоскости 1", 0.5, 20.0);
        assert_rendered_weight(&output, "Докоррекция в плоскости 2", 0.5, 135.0);

        for (mass, angle) in [("3,5", "20"), ("2", "135")] {
            ui.fill("Масса", mass);
            ui.fill("Угол", angle);
        }
        ui.click("Рассчитать", 0);
        let output = ui.scroll_down("Рассчитать");
        // Фазы следуют из геометрии стенда с добавлением сдвига метки на 9°.
        for (support, amplitude, phase) in [(1, 45.0, "-76.0°"), (2, 80.92, "-149.8°")] {
            let prefix = format!("Ожидаемый 1× · опора {support} · ");
            assert_shown_amplitudes(&output, &prefix, &[amplitude]);
            let predicted = text_shapes(&output)
                .find(|shape| shape.galley.job.text.starts_with(&prefix))
                .unwrap();
            assert!(
                predicted.galley.job.text.ends_with(phase),
                "{}",
                predicted.galley.job.text
            );
            assert_shown_amplitudes(&output, &format!("Расхождение 1× · опора {support} · "), &[0.0]);
        }
        let spreads = |grams| {
            two_plane_spreads(
                [
                    INSTALLED[0],
                    Mass {
                        grams,
                        ..INSTALLED[1]
                    },
                ],
                iq_spreads,
            )
        };
        assert_support_spreads(&output, spreads(2.0), [false; 2], warning);

        ui.fill("2", "3");
        let output = ui.frame(Vec::new());
        assert!(text_shapes(&output).all(|shape| !shape.galley.job.text.starts_with("Ожидаемый 1×")));
        assert!(text_shapes(&output).all(|shape| !shape.galley.job.text.starts_with("Расхождение 1×")));
        ui.click("Рассчитать", 0);
        let calculate = button_pos(&ui.frame(Vec::new()), "Рассчитать", 0);
        let output = ui.scroll_at(calculate, -400.0);
        assert_shown_amplitudes(&output, "Остаток · опора 1 · ", &[45.0]);
        assert_shown_amplitudes(&output, "Остаток · опора 2 · ", &[80.92]);
        assert_shown_amplitudes(&output, "Ожидаемый 1× · опора 1 · ", &[113.30]);
        assert_shown_amplitudes(&output, "Ожидаемый 1× · опора 2 · ", &[58.43]);
        // Лишний грамм во второй плоскости даёт расхождение по второму столбцу матрицы.
        assert_shown_amplitudes(&output, "Расхождение 1× · опора 1 · ", &[85.0]);
        assert_shown_amplitudes(&output, "Расхождение 1× · опора 2 · ", &[130.0]);
        assert_support_spreads(&output, spreads(3.0), [true; 2], warning);
        assert_rendered_weight(&output, "Докоррекция в плоскости 1", 0.5, 20.0);
        assert_rendered_weight(&output, "Докоррекция в плоскости 2", 0.5, 135.0);

        ui.scroll_at(calculate, 400.0);
        ui.click("Обновить сеанс", 0);
        session = serde_json::from_slice(&fs::read(&path).unwrap()).unwrap();
        let mut matrix: [[[f64; 2]; 2]; 2] = serde_json::from_value(session["influence"].clone()).unwrap();
        for component in matrix.iter_mut().flatten().flatten() {
            *component *= 2.0;
        }
        session["influence"] = serde_json::to_value(matrix).unwrap();
        fs::write(dir.join(LEGACY_TWO_PLANES), serde_json::to_vec(&session).unwrap()).unwrap();
        ui.open_legacy(LEGACY_TWO_PLANES);
        assert!(matches!(
            &ui.app.balance.two_planes.status,
            Some(Err(error)) if error.contains("опора 1, плоскость 1")
        ));
    }

    #[test]
    fn copied_run_capture_integrity_two_planes() {
        for acquisition in [Acquisition::Together, Acquisition::MoveSensor(Channel::Ch0)] {
            let temp = tempfile::tempdir().unwrap();
            let dir = temp.path();
            let mut session = super::two_plane_rig::session_fixture(dir, acquisition);
            let legacy: &[&str] = if acquisition == Acquisition::Together {
                &["038.parquet"]
            } else {
                &["039.parquet"]
            };
            let shared = capture_report_recordings(
                dir,
                session
                    .setup
                    .references()
                    .chain(session.history.runs().flat_map(RunRefs::refs)),
                legacy,
            );
            let mut history = std::mem::take(&mut session.history);
            let selected = history.entries.pop().unwrap();
            session.setup.control = Some(history.entries.pop().unwrap().runs);
            let open = |session: &TwoPlaneSession| {
                fs::write(dir.join(LEGACY_TWO_PLANES), serde_json::to_vec(session).unwrap()).unwrap();
                let mut ui = Harness::new(dir, shared.clone());
                ui.click("Балансировка", 0);
                ui.click("Две плоскости", 0);
                ui.open_legacy(LEGACY_TWO_PLANES);
                ui.scroll("Две плоскости", -280.0);
                ui
            };
            let check = |copied: &str, control| {
                let [initial, trial1, trial2] = &session.setup.calibration;
                let runs = [
                    ("Начальный", initial),
                    ("Пробный 1", trial1),
                    ("Пробный 2", trial2),
                    ("Контрольный пуск", control),
                ];
                let rows = runs.into_iter().flat_map(|(role, refs)| {
                    refs.sources(acquisition)
                        .into_iter()
                        .enumerate()
                        .map(move |(i, (run, channel))| (format!("{role} · опора {}", i + 1), run, channel))
                });
                assert_copied_capture_rows(copied, &shared, rows, legacy);
            };
            let mut draft = open(&session);
            draft.click("Рассчитать", 0);
            draft.scroll("Рассчитать", -200.0);
            check(&draft.copy_balance_result(), session.setup.control.as_ref().unwrap());

            session.history = SavedHistory {
                entries:  vec![selected.clone()],
                selected: Some(ControlIndex(0)),
            };
            let mut restored = open(&session);
            assert!(
                matches!(&restored.app.balance.two_planes.status, Some(Ok(_))),
                "{:?}",
                restored.app.balance.two_planes.status,
            );
            restored.scroll_down("Рассчитать");
            check(&restored.copy_balance_result(), &selected.runs);
        }
    }

    #[test]
    fn copied_control_installed_loads_two_planes() {
        for acquisition in [Acquisition::Together, Acquisition::MoveSensor(Channel::Ch0)] {
            let dir = tempfile::tempdir().unwrap();
            let dir = dir.path();
            let mut session = super::two_plane_rig::session_fixture(dir, acquisition);
            session.history.selected = Some(ControlIndex(1));
            fs::write(dir.join(LEGACY_TWO_PLANES), serde_json::to_vec(&session).unwrap()).unwrap();
            let mut shared = Shared::new();
            shared.recordings = session
                .setup
                .references()
                .chain(session.history.runs().flat_map(RunRefs::refs))
                .map(|run| load_recording(&dir.join(&run.filename), None))
                .collect();
            let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
            ui.click("Балансировка", 0);
            ui.click("Две плоскости", 0);
            ui.open_legacy(LEGACY_TWO_PLANES);
            ui.scroll("Рассчитать", -200.0);
            let copied = ui.copy_balance_result();
            assert_copied_lines(
                &copied,
                &["Контрольный пуск · опора 1 · 038.parquet · 0.300–0.560 с · ch0"],
            );
            assert_copied_installed_loads(
                &copied,
                &[
                    "Установлено в плоскости 1 · 3.50 г @ 20.0°",
                    "Установлено в плоскости 2 · 2.00 г @ 135.0°",
                ],
            );

            ui.scroll(COPY_RESULT_LABEL, -550.0);
            ui.click("Контрольный пуск 1", 0);
            ui.scroll("Контрольный пуск 1", 400.0);
            let copied = ui.copy_balance_result();
            assert_copied_lines(
                &copied,
                &["Контрольный пуск · опора 1 · 036.parquet · 0.300–0.560 с · ch0"],
            );
            assert_copied_installed_loads(
                &copied,
                &[
                    "Установлено в плоскости 1 · без груза",
                    "Установлено в плоскости 2 · 2.00 г @ 135.0°",
                ],
            );
        }
    }

    #[test]
    fn copied_control_prediction_comparison_per_channel() {
        let dir = tempfile::tempdir().unwrap();
        let dir = dir.path();
        let mut ui = two_plane_panel(dir, &TwoPlaneRig::new(), false, TWO_PLANE_SCATTER);
        let warning = ui.ctx.global_style().visuals.warn_fg_color;
        let name = "Ротор с двумя каналами";
        ui.name_session("Имя сеанса", name);
        ui.click("Сохранить сеанс", 0);

        let selection = ui.app.shared.lock().unwrap().recordings[3].selection.clone();
        ui.view_run(3, selection);
        ui.click("Назначить", 3);
        ui.click("Рассчитать", 0);
        ui.scroll("Рассчитать", -150.0);
        let draft = ui.copy_balance_result();
        assert_copied_control_prediction(&draft, &ui.frame(Vec::new()), 0);
        assert_copied_installed_loads(&draft, &["Установлено · нет сведений о грузах"]);
        assert_eq!(draft.matches(PREDICTION_HINT).count(), 1);
        for (mass, angle) in [("3,5", "20"), ("2,5", "135")] {
            ui.fill("Масса", mass);
            ui.fill("Угол", angle);
        }
        ui.click("Рассчитать", 0);
        let wrong_load = Mass {
            grams: 2.5,
            ..INSTALLED[1]
        };
        let spreads = two_plane_spreads([INSTALLED[0], wrong_load], two_plane_iq_spreads(&ui, false));
        let assert_comparison = |output: &egui::FullOutput| {
            // Лишние 0,5 г во второй плоскости дают отклики 42,5 и 65 LSB.
            assert_shown_amplitudes(output, "Расхождение 1× · опора 1 · ", &[42.5]);
            assert_shown_amplitudes(output, "Расхождение 1× · опора 2 · ", &[65.0]);
            assert_support_spreads(output, spreads, [true, false], warning);
        };
        assert_comparison(&ui.scroll_down("Рассчитать"));
        ui.click("Добавить контрольный пуск", 0);
        ui.click("Обновить сеанс", 0);
        let copied = ui.copy_balance_result();
        assert_copied_two_plane_calibration(&copied, false);
        assert_copied_lines(
            &copied,
            &[
                "Контрольный пуск · опора 1 · 036.parquet · 0.300–0.560 с · ch0",
                "Контрольный пуск · опора 2 · 036.parquet · 0.300–0.560 с · ch1",
            ],
        );
        assert_copied_two_plane_trim(&copied, [0.5, 0.5]);
        assert_copied_residual(&copied, "Остаток 1× · опора 1 · ", 45.0);
        assert_copied_residual(&copied, "Остаток 1× · опора 2 · ", 80.92);

        let session: serde_json::Value = serde_json::from_slice(
            &fs::read(dir.join(format!("balance-2planes-session--{name}.json"))).unwrap(),
        )
        .unwrap();
        assert_eq!(session["setup"]["acquisition"], "together");
        let runs = &session["history"]["entries"][0]["runs"];
        assert_eq!(runs["first"]["filename"], "036.parquet");
        assert!(runs["second"].is_null());

        let mut ui = Harness::new(dir, ui.app.shared.clone());
        ui.click("Балансировка", 0);
        ui.click("Две плоскости", 0);
        ui.open_session(name);
        assert_eq!(ui.copy_balance_result(), copied);
        let output = ui.scroll("Рассчитать", -500.0);
        assert_comparison(&output);
        assert_copied_comparisons(&copied, &output, 2);
        assert_copied_control_prediction(&copied, &output, 2);
    }

    #[test]
    fn copied_run_iq_warning_marks_only_the_affected_support() {
        for moved_sensor in [false, true] {
            let dir = tempfile::tempdir().unwrap();
            let mut scatter = [[0.0; 2]; 4];
            scatter[3][1] = 1200.0;
            let mut ui = two_plane_panel_with_runs(dir.path(), &TwoPlaneRig::new(), moved_sensor, scatter);
            let controls = if moved_sensor { 6..8 } else { 3..4 };
            for index in controls {
                let selection = ui.app.shared.lock().unwrap().recordings[index].selection.clone();
                ui.view_run(index, selection);
                ui.click("Назначить", index);
            }
            calculate_two_planes(&mut ui);
            ui.scroll("Рассчитать", -200.0);
            let copied = ui.copy_balance_result();
            assert_copied_lines(
                &copied,
                &["Контрольный пуск · опора 1 · 036.parquet · 0.300–0.560 с · ch0"],
            );
            let source = if moved_sensor {
                "Контрольный пуск · опора 2 · 037.parquet · 0.340–0.560 с · ch0"
            } else {
                "Контрольный пуск · опора 2 · 036.parquet · 0.300–0.560 с · ch1"
            };
            let warning = assert_copied_run_iq_warning(&copied, source);
            assert!(
                warning.contains("радиус разброса IQ") && warning.contains("≥ амплитуды среднего вектора")
            );
            let (_, run) = copied.split_once(source).unwrap();
            assert!(
                run.lines()
                    .skip(1)
                    .take_while(|line| line.starts_with("  "))
                    .any(|line| {
                        line.starts_with("  Обороты · 3000.0 (3000.0–3000.0) об/мин")
                            && line.contains("CV 0.00 %")
                    })
            );
        }
    }

    #[test]
    fn copied_run_saturation_marks_only_the_affected_support() {
        for moved_sensor in [false, true] {
            let dir = tempfile::tempdir().unwrap();
            let dir = dir.path();
            let mut ui = two_plane_panel(dir, &TwoPlaneRig::new(), moved_sensor, [[0.0; 2]; 4]);
            let shared = ui.app.shared.clone();
            let controls = if moved_sensor { 6..8 } else { 3..4 };
            {
                let mut shared = shared.lock().unwrap();
                let rec = &mut shared.recordings[controls.end - 1];
                if moved_sensor {
                    rec.samples[680].ch0.0 = 8_388_607;
                    rec.samples[900].ch0.0 = -8_388_608;
                    rec.samples[1120].ch0.0 = 8_388_607;
                } else {
                    rec.samples[600].ch1.0 = 8_388_607;
                    rec.samples[1120].ch1.0 = -8_388_608;
                }
                let path = dir.join(&rec.filename);
                write_parquet(&path, rec);
                *rec = load_recording(&path, None);
            }
            for index in controls {
                let selection = shared.lock().unwrap().recordings[index].selection.clone();
                ui.view_run(index, selection);
                ui.click("Назначить", index);
            }
            if moved_sensor {
                ui.scroll_down("Контрольный · опора 2");
            }
            for (mass, angle) in [("3,5", "20"), ("2", "135")] {
                ui.fill("Масса", mass);
                ui.fill("Угол", angle);
            }
            ui.scroll("Рассчитать", -150.0);
            ui.click("Добавить контрольный пуск", 0);
            let name = "Ротор с двумя опорами";
            ui.name_session("Имя сеанса", name);
            ui.click("Сохранить сеанс", 0);

            let mut ui = Harness::new(dir, shared);
            ui.click("Балансировка", 0);
            ui.click("Две плоскости", 0);
            ui.open_session(name);
            let output = ui.scroll("Рассчитать", -690.0);
            let expected = if moved_sensor {
                "Опора 2 · 037.parquet · 0.340–0.560 с · ch0 · Насыщение ADS1256 · число предельных отсчётов 3"
            } else {
                "Опора 2 · 036.parquet · 0.300–0.560 с · ch1 · Насыщение ADS1256 · число предельных отсчётов 2"
            };
            assert_eq!(history_saturation_warnings(&output), [expected]);
            ui.scroll("Контрольный пуск 1", 400.0);
            let saturated = if moved_sensor {
                (
                    "Контрольный пуск · опора 2 · 037.parquet · 0.340–0.560 с · ch0",
                    3,
                )
            } else {
                (
                    "Контрольный пуск · опора 2 · 036.parquet · 0.300–0.560 с · ch1",
                    2,
                )
            };
            let copied = ui.copy_balance_result();
            assert_copied_run_saturation(&copied, &[saturated]);
            assert_copied_lines(
                &copied,
                &["Контрольный пуск · опора 1 · 036.parquet · 0.300–0.560 с · ch0"],
            );
        }
    }

    #[test]
    fn copied_control_prediction_comparison_and_run_iq_intervals_two_planes() {
        let dir = tempfile::tempdir().unwrap();
        let dir = dir.path();
        let rig = TwoPlaneRig::new();
        let mut ui = two_plane_panel(dir, &rig, true, [[0.0; 2]; 4]);
        let name = "Ротор с двумя опорами";
        let path = dir.join(format!("balance-2planes-session--{name}.json"));
        ui.name_session("Имя сеанса", name);
        ui.click("Сохранить сеанс", 0);
        let after = [
            Some(Mass {
                grams:     3.8,
                angle_deg: 20.0,
            }),
            Some(Mass {
                grams:     2.4,
                angle_deg: 135.0,
            }),
        ];
        let shared = ui.app.shared.clone();
        for rec in rig.run(after, true, 38, [0.0; 2]) {
            let path = dir.join(&rec.filename);
            write_parquet(&path, &rec);
            shared
                .lock()
                .unwrap()
                .recordings
                .push(load_recording(&path, None));
        }
        // Приёмник сначала автоматически открывает последнюю появившуюся запись.
        ui.frame(Vec::new());
        for (step, (indices, loads)) in [([6, 7], ["3,5", "2"]), ([8, 9], ["3,8", "2,4"])]
            .into_iter()
            .enumerate()
        {
            for (offset, index) in indices.into_iter().enumerate() {
                let selection = shared.lock().unwrap().recordings[index].selection.clone();
                ui.view_run(index, selection);
                ui.click("Назначить", 6 + offset);
            }
            ui.scroll_down("Контрольный · опора 2");
            for (mass, angle) in loads.into_iter().zip(["20", "135"]) {
                ui.fill("Масса", mass);
                ui.fill("Угол", angle);
            }
            ui.click("Добавить контрольный пуск", 0);
            ui.click("Обновить сеанс", 0);
            let json: serde_json::Value = serde_json::from_slice(&fs::read(&path).unwrap()).unwrap();
            let entries = json["history"]["entries"].as_array().unwrap();
            assert_eq!(entries.len(), step + 1, "{entries:?}");
            let first_number = 36 + 2 * step;
            assert_eq!(
                entries[step]["runs"]["first"]["filename"],
                format!("{first_number:03}.parquet")
            );
            assert_eq!(
                entries[step]["runs"]["second"]["filename"],
                format!("{:03}.parquet", first_number + 1)
            );
            ui.scroll("Рассчитать", 400.0);
        }
        let json: serde_json::Value = serde_json::from_slice(&fs::read(path).unwrap()).unwrap();
        let entries = json["history"]["entries"].as_array().unwrap();
        assert_eq!(entries.len(), 2);
        for entry in entries {
            assert_eq!(entry["runs"]["first"]["window"]["t_from"], 0.30);
            assert_eq!(entry["runs"]["first"]["window"]["t_to"], 0.56);
            assert_eq!(entry["runs"]["second"]["window"]["t_from"], 0.34);
            assert_eq!(entry["runs"]["second"]["window"]["t_to"], 0.56);
        }

        let mut ui = Harness::new(dir, shared);
        ui.click("Балансировка", 0);
        ui.click("Две плоскости", 0);
        ui.open_session(name);
        ui.scroll_down("Рассчитать");
        let copied = ui.copy_balance_result();
        assert_copied_two_plane_calibration(&copied, true);
        let saved: TwoPlaneSession = serde_json::from_value(json.clone()).unwrap();
        let assert_support_intervals = |text: &str, role: &str, runs: &RunRefs| {
            for (i, (run, channel)) in runs.sources(saved.setup.acquisition).into_iter().enumerate() {
                let role = format!("{role} · опора {}", i + 1);
                assert_copied_run_iq_intervals(text, dir, &role, run, channel);
            }
        };
        let assert_intervals = |text: &str, control_index: ControlIndex| {
            for (role, runs) in ["Начальный", "Пробный 1", "Пробный 2"]
                .into_iter()
                .zip(&saved.setup.calibration)
            {
                assert_support_intervals(text, role, runs);
            }
            assert_support_intervals(
                text,
                "Контрольный пуск",
                &saved.history.entries[control_index.0].runs,
            );
            assert_eq!(text.matches("Интервалы 1× по диску IQ").count(), 8);
        };
        assert_intervals(&copied, ControlIndex(1));
        assert_copied_lines(
            &copied,
            &[
                "Контрольный пуск · опора 1 · 038.parquet · 0.300–0.560 с · ch0",
                "Контрольный пуск · опора 2 · 039.parquet · 0.340–0.560 с · ch0",
            ],
        );
        assert_copied_two_plane_trim(&copied, [0.2, 0.1]);
        assert_copied_residual(&copied, "Остаток 1× · опора 1 · ", 23.23);
        assert_copied_residual(&copied, "Остаток 1× · опора 2 · ", 20.38);
        let details = operator_report_details(&copied);
        assert!(!details.contains("036.parquet") && !details.contains("037.parquet"));
        let output = ui.scroll(COPY_RESULT_LABEL, -680.0);
        let comparisons = assert_copied_comparisons(&copied, &output, 2);
        assert_copied_control_prediction(&copied, &output, 2);
        assert_copied_residual(&copied, "Ожидаемый 1× · опора 1 · ", 23.23);
        assert_copied_residual(&copied, "Ожидаемый 1× · опора 2 · ", 20.38);
        // Амплитуды из геометрии стенда для оставшихся 0,5/0,5 г и 0,2/0,1 г.
        assert_shown_amplitudes(&output, "Остаток · опора 1 · ", &[45.0, 23.23]);
        assert_shown_amplitudes(&output, "Остаток · опора 2 · ", &[80.92, 20.38]);
        assert_shown_amplitudes(&output, "Ожидаемый 1× · опора 1 · ", &[45.0, 23.23]);
        assert_shown_amplitudes(&output, "Ожидаемый 1× · опора 2 · ", &[80.92, 20.38]);
        assert_shown_amplitudes(&output, "Расхождение 1× · опора 1 · ", &[0.0, 0.0]);
        assert_shown_amplitudes(&output, "Расхождение 1× · опора 2 · ", &[0.0, 0.0]);
        for (plane, expected) in [
            (1, ["3.50 г @ 20.0°", "3.80 г @ 20.0°"]),
            (2, ["2.00 г @ 135.0°", "2.40 г @ 135.0°"]),
        ] {
            let prefix = format!("Установлено в плоскости {plane} · ");
            let installed = text_shapes(&output)
                .filter_map(|text| text.galley.job.text.strip_prefix(&prefix))
                .collect::<Vec<_>>();
            assert_eq!(installed, expected);
        }
        assert_rendered_weight(&output, "Докоррекция в плоскости 1", 0.2, 20.0);
        assert_rendered_weight(&output, "Докоррекция в плоскости 2", 0.1, 135.0);
        ui.click("Контрольный пуск 1", 0);
        let output = ui.frame(Vec::new());
        assert_rendered_weight(&output, "Докоррекция в плоскости 1", 0.5, 20.0);
        assert_rendered_weight(&output, "Докоррекция в плоскости 2", 0.5, 135.0);
        ui.scroll("Контрольный пуск 1", 400.0);
        let copied = ui.copy_balance_result();
        assert_copied_two_plane_calibration(&copied, true);
        assert_intervals(&copied, ControlIndex(0));
        assert_copied_lines(
            &copied,
            &[
                "Контрольный пуск · опора 1 · 036.parquet · 0.300–0.560 с · ch0",
                "Контрольный пуск · опора 2 · 037.parquet · 0.340–0.560 с · ch0",
            ],
        );
        assert_copied_two_plane_trim(&copied, [0.5, 0.5]);
        assert_copied_residual(&copied, "Остаток 1× · опора 1 · ", 45.0);
        assert_copied_residual(&copied, "Остаток 1× · опора 2 · ", 80.92);
        assert_copied_control_prediction(&copied, &output, 2);
        assert_copied_residual(&copied, "Ожидаемый 1× · опора 1 · ", 45.0);
        assert_copied_residual(&copied, "Ожидаемый 1× · опора 2 · ", 80.92);
        let selected = assert_copied_comparisons(&copied, &output, 2);
        for (old, new) in comparisons.into_iter().zip(selected) {
            assert_ne!(old, new);
        }
        let details = operator_report_details(&copied);
        assert!(!details.contains("038.parquet") && !details.contains("039.parquet"));
        ui.scroll("Копировать результат", -400.0);

        // Имитируем изменение выделений записей после сохранения сеанса.
        let runs = ["first", "second"]
            .map(|key| serde_json::from_value::<RunRef>(entries[0]["runs"][key].clone()).unwrap());
        let original = Selection {
            t_from: 0.40,
            t_to:   0.56,
        };
        for run in &runs {
            let path = dir.join(&run.filename);
            let mut rec = load_recording(&path, None);
            rec.selection = Some(original.clone());
            write_parquet(&path, &rec);
            let mut sh = ui.app.shared.lock().unwrap();
            let loaded = sh
                .recordings
                .iter_mut()
                .find(|rec| rec.filename == run.filename)
                .unwrap();
            loaded.selection = rec.selection;
        }
        for (index, run) in runs.iter().enumerate() {
            let support = index + 1;
            let output = ui.frame(Vec::new());
            let label = format!("Опора {support} · {}", run.label());
            let pos = button_pos(&output, &label, 0);
            let link = text_shapes(&output)
                .find(|shape| {
                    shape.galley.job.text == "На графике"
                        && (shape.visual_bounding_rect().center().y - pos.y).abs() < 2.0
                })
                .expect("переход к выбранной опоре")
                .visual_bounding_rect()
                .center();
            let expected = run.measure(dir, &ui.app.shared, Channel::Ch0).unwrap();
            ui.click_at(link);
            assert_run_on_chart(&mut ui, run, Channel::Ch0, expected);
            if support == 1 {
                ui.click("Балансировка", 0);
            }
        }
        ui.click("Live", 0);
        for run in &runs {
            assert_eq!(
                load_recording(&dir.join(&run.filename), None).selection.as_ref(),
                Some(&original)
            );
        }
    }

    #[test]
    fn copied_matrix_conditioning_matches_panel() {
        const PREFIX: &str = "Обусловленность матрицы κ_F = ";
        const WARNING: &str = "Матрица коэффициентов влияния плохо обусловлена. Масса и угол чувствительны к погрешностям измерения.";
        // κ_F = Σ|aᵢⱼ|² / |det A| для коэффициентов синтетических стендов.
        for (rig, expected, tolerance, quality, warns) in [
            (TwoPlaneRig::new(), 2.104, 0.02, "OK", false),
            (
                TwoPlaneRig::nearly_singular(),
                467.41,
                20.0,
                "плохо: слабый отклик или слабая разделимость плоскостей",
                true,
            ),
        ] {
            let dir = tempfile::tempdir().unwrap();
            let mut ui = two_plane_panel(dir.path(), &rig, false, [[0.0; 2]; 4]);
            let output = ui.frame(Vec::new());
            let panel_line = text_shapes(&output)
                .map(|shape| shape.galley.text())
                .find(|line| line.starts_with(PREFIX))
                .expect("панель показывает обусловленность матрицы");
            let (condition, panel_quality) = panel_line[PREFIX.len()..].split_once(" · ").unwrap();
            let condition: f64 = condition.parse().unwrap();
            assert!((condition - expected).abs() < tolerance, "{panel_line}");
            assert_eq!(panel_quality, quality);
            assert_eq!(
                text_shapes(&output).any(|shape| shape.galley.text() == WARNING),
                warns
            );

            let copied = ui.copy_balance_result();
            assert_eq!(
                copied
                    .lines()
                    .filter(|line| line.starts_with(PREFIX))
                    .collect::<Vec<_>>(),
                [panel_line]
            );
            assert_eq!(
                copied.lines().filter(|&line| line == WARNING).count(),
                usize::from(warns)
            );
        }
    }

    fn assert_copied_uncertainties<'a>(
        copied: &'a str,
        panel: &egui::FullOutput,
        load_prefix: &str,
        undefined_angles: &[bool],
    ) -> Vec<&'a str> {
        let lines = copied.lines().collect::<Vec<_>>();
        let rows = lines
            .windows(2)
            .filter(|pair| pair[0].starts_with(load_prefix))
            .map(|pair| (pair[0], pair[1]))
            .collect::<Vec<_>>();
        assert_eq!(rows.len(), undefined_angles.len(), "{copied}");
        let rendered = text_shapes(panel)
            .map(|shape| shape.galley.text())
            .filter(|line| {
                line.starts_with(load_prefix) || line.starts_with("Оценка погрешности по оборотам")
            })
            .collect::<Vec<_>>();
        for (&(load, row), &undefined) in rows.iter().zip(undefined_angles) {
            let (mass, angle) = row
                .strip_prefix("Оценка погрешности по оборотам · ±")
                .and_then(|row| row.split_once(" г · "))
                .unwrap_or_else(|| panic!("нет погрешности массы и угла: {row}"));
            assert!(mass.parse::<f64>().unwrap() > 0.0, "{row}");
            if undefined {
                assert_eq!(angle, "угол неопределён");
            } else {
                let width = angle
                    .strip_prefix('±')
                    .and_then(|angle| angle.strip_suffix('°'))
                    .unwrap_or_else(|| panic!("нет полуширины углового интервала: {row}"));
                assert!(width.parse::<f64>().unwrap() > 0.0, "{row}");
            }
            assert!(
                rendered.windows(2).any(|pair| pair == [load, row]),
                "нет строки {row:?} после {load:?} на панели: {rendered:?}"
            );
        }
        rows.into_iter().map(|(_, row)| row).collect()
    }

    #[test]
    fn copied_load_uncertainty_one_plane_matches_panel() {
        let dir = tempfile::tempdir().unwrap();
        let dir = dir.path();
        let session = write_one_plane_prediction_history(dir);
        let mut shared = Shared::new();
        shared.recordings = session
            .setup
            .runs()
            .chain(session.history.runs())
            .map(|run| load_recording(&dir.join(&run.filename), None))
            .collect();
        let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
        ui.click("Балансировка", 0);
        ui.open_session(session_rig::NAME);
        let first = ui.copy_balance_result();
        let correction =
            assert_copied_uncertainties(&first, &ui.frame(Vec::new()), "Корректирующий груз", &[false]);
        let panel = ui.scroll("Рассчитать", -750.0);
        let first_trim = assert_copied_uncertainties(&first, &panel, "Докоррекция", &[false]);

        // У третьего пуска остаток 20 LSB, а радиус разброса больше остатка.
        ui.click("Контрольный пуск 3", 0);
        let panel = ui.frame(Vec::new());
        ui.scroll("Контрольный пуск 3", 400.0);
        let third = ui.copy_balance_result();
        assert_copied_lines(&third, &["Контрольный пуск · 014.parquet · 0.300–0.560 с · ch1"]);
        let third_trim = assert_copied_uncertainties(&third, &panel, "Докоррекция", &[true]);
        assert_ne!(third_trim, first_trim);
        assert_eq!(
            assert_copied_uncertainties(&third, &ui.frame(Vec::new()), "Корректирующий груз", &[false]),
            correction
        );
    }

    #[test]
    fn copied_load_uncertainty_two_planes_matches_panel() {
        // С перестановкой у второй опоры меньше оборотов. Разброс в первой
        // плоскости достигает 0,52 г и накрывает докоррекцию 0,50 г.
        for (acquisition, second_trim_angles) in [
            (Acquisition::Together, [false, true]),
            (Acquisition::MoveSensor(Channel::Ch0), [true, true]),
        ] {
            let dir = tempfile::tempdir().unwrap();
            let dir = dir.path();
            let session = super::two_plane_rig::session_fixture(dir, acquisition);
            fs::write(dir.join(LEGACY_TWO_PLANES), serde_json::to_vec(&session).unwrap()).unwrap();
            let mut shared = Shared::new();
            shared.recordings = session
                .setup
                .references()
                .chain(session.history.runs().flat_map(RunRefs::refs))
                .map(|run| load_recording(&dir.join(&run.filename), None))
                .collect();
            let mut ui = Harness::new(dir, Arc::new(Mutex::new(shared)));
            ui.click("Балансировка", 0);
            ui.click("Две плоскости", 0);
            ui.open_legacy(LEGACY_TWO_PLANES);
            let panel = ui.scroll("Рассчитать", -200.0);
            let first = ui.copy_balance_result();
            let correction =
                assert_copied_uncertainties(&first, &panel, "Корректирующий груз", &[false, false]);
            let panel = ui.scroll(COPY_RESULT_LABEL, -750.0);
            let first_trim = assert_copied_uncertainties(&first, &panel, "Докоррекция", &[false, true]);

            ui.click("Контрольный пуск 2", 0);
            let panel = ui.scroll("Контрольный пуск 2", -200.0);
            ui.scroll("Контрольный пуск 2", 750.0);
            let second = ui.copy_balance_result();
            assert_copied_two_plane_trim(&second, [0.5, 0.5]);
            let second_trim =
                assert_copied_uncertainties(&second, &panel, "Докоррекция", &second_trim_angles);
            assert_ne!(second_trim, first_trim);
            assert_eq!(
                assert_copied_uncertainties(
                    &second,
                    &ui.frame(Vec::new()),
                    "Корректирующий груз",
                    &[false, false]
                ),
                correction
            );
        }
    }
}
