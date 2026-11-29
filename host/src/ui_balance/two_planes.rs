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
use vibro_analysis::balance::influence::InfluenceMatrix;
use vibro_receiver::balancing::{
    TwoPlaneBalance,
    TwoPlaneMeasurements,
};
use vibro_receiver::order_tracking::Channel;
use vibro_receiver::run_estimate::RunMeasurement;

use super::{
    RunChannels,
    RunRef,
    RunSlot,
    RunSource,
    TrialLoad,
    load_session,
    run_row,
    save_session,
    show_status,
    trial_fields,
};
use crate::recording::Shared;

const SESSION_FILENAME: &str = "balance-2planes-session.json";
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
    fn ui(
        &mut self,
        ui: &mut egui::Ui,
        role: &str,
        acquisition: Acquisition,
        current: Option<&RunRef>,
        source: &RunSource<'_>,
        initial: Option<&RunSlot>,
    ) -> bool {
        let initial_rpm = initial.and_then(RunSlot::rpm);
        match acquisition {
            Acquisition::Together => {
                run_row(
                    ui,
                    role,
                    &mut self.first,
                    current,
                    RunChannels::Pair,
                    source,
                    initial_rpm,
                )
            }
            Acquisition::MoveSensor(channel) => {
                let channels = RunChannels::Single(channel);
                let first = run_row(
                    ui,
                    &format!("{role} · опора 1"),
                    &mut self.first,
                    current,
                    channels,
                    source,
                    initial_rpm,
                );
                // В начальном пуске опора 1 задаёт эталон и для опоры 2.
                let reference_rpm = initial.unwrap_or(&self.first).rpm();
                let second = run_row(
                    ui,
                    &format!("{role} · опора 2"),
                    &mut self.second,
                    current,
                    channels,
                    source,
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

#[derive(Serialize, Deserialize)]
struct RunRefs {
    first:  RunRef,
    second: Option<RunRef>,
}

impl RunRefs {
    fn refs(&self) -> impl Iterator<Item = &RunRef> {
        std::iter::once(&self.first).chain(self.second.as_ref())
    }

    fn measure(
        &self,
        acquisition: Acquisition,
        dir: &Path,
        shared: &Mutex<Shared>,
    ) -> anyhow::Result<[RunMeasurement; 2]> {
        match (acquisition, &self.second) {
            (Acquisition::Together, None) => self.first.measure_pair(dir, shared),
            (Acquisition::MoveSensor(channel), Some(second)) => {
                ensure!(
                    self.first.filename != second.filename,
                    "перестановка датчика требует двух разных записей"
                );
                Ok([
                    self.first.measure(dir, shared, channel).context("Опора 1")?,
                    second.measure(dir, shared, channel).context("Опора 2")?,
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

#[derive(Serialize, Deserialize)]
struct Setup {
    acquisition: Acquisition,
    calibration: [RunRefs; 3],
    control:     Option<RunRefs>,
    trials:      [TrialLoad; 2],
}

#[derive(Serialize, Deserialize)]
struct Session {
    setup:     Setup,
    // [опора][плоскость][Re, Im], LSB при PGA 1 на грамм.
    influence: [[[f64; 2]; 2]; 2],
}

struct Report {
    balance: TwoPlaneBalance,
}

impl Setup {
    fn references(&self) -> impl Iterator<Item = &RunRef> {
        self.calibration
            .iter()
            .chain(self.control.as_ref())
            .flat_map(RunRefs::refs)
    }

    fn evaluate(
        &self,
        dir: &Path,
        shared: &Mutex<Shared>,
        saved: Option<InfluenceMatrix>,
    ) -> anyhow::Result<Report> {
        let [load1, load2] = self.trials;
        let weights = [
            load1.weight().context("Плоскость 1")?,
            load2.weight().context("Плоскость 2")?,
        ];
        let mut seen = Vec::new();
        for run in self.references() {
            ensure!(
                !seen.contains(&run),
                "окно записи {} назначено несколько раз",
                run.filename
            );
            seen.push(run);
        }

        let measure = |run: &RunRefs, label: &str| {
            run.measure(self.acquisition, dir, shared)
                .with_context(|| format!("{label} пуск"))
        };
        let [initial, trial1, trial2] = &self.calibration;
        let measurements = TwoPlaneMeasurements {
            initial: measure(initial, CALIBRATION_LABELS[0])?,
            trials:  [
                measure(trial1, CALIBRATION_LABELS[1])?,
                measure(trial2, CALIBRATION_LABELS[2])?,
            ],
            control: self
                .control
                .as_ref()
                .map(|run| measure(run, "Контрольный"))
                .transpose()?,
        };
        let balance = measurements.balance(weights, saved)?;
        Ok(Report { balance })
    }
}

#[derive(Default)]
pub(super) struct Panel {
    acquisition: Acquisition,
    calibration: [RunSlots; 3],
    control:     RunSlots,
    masses:      [String; 2],
    angles:      [String; 2],
    influence:   Option<InfluenceMatrix>,
    report:      Option<Report>,
    status:      Option<Result<String, String>>,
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
            control: self.control.control(acquisition)?,
            trials: [
                TrialLoad::parse(&self.masses[0], &self.angles[0]).context("Плоскость 1")?,
                TrialLoad::parse(&self.masses[1], &self.angles[1]).context("Плоскость 2")?,
            ],
        })
    }

    fn calculate(&mut self, dir: &Path, shared: &Mutex<Shared>) -> anyhow::Result<()> {
        self.report = None;
        let report = self.setup()?.evaluate(dir, shared, self.influence)?;
        self.influence = Some(report.balance.influence);
        self.report = Some(report);
        Ok(())
    }

    fn save(&self, dir: &Path) -> anyhow::Result<()> {
        let report = self.report.as_ref().context("Сначала рассчитайте коррекцию")?;
        let setup = self.setup()?;
        for run in setup.references() {
            run.check_file(dir)?;
        }
        save_session(
            dir,
            SESSION_FILENAME,
            &Session {
                setup,
                influence: report.balance.influence.components(),
            },
        )
    }

    fn load(&mut self, dir: &Path) -> anyhow::Result<()> {
        let Session { setup, influence } = load_session(dir, SESSION_FILENAME)?;
        let influence = InfluenceMatrix::from_components(influence)?;
        for run in setup.references() {
            run.check_file(dir)?;
        }
        self.acquisition = setup.acquisition;
        self.calibration = setup.calibration.map(RunSlots::from);
        self.control = setup.control.map(RunSlots::from).unwrap_or_default();
        self.masses = setup.trials.map(|load| load.mass_g.as_f64().to_string());
        self.angles = setup.trials.map(|load| load.angle_deg.as_f64().to_string());
        self.influence = Some(influence);
        self.report = None;
        Ok(())
    }

    pub(super) fn ui(
        &mut self,
        ui: &mut egui::Ui,
        current: Option<&RunRef>,
        dir: &Path,
        shared: &Mutex<Shared>,
    ) {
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
        let mut calibration_changed = self.acquisition != old_acquisition;
        let source = RunSource { dir, shared };
        let [initial, trials @ ..] = &mut self.calibration;
        let [initial_role, trial_roles @ ..] = CALIBRATION_LABELS;
        calibration_changed |= initial.ui(ui, initial_role, self.acquisition, current, &source, None);
        let reference = Some(&initial.first);
        for (role, slot) in trial_roles.into_iter().zip(trials) {
            calibration_changed |= slot.ui(ui, role, self.acquisition, current, &source, reference);
        }
        if self
            .control
            .ui(ui, "Контрольный", self.acquisition, current, &source, reference)
        {
            self.report = None;
            self.status = None;
        }
        ui.label("Пробный груз ставьте только в указанной плоскости. Углы — от метки против вращения. Сохраняйте радиус установки в каждой плоскости.");
        for (i, (mass, angle)) in self.masses.iter_mut().zip(&mut self.angles).enumerate() {
            calibration_changed |= trial_fields(ui, &format!("Груз в плоскости {}", i + 1), mass, angle);
        }
        if calibration_changed {
            self.influence = None;
            self.report = None;
            self.status = None;
        }

        ui.horizontal(|ui| {
            if ui.button("Рассчитать").clicked() {
                self.status = self.calculate(dir, shared).err().map(|e| Err(format!("{e:#}")));
            }
            if ui
                .add_enabled(self.report.is_some(), egui::Button::new("Сохранить JSON"))
                .clicked()
            {
                self.status = Some(
                    self.save(dir)
                        .map(|()| format!("Сеанс сохранён в {SESSION_FILENAME}"))
                        .map_err(|e| format!("Не удалось сохранить сеанс: {e:#}")),
                );
            }
            if ui.button("Открыть JSON").clicked() {
                self.status = Some(
                    self.load(dir)
                        .map(|()| format!("Сеанс загружен из {SESSION_FILENAME}"))
                        .map_err(|e| format!("Не удалось открыть сеанс: {e:#}")),
                );
            }
        });
        show_status(ui, &self.status);
        if let Some(report) = &self.report {
            report.show(ui);
        }
    }
}

impl Report {
    fn show(&self, ui: &mut egui::Ui) {
        ui.separator();
        let diag = self.balance.diagnostics;
        ui.label(format!(
            "Обусловленность матрицы κ_F = {:.2} · {}",
            diag.condition_number, diag.quality
        ));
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
        if let Some(control) = &self.balance.control {
            let [first, second] = control.residual_ratios.map(|ratio| {
                ratio.map_or_else(
                    || "начальная амплитуда ≈ 0".into(),
                    |p| format!("{:.2} % начальной", p * 100.0),
                )
            });
            ui.label(format!("Остаток · опора 1 {first} · опора 2 {second}"));
            for (i, trim) in control.trim.into_iter().enumerate() {
                ui.strong(format!("Докоррекция в плоскости {} · {trim}°", i + 1));
                ui.label(control.uncertainty[i].to_string());
            }
            ui.small("Добавьте эти грузы к установленной коррекции.");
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
    }
}
