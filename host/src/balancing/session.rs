//! Формат сохранённых сеансов и повторный расчёт по закреплённым окнам.

use std::fs;
use std::io::Write as _;
use std::num::NonZeroU32;
use std::path::{
    Path,
    PathBuf,
};

use anyhow::{
    Context as _,
    ensure,
};
use serde::de::DeserializeOwned;
use serde::{
    Deserialize,
    Serialize,
};
use vibro_analysis::balance::influence::{
    InfluenceCoefficient,
    InfluenceMatrix,
    TrialWeight,
};
use vibro_types::{
    AngleDeg,
    MassGrams,
};

use super::{
    OnePlaneBalance,
    TwoPlaneBalance,
    TwoPlaneMeasurements,
    balance_1plane,
    balance_with_influence,
    measure_run,
    measure_run_pair,
    whole_recording,
};
use crate::order_tracking::Channel;
use crate::recording_file::{
    Recording,
    Selection,
    try_load_recording,
};
use crate::run_estimate::{
    RunError,
    RunMeasurement,
};

#[derive(Clone, Copy)]
pub enum Mode {
    OnePlane,
    TwoPlanes,
}

impl Mode {
    pub fn stem(self) -> &'static str {
        match self {
            Self::OnePlane => "balance-session",
            Self::TwoPlanes => "balance-2planes-session",
        }
    }
}

#[derive(Clone, PartialEq, Eq, PartialOrd, Ord)]
pub struct SessionName(String);

impl SessionName {
    pub fn parse(name: &str) -> anyhow::Result<Self> {
        ensure!(!name.is_empty(), "Введите имя сеанса");
        ensure!(name.len() <= 180, "Имя сеанса слишком длинное");
        ensure!(
            name == name.trim()
                && !name
                    .chars()
                    .any(|ch| ch.is_control() || r#"\/:*?"<>|"#.contains(ch)),
            "Имя сеанса содержит недопустимый символ"
        );
        Ok(Self(name.into()))
    }

    pub fn as_str(&self) -> &str {
        &self.0
    }
}

#[derive(Clone, PartialEq, Eq, PartialOrd, Ord)]
pub enum SessionFile {
    Named(SessionName),
    Legacy,
}

impl SessionFile {
    pub fn filename(&self, mode: Mode) -> String {
        let stem = mode.stem();
        match self {
            Self::Named(name) => format!("{stem}--{}.json", name.as_str()),
            Self::Legacy => format!("{stem}.json"),
        }
    }

    pub fn label(&self, mode: Mode) -> String {
        match self {
            Self::Named(name) => name.as_str().into(),
            Self::Legacy => format!("Прежний JSON ({})", self.filename(mode)),
        }
    }

    pub fn calibration_source(&self, mode: Mode) -> String {
        format!("Источник калибровки · {}", self.label(mode))
    }

    pub fn read<T: DeserializeOwned>(&self, dir: &Path, mode: Mode) -> anyhow::Result<T> {
        let path = dir.join(self.filename(mode));
        let json = fs::read(&path).with_context(|| format!("не удалось открыть {}", path.display()))?;
        serde_json::from_slice(&json).context("не удалось прочитать JSON сеанса")
    }

    pub fn write_operator_report(&self, dir: &Path, mode: Mode, text: &str) -> anyhow::Result<PathBuf> {
        let json = dir.join(self.filename(mode));
        let metadata = fs::metadata(&json).with_context(|| format!("сеанс {} недоступен", json.display()))?;
        ensure!(metadata.is_file(), "{} не является файлом сеанса", json.display());
        let path = json.with_extension("txt");
        let mut temp = tempfile::NamedTempFile::new_in(dir)?;
        temp.write_all(text.as_bytes())?;
        temp.as_file().sync_all()?;
        temp.persist(&path)
            .with_context(|| format!("не удалось заменить {}", path.display()))?;
        Ok(path)
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RunRef {
    pub filename: String,
    // Снимок выделения в момент назначения. Правка выделения в Parquet не меняет сеанс.
    pub window:   Selection,
}

impl RunRef {
    pub fn capture(rec: &Recording, selection: Option<&Selection>) -> Option<Self> {
        if rec.samples.is_empty() || rec.filename.is_empty() {
            return None;
        }
        Some(Self {
            filename: rec.filename.clone(),
            window:   selection.cloned().unwrap_or_else(|| whole_recording(rec)),
        })
    }

    pub fn check_file(&self, dir: &Path) -> anyhow::Result<()> {
        let filename = Path::new(&self.filename);
        ensure!(
            filename
                .file_name()
                .is_some_and(|name| name == self.filename.as_str())
                && filename.extension().is_some_and(|ext| ext == "parquet"),
            "недопустимое имя записи {:?}",
            self.filename
        );
        let path = dir.join(filename);
        let meta = fs::metadata(&path).with_context(|| format!("запись {} недоступна", path.display()))?;
        ensure!(meta.is_file(), "{} не является файлом записи", path.display());
        ensure!(
            self.window.t_from.is_finite()
                && self.window.t_to.is_finite()
                && self.window.t_from <= self.window.t_to,
            "недопустимое окно записи {}",
            self.filename
        );
        Ok(())
    }

    pub fn measure_parquet(&self, dir: &Path, channel: Channel) -> anyhow::Result<RunMeasurement> {
        let rec = self.recording_parquet(dir)?;
        self.measurement_context(measure_run(&rec, &self.window, channel))
    }

    pub fn recording_parquet(&self, dir: &Path) -> anyhow::Result<Recording> {
        self.check_file(dir)?;
        Ok(try_load_recording(&dir.join(&self.filename), None)?)
    }

    pub fn measurement_context<T>(&self, result: Result<T, RunError>) -> anyhow::Result<T> {
        let refused = matches!(&result, Err(RunError::Capture { .. }));
        result.with_context(|| {
            if refused {
                format!(
                    "запись {} (после смены выделения назначьте пуск заново)",
                    self.filename
                )
            } else {
                format!("запись {}", self.filename)
            }
        })
    }

    pub fn label(&self) -> String {
        format!(
            "{} · {:.3}–{:.3} с",
            self.filename, self.window.t_from, self.window.t_to
        )
    }

    pub fn source_label(&self, channel: Channel) -> String {
        let channel = match channel {
            Channel::Ch0 => "ch0",
            Channel::Ch1 => "ch1",
        };
        format!("{} · {channel}", self.label())
    }

    fn overlap(&self, other: &Self) -> Option<Selection> {
        if self.filename != other.filename {
            return None;
        }
        let t_from = self.window.t_from.max(other.window.t_from);
        let t_to = self.window.t_to.min(other.window.t_to);
        // Общая граница допустима. Для предупреждения нужен интервал положительной длины.
        (t_from < t_to).then_some(Selection { t_from, t_to })
    }
}

pub fn overlapping_run_windows<'a>(
    runs: impl IntoIterator<Item = (&'a str, &'a RunRef, Channel)>,
) -> Vec<String> {
    let mut warnings = Vec::new();
    let mut seen: Vec<(&str, &RunRef, Channel)> = Vec::new();
    for (role, run, channel) in runs {
        for &(previous_role, previous, previous_channel) in &seen {
            if channel == previous_channel
                && let Some(overlap) = run.overlap(previous)
            {
                warnings.push(format!(
                    "Пересечение окон пусков · {previous_role} ({}) и {role} ({}) · общий интервал {:.6}–{:.6} с",
                    previous.source_label(channel),
                    run.source_label(channel),
                    overlap.t_from,
                    overlap.t_to,
                ));
            }
        }
        seen.push((role, run, channel));
    }
    warnings
}

pub fn check_distinct<'a>(runs: impl IntoIterator<Item = &'a RunRef>) -> anyhow::Result<()> {
    let mut seen = Vec::new();
    for run in runs {
        ensure!(
            !seen.contains(&run),
            "окно записи {} назначено несколько раз",
            run.filename
        );
        seen.push(run);
    }
    Ok(())
}

#[derive(Clone, Copy, Serialize, Deserialize)]
pub struct Load {
    pub mass_g:    MassGrams,
    pub angle_deg: AngleDeg,
}

impl std::fmt::Display for Load {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{} г @ {}°", self.mass_g, self.angle_deg)
    }
}

impl Load {
    pub fn parse(mass: &str, angle: &str) -> anyhow::Result<Self> {
        let mass = mass
            .trim()
            .replace(',', ".")
            .parse()
            .context("Введите массу груза в граммах")?;
        let angle = angle
            .trim()
            .replace(',', ".")
            .parse()
            .context("Введите угол груза в градусах")?;
        Ok(Self {
            mass_g:    MassGrams::new(mass),
            angle_deg: AngleDeg::new(angle),
        })
    }

    pub fn weight(self) -> anyhow::Result<TrialWeight> {
        let mass = self.mass_g.as_f64();
        ensure!(
            mass.is_finite() && mass > 0.0,
            "масса груза должна быть конечной и больше нуля"
        );
        ensure!(
            self.angle_deg.as_f64().is_finite(),
            "угол груза должен быть конечным"
        );
        Ok(TrialWeight::new(self.mass_g, self.angle_deg.to_radians()))
    }
}

pub type Installed<const N: usize> = [Vec<Load>; N];

pub fn installed_weights(loads: &[Load]) -> anyhow::Result<Vec<TrialWeight>> {
    loads.iter().map(|load| load.weight()).collect()
}

#[derive(Clone, Copy, Serialize, Deserialize)]
#[serde(transparent)]
pub struct ControlIndex(pub usize);

#[derive(Clone, Serialize, Deserialize)]
pub struct Entry<R, L> {
    pub runs:      R,
    pub installed: L,
}

#[derive(Serialize, Deserialize)]
pub struct SavedHistory<R, L> {
    pub entries:  Vec<Entry<R, L>>,
    pub selected: Option<ControlIndex>,
}

impl<R, L> Default for SavedHistory<R, L> {
    fn default() -> Self {
        Self {
            entries:  Vec::new(),
            selected: None,
        }
    }
}

impl<R, L> SavedHistory<R, L> {
    pub fn indexed_entries(&self) -> impl Iterator<Item = (ControlIndex, &Entry<R, L>)> {
        self.entries
            .iter()
            .enumerate()
            .map(|(index, entry)| (ControlIndex(index), entry))
    }

    pub fn runs(&self) -> impl Iterator<Item = &R> {
        self.entries.iter().map(|entry| &entry.runs)
    }

    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    pub fn selected_entry(&self) -> anyhow::Result<Option<(ControlIndex, &Entry<R, L>)>> {
        match self.selected {
            Some(idx) => {
                self.entries
                    .get(idx.0)
                    .map(|entry| Some((idx, entry)))
                    .context("неверный номер выбранного контрольного пуска")
            }
            None if self.is_empty() => Ok(None),
            None => anyhow::bail!("неверный номер выбранного контрольного пуска"),
        }
    }
}

#[derive(Clone, Serialize, Deserialize)]
pub struct OnePlaneSetup {
    pub initial:    RunRef,
    pub with_trial: RunRef,
    pub control:    Option<RunRef>,
    pub channel:    Channel,
    pub trial:      Load,
}

/// Настройки подстановки для одной плоскости. Поля ввода хранятся текстом,
/// чтобы восстановить их и при выключенной привязке или незавершённом вводе.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct MountingSetup {
    pub positions_enabled: bool,
    pub position_count:    String,
    pub first_angle_deg:   String,
    pub mass_step_enabled: bool,
    pub mass_step_g:       String,
}

impl MountingSetup {
    pub fn place(&self, mut load: Load) -> anyhow::Result<Option<Load>> {
        if self.positions_enabled {
            load.angle_deg = self.nearest_position(load.angle_deg)?;
        }
        if self.mass_step_enabled {
            load.mass_g = self.nearest_mass(load.mass_g)?;
        }
        Ok((load.mass_g.as_f64() > 0.0).then_some(load))
    }

    fn nearest_position(&self, angle: AngleDeg) -> anyhow::Result<AngleDeg> {
        let count: NonZeroU32 = self
            .position_count
            .trim()
            .parse()
            .context("Введите целое число позиций больше нуля")?;
        let first: f64 = self
            .first_angle_deg
            .trim()
            .replace(',', ".")
            .parse()
            .context("Введите угол первой позиции в градусах")?;
        ensure!(first.is_finite(), "Угол первой позиции должен быть конечным");

        let first = first.rem_euclid(360.0);
        let count = f64::from(count.get());
        let step = 360.0 / count;
        // За последней позицией снова идёт первая. При равном расстоянии берём следующую по углу.
        let from_first = (angle.as_f64() - first).rem_euclid(360.0);
        let position = (from_first / step).round() % count;
        Ok(AngleDeg::new((first + position * step).rem_euclid(360.0)))
    }

    fn nearest_mass(&self, mass: MassGrams) -> anyhow::Result<MassGrams> {
        let message = "Введите конечный шаг массы больше нуля";
        let step: f64 = self
            .mass_step_g
            .trim()
            .replace(',', ".")
            .parse()
            .context(message)?;
        ensure!(step.is_finite() && step > 0.0, "{message}");

        let mass = mass.as_f64();
        // Сравниваем расстояния до соседних кратных без деления на малый шаг.
        let below = mass % step;
        let above = step - below;
        let snapped = if below < above { mass - below } else { mass + above };
        ensure!(snapped.is_finite(), "Кратная масса груза должна быть конечной");
        Ok(MassGrams::new(snapped))
    }
}

#[derive(Serialize, Deserialize)]
pub struct OnePlaneSession {
    pub setup:     OnePlaneSetup,
    // [Re α, Im α] в LSB при PGA 1 на грамм.
    pub influence: [f64; 2],
    #[serde(default, skip_serializing_if = "SavedHistory::is_empty")]
    pub history:   SavedHistory<RunRef, Installed<1>>,
    #[serde(default)]
    pub mounting:  MountingSetup,
}

pub struct OnePlaneCalibration {
    pub initial:    RunMeasurement,
    pub with_trial: RunMeasurement,
    pub trial:      TrialWeight,
    pub balance:    OnePlaneBalance,
}

impl OnePlaneSetup {
    pub fn runs(&self) -> impl Iterator<Item = &RunRef> {
        [&self.initial, &self.with_trial]
            .into_iter()
            .chain(self.control.as_ref())
    }

    pub fn calibrate(
        &self,
        saved: Option<InfluenceCoefficient>,
        mut measure: impl FnMut(&RunRef) -> anyhow::Result<RunMeasurement>,
    ) -> anyhow::Result<OnePlaneCalibration> {
        let trial = self.trial.weight()?;
        let initial = measure(&self.initial).context("Начальный пуск")?;
        let with_trial = measure(&self.with_trial).context("Пробный пуск")?;
        let balance = match saved {
            Some(influence) => {
                let recalculated = InfluenceCoefficient::from_trial(initial.vector, with_trial.vector, trial)
                    .context("Не удалось пересчитать сохранённый коэффициент влияния")?;
                ensure!(
                    same_influence(influence.components(), recalculated.components()),
                    "Сохранённый коэффициент влияния расходится с расчётом по закреплённым окнам ({}; {})",
                    self.initial.label(),
                    self.with_trial.label(),
                );
                balance_with_influence(&initial, &with_trial, trial, influence)?
            }
            None => balance_1plane(&initial, &with_trial, trial)?,
        };
        Ok(OnePlaneCalibration {
            initial,
            with_trial,
            trial,
            balance,
        })
    }
}

fn same_influence([re, im]: [f64; 2], [calc_re, calc_im]: [f64; 2]) -> bool {
    // Допуск на округление JSON и вычислений. Общий масштаб сохраняет чувствительность к фазе.
    let scale = re.abs().max(im.abs()).max(calc_re.abs()).max(calc_im.abs());
    [re, im] == [calc_re, calc_im]
        || (re / scale - calc_re / scale).hypot(im / scale - calc_im / scale) <= 1e-9
}

#[derive(Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Acquisition {
    #[default]
    Together,
    MoveSensor(Channel),
}

#[derive(Clone, Serialize, Deserialize)]
pub struct RunRefs {
    pub first:  RunRef,
    pub second: Option<RunRef>,
}

impl RunRefs {
    pub fn refs(&self) -> impl Iterator<Item = &RunRef> {
        std::iter::once(&self.first).chain(self.second.as_ref())
    }

    /// Источники по опорам после проверки состава пуска в `measure`.
    pub fn sources(&self, acquisition: Acquisition) -> [(&RunRef, Channel); 2] {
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

    pub fn assignments<'a>(
        &'a self,
        role: &'a str,
        acquisition: Acquisition,
    ) -> [(&'a str, &'a RunRef, Channel); 2] {
        self.sources(acquisition).map(|(run, channel)| (role, run, channel))
    }

    pub fn measure(
        &self,
        acquisition: Acquisition,
        recording: impl Fn(&RunRef) -> anyhow::Result<Recording>,
    ) -> anyhow::Result<[RunMeasurement; 2]> {
        match (acquisition, &self.second) {
            (Acquisition::Together, None) => {
                let rec = recording(&self.first).context("Опоры 1 и 2")?;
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

#[derive(Clone, Serialize, Deserialize)]
pub struct TwoPlaneSetup {
    pub acquisition: Acquisition,
    pub calibration: [RunRefs; 3],
    pub control:     Option<RunRefs>,
    pub trials:      [Load; 2],
}

#[derive(Serialize, Deserialize)]
pub struct TwoPlaneSession {
    pub setup:     TwoPlaneSetup,
    // [опора][плоскость][Re, Im], LSB при PGA 1 на грамм.
    pub influence: [[[f64; 2]; 2]; 2],
    #[serde(default, skip_serializing_if = "SavedHistory::is_empty")]
    pub history:   SavedHistory<RunRefs, Installed<2>>,
    #[serde(default)]
    pub mounting:  [MountingSetup; 2],
}

pub struct TwoPlaneCalibration {
    pub measurements: TwoPlaneMeasurements,
    pub weights:      [TrialWeight; 2],
    pub balance:      TwoPlaneBalance,
}

impl TwoPlaneSetup {
    pub fn references(&self) -> impl Iterator<Item = &RunRef> {
        self.calibration
            .iter()
            .chain(self.control.as_ref())
            .flat_map(RunRefs::refs)
    }

    pub fn calibrate(
        &self,
        saved: Option<InfluenceMatrix>,
        recording: impl Fn(&RunRef) -> anyhow::Result<Recording>,
    ) -> anyhow::Result<TwoPlaneCalibration> {
        let [load1, load2] = self.trials;
        let weights = [
            load1.weight().context("Плоскость 1")?,
            load2.weight().context("Плоскость 2")?,
        ];
        let measure = |run: &RunRefs, label| run.measure(self.acquisition, &recording).context(label);
        let [initial, trial1, trial2] = &self.calibration;
        let measurements = TwoPlaneMeasurements {
            initial: measure(initial, "Начальный пуск")?,
            trials:  [
                measure(trial1, "Пробный пуск 1")?,
                measure(trial2, "Пробный пуск 2")?,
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
        Ok(TwoPlaneCalibration {
            balance: measurements.balance(weights, saved)?,
            measurements,
            weights,
        })
    }
}
