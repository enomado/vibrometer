//! Формат сохранённых сеансов и повторный расчёт по закреплённым окнам.

use std::fs;
use std::path::Path;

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
    TrialWeight,
};
use vibro_types::{
    AngleDeg,
    MassGrams,
};

use super::{
    OnePlaneBalance,
    balance_1plane,
    balance_with_influence,
    measure_run,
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

    pub fn read<T: DeserializeOwned>(&self, dir: &Path, mode: Mode) -> anyhow::Result<T> {
        let path = dir.join(self.filename(mode));
        let json = fs::read(&path).with_context(|| format!("не удалось открыть {}", path.display()))?;
        serde_json::from_slice(&json).context("не удалось прочитать JSON сеанса")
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

#[derive(Serialize, Deserialize)]
pub struct OnePlaneSession {
    pub setup:     OnePlaneSetup,
    // [Re α, Im α] в LSB при PGA 1 на грамм.
    pub influence: [f64; 2],
    #[serde(default, skip_serializing_if = "SavedHistory::is_empty")]
    pub history:   SavedHistory<RunRef, Installed<1>>,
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

pub fn same_influence([re, im]: [f64; 2], [calc_re, calc_im]: [f64; 2]) -> bool {
    // Допуск на округление JSON и вычислений. Общий масштаб сохраняет чувствительность к фазе.
    let scale = re.abs().max(im.abs()).max(calc_re.abs()).max(calc_im.abs());
    [re, im] == [calc_re, calc_im]
        || (re / scale - calc_re / scale).hypot(im / scale - calc_im / scale) <= 1e-9
}
