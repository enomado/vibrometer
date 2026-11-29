use anyhow::{
    Context as _,
    ensure,
};
use eframe::egui;
use serde::{
    Deserialize,
    Serialize,
};
use vibro_analysis::balance::influence::TrialWeight;
use vibro_analysis::math::complex::VibroVector;
use vibro_receiver::run_estimate::RunMeasurement;

use super::{
    Load,
    RunRef,
    trial_fields,
};

#[derive(Clone, Copy, Serialize, Deserialize)]
#[serde(transparent)]
struct ControlIndex(usize);

#[derive(Clone, Serialize, Deserialize)]
struct Entry<R, L> {
    runs:      R,
    installed: L,
}

#[derive(Serialize, Deserialize)]
pub(super) struct SavedHistory<R, L> {
    entries:  Vec<Entry<R, L>>,
    selected: Option<ControlIndex>,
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
    pub(super) fn runs(&self) -> impl Iterator<Item = &R> {
        self.entries.iter().map(|entry| &entry.runs)
    }

    pub(super) fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }
}

pub(super) type Installed<const N: usize> = [Vec<Load>; N];

pub(super) fn installed_weights(loads: &[Load]) -> anyhow::Result<Vec<TrialWeight>> {
    loads.iter().map(|load| load.weight()).collect()
}

pub(super) const PREDICTION_HINT: &str = "Для прогноза укажите установленные грузы и нажмите «Рассчитать».";

pub(super) struct History<R, L, T> {
    entries:  Vec<(Entry<R, L>, T)>,
    selected: Option<ControlIndex>,
}

impl<R, L, T> Default for History<R, L, T> {
    fn default() -> Self {
        Self {
            entries:  Vec::new(),
            selected: None,
        }
    }
}

impl<R, L, T> History<R, L, T> {
    pub(super) fn runs(&self) -> impl Iterator<Item = &R> {
        self.entries.iter().map(|(entry, _)| &entry.runs)
    }

    pub(super) fn results(&self) -> impl Iterator<Item = &T> {
        self.entries.iter().map(|(_, result)| result)
    }

    pub(super) fn selected_result(&self) -> Option<&T> {
        self.selected.map(|index| &self.entries[index.0].1)
    }

    pub(super) fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    pub(super) fn snapshot(&self) -> SavedHistory<R, L>
    where
        R: Clone,
        L: Clone,
    {
        SavedHistory {
            entries:  self.entries.iter().map(|(entry, _)| entry.clone()).collect(),
            selected: self.selected,
        }
    }

    pub(super) fn push(&mut self, runs: R, installed: L, result: T) {
        self.selected = Some(ControlIndex(self.entries.len()));
        self.entries.push((Entry { runs, installed }, result));
    }
}

impl<R, T, const N: usize> History<R, Installed<N>, T> {
    pub(super) fn restore(
        saved: SavedHistory<R, Installed<N>>,
        mut evaluate: impl FnMut(&R, &Installed<N>) -> anyhow::Result<T>,
    ) -> anyhow::Result<Self> {
        ensure!(
            saved
                .selected
                .map(|idx| idx.0 < saved.entries.len())
                .unwrap_or_else(|| saved.is_empty()),
            "неверный номер выбранного контрольного пуска"
        );
        let mut entries = Vec::with_capacity(saved.entries.len());
        for (index, entry) in saved.entries.into_iter().enumerate() {
            let result = (|| {
                for load in entry.installed.iter().flatten() {
                    load.weight().context("Установленный груз")?;
                }
                evaluate(&entry.runs, &entry.installed)
            })()
            .with_context(|| format!("Контрольный пуск {}", index + 1))?;
            entries.push((entry, result));
        }
        Ok(Self {
            entries,
            selected: saved.selected,
        })
    }

    pub(super) fn show(
        &mut self,
        ui: &mut egui::Ui,
        mut show_run: impl FnMut(&mut egui::Ui, &R, &T),
        mut show_trim: impl FnMut(&mut egui::Ui, &T),
    ) {
        for (index, (entry, result)) in self.entries.iter().enumerate() {
            ui.separator();
            let selected = self.selected.is_some_and(|current| current.0 == index);
            if ui
                .selectable_label(selected, format!("Контрольный пуск {}", index + 1))
                .clicked()
            {
                self.selected = Some(ControlIndex(index));
                ui.ctx().request_repaint();
            }
            show_run(ui, &entry.runs, result);
            for (plane, loads) in entry.installed.iter().enumerate() {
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
                        .map(|load| format!("{} г @ {}°", load.mass_g, load.angle_deg))
                        .collect::<Vec<_>>()
                        .join(" + ")
                };
                ui.label(format!("{label} · {values}"));
            }
            if selected {
                show_trim(ui, result);
            }
        }
    }
}

#[derive(Default)]
struct LoadFields {
    mass:  String,
    angle: String,
}

pub(super) struct InstalledFields<const N: usize>([Vec<LoadFields>; N]);

impl<const N: usize> Default for InstalledFields<N> {
    fn default() -> Self {
        Self(std::array::from_fn(|_| vec![LoadFields::default()]))
    }
}

impl<const N: usize> InstalledFields<N> {
    pub(super) fn parse(&self) -> anyhow::Result<Installed<N>> {
        let mut installed = std::array::from_fn(|_| Vec::new());
        for (plane, (loads, fields)) in installed.iter_mut().zip(&self.0).enumerate() {
            for field in fields {
                let load = (|| {
                    let load = Load::parse(&field.mass, &field.angle)?;
                    load.weight()?;
                    Ok::<_, anyhow::Error>(load)
                })()
                .with_context(|| format!("Установленный груз в плоскости {}", plane + 1))?;
                loads.push(load);
            }
        }
        Ok(installed)
    }

    pub(super) fn ui(&mut self, ui: &mut egui::Ui) -> egui::Response {
        let mut changed = false;
        for (plane, fields) in self.0.iter_mut().enumerate() {
            ui.push_id(plane, |ui| {
                let label = if N == 1 {
                    "Фактически установленные грузы".into()
                } else {
                    format!("Фактически установленные грузы · плоскость {}", plane + 1)
                };
                ui.label(label);
                if fields.is_empty() {
                    ui.label("Без груза");
                }
                let mut remove = None;
                for (index, field) in fields.iter_mut().enumerate() {
                    ui.push_id(index, |ui| {
                        ui.horizontal_wrapped(|ui| {
                            changed |= trial_fields(ui, "Груз", &mut field.mass, &mut field.angle);
                            if ui.small_button("Убрать груз").clicked() {
                                remove = Some(index);
                            }
                        });
                    });
                }
                if let Some(index) = remove {
                    fields.remove(index);
                    changed = true;
                }
                if ui.small_button("Ещё груз").clicked() {
                    fields.push(LoadFields::default());
                    changed = true;
                }
            });
        }
        let mut add = ui.button("Добавить контрольный пуск");
        if changed {
            add.mark_changed();
        }
        add
    }
}

pub(super) fn check_distinct<'a>(runs: impl IntoIterator<Item = &'a RunRef>) -> anyhow::Result<()> {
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

fn residual_text(amplitude: f64, ratio: Option<f64>) -> String {
    let ratio = ratio.map_or_else(String::new, |ratio| {
        format!(" ({:.2} % начальной)", ratio * 100.0)
    });
    format!("{amplitude:.2} LSB при PGA 1{ratio}")
}

#[derive(Clone, Copy)]
pub(super) struct ResidualPrediction {
    pub vector: VibroVector,
    pub spread: f64,
}

pub(super) fn show_residual_comparison(
    ui: &mut egui::Ui,
    support: Option<usize>,
    initial: &RunMeasurement,
    control: &RunMeasurement,
    expected: Option<ResidualPrediction>,
) {
    let initial_amplitude = initial.vector.amplitude;
    let measured = control.vector;
    let text = |amplitude| {
        let ratio = (initial_amplitude > 1e-10).then(|| amplitude / initial_amplitude);
        residual_text(amplitude, ratio)
    };
    let vector_text = |vector: VibroVector| {
        let value = text(vector.amplitude);
        if vector.amplitude > 1e-10 {
            format!("{value} · фаза {:.1}°", vector.phase_deg())
        } else {
            value
        }
    };
    let support = support.map_or_else(String::new, |support| format!("опора {support} · "));
    ui.label(format!("Остаток · {support}{}", vector_text(measured)));
    if let Some(expected) = expected {
        ui.label(format!(
            "Ожидаемый 1× · {support}{}",
            vector_text(expected.vector)
        ));
        let difference = (measured - expected.vector).amplitude;
        let spread = expected.spread;
        let exceeds = difference > spread;
        let verdict = if exceeds {
            "выше разброса"
        } else {
            "в пределах разброса"
        };
        let mut comparison = egui::RichText::new(format!(
            "Расхождение 1× · {support}{} · разброс по оборотам {spread:.2} LSB при PGA 1 · {verdict}",
            text(difference)
        ));
        if exceeds {
            comparison = comparison.color(ui.visuals().warn_fg_color);
        }
        ui.label(comparison)
            .on_hover_text("Модуль разности векторов 1× и оценка её разброса по IQ отдельных оборотов.");
    }
    show_amplitude_comparison(ui, &support, initial, control);
}

fn show_amplitude_comparison(
    ui: &mut egui::Ui,
    support: &str,
    initial: &RunMeasurement,
    control: &RunMeasurement,
) {
    // Модули точек диска вокруг среднего IQ лежат в интервале A ± радиус,
    // с нижней границей в нуле, если диск накрывает начало координат.
    let interval = |run: &RunMeasurement| {
        let amplitude = run.vector.amplitude;
        ((amplitude - run.iq_std).max(0.0), amplitude + run.iq_std)
    };
    let (initial_lo, initial_hi) = interval(initial);
    let (control_lo, control_hi) = interval(control);
    let decreased = control_hi < initial_lo;
    let verdict = if decreased {
        "снижение различимо"
    } else if initial_hi < control_lo {
        "рост различим"
    } else {
        "интервалы перекрываются"
    };
    let mut label = egui::RichText::new(format!(
        "Изменение 1× · {support}{verdict} · {initial_lo:.2}–{initial_hi:.2} → {control_lo:.2}–{control_hi:.2} LSB при PGA 1"
    ));
    if !decreased {
        label = label.color(ui.visuals().warn_fg_color);
    }
    ui.label(label).on_hover_text(
        "Интервалы амплитуды начального и контрольного пусков построены по радиусам разброса IQ отдельных оборотов. Изменение различимо, если интервалы лежат строго друг за другом.",
    );
}

pub(super) fn new_session(ui: &mut egui::Ui) -> bool {
    ui.menu_button("Новый сеанс", |ui| {
        ui.label("Несохранённые изменения будут сброшены.");
        let start = ui.button("Начать новый сеанс").clicked();
        if start {
            ui.close();
        }
        start
    })
    .inner
    .unwrap_or(false)
}
