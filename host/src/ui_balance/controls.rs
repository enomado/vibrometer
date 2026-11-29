use std::fmt::Write as _;

use anyhow::Context as _;
use eframe::egui;
use vibro_analysis::balance::influence::Correction;
use vibro_analysis::math::complex::VibroVector;
use vibro_receiver::balancing::ResidualPrediction;
use vibro_receiver::balancing::session::{
    ControlIndex,
    Entry,
    Installed,
    Load,
    SavedHistory,
};
use vibro_receiver::balancing::uncertainty::{
    AdjacentControlComparison,
    AmplitudeComparison,
    AmplitudeInterval,
    ResidualComparison,
    disk_phase_half_width,
};
use vibro_receiver::run_estimate::RunMeasurement;

use super::{
    LoadFields,
    trial_fields,
};

pub(super) const PREDICTION_HINT: &str = "Для прогноза укажите установленные грузы и нажмите «Рассчитать».";
pub(super) const PREFILL_PREVIEW_LABEL: &str = "Подставить рекомендованные грузы";
pub(super) const TRANSFER_PREVIEW_LABEL: &str = "Перенести в черновик";
pub(super) const TRANSFER_PREVIEW_STATUS: &str = "Грузы из прогноза перенесены в черновик.";

pub(super) struct DraftControl<T, const N: usize> {
    pub(super) result:    T,
    pub(super) installed: Option<Installed<N>>,
}

pub(super) struct History<R, L, T> {
    entries:  Vec<(Entry<R, L>, T)>,
    selected: Option<ControlIndex>,
}

enum AdjacentLineKind {
    Info,
    RpmMismatch,
    Amplitude { decrease: bool },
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

    pub(super) fn selected(&self) -> Option<(&Entry<R, L>, &T)> {
        self.selected.map(|index| {
            let (entry, result) = &self.entries[index.0];
            (entry, result)
        })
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
        saved.selected_entry()?;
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

    pub(super) fn show_amplitudes(
        &self,
        ui: &mut egui::Ui,
        initial: [RunMeasurement; N],
        measure: impl Fn(&T) -> [RunMeasurement; N],
    ) {
        if self.is_empty() {
            return;
        }

        ui.strong("История остатка 1× · LSB при PGA 1");
        egui::ScrollArea::horizontal()
            .id_salt("balance_residual_history")
            .show(ui, |ui| {
                egui::Grid::new("balance_residual_amplitudes").show(ui, |ui| {
                    if N > 1 {
                        ui.label("");
                    }
                    ui.label("Начальный пуск");
                    for index in 0..self.entries.len() {
                        let number = index + 1;
                        ui.label(if self.is_selected(index) {
                            format!("Пуск {number} · выбран")
                        } else {
                            format!("Пуск {number}")
                        });
                    }
                    ui.end_row();

                    let selection = ui.visuals().selection;
                    for (support, run) in initial.into_iter().enumerate() {
                        if N > 1 {
                            ui.label(format!("Опора {}", support + 1));
                        }
                        ui.label(format!("{:.2}", run.vector.amplitude));
                        for (index, result) in self.results().enumerate() {
                            let value = format!("{:.2}", measure(result)[support].vector.amplitude);
                            let mut value = egui::RichText::new(value);
                            if self.is_selected(index) {
                                value = value
                                    .background_color(selection.bg_fill)
                                    .color(selection.stroke.color);
                            }
                            ui.label(value);
                        }
                        ui.end_row();
                    }
                });
            });

        self.for_each_adjacent_line(measure, |text, kind| {
            match kind {
                AdjacentLineKind::Info => {
                    ui.label(text);
                }
                AdjacentLineKind::RpmMismatch => {
                    ui.colored_label(ui.visuals().warn_fg_color, text);
                }
                AdjacentLineKind::Amplitude { decrease } => show_amplitude_comparison(ui, text, decrease),
            }
        });
    }

    pub(super) fn write_adjacent_comparison(
        &self,
        text: &mut String,
        measure: impl Fn(&T) -> [RunMeasurement; N],
    ) {
        self.for_each_adjacent_line(measure, |line, _| writeln!(text, "{line}").unwrap());
    }

    fn for_each_adjacent_line(
        &self,
        measure: impl Fn(&T) -> [RunMeasurement; N],
        mut line: impl FnMut(String, AdjacentLineKind),
    ) {
        let Some(ControlIndex(current)) = self.selected else {
            return;
        };
        let Some(previous) = current.checked_sub(1) else {
            line(
                "Сравнение 1× · у первого контрольного пуска нет предыдущего".into(),
                AdjacentLineKind::Info,
            );
            return;
        };
        let previous_runs = measure(&self.entries[previous].1);
        let current_runs = measure(&self.entries[current].1);
        let pair = format!("пуск {} → {}", previous + 1, current + 1);
        for (support, (before, after)) in previous_runs.iter().zip(&current_runs).enumerate() {
            let support = if N > 1 {
                format!("опора {} · ", support + 1)
            } else {
                String::new()
            };
            let comparison = AdjacentControlComparison::between(before, after);
            if let (Some(amplitude), Some(phase)) = (comparison.amplitude(), comparison.phase()) {
                line(
                    format!("Сравнение 1× · {pair} · {support}{amplitude}"),
                    AdjacentLineKind::Amplitude {
                        decrease: amplitude.is_decrease(),
                    },
                );
                line(
                    format!("Сравнение фаз 1× · {pair} · {support}{phase}"),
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

    fn is_selected(&self, index: usize) -> bool {
        self.selected.is_some_and(|current| current.0 == index)
    }

    pub(super) fn show(
        &mut self,
        ui: &mut egui::Ui,
        mut show_run: impl FnMut(&mut egui::Ui, &R, &T),
        mut show_trim: impl FnMut(&mut egui::Ui, &T),
    ) {
        for (index, (entry, result)) in self.entries.iter().enumerate() {
            ui.separator();
            let selected = self.is_selected(index);
            if ui
                .selectable_label(selected, format!("Контрольный пуск {}", index + 1))
                .clicked()
            {
                self.selected = Some(ControlIndex(index));
                ui.ctx().request_repaint();
            }
            show_run(ui, &entry.runs, result);
            for line in installed_load_lines(&entry.installed) {
                ui.label(line);
            }
            if selected {
                show_trim(ui, result);
            }
        }
    }
}

fn installed_load_lines<const N: usize>(installed: &Installed<N>) -> impl Iterator<Item = String> {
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
                .map(|load| format!("{} г @ {}°", load.mass_g, load.angle_deg))
                .collect::<Vec<_>>()
                .join(" + ")
        };
        format!("{label} · {values}")
    })
}

pub(super) fn write_installed_loads<const N: usize>(text: &mut String, installed: Option<&Installed<N>>) {
    if let Some(installed) = installed {
        for line in installed_load_lines(installed) {
            writeln!(text, "{line}").unwrap();
        }
    } else {
        writeln!(text, "Установлено · нет сведений о грузах").unwrap();
    }
}

pub(super) struct InstalledFields<const N: usize>([Vec<LoadFields>; N]);

pub(super) fn recommended_load(correction: Correction) -> Option<Load> {
    (correction.mass_g.as_f64() > 0.0).then(|| {
        Load {
            mass_g:    correction.mass_g,
            angle_deg: correction.angle_deg(),
        }
    })
}

impl<const N: usize> Default for InstalledFields<N> {
    fn default() -> Self {
        Self(std::array::from_fn(|_| vec![LoadFields::default()]))
    }
}

impl<const N: usize> InstalledFields<N> {
    pub(super) fn fill(&mut self, installed: &Installed<N>) {
        self.0 = installed
            .each_ref()
            .map(|loads| loads.iter().map(LoadFields::from).collect());
    }

    pub(super) fn is_complete(&self) -> bool {
        self.0
            .iter()
            .flatten()
            .all(|field| !field.mass.trim().is_empty() && !field.angle.trim().is_empty())
    }

    pub(super) fn parse(&self) -> anyhow::Result<Installed<N>> {
        let mut installed = std::array::from_fn(|_| Vec::new());
        for (plane, (loads, fields)) in installed.iter_mut().zip(&self.0).enumerate() {
            for field in fields {
                let load = (|| {
                    let load = Load::parse(&field.mass, &field.angle)?;
                    load.weight()?;
                    Ok::<_, anyhow::Error>(load)
                })()
                .with_context(|| format!("Груз в плоскости {}", plane + 1))?;
                loads.push(load);
            }
        }
        Ok(installed)
    }

    pub(super) fn ui(&mut self, ui: &mut egui::Ui) -> egui::Response {
        let changed = self.show_loads(ui, "Фактически установленные грузы");
        let mut add = ui.button("Добавить контрольный пуск");
        if changed {
            add.mark_changed();
        }
        add
    }

    pub(super) fn show_loads(&mut self, ui: &mut egui::Ui, label: &str) -> bool {
        let mut changed = false;
        for (plane, fields) in self.0.iter_mut().enumerate() {
            ui.push_id(plane, |ui| {
                if N == 1 {
                    ui.label(label);
                } else {
                    ui.label(format!("{label} · плоскость {}", plane + 1));
                }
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
        changed
    }
}

fn residual_text(amplitude: f64, initial_amplitude: f64) -> String {
    let ratio = (initial_amplitude > 1e-10).then(|| amplitude / initial_amplitude);
    let ratio = ratio.map_or_else(String::new, |ratio| {
        format!(" ({:.2} % начальной)", ratio * 100.0)
    });
    format!("{amplitude:.2} LSB при PGA 1{ratio}")
}

pub(super) fn residual_vector_text(vector: VibroVector, initial_amplitude: f64) -> String {
    let amplitude = residual_text(vector.amplitude, initial_amplitude);
    if vector.amplitude > 1e-10 {
        format!("{amplitude} · фаза {:.1}°", vector.phase_deg())
    } else {
        amplitude
    }
}

fn amplitude_comparison_text(support: Option<usize>, comparison: &AmplitudeComparison) -> String {
    let support = support.map_or_else(String::new, |support| format!("опора {support} · "));
    format!("Изменение 1× · {support}{comparison}")
}

fn show_amplitude_comparison(ui: &mut egui::Ui, text: String, decrease: bool) {
    let mut label = egui::RichText::new(text);
    if !decrease {
        label = label.color(ui.visuals().warn_fg_color);
    }
    ui.label(label).on_hover_text(
        "Интервалы амплитуды пусков построены по радиусам разброса IQ отдельных оборотов. Изменение различимо, если интервалы лежат строго друг за другом.",
    );
}

pub(super) fn show_prediction_preview(
    prediction: ResidualPrediction,
    ui: &mut egui::Ui,
    support: Option<usize>,
    initial_amplitude: f64,
) {
    let support = support.map_or_else(String::new, |support| format!("опора {support} · "));
    let amplitude = prediction.vector.amplitude;
    let phase = disk_phase_half_width(amplitude, prediction.spread).map_or_else(
        || "фаза неопределённа".into(),
        |width| {
            format!(
                "фаза {:.1}° ±{:.1}°",
                prediction.vector.phase_deg(),
                width.to_degrees().as_f64()
            )
        },
    );
    let vector = residual_text(amplitude, initial_amplitude);
    ui.label(format!("Прогноз 1× · {support}{vector} · {phase}"))
        .on_hover_text(
            "Погрешность фазы по разбросу IQ. Если диск разброса достигает нуля, фаза неопределённа.",
        );
    let interval = AmplitudeInterval::around(amplitude, prediction.spread);
    ui.label(format!("Интервал амплитуды · {support}{interval} LSB при PGA 1"))
        .on_hover_text("Оценка по разбросу IQ отдельных оборотов начального и пробных пусков.");
}

struct PredictionComparisonText {
    expected:       String,
    difference:     String,
    phase:          String,
    exceeds_spread: bool,
}

impl PredictionComparisonText {
    fn new(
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
            phase:          format!(
                "Фазы остатка 1× · {support_label}прогноз → измерение · {}",
                comparison.phase,
            ),
            exceeds_spread: comparison.exceeds_spread(),
        }
    }
}

pub(super) fn write_control_residual(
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
            "{}\n{}\n{}",
            prediction.expected, prediction.difference, prediction.phase
        )
        .unwrap();
    }
    let comparison = AmplitudeComparison::between(initial, control);
    writeln!(text, "{}", amplitude_comparison_text(support, &comparison)).unwrap();
}

pub(super) fn show_residual_comparison(
    ui: &mut egui::Ui,
    support: Option<usize>,
    initial: &RunMeasurement,
    control: &RunMeasurement,
    expected: Option<ResidualPrediction>,
) {
    let initial_amplitude = initial.vector.amplitude;
    let measured = residual_vector_text(control.vector, initial_amplitude);
    let support_label = support.map_or_else(String::new, |support| format!("опора {support} · "));
    ui.label(format!("Остаток · {support_label}{measured}"));
    if let Some(expected) = expected {
        let prediction = PredictionComparisonText::new(&support_label, initial_amplitude, control, expected);
        ui.label(prediction.expected);
        let label = egui::RichText::new(prediction.difference);
        let label = if prediction.exceeds_spread {
            label.color(ui.visuals().warn_fg_color)
        } else {
            label
        };
        ui.label(label)
            .on_hover_text("Модуль разности векторов 1× и оценка её разброса по IQ отдельных оборотов.");
        ui.label(prediction.phase)
            .on_hover_text("Интервал прогноза по разбросу IQ калибровочных пусков, интервал измерения по разбросу IQ контрольного пуска.");
    }
    let comparison = AmplitudeComparison::between(initial, control);
    show_amplitude_comparison(
        ui,
        amplitude_comparison_text(support, &comparison),
        comparison.is_decrease(),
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
