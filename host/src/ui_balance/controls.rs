use std::num::NonZeroU32;

use anyhow::Context as _;
use eframe::egui;
use vibro_analysis::balance::influence::Correction;
use vibro_receiver::balancing::ResidualPrediction;
use vibro_receiver::balancing::report::{
    AdjacentLineKind,
    ControlIq,
    ControlRunIq,
    PredictionComparisonText,
    ReportControl,
    amplitude_comparison_text,
    for_each_adjacent_line,
    installed_load_lines,
    residual_text,
    residual_vector_text,
    write_adjacent_comparison,
    write_control_history,
};
use vibro_receiver::balancing::session::{
    ControlIndex,
    Entry,
    Installed,
    Load,
    RunRef,
    SavedHistory,
};
use vibro_receiver::balancing::uncertainty::{
    AmplitudeComparison,
    AmplitudeInterval,
    disk_phase_half_width,
};
use vibro_receiver::order_tracking::Channel;
use vibro_receiver::run_estimate::RunMeasurement;
use vibro_types::{
    AngleDeg,
    MassGrams,
};

use super::{
    LoadFields,
    trial_fields,
};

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

    pub(super) fn previous_result(&self) -> Option<&T> {
        let previous = self.selected?.0.checked_sub(1)?;
        Some(&self.entries[previous].1)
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

impl<R, T: ControlRunIq<N>, const N: usize> History<R, Installed<N>, T> {
    pub(super) fn report_control<'a>(
        &'a self,
        draft: Option<(&'a R, &'a DraftControl<T, N>)>,
    ) -> Option<ReportControl<'a, R, T, N>> {
        self.selected()
            .map(|(entry, result)| {
                ReportControl {
                    runs: &entry.runs,
                    installed: Some(&entry.installed),
                    result,
                }
            })
            .or_else(|| {
                draft.map(|(runs, draft)| {
                    ReportControl {
                        runs,
                        installed: draft.installed.as_ref(),
                        result: &draft.result,
                    }
                })
            })
    }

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

    pub(super) fn show_amplitudes(&self, ui: &mut egui::Ui, initial: [RunMeasurement; N]) {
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
                            let value = format!("{:.2}", result.iq().measured[support].vector.amplitude);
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

        let Some((index, previous, current)) = self.adjacent_runs() else {
            return;
        };
        for_each_adjacent_line(index, previous, current, |text, kind| {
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

    pub(super) fn write_report(
        &self,
        text: &mut String,
        initial: [RunMeasurement; N],
        sources: impl Fn(&R) -> [(&RunRef, Channel); N],
    ) {
        if let Some((index, previous, current)) = self.adjacent_runs() {
            write_adjacent_comparison(text, index, previous, current);
            let entries = self
                .entries
                .iter()
                .map(|(entry, result)| (entry, result.iq().measured));
            write_control_history(text, index, entries, sources, initial);
        }
    }

    fn adjacent_runs(&self) -> Option<(ControlIndex, Option<ControlIq<N>>, ControlIq<N>)> {
        let index = self.selected?;
        let previous = self.previous_result().map(ControlRunIq::iq);
        Some((index, previous, self.entries[index.0].1.iq()))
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

pub(super) struct InstalledFields<const N: usize>([Vec<LoadFields>; N]);

pub(super) fn recommended_load(correction: Correction) -> Option<Load> {
    (correction.mass_g.as_f64() > 0.0).then(|| {
        Load {
            mass_g:    correction.mass_g,
            angle_deg: correction.angle_deg(),
        }
    })
}

#[derive(Default)]
pub(super) struct MountingPositions {
    enabled: bool,
    count:   String,
    first:   String,
}

impl MountingPositions {
    pub(super) fn show(&mut self, ui: &mut egui::Ui, label: &str) {
        ui.checkbox(&mut self.enabled, label);
        if self.enabled {
            ui.horizontal_wrapped(|ui| {
                ui.label("Число позиций");
                ui.add(
                    egui::TextEdit::singleline(&mut self.count)
                        .desired_width(65.0)
                        .hint_text("Число"),
                );
                ui.label("Угол первой от метки");
                ui.add(
                    egui::TextEdit::singleline(&mut self.first)
                        .desired_width(65.0)
                        .hint_text("Первый угол"),
                );
                ui.label("°");
            });
        }
    }

    pub(super) fn place(&self, mut load: Load) -> anyhow::Result<Load> {
        if !self.enabled {
            return Ok(load);
        }
        let count: NonZeroU32 = self
            .count
            .trim()
            .parse()
            .context("Введите целое число позиций больше нуля")?;
        let first: f64 = self
            .first
            .trim()
            .replace(',', ".")
            .parse()
            .context("Введите угол первой позиции в градусах")?;
        anyhow::ensure!(first.is_finite(), "Угол первой позиции должен быть конечным");

        let first = first.rem_euclid(360.0);
        let count = f64::from(count.get());
        let step = 360.0 / count;
        // За последней позицией снова идёт первая. При равном расстоянии берём следующую по углу.
        let from_first = (load.angle_deg.as_f64() - first).rem_euclid(360.0);
        let position = (from_first / step).round() % count;
        load.angle_deg = AngleDeg::new((first + position * step).rem_euclid(360.0));
        Ok(load)
    }
}

#[derive(Default)]
pub(super) struct MassStep {
    enabled: bool,
    grams:   String,
}

impl MassStep {
    pub(super) fn show(&mut self, ui: &mut egui::Ui, label: &str) {
        ui.horizontal_wrapped(|ui| {
            ui.checkbox(&mut self.enabled, label);
            if self.enabled {
                ui.add(
                    egui::TextEdit::singleline(&mut self.grams)
                        .desired_width(65.0)
                        .hint_text("Шаг массы"),
                );
                ui.label("г");
            }
        });
    }

    pub(super) fn snap(&self, mut load: Load) -> anyhow::Result<Option<Load>> {
        if !self.enabled {
            return Ok(Some(load));
        }
        let message = "Введите конечный шаг массы больше нуля";
        let step: f64 = self.grams.trim().replace(',', ".").parse().context(message)?;
        anyhow::ensure!(step.is_finite() && step > 0.0, "{message}");

        let mass = load.mass_g.as_f64();
        // Сравниваем расстояния до соседних кратных без деления на малый шаг.
        let below = mass % step;
        let above = step - below;
        let snapped = if below < above { mass - below } else { mass + above };
        anyhow::ensure!(snapped.is_finite(), "Кратная масса груза должна быть конечной");
        load.mass_g = MassGrams::new(snapped);
        Ok((snapped > 0.0).then_some(load))
    }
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

pub(super) fn show_predicted_relative_reduction(
    ui: &mut egui::Ui,
    support: Option<usize>,
    initial: &RunMeasurement,
    prediction: ResidualPrediction,
) {
    let support = support.map_or_else(String::new, |support| format!("опора {support} · "));
    let comparison = AmplitudeComparison::against_prediction(initial, prediction);
    let range = comparison.relative_reduction_range();
    ui.label(format!("Ожидаемое относительное снижение 1× · {support}{range}"))
        .on_hover_text(
            "Границы рассчитаны по крайним амплитудам начального пуска и прогноза. Отрицательное снижение соответствует росту.",
        );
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
        ui.label(prediction.spread_sources);
        ui.label(prediction.phase)
            .on_hover_text("Интервал прогноза по разбросу IQ калибровочных пусков, интервал измерения по разбросу IQ контрольного пуска.");
    }
    let comparison = AmplitudeComparison::between(initial, control);
    show_amplitude_comparison(
        ui,
        amplitude_comparison_text(support, &comparison),
        comparison.is_decrease(),
    );
    ui.label(comparison.relative_reduction_label(&support_label))
        .on_hover_text(
            "Границы рассчитаны по крайним амплитудам начального и контрольного пусков. Отрицательное снижение соответствует росту.",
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
