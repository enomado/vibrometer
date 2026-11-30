mod capture_plot;
mod format;
mod recording;
mod sound;
mod strip;
mod tcp;
mod ui_balance;
mod ui_polar;

use std::path::PathBuf;
use std::sync::{
    Arc,
    Mutex,
};

use clap::Parser;
use eframe::egui;
use vibro_analysis::signal::pll::{
    PllParams,
    PllPoint,
    aligned_kp_times,
    run_pll,
};
use vibro_analysis::signal::spline::{
    smoothing_spline,
    spline_to_pll,
};
use vibro_protocol::{
    CapturePhase,
    Command,
    Sample,
};
use vibro_receiver::balancing::uncertainty::RunIqIntervals;
use vibro_receiver::capture_summary::CaptureSummary;
use vibro_receiver::order_tracking::{
    Channel,
    OrderPoint,
    order_track,
    smooth_order_points,
};
use vibro_receiver::recording_file::{
    RecordingCapture,
    SYSTIMER_HZ,
    Selection,
    keyphasor_ticks,
};
use vibro_receiver::run_estimate::capture::capture_fault_label;
use vibro_receiver::run_estimate::{
    RunError,
    RunLimits,
    RunMeasurement,
    RunRevolution,
    SteadyWindow,
    SteadyWindowSearch,
    find_steady_windows_with_diagnostics,
    measure_recording_with_revolutions,
};
use vibro_types::SampleRateHz;

use crate::capture_plot::{
    CapturePlot,
    PlotSpan,
};
use crate::recording::{
    ConnStatus,
    RecordMode,
    Shared,
    finish_recording,
    flush_stopped_recordings,
    load_all_recordings,
};
use crate::strip::{
    LaneData,
    StripChart,
    show_strip_chart,
};
use crate::tcp::tcp_listener_thread;

// ---------------------------------------------------------------------------
// ADC options
// ---------------------------------------------------------------------------

const PGA_OPTIONS: &[u8] = &[1, 2, 4, 8, 16, 32, 64];

const DATA_RATE_OPTIONS: &[SampleRateHz] = &[
    SampleRateHz(30000),
    SampleRateHz(15000),
    SampleRateHz(7500),
    SampleRateHz(3750),
    SampleRateHz(2000),
    SampleRateHz(1000),
    SampleRateHz(500),
    SampleRateHz(100),
    SampleRateHz(60),
    SampleRateHz(50),
    SampleRateHz(30),
    SampleRateHz(25),
    SampleRateHz(15),
    SampleRateHz(10),
    SampleRateHz(5),
];

// ---------------------------------------------------------------------------
// Tacho data: RPM ступеньки из keyphasor-импульсов
// ---------------------------------------------------------------------------

/// Один оборот: начало, конец (секунды), мгновенная RPM.
struct TachoStep {
    t_start: f64,
    t_end:   f64,
    rpm:     f64,
}

/// Конвертировать абсолютные kp_ticks в позиции на timeline (секунды от начала данных).
/// Фильтрует тики, попадающие в окно сэмплов [start_tick, end_tick].
fn kp_ticks_to_times(kp_ticks: &[u64], start_tick: u64, end_tick: u64) -> Vec<f64> {
    kp_ticks
        .iter()
        .filter(|&&t| t >= start_tick && t <= end_tick)
        .map(|&t| (t - start_tick) as f64 / SYSTIMER_HZ)
        .collect()
}

/// Вычислить угол ротора в точке cursor_t (секунды от start_tick).
/// Находит два соседних KP-тика, возвращает фазу 0..2π между ними.
/// Возвращает None если cursor_t не попадает между двумя KP.
fn cursor_rotor_phase(cursor_t: f64, kp_ticks: &[u64], start_tick: u64) -> Option<f64> {
    if kp_ticks.len() < 2 {
        return None;
    }
    // Перевод cursor_t в абсолютные тики.
    let cursor_tick = (cursor_t * SYSTIMER_HZ) as u64 + start_tick;
    // Бинарный поиск: найти индекс первого KP > cursor_tick.
    let idx_after = kp_ticks.partition_point(|&t| t <= cursor_tick);
    if idx_after == 0 || idx_after >= kp_ticks.len() {
        return None;
    }
    let t_before = kp_ticks[idx_after - 1];
    let t_after = kp_ticks[idx_after];
    let period = (t_after - t_before) as f64;
    if period < 1.0 {
        return None;
    }
    let phase = (cursor_tick - t_before) as f64 / period * std::f64::consts::TAU;
    Some(phase)
}

/// Группировка KEYPHASOR_LEVEL_FLAG в отрезки (t_start, t_end) секунды.
/// Используем hardware tick каждого сэмпла, чтобы спаны не плыли относительно KpEvent.
fn kp_flag_spans(samples: &[Sample], start_tick: u64) -> Vec<(f64, f64)> {
    let mut spans = Vec::new();
    let mut span_start: Option<usize> = None;

    for (i, s) in samples.iter().enumerate() {
        let level = s.keyphasor_level();
        match (level, span_start) {
            (true, None) => span_start = Some(i),
            (false, Some(start)) => {
                let t0 = (samples[start].tick - start_tick) as f64 / SYSTIMER_HZ;
                let t1 = (s.tick - start_tick) as f64 / SYSTIMER_HZ;
                spans.push((t0, t1));
                span_start = None;
            }
            _ => {}
        }
    }
    // Незакрытый span в конце данных.
    if let Some(start) = span_start {
        let t0 = (samples[start].tick - start_tick) as f64 / SYSTIMER_HZ;
        let t1 = samples
            .last()
            .map(|s| (s.tick - start_tick) as f64 / SYSTIMER_HZ)
            .unwrap_or(t0);
        spans.push((t0, t1));
    }
    spans
}

fn kp_flag_steps(samples: &[Sample], start_tick: u64, low: f64, high: f64) -> Vec<(f64, f64, f64)> {
    let mut steps = Vec::new();
    let mut end = (samples[0].tick - start_tick) as f64 / SYSTIMER_HZ;
    for (from, to) in kp_flag_spans(samples, start_tick) {
        if from > end {
            steps.push((end, from, low));
        }
        steps.push((from, to, high));
        end = to;
    }
    let last = (samples.last().unwrap().tick - start_tick) as f64 / SYSTIMER_HZ;
    if end < last {
        steps.push((end, last, low));
    }
    steps
}

/// Извлечь ступеньки RPM из keyphasor-тиков.
/// Каждая ступенька — один оборот между двумя фронтами.
/// RPM = 60 / dt. Время — относительно start_tick.
fn tacho_steps(kp_ticks: &[u64], start_tick: u64, end_tick: u64) -> Vec<TachoStep> {
    // Фильтруем тики, попадающие в окно данных.
    let visible: Vec<u64> = kp_ticks
        .iter()
        .copied()
        .filter(|&t| t >= start_tick && t <= end_tick)
        .collect();

    if visible.len() < 2 {
        return Vec::new();
    }

    let mut steps = Vec::with_capacity(visible.len() - 1);
    for pair in visible.windows(2) {
        let dt_ticks = pair[1] - pair[0];
        let dt = dt_ticks as f64 / SYSTIMER_HZ;
        let rpm = 60.0 / dt;
        let t_start = (pair[0] - start_tick) as f64 / SYSTIMER_HZ;
        let t_end = (pair[1] - start_tick) as f64 / SYSTIMER_HZ;
        steps.push(TachoStep { t_start, t_end, rpm });
    }
    steps
}

/// Точки сглаженной RPM на временной шкале окна сэмплов.
fn pll_rpm_in_window(pll: &[PllPoint], start_tick: u64, end_tick: u64) -> Vec<(f64, f64)> {
    pll.iter()
        .filter(|p| (start_tick..=end_tick).contains(&p.tick))
        .map(|p| {
            let t = (p.tick - start_tick) as f64 / SYSTIMER_HZ;
            (t, p.rpm(SYSTIMER_HZ))
        })
        .collect()
}

fn waveform_range(lines: &[Vec<(f64, f64)>]) -> (f64, f64) {
    let mut values = lines.iter().flatten().map(|&(_, y)| y);
    let Some(first) = values.next() else {
        return (0.0, 1.0);
    };
    let (lo, hi) = values.fold((first, first), |(lo, hi), y| (lo.min(y), hi.max(y)));
    let margin = (hi - lo).max(1.0) * 0.05;
    (lo - margin, hi + margin)
}

fn amplitude_range(lines: &[Vec<(f64, f64)>]) -> (f64, f64) {
    let hi = lines.iter().flatten().map(|&(_, y)| y).reduce(f64::max);
    (0.0, hi.map_or(1.0, |hi| hi + hi.max(1.0) * 0.05))
}

fn order_lines(groups: &[Vec<OrderPoint>], value: impl Fn(&OrderPoint) -> f64) -> Vec<Vec<(f64, f64)>> {
    groups
        .iter()
        .map(|points| points.iter().map(|p| (p.t_mid, value(p))).collect())
        .collect()
}

// ---------------------------------------------------------------------------
// App state
// ---------------------------------------------------------------------------

struct ViewData {
    samples:     Vec<Sample>,
    /// Настройки первого периода или всего файла без журнала.
    pga:         u8,
    sample_rate: SampleRateHz,
    capture:     Option<RecordingCapture>,
    kp_ticks:    Vec<u64>,
}

struct ViewedRunEstimate {
    recording:         usize,
    window:            Selection,
    channel:           Channel,
    result:            Result<(RunMeasurement, Vec<RunRevolution>), RunError>,
    focused_run_range: Option<Selection>,
}

enum RunSummaryAction {
    ShowSample(u64),
    ShowRange(Selection),
}

impl ViewedRunEstimate {
    fn show_summary(&self, ui: &mut egui::Ui) -> Option<RunSummaryAction> {
        match &self.result {
            Ok((run, revolutions)) => {
                ui.label(run.to_string())
                    .on_hover_text("LSB при PGA 1. ± показывает разброс по оборотам.");
                ui.label(run.saturated_revolutions_report());
                if let Some(warning) = run.saturation_warning() {
                    ui.colored_label(ui.visuals().warn_fg_color, format!("Оценка 1× · {warning}"));
                }
                if let Some(warning) = run.iq_warning() {
                    ui.colored_label(ui.visuals().warn_fg_color, warning);
                }
                ui.label(run.partial_edges.to_string());
                ui.label(run.adc_headroom.code_report());
                let tick = run.adc_headroom.tick;
                let sample_clicked = ui
                    .link(format!("тик {tick}"))
                    .on_hover_text("Показать отсчёт на графике")
                    .clicked();
                ui.label(RunIqIntervals::from_measurement(run).to_string());
                ui.label(run.capture_report());
                let range_clicked = ui
                    .link(run.evaluated_window_report())
                    .on_hover_text("Показать все полные обороты оценки на графике")
                    .clicked();
                if range_clicked {
                    // Успешная оценка содержит полные обороты в порядке времени.
                    Some(RunSummaryAction::ShowRange(Selection {
                        t_from: revolutions.first().unwrap().bounds.t_from,
                        t_to:   revolutions.last().unwrap().bounds.t_to,
                    }))
                } else {
                    sample_clicked.then_some(RunSummaryAction::ShowSample(tick))
                }
            }
            Err(err) => {
                ui.colored_label(ui.visuals().warn_fg_color, format!("Оценка 1× · {err}"));
                let extrema = err.unsteady_speed_extrema()?;
                ui.horizontal_wrapped(|ui| {
                    let mut focused = None;
                    for (label, bounds) in extrema {
                        if ui
                            .link(label)
                            .on_hover_text("Показать оборот на графике")
                            .clicked()
                        {
                            focused = Some(RunSummaryAction::ShowRange(bounds.clone()));
                        }
                    }
                    focused
                })
                .inner
            }
        }
    }

    fn focus_range(&mut self, chart: &mut StripChart, bounds: Selection) {
        chart.show_run_range(&bounds);
        self.focused_run_range = Some(bounds);
    }

    fn show_revolutions(&self, ui: &mut egui::Ui, channel_label: &str) -> Option<Selection> {
        let Ok((run, revolutions)) = &self.result else {
            return None;
        };
        egui::CollapsingHeader::new(format!(
            "Обороты в оценке 1× · {channel_label} · {}",
            revolutions.len()
        ))
        .id_salt("run_estimate_revolutions")
        .show(ui, |ui| {
            let mut focused = None;
            if let Some(extrema) = RunRevolution::sample_count_extrema(revolutions) {
                ui.horizontal_wrapped(|ui| {
                    ui.label("Сэмплов в оценке 1× на полный оборот");
                    for (label, revolution) in ["минимум", "максимум"].into_iter().zip(extrema)
                    {
                        if ui
                            .link(format!("{label} {}", revolution.iq_sample_count))
                            .on_hover_text("Показать оборот на графике")
                            .clicked()
                        {
                            focused = Some(revolution.bounds.clone());
                        }
                    }
                });
            }
            if let Some(step) = RunRevolution::largest_sample_count_step(revolutions)
                && ui
                    .link(step.to_string())
                    .on_hover_text("Показать пару оборотов на графике")
                    .clicked()
            {
                focused = Some(step.bounds);
            }
            if let Some(sequence) = RunRevolution::longest_saturated_sequence(revolutions)
                && ui
                    .link(sequence.to_string())
                    .on_hover_text("Показать границы последовательности на графике")
                    .clicked()
            {
                focused = Some(sequence.bounds);
            }
            ui.horizontal_wrapped(|ui| {
                for (label, rpm) in [("Минимум", run.rpm_min), ("Максимум", run.rpm_max)] {
                    // Диапазон оценки вычислен по этому же списку полных оборотов.
                    let revolution = revolutions
                        .iter()
                        .find(|revolution| revolution.rpm == rpm)
                        .expect("граница диапазона есть в списке оборотов оценки");
                    if ui
                        .link(format!("{label} · {:.3} об/мин", rpm.as_f64()))
                        .on_hover_text("Показать оборот на графике")
                        .clicked()
                    {
                        focused = Some(revolution.bounds.clone());
                    }
                }
                if let Some(revolution) = RunRevolution::farthest_from_mean(revolutions)
                    && ui
                        .link(format!(
                            "Макс. расстояние до среднего IQ · {}",
                            revolution.iq_distance
                        ))
                        .on_hover_text("Показать оборот на графике")
                        .clicked()
                {
                    focused = Some(revolution.bounds.clone());
                }
            });
            let rpm_excursions = RunRevolution::rpm_out_of_band_counts(revolutions, run.rpm);
            ui.label(rpm_excursions.to_string());
            for sequence in rpm_excursions.longest_sequences() {
                if ui
                    .link(sequence.to_string())
                    .on_hover_text("Показать границы участка на графике")
                    .clicked()
                {
                    focused = Some(sequence.bounds.clone());
                }
            }
            if let Some(extrema) = RunRevolution::amplitude_extrema(revolutions) {
                for (label, revolution) in ["Минимум", "Максимум"].into_iter().zip(extrema) {
                    if ui
                        .link(format!("{label} амплитуды 1× · {}", revolution.amplitude_label()))
                        .on_hover_text("Показать оборот на графике")
                        .clicked()
                    {
                        focused = Some(revolution.bounds.clone());
                    }
                }
            }
            if let Some(trend) = RunRevolution::amplitude_trend(revolutions) {
                ui.label(trend.to_string());
            }
            ui.label(RunRevolution::phase_trend(revolutions).to_string());
            if let Some(step) = RunRevolution::largest_rpm_step(revolutions)
                && ui
                    .link(step.to_string())
                    .on_hover_text("Показать пару оборотов на графике")
                    .clicked()
            {
                focused = Some(step.bounds);
            }
            if let Some(step) = RunRevolution::largest_amplitude_step(revolutions)
                && ui
                    .link(step.to_string())
                    .on_hover_text("Показать пару оборотов на графике")
                    .clicked()
            {
                focused = Some(step.bounds);
            }
            if let Some(step) = RunRevolution::largest_phase_step(revolutions)
                && ui
                    .link(step.to_string())
                    .on_hover_text("Показать пару оборотов на графике")
                    .clicked()
            {
                focused = Some(step.bounds);
            }
            if let Some(step) = RunRevolution::largest_iq_step(revolutions)
                && ui
                    .link(step.to_string())
                    .on_hover_text("Показать пару оборотов на графике")
                    .clicked()
            {
                focused = Some(step.bounds);
            }
            if let Some(halves) = RunRevolution::half_window_iq(revolutions) {
                ui.label(halves.to_string());
                ui.label(halves.spread_label());
            }
            if let Some(edges) = RunRevolution::iq_window_edge_sensitivity(revolutions, run.vector) {
                for edge in edges {
                    ui.label(edge.to_string());
                }
            }
            if let Some(halves) = RunRevolution::half_window_speed(revolutions) {
                ui.label(halves.to_string());
            }
            ui.label(RunRevolution::iq_mean_amplitude_ratio(revolutions, run.vector).to_string());
            ui.small("Амплитуда в LSB при PGA 1");
            let row_height = ui.text_style_height(&egui::TextStyle::Body);
            egui::ScrollArea::both()
                .id_salt("run_estimate_revolution_rows")
                .max_height(180.0)
                .show_rows(ui, row_height, revolutions.len(), |ui, rows| {
                    ui.style_mut().wrap_mode = Some(egui::TextWrapMode::Extend);
                    for revolution in &revolutions[rows] {
                        if ui
                            .link(revolution.to_string())
                            .on_hover_text("Показать оборот на графике")
                            .clicked()
                        {
                            focused = Some(revolution.bounds.clone());
                        }
                    }
                });
            focused
        })
        .body_returned
        .flatten()
    }
}

impl ViewData {
    /// SystemTimer tick первого сэмпла (0 если пусто).
    fn start_tick(&self) -> u64 {
        self.samples.first().map_or(0, |s| s.tick)
    }

    /// SystemTimer tick последнего сэмпла (0 если пусто).
    fn end_tick(&self) -> u64 {
        self.samples.last().map_or(0, |s| s.tick)
    }
}

/// Состояние collapse/expand для секций side panel.
/// Сохраняется между сессиями через eframe::Storage.
#[derive(serde::Serialize, serde::Deserialize)]
struct SectionState {
    record: bool,
    adc:    bool,
    chart:  bool,
    phase:  bool,
    polar:  bool,
}

impl Default for SectionState {
    fn default() -> Self {
        Self {
            record: true,
            adc:    true,
            chart:  true,
            phase:  true,
            polar:  true,
        }
    }
}

struct RecordingListEntry {
    label:    String,
    filename: String,
}

struct VibroApp {
    shared:              Arc<Mutex<Shared>>,
    recordings_dir:      PathBuf,
    pga_idx:             usize,
    data_rate_idx:       usize,
    /// Strip chart для записи. None если нет данных.
    chart:               StripChart,
    /// Канал графика после перехода от назначенного пуска к найденному окну.
    chart_channel:       Channel,
    /// Какую запись смотрим (None = live/текущая).
    view_recording:      Option<usize>,
    /// PLL smoothing (обороты). Больше → глаже RPM.
    pll_smoothing:       f64,
    /// Whittaker lambda для spline-сглаживания.
    spline_lambda:       f64,
    /// true = Whittaker spline, false = PLL.
    use_spline:          bool,
    /// Усреднение 1x-вектора: количество оборотов скользящего среднего.
    smooth_1x:           usize,
    /// Зеркалирование polar plot (отражение по оси X).
    polar_mirror:        bool,
    /// Инверсия CH0 (отладка полярности датчика).
    invert_ch0:          bool,
    /// Velocity transducer: зеркало фазы + 90° (velocity опережает displacement на π/2).
    velocity_sensor:     bool,
    balance:             ui_balance::BalancePanel,
    /// Видимость lane'ов: [Tacho, CH0, 1xA, 1xΦ, 2xA, 2xΦ].
    lane_visible:        [bool; 6],
    /// Collapse-стейт секций side panel (сохраняется между сессиями).
    sections:            SectionState,
    /// Комментарии к записям: filename → comment text.
    /// Хранятся в recordings/comments.json, загружаются при старте.
    rec_comments:        std::collections::HashMap<String, String>,
    /// Буфер редактирования комментария для текущей выбранной записи.
    /// Синхронизируется с rec_comments при смене выбора.
    editing_comment:     String,
    /// Подписанные строки списка. Покрытие завершённой записи не меняется
    /// при редактировании её выделения или комментария.
    rec_list_cache:      Vec<RecordingListEntry>,
    /// Кеш средних 1x-векторов CH0 по selection-области: recording idx → VibroVector.
    /// Заполняется при просмотре записи с выделением.
    rec_mean_1x:         std::collections::HashMap<usize, vibro_analysis::math::complex::VibroVector>,
    run_estimate:        Option<ViewedRunEstimate>,
    steady_windows:      Option<Result<SteadyWindowSearch, RunError>>,
    /// Длина recordings на предыдущем кадре — для детекции завершения записи.
    prev_rec_count:      usize,
}

impl VibroApp {
    fn new(cc: &eframe::CreationContext<'_>) -> Self {
        let shared = Arc::new(Mutex::new(Shared::new()));

        // Загрузить ранее сохранённые записи с диска.
        let recordings_dir = recording::recordings_dir();
        let loaded = load_all_recordings(&recordings_dir);
        shared.lock().unwrap().recordings = loaded;

        // Начальные желаемые настройки ADC — TCP-поток отправит их firmware при коннекте.
        {
            let mut sh = shared.lock().unwrap();
            sh.desired_pga = PGA_OPTIONS[0];
            sh.desired_rate = DATA_RATE_OPTIONS[4];
        }

        // Загрузить SectionState из eframe persistent storage.
        let sections = cc
            .storage
            .and_then(|s| s.get_string("section_state"))
            .and_then(|s| serde_json::from_str(&s).ok())
            .unwrap_or_default();

        let app = Self::from_shared(
            shared.clone(),
            sections,
            load_comments(),
            recordings_dir,
        );
        let ctx = cc.egui_ctx.clone();
        std::thread::spawn(move || tcp_listener_thread(shared, ctx));
        app
    }

    fn from_shared(
        shared: Arc<Mutex<Shared>>,
        sections: SectionState,
        rec_comments: std::collections::HashMap<String, String>,
        recordings_dir: PathBuf,
    ) -> Self {
        let mut chart = StripChart::new(0.0);
        let (n_loaded, editing_comment) = {
            let sh = shared.lock().unwrap();
            let editing_comment = if let Some(rec) = sh.recordings.last() {
                chart.selection = rec.selection.clone();
                rec_comments.get(&rec.filename).cloned().unwrap_or_default()
            } else {
                String::new()
            };
            (sh.recordings.len(), editing_comment)
        };

        Self {
            shared,
            pga_idx: 0,
            data_rate_idx: 4,
            chart,
            view_recording: n_loaded.checked_sub(1),
            pll_smoothing: 8.0,
            spline_lambda: 100.0,
            use_spline: false,
            smooth_1x: 1,
            polar_mirror: false,
            invert_ch0: false,
            velocity_sensor: false,
            balance: ui_balance::BalancePanel::new(recordings_dir.clone()),
            recordings_dir,
            lane_visible: [true; 6],
            sections,
            rec_comments,
            editing_comment,
            rec_list_cache: Vec::new(),
            rec_mean_1x: std::collections::HashMap::new(),
            run_estimate: None,
            steady_windows: None,
            chart_channel: Channel::Ch0,
            prev_rec_count: n_loaded,
        }
    }

    fn show_recording_list(&mut self, ui: &mut egui::Ui) {
        {
            let sh = self.shared.lock().unwrap();
            // Завершённые записи добавляются в конец списка. Их метаданные
            // покрытия больше не меняются, поэтому считаем подпись один раз.
            let new_recordings = &sh.recordings[self.rec_list_cache.len()..];
            self.rec_list_cache.extend(new_recordings.iter().map(|rec| {
                let display = if rec.filename.is_empty() {
                    "new"
                } else {
                    rec.filename.strip_suffix(".parquet").unwrap_or(&rec.filename)
                };
                let coverage = rec
                    .capture
                    .as_ref()
                    .map_or("покрытие журнала неизвестно", |capture| {
                        CaptureSummary::new(capture, &rec.samples).coverage_title()
                    });
                RecordingListEntry {
                    label:    format!("{display} · {coverage}"),
                    filename: rec.filename.clone(),
                }
            }));
        }

        ui.label("Recordings:");
        egui::ScrollArea::vertical()
            .max_height(120.0)
            .scroll_bar_visibility(egui::scroll_area::ScrollBarVisibility::AlwaysVisible)
            .id_salt("rec_list")
            .show(ui, |ui| {
                ui.set_width(ui.available_width());
                if ui.selectable_label(self.view_recording.is_none(), "Live").clicked() {
                    self.switch_recording(None);
                }
                // Свежие записи сверху, индексы совпадают с Shared::recordings.
                for i in (0..self.rec_list_cache.len()).rev() {
                    let entry = &self.rec_list_cache[i];
                    let is_sel = self.view_recording == Some(i);
                    let text = if let Some(vv) = self.rec_mean_1x.get(&i) {
                        let font = egui::FontId::proportional(13.0);
                        let mut job = egui::text::LayoutJob::default();
                        let mut append = |text: &str, color| {
                            job.append(
                                text,
                                0.0,
                                egui::TextFormat {
                                    font_id: font.clone(),
                                    color,
                                    ..Default::default()
                                },
                            );
                        };
                        append(&entry.label, egui::Color32::from_gray(160));
                        append(
                            &format!(" {}", format_amp_k(vv.amplitude)),
                            egui::Color32::from_rgb(255, 100, 100),
                        );
                        append(
                            &format!(" {:.0}deg", vv.phase_deg()),
                            egui::Color32::from_rgb(100, 220, 100),
                        );
                        egui::WidgetText::from(job)
                    } else {
                        egui::WidgetText::from(entry.label.as_str())
                    };
                    if ui.add(egui::Button::selectable(is_sel, text).wrap()).clicked() {
                        self.switch_recording(Some(i));
                    }
                }
            });
    }

    /// Сохранить текущее выделение в Recording (+ перезаписать parquet),
    /// затем переключиться на запись `new_idx` и восстановить её выделение.
    fn switch_recording(&mut self, new_idx: Option<usize>) {
        self.switch_recording_impl(new_idx, false);
    }

    /// Переключиться на запись, сохранив текущие Y-масштабы (для авто-перехода).
    fn switch_recording_keep_y(&mut self, new_idx: Option<usize>) {
        self.switch_recording_impl(new_idx, true);
    }

    fn switch_recording_impl(&mut self, new_idx: Option<usize>, keep_y: bool) {
        // Сохранить выделение текущей записи в Recording и на диск.
        self.flush_selection();

        self.view_recording = new_idx;
        self.steady_windows = None;
        self.chart_channel = Channel::Ch0;
        self.chart.run_preview = None;
        self.chart.capture_focus = None;
        // Восстановить выделение новой записи.
        let (selection, comment) = {
            let sh = self.shared.lock().unwrap();
            let rec = new_idx.and_then(|idx| sh.recordings.get(idx));
            (
                rec.and_then(|r| r.selection.clone()),
                rec.and_then(|r| self.rec_comments.get(&r.filename))
                    .cloned()
                    .unwrap_or_default(),
            )
        };
        self.chart.selection = selection;
        self.editing_comment = comment;

        if keep_y {
            // Только X fit — Y остаётся от предыдущей записи.
            self.chart.fit_x();
        } else {
            // Полный reset: X + Y.
            self.chart.fit_all();
        }
    }

    fn open_balance_run(&mut self, run: ui_balance::ChartRun) {
        let viewed = {
            let sh = self.shared.lock().unwrap();
            sh.recordings
                .iter()
                .enumerate()
                .find(|(_, rec)| rec.filename == run.filename)
                .and_then(|(idx, rec)| {
                    let first = rec.samples.first()?;
                    let last = rec.samples.last().unwrap();
                    Some((idx, first.tick..=last.tick))
                })
        };
        if let Some((idx, ticks)) = viewed {
            let duration = ticks.end().saturating_sub(*ticks.start()) as f64 / SYSTIMER_HZ;
            self.switch_recording(Some(idx));
            self.chart.open_run(run.preview, duration);
            if let Some(mark) = run
                .sample_interval
                .and_then(|pair| capture_plot::CaptureMark::assigned_run_interval(pair, &ticks))
            {
                self.chart.locked_cursor_t = Some(mark.from.midpoint(mark.to));
                self.chart.capture_focus = Some(mark);
            }
            self.sections.chart = true;
            self.balance.open = false;
        } else {
            self.balance
                .set_run_action_error(Some(format!("Запись {} не загружена в приёмник", run.filename)));
        }
    }

    fn search_steady_windows(&mut self, idx: usize) {
        let rec = self.shared.lock().unwrap().recordings[idx].clone();
        let result = find_steady_windows_with_diagnostics(&rec, RunLimits::default());
        if let Ok(search) = &result
            && let Some(best) = SteadyWindow::longest(&search.windows)
        {
            self.select_steady_window(best.bounds.clone());
        }
        self.steady_windows = Some(result);
    }

    fn select_steady_window(&mut self, window: Selection) {
        self.chart.fit_x();
        if let Some(preview) = self.chart.run_preview.take() {
            self.chart_channel = preview.channel;
        }
        self.chart.selection = Some(window);
        self.run_estimate = None;
    }

    /// Записать текущее chart.selection в Recording и перезаписать parquet.
    fn flush_selection(&self) {
        if let Some(idx) = self.view_recording {
            let mut sh = self.shared.lock().unwrap();
            if let Some(rec) = sh.recordings.get_mut(idx) {
                let changed = rec.selection != self.chart.selection;
                if changed {
                    rec.selection = self.chart.selection.clone();
                    recording::resave_recording(&self.recordings_dir, rec);
                }
            }
        }
    }

    /// Данные для отображения: сэмплы, настройки, журнал и метки оборота.
    /// start_tick/end_tick вычисляются из samples[0].tick / samples.last().tick.
    fn view_data(&self) -> Option<ViewData> {
        let sh = self.shared.lock().unwrap();
        match self.view_recording {
            None => {
                if sh.sample_rate.as_f64() < 1.0 {
                    return None;
                }
                let samples = if sh.recording && !sh.rec_buf.is_empty() {
                    sh.rec_buf.clone()
                } else {
                    sh.live_buf.iter().copied().collect()
                };
                let capture = samples
                    .first()
                    .zip(samples.last())
                    .filter(|_| !sh.capture_timeline.periods.is_empty())
                    .map(|(first, last)| {
                        sh.capture_timeline
                            .recording_window(first.tick..=last.tick, false)
                    });
                Some(ViewData {
                    samples,
                    pga: sh.pga,
                    sample_rate: sh.sample_rate,
                    capture,
                    kp_ticks: sh.kp_ticks.clone(),
                })
            }
            Some(idx) => {
                let rec = sh.recordings.get(idx)?;
                Some(ViewData {
                    samples:     rec.samples.clone(),
                    pga:         rec.pga,
                    sample_rate: rec.sample_rate,
                    capture:     rec.capture.clone(),
                    kp_ticks:    rec.kp_ticks.clone(),
                })
            }
        }
    }

    /// Вычислить сглаженные keyphasor-точки: PLL или Whittaker spline.
    /// Возвращает Vec<PllPoint> (единый формат для order_track и strip chart).
    fn compute_phase_points(&self, kp_ticks: &[u64]) -> Vec<PllPoint> {
        if kp_ticks.len() < 2 {
            return Vec::new();
        }
        if self.use_spline && kp_ticks.len() >= 3 {
            let spline = smoothing_spline(kp_ticks, self.spline_lambda);
            spline_to_pll(&spline)
        } else {
            let pll_params = PllParams {
                smoothing:   self.pll_smoothing,
                damping:     0.707,
                systimer_hz: SYSTIMER_HZ,
            };
            run_pll(kp_ticks, &pll_params)
        }
    }

    fn compute_order_points(
        &self,
        span: &PlotSpan<'_>,
        pll: &[PllPoint],
        start_tick: u64,
    ) -> Vec<OrderPoint> {
        let raw = order_track(
            span.samples,
            pll,
            start_tick,
            SYSTIMER_HZ,
            span.pga,
            self.invert_ch0,
            self.velocity_sensor,
        );
        smooth_order_points(raw, self.smooth_1x)
    }
}

impl eframe::App for VibroApp {
    fn on_exit(&mut self) {
        flush_stopped_recordings(&mut self.shared.lock().unwrap());
    }

    fn save(&mut self, storage: &mut dyn eframe::Storage) {
        let json = serde_json::to_string(&self.sections).unwrap();
        storage.set_string("section_state", json);
        self.flush_selection();
    }

    // egui 0.35: App отдаёт корневой `Ui` вместо `Context`; панели показываются
    // внутрь этого ui (`Panel::show(ui, …)`), а не в контекст.
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        // --- Детекция новой записи: авто-переход с сохранением Y-масштабов ---
        {
            let cur_count = self.shared.lock().unwrap().recordings.len();
            if cur_count > self.prev_rec_count {
                // Новая запись добавлена → переключиться на неё, сохранив Y.
                let new_idx = cur_count - 1;
                self.switch_recording_keep_y(Some(new_idx));
                self.editing_comment.clear();
            }
            self.prev_rec_count = cur_count;
        }

        // --- Top panel: connection status ---
        egui::Panel::top("top_panel").show(ui, |ui| {
            ui.horizontal(|ui| {
                let mut sh = self.shared.lock().unwrap();
                match &sh.status {
                    ConnStatus::Listening => {
                        ui.colored_label(egui::Color32::YELLOW, "⏳ Listening on :7100");
                    }
                    ConnStatus::Connected(addr) => {
                        ui.colored_label(egui::Color32::GREEN, format!("● Connected: {addr}"));
                    }
                    ConnStatus::Disconnected(reason) => {
                        ui.colored_label(egui::Color32::RED, format!("✕ {reason}"));
                    }
                }
                ui.separator();
                let stream_status = match sh.last_packet_at {
                    Some(t) => {
                        let age_ms = t.elapsed().as_millis();
                        if age_ms < 500 {
                            format!("stream: live ({age_ms} ms)")
                        } else {
                            format!("stream: stale ({age_ms} ms)")
                        }
                    }
                    None => "stream: no packets yet".to_string(),
                };
                ui.label(format!(
                    "rate: {}Hz | samples: {} | kp: {} | seq: {} | {}",
                    sh.sample_rate, sh.total_samples, sh.keyphasor_count, sh.last_seq, stream_status
                ));
                if let Some(status) = sh.capture_status {
                    let (color, label) = match status.phase {
                        CapturePhase::Configuring => (egui::Color32::YELLOW, "Настройка АЦП".to_owned()),
                        CapturePhase::Running => (egui::Color32::GREEN, "АЦП работает".to_owned()),
                        CapturePhase::Recovering(fault) => (egui::Color32::YELLOW, format!("Восстановление АЦП · {}", capture_fault_label(fault))),
                        CapturePhase::Stopped(fault) => (egui::Color32::RED, format!("АЦП остановлен · {}", capture_fault_label(fault))),
                    };
                    let losses = status.losses;
                    ui.colored_label(color, label).on_hover_text(format!(
                        "Переполнение очередей · сэмплы {}, метки {}\nОшибки RDATA {} · отсчёты без тика {}\nТаймауты DRDY {} · попытки RESET {}",
                        losses.sample_queue, losses.keyphasor_queue, losses.sample_spi,
                        losses.sample_untimed, losses.drdy_timeouts, status.reset_attempts,
                    ));
                    if matches!(status.phase, CapturePhase::Stopped(_)) && ui.button("Повторить захват").clicked() {
                        sh.enqueue_command(Command::RetryCapture);
                    }
                }
                if ui.button("Балансировка").clicked() {
                    self.balance.open = true;
                }
            });
        });

        // --- Pre-compute: один раз на кадр ---
        // ViewData, PLL/spline, order_track — используются и в side panel, и в central.
        let view_data = self.view_data();
        let ticks = view_data
            .as_ref()
            .map(|vd| keyphasor_ticks(&vd.samples, &vd.kp_ticks));
        let plot_ticks = ticks
            .as_deref()
            .filter(|ticks| ticks.is_sorted_by(|a, b| a < b))
            .unwrap_or_default();
        let capture_plot = view_data
            .as_ref()
            .map(|view| CapturePlot::new(view, self.view_recording.is_some()))
            .unwrap_or_default();
        let start_tick = view_data.as_ref().map_or(0, ViewData::start_tick);
        let keep_phase_history =
            view_data.as_ref().is_some_and(|vd| vd.capture.is_none()) && capture_plot.spans.len() == 1;
        let phase_spans: Vec<_> = capture_plot
            .spans
            .iter()
            .filter(|span| span.has_continuous_capture)
            .map(|span| {
                // PLL и сплайн не используют метки соседнего периода. Для
                // непрерывной записи без журнала сохраняем прежний прогрев.
                let ticks = if keep_phase_history {
                    plot_ticks
                } else {
                    span.keyphasor_ticks(plot_ticks)
                };
                (span, ticks, self.compute_phase_points(ticks))
            })
            .collect();
        let order_points: Vec<_> = phase_spans
            .iter()
            .map(|(span, _, pll)| self.compute_order_points(span, pll, start_tick))
            .filter(|points| !points.is_empty())
            .collect();

        let chart_channel = self
            .chart
            .run_preview
            .as_ref()
            .map_or(self.chart_channel, |run| run.channel);
        let channel_label = match chart_channel {
            Channel::Ch0 => "CH0",
            Channel::Ch1 => "CH1",
        };
        if let Some((idx, vd)) = self.view_recording.zip(view_data.as_ref()) {
            let window = self.chart.visible_selection().cloned().unwrap_or_else(|| {
                Selection {
                    t_from: 0.0,
                    t_to:   vd.end_tick().saturating_sub(vd.start_tick()) as f64 / SYSTIMER_HZ,
                }
            });
            if self.run_estimate.as_ref().is_none_or(|prev| {
                prev.recording != idx || prev.window != window || prev.channel != chart_channel
            }) {
                let rec = self.shared.lock().unwrap().recordings[idx].clone();
                let result = measure_recording_with_revolutions(&rec, Some(&window), RunLimits::default(), chart_channel)
                    .map(|(run, _, revolutions)| (run, revolutions));
                self.run_estimate = Some(ViewedRunEstimate {
                    recording: idx,
                    window,
                    channel: chart_channel,
                    result,
                    focused_run_range: None,
                });
            }
            if self.chart.run_preview.is_none() {
                if let (Channel::Ch0, Some(_), Ok((run, _))) = (
                    chart_channel,
                    &self.chart.selection,
                    &self.run_estimate.as_ref().unwrap().result,
                ) {
                    self.rec_mean_1x.insert(idx, run.vector);
                } else {
                    self.rec_mean_1x.remove(&idx);
                }
            }
        } else {
            self.run_estimate = None;
        }

        // --- Left panel: Record + ADC ---
        egui::Panel::left("controls")
            .default_size(160.0)
            .show(ui, |ui| {
                egui::ScrollArea::vertical().show(ui, |ui| {

                // Helper: рисует collapsible заголовок с нашим стейтом.
                // Возвращает true если секция открыта.
                // Используем egui::CollapsingHeader с open(…) для ручного управления стейтом.

                // ── Record ───────────────────────────────────────────────
                let hdr = egui::CollapsingHeader::new("Record")
                    .open(Some(self.sections.record))
                    .show(ui, |ui| {
                        // Record / Stop / Auto
                        {
                            let mut sh = self.shared.lock().unwrap();
                            if sh.recording {
                                let n = sh.rec_buf.len();
                                let sr = sh.sample_rate.as_f64().max(1.0);
                                let dur = n as f64 / sr;
                                let plus_label = if sh.auto_rec_plus { " [auto+]" }
                                    else if sh.auto_rec_last_kp_at.is_some() { " [auto]" }
                                    else { "" };
                                ui.label(format!("Recording: {n} samples ({dur:.1}s){plus_label}"));
                                if ui.button("⏹ Stop").clicked() {
                                    sh.auto_rec_plus = false;
                                    finish_recording(&mut sh);
                                }
                            } else if sh.auto_rec_armed {
                                let plus_label = if sh.auto_rec_plus { " (auto+)" } else { "" };
                                ui.label(format!("Waiting for KP…{plus_label}"));
                                if ui.button("✕ Cancel").clicked() {
                                    sh.auto_rec_armed = false;
                                    sh.auto_rec_plus = false;
                                }
                            } else {
                                ui.horizontal(|ui| {
                                    if ui.button("⏺ Record").clicked() {
                                        sh.recording = true;
                                        sh.record_mode = RecordMode::Continuous;
                                        sh.rec_buf.clear();
                                        sh.rec_captured_revs = 0;
                                        sh.rec_waiting_kp = false;
                                    }
                                    // Запуск по первому KP-фронту; авто-стоп через 2с без KP.
                                    if ui.button("⏺ Auto").on_hover_text("Start on first KP, stop after 2s idle").clicked() {
                                        sh.auto_rec_armed = true;
                                        sh.auto_rec_plus = false;
                                    }
                                    // Auto+: цикл записей — re-arm после каждого finish.
                                    if ui.button("⏺ Auto+").on_hover_text("Loop: record on KP, stop on idle, repeat").clicked() {
                                        sh.auto_rec_armed = true;
                                        sh.auto_rec_plus = true;
                                    }
                                    // Тестовая кнопка для проверки звука.
                                    if sound::is_enabled() && ui.button("🔊 Test").clicked() {
                                        sound::beep_rec_start();
                                    }
                                });
                            }
                        }

                        ui.add_space(4.0);

                        self.show_recording_list(ui);

                        // Комментарий к выбранной записи.
                        if let Some(idx) = self.view_recording {
                            if let Some(entry) = self.rec_list_cache.get(idx) {
                                let fname = entry.filename.clone();
                                ui.add_space(4.0);
                                ui.label("Comment:");
                                let resp = ui.add(
                                    egui::TextEdit::multiline(&mut self.editing_comment)
                                        .desired_rows(2)
                                        .desired_width(f32::INFINITY)
                                        .hint_text("добавить комментарий…"),
                                );
                                if resp.lost_focus() {
                                    if self.editing_comment.trim().is_empty() {
                                        self.rec_comments.remove(&fname);
                                    } else {
                                        self.rec_comments.insert(fname, self.editing_comment.clone());
                                    }
                                    save_comments(&self.rec_comments);
                                }
                            }
                        }
                    });
                if hdr.header_response.clicked() {
                    self.sections.record = !self.sections.record;
                }

                ui.separator();

                // ── ADC Control ──────────────────────────────────────────
                let hdr = egui::CollapsingHeader::new("ADC Control")
                    .open(Some(self.sections.adc))
                    .show(ui, |ui| {
                        ui.horizontal(|ui| {
                            let pga_pending = self.shared.lock().unwrap().pending_pga.is_some();
                            ui.label("PGA:");
                            egui::ComboBox::from_id_salt("pga_combo")
                                .selected_text(format!("×{}", PGA_OPTIONS[self.pga_idx]))
                                .show_ui(ui, |ui| {
                                    for (i, &val) in PGA_OPTIONS.iter().enumerate() {
                                        ui.selectable_value(&mut self.pga_idx, i, format!("×{val}"));
                                    }
                                });
                            if ui.add_enabled(!pga_pending, egui::Button::new("Set")).clicked() {
                                let pga = PGA_OPTIONS[self.pga_idx];
                                let mut sh = self.shared.lock().unwrap();
                                sh.desired_pga = pga;
                                sh.enqueue_command(Command::SetPga(pga));
                            }
                            if pga_pending {
                                ui.small("Applying...");
                            }
                        });
                        ui.horizontal(|ui| {
                            let rate_pending = self.shared.lock().unwrap().pending_rate.is_some();
                            ui.label("Rate:");
                            egui::ComboBox::from_id_salt("rate_combo")
                                .selected_text(format!("{} SPS", DATA_RATE_OPTIONS[self.data_rate_idx]))
                                .show_ui(ui, |ui| {
                                    for (i, &val) in DATA_RATE_OPTIONS.iter().enumerate() {
                                        ui.selectable_value(&mut self.data_rate_idx, i, format!("{val} SPS"));
                                    }
                                });
                            if ui.add_enabled(!rate_pending, egui::Button::new("Set")).clicked() {
                                let rate = DATA_RATE_OPTIONS[self.data_rate_idx];
                                let mut sh = self.shared.lock().unwrap();
                                sh.desired_rate = rate;
                                sh.enqueue_command(Command::SetDataRate(rate));
                            }
                            if rate_pending {
                                ui.small("Applying...");
                            }
                        });
                    });
                if hdr.header_response.clicked() {
                    self.sections.adc = !self.sections.adc;
                }

                ui.separator();

                // ── Chart ────────────────────────────────────────────────
                let hdr = egui::CollapsingHeader::new("Chart")
                    .open(Some(self.sections.chart))
                    .show(ui, |ui| {
                        // Lane visibility toggles.
                        ui.horizontal_wrapped(|ui| {
                            let names = ["Tacho", channel_label, "1x A", "1x Φ", "2x A", "2x Φ"];
                            for (i, name) in names.iter().enumerate() {
                                ui.checkbox(&mut self.lane_visible[i], *name);
                            }
                        });
                        ui.horizontal_wrapped(|ui| {
                            if ui.button("Fit all").clicked() {
                                self.chart.fit_all();
                            }
                            if ui.button("Clear selection").clicked() {
                                self.chart.clear_selection();
                                self.run_estimate = None;
                                ui.ctx().request_repaint();
                            }
                            if ui.button("Clear cursor lock").clicked() {
                                self.chart.locked_cursor_t = None;
                            }
                        });
                        if let Some(idx) = self.view_recording
                            && ui.button("Найти стационарное окно").clicked()
                        {
                            self.search_steady_windows(idx);
                            ui.ctx().request_repaint();
                        }
                        if let Some(sel) = self.chart.visible_selection() {
                            let label = if self.chart.run_preview.is_some() { "Окно пуска" } else { "Sel" };
                            ui.label(format!(
                                "{label}: {:.3}s – {:.3}s ({:.3}s)",
                                sel.t_from,
                                sel.t_to,
                                sel.t_to - sel.t_from
                            ));
                        }
                        if let Some(estimate) = &mut self.run_estimate
                            && Some(estimate.recording) == self.view_recording
                            && let Some(action) = estimate.show_summary(ui)
                        {
                            match action {
                                RunSummaryAction::ShowSample(tick) => {
                                    self.chart.show_run_sample((tick - start_tick) as f64 / SYSTIMER_HZ);
                                    estimate.focused_run_range = None;
                                }
                                RunSummaryAction::ShowRange(bounds) => {
                                    estimate.focus_range(&mut self.chart, bounds);
                                }
                            }
                            ui.ctx().request_repaint();
                        }
                        match &self.steady_windows {
                            Some(Ok(search)) => {
                                let mut selection = None;
                                if search.windows.is_empty() {
                                    let error = RunLimits::default().no_steady_window();
                                    ui.colored_label(ui.visuals().warn_fg_color, format!("Поиск окна · {error}"));
                                }
                                for segment in &search.rejected_segments {
                                    ui.colored_label(ui.visuals().warn_fg_color, segment.to_string());
                                }
                                for window in search.windows.iter().filter(|_| search.windows.len() > 1) {
                                    let selected = self.chart.run_preview.is_none()
                                        && self.chart.selection.as_ref() == Some(&window.bounds);
                                    let run = window.measurement(chart_channel);
                                    let label = format!(
                                        "{:.3}–{:.3} с · {channel_label}\n{run}\nРадиус разброса IQ {:.2} LSB при PGA 1",
                                        window.bounds.t_from,
                                        window.bounds.t_to,
                                        run.iq_std,
                                    );
                                    if ui.selectable_label(selected, label).clicked() {
                                        selection = Some(window.bounds.clone());
                                    }
                                    if let Some(warning) = run.iq_warning() {
                                        ui.colored_label(ui.visuals().warn_fg_color, "Фаза 1× ненадёжна")
                                            .on_hover_text(warning);
                                    }
                                    if let Some(warning) = run.saturation_warning() {
                                        ui.colored_label(ui.visuals().warn_fg_color, warning);
                                    }
                                }
                                if let Some(window) = selection {
                                    self.select_steady_window(window);
                                    ui.ctx().request_repaint();
                                }
                            }
                            Some(Err(error)) => {
                                ui.colored_label(ui.visuals().warn_fg_color, format!("Поиск окна · {error}"));
                            }
                            None => {}
                        }
                        if let Some(ct) = self.chart.active_cursor_t() {
                            let suffix = if self.chart.locked_cursor_t.is_some() { " [locked]" } else { "" };
                            ui.label(format!("Cursor: {ct:.3}s{suffix}"));
                        }
                    });
                if hdr.header_response.clicked() {
                    self.sections.chart = !self.sections.chart;
                }

                ui.separator();

                // ── Phase ────────────────────────────────────────────────
                let hdr = egui::CollapsingHeader::new("Фаза на графике")
                    .open(Some(self.sections.phase))
                    .show(ui, |ui| {
                        ui.horizontal(|ui| {
                            ui.selectable_value(&mut self.use_spline, false, "PLL");
                            ui.selectable_value(&mut self.use_spline, true, "Spline");
                        });
                        if self.use_spline {
                            ui.horizontal(|ui| {
                                ui.label("lambda:");
                                ui.add(
                                    egui::DragValue::new(&mut self.spline_lambda)
                                        .range(1.0..=10000.0)
                                        .speed(1.0),
                                );
                            });
                        } else {
                            ui.horizontal(|ui| {
                                ui.label("Smooth:");
                                ui.add(
                                    egui::DragValue::new(&mut self.pll_smoothing)
                                        .range(1.0..=600.0)
                                        .speed(0.2)
                                        .suffix(" rev"),
                                );
                            });
                        }
                        ui.checkbox(&mut self.velocity_sensor, "Velocity sensor")
                            .on_hover_text("Коррекция фазы для датчика скорости: зеркало + 90° (velocity опережает displacement на π/2)");
                        ui.horizontal(|ui| {
                            ui.label("1x avg:");
                            ui.add(
                                egui::DragValue::new(&mut self.smooth_1x)
                                    .range(1..=200)
                                    .speed(1.0)
                                    .suffix(" rev"),
                            );
                        });
                    });
                if hdr.header_response.clicked() {
                    self.sections.phase = !self.sections.phase;
                }

                // ── 1x Polar ─────────────────────────────────────────────
                if !order_points.is_empty() {
                    ui.separator();

                    let hdr = egui::CollapsingHeader::new("1x Polar")
                        .open(Some(self.sections.polar))
                        .show(ui, |ui| {
                            let cursor_order = self.chart.active_cursor_t().and_then(|t| {
                                order_points.iter().find_map(|points| {
                                    let idx = points.partition_point(|p| p.t_to < t);
                                    points.get(idx).filter(|p| p.t_from <= t).map(|_| (points, idx))
                                })
                            });

                            if let Some((points, idx)) = cursor_order {
                                let vectors = [points[idx].vv_ch0_1x, points[idx].vv_ch1_1x];
                                let cursor_rotor = self.chart.active_cursor_t()
                                    .and_then(|t| cursor_rotor_phase(t, plot_ticks, start_tick));
                                let from = idx.saturating_sub(ui_polar::POLAR_TRAIL_HALF);
                                let to = (idx + ui_polar::POLAR_TRAIL_HALF + 1).min(points.len());
                                let polar_trail: Vec<_> = points[from..to].iter()
                                    .map(|p| [p.vv_ch0_1x, p.vv_ch1_1x])
                                    .collect();
                                ui.horizontal(|ui| {
                                    let mirror_label = if self.polar_mirror { "Mirror: ON" } else { "Mirror: OFF" };
                                    if ui.button(mirror_label).clicked() {
                                        self.polar_mirror = !self.polar_mirror;
                                    }
                                    let inv_label = if self.invert_ch0 { "CH0 inv: ON" } else { "CH0 inv: OFF" };
                                    if ui.button(inv_label).clicked() {
                                        self.invert_ch0 = !self.invert_ch0;
                                    }
                                });
                                ui_polar::draw_polar_view(
                                    ui,
                                    vectors,
                                    &polar_trail,
                                    2,                  // channel_mode: both
                                    0.0,                // rotation_deg
                                    self.polar_mirror,  // mirror
                                    None,               // max_amp_override
                                    cursor_rotor,
                                );
                            } else if self.chart.active_cursor_t().is_some() {
                                ui.small("В позиции курсора нет IQ полного оборота.");
                            } else {
                                ui.small("Наведите курсор на график или кликните, чтобы зафиксировать вертикальную линию.");
                            }
                            if ui.link("Рассчитать груз по пускам").clicked() {
                                self.balance.open = true;
                            }
                        });
                    if hdr.header_response.clicked() {
                        self.sections.polar = !self.sections.polar;
                    }
                }

                }); // ScrollArea
            });

        // --- Central panel: strip chart ---
        egui::CentralPanel::default().show(ui, |ui| {
            let capture_action = self
                .view_recording
                .zip(view_data.as_ref())
                .and_then(|(_, view)| capture_plot::summary::show(ui, view, self.chart.visible_selection()));
            let vd = match &view_data {
                Some(vd) if !vd.samples.is_empty() => vd,
                _ => {
                    ui.centered_and_justified(|ui| {
                        ui.label("No data. Connect firmware and press Record.");
                    });
                    return;
                }
            };

            let start_tick = vd.start_tick();
            let end_tick = vd.end_tick();
            let sample_duration = end_tick.saturating_sub(start_tick) as f64 / SYSTIMER_HZ;
            let follow_recording = self.view_recording.is_none() && self.shared.lock().unwrap().recording;
            self.chart.set_total(sample_duration, follow_recording);
            if let Some(action) = capture_action {
                match action {
                    capture_plot::summary::Action::SelectWindow(window) => self.select_steady_window(window),
                    capture_plot::summary::Action::ShowCaptureEvent(times) => {
                        self.chart.show_capture_event(times)
                    }
                    capture_plot::summary::Action::ShowCaptureInterval(mark) => {
                        self.chart.show_capture_event(mark.from..mark.to);
                        self.chart.capture_focus = Some(mark);
                    }
                }
                self.sections.chart = true;
                ui.ctx().request_repaint();
            }
            if let Some(estimate) = &mut self.run_estimate
                && Some(estimate.recording) == self.view_recording
                && let Some(bounds) = estimate.show_revolutions(ui, channel_label)
            {
                estimate.focus_range(&mut self.chart, bounds);
                self.sections.chart = true;
                ui.ctx().request_repaint();
            }

            // --- Подготовка данных для lanes ---

            let mut step_data = Vec::new();
            let mut pll_rpm_lines = Vec::new();
            let mut pll_aligned_kp = Vec::new();
            for (span, ticks, pll) in &phase_spans {
                step_data.push(
                    tacho_steps(ticks, start_tick, end_tick)
                        .into_iter()
                        .map(|s| (s.t_start, s.t_end, s.rpm))
                        .collect::<Vec<_>>(),
                );
                pll_rpm_lines.push(pll_rpm_in_window(pll, start_tick, end_tick));
                let aligned_bounds = if self.view_recording.is_some() && vd.capture.is_some() {
                    let first = span.samples[0].tick;
                    let last = span.samples.last().unwrap().tick;
                    (first - start_tick) as f64 / SYSTIMER_HZ..=(last - start_tick) as f64 / SYSTIMER_HZ
                } else {
                    0.0..=sample_duration
                };
                pll_aligned_kp.extend(
                    aligned_kp_times(pll, start_tick, SYSTIMER_HZ)
                        .into_iter()
                        .filter(|t| aligned_bounds.contains(t)),
                );
            }

            let (rpm_min, rpm_max) = {
                // Y-range из всех источников RPM через квантили —
                // выбрасываем пики (артефакты при старте/стопе вала).
                let mut rpms: Vec<_> = step_data
                    .iter()
                    .flatten()
                    .map(|&(_, _, rpm)| rpm)
                    .chain(pll_rpm_lines.iter().flatten().map(|&(_, rpm)| rpm))
                    .collect();
                if rpms.is_empty() {
                    (0.0, 1.0)
                } else {
                    rpms.sort_unstable_by(|a, b| a.partial_cmp(b).unwrap());
                    // 2-й и 98-й перцентили: обрезаем хвосты с артефактами.
                    let lo_idx = (rpms.len() as f64 * 0.02) as usize;
                    let hi_idx = ((rpms.len() as f64 * 0.98) as usize)
                        .max(lo_idx + 1)
                        .min(rpms.len() - 1);
                    let lo = rpms[lo_idx];
                    let hi = rpms[hi_idx];
                    let margin = (hi - lo).max(10.0) * 0.1;
                    (lo - margin, hi + margin)
                }
            };

            // KP events — вертикальные линии (точные тики с аппаратного таймера).
            let kp_times = kp_ticks_to_times(plot_ticks, start_tick, end_tick);

            // KP flag spans — прямоугольники из KEYPHASOR_LEVEL_FLAG (ширина метки).
            // Рисуем step_line внизу 10% Y-range.
            let sign = if self.invert_ch0 && chart_channel == Channel::Ch0 {
                -1.0
            } else {
                1.0
            };
            let wave: Vec<_> = capture_plot
                .spans
                .iter()
                .map(|span| span.wave(start_tick, chart_channel, sign))
                .collect();
            let spans = &capture_plot.spans;
            let (wave_min, wave_max) = waveform_range(&wave);

            let amp_line = order_lines(&order_points, |p| p.vv_1x(chart_channel).amplitude);
            let phase_line = order_lines(&order_points, |p| p.vv_1x(chart_channel).phase_deg());
            let vv_2x = |p: &OrderPoint| {
                match chart_channel {
                    Channel::Ch0 => p.vv_ch0_2x,
                    Channel::Ch1 => p.vv_ch1_2x,
                }
            };
            let amp_2x_line = order_lines(&order_points, |p| vv_2x(p).amplitude);
            let phase_2x_line = order_lines(&order_points, |p| vv_2x(p).phase_deg());

            let (amp_min, amp_max) = amplitude_range(&amp_line);
            let (amp_2x_min, amp_2x_max) = amplitude_range(&amp_2x_line);

            // Phase: -180..+180 (ноль по центру).
            let phase_min = -180.0;
            let phase_max = 180.0;

            // --- Lanes ---
            let rpm_color = egui::Color32::from_rgb(255, 200, 50);
            let kp_color = egui::Color32::from_rgb(255, 100, 100);
            let flag_color = egui::Color32::from_rgb(100, 180, 255);
            let wave_color = egui::Color32::from_rgb(100, 200, 100);

            let pll_color = egui::Color32::from_rgb(50, 255, 150);
            let pll_kp_color = egui::Color32::from_rgb(50, 200, 255);

            let amp_color = egui::Color32::from_rgb(255, 150, 50);
            let phase_color = egui::Color32::from_rgb(150, 130, 255);
            let amp_2x_color = egui::Color32::from_rgb(255, 100, 120);
            let phase_2x_color = egui::Color32::from_rgb(120, 220, 255);

            let lanes = vec![
                LaneData {
                    label:      "Tacho",
                    color:      rpm_color,
                    y_range:    Some((rpm_min, rpm_max)),
                    y_view_idx: 0,
                    draw:       Box::new(move |lp| {
                        // KP flag/event Y позиции: нижние 10% экрана lane (привязка к пикселям).
                        let kp_y_lo = lp.screen_frac_to_y(0.0);
                        let kp_y_hi = lp.screen_frac_to_y(0.10);

                        // KP flag level — прямоугольники (ширина метки на валу).
                        for span in spans {
                            let flags = kp_flag_steps(span.samples, start_tick, kp_y_lo, kp_y_hi);
                            lp.step_line(&flags, flag_color, 0.5);
                        }
                        // KP events — сырые фронты.
                        lp.vlines(&kp_times, kp_y_lo, kp_y_hi, kp_color, 0.5);
                        // RPM ступеньки (сырые).
                        for steps in &step_data {
                            lp.step_line(steps, rpm_color, 0.5);
                        }
                        // PLL RPM — сглаженная линия.
                        lp.lines(&pll_rpm_lines, pll_color, 1.0);
                        // PLL-выровненные метки — 10px выше сырых, чтобы различать.
                        lp.vlines_offset(&pll_aligned_kp, kp_y_lo, kp_y_hi, pll_kp_color, 1.0, -10.0);
                        lp.legend(&[
                            ("RPM", rpm_color),
                            ("PLL", pll_color),
                            ("KP", kp_color),
                            ("PLL KP", pll_kp_color),
                            ("Flag", flag_color),
                        ]);
                    }),
                },
                LaneData {
                    label:      channel_label,
                    color:      wave_color,
                    y_range:    Some((wave_min, wave_max)),
                    y_view_idx: 1,
                    draw:       Box::new(move |lp| {
                        lp.lines(&wave, wave_color, 1.0);
                    }),
                },
                LaneData {
                    label:      "1x A",
                    color:      amp_color,
                    y_range:    Some((amp_min, amp_max)),
                    y_view_idx: 2,
                    draw:       Box::new(move |lp| {
                        let zero_color = egui::Color32::from_rgb(60, 60, 65);
                        lp.hline(0.0, zero_color, 0.5);
                        lp.lines(&amp_line, amp_color, 1.5);
                    }),
                },
                LaneData {
                    label:      "1x Φ",
                    color:      phase_color,
                    y_range:    Some((phase_min, phase_max)),
                    y_view_idx: 3,
                    draw:       Box::new(move |lp| {
                        let zero_color = egui::Color32::from_rgb(60, 60, 65);
                        lp.hline(0.0, zero_color, 0.5);
                        lp.lines(&phase_line, phase_color, 1.5);
                    }),
                },
                LaneData {
                    label:      "2x A",
                    color:      amp_2x_color,
                    y_range:    Some((amp_2x_min, amp_2x_max)),
                    y_view_idx: 4,
                    draw:       Box::new(move |lp| {
                        let zero_color = egui::Color32::from_rgb(60, 60, 65);
                        lp.hline(0.0, zero_color, 0.5);
                        lp.lines(&amp_2x_line, amp_2x_color, 1.5);
                    }),
                },
                LaneData {
                    label:      "2x Φ",
                    color:      phase_2x_color,
                    y_range:    Some((phase_min, phase_max)),
                    y_view_idx: 5,
                    draw:       Box::new(move |lp| {
                        let zero_color = egui::Color32::from_rgb(60, 60, 65);
                        lp.hline(0.0, zero_color, 0.5);
                        lp.lines(&phase_2x_line, phase_2x_color, 1.5);
                    }),
                },
            ];

            // Фильтруем lane'ы по видимости.
            let visible_lanes: Vec<LaneData<'_>> = lanes
                .into_iter()
                .enumerate()
                .filter(|(i, _)| self.lane_visible[*i])
                .map(|(_, l)| l)
                .collect();
            let focused_run_range = self
                .run_estimate
                .as_ref()
                .and_then(|estimate| estimate.focused_run_range.as_ref());
            show_strip_chart(
                ui,
                &mut self.chart,
                visible_lanes,
                &capture_plot.marks,
                focused_run_range,
            );
        });
        if let Some(action) = self.balance.show(
            ui.ctx(),
            &self.shared,
            self.view_recording,
            self.chart.visible_selection(),
        ) {
            match action {
                ui_balance::RunAction::OpenOnChart(run) => self.open_balance_run(run),
                ui_balance::RunAction::ApplyWindow(window) => {
                    self.select_steady_window(window);
                    self.balance.set_run_action_error(None);
                }
                ui_balance::RunAction::SearchFailed(message) => {
                    self.balance.set_run_action_error(Some(message))
                }
            }
            ui.ctx().request_repaint();
        }
    }
}

// ---------------------------------------------------------------------------
// Recording comments persistence
// ---------------------------------------------------------------------------

/// Путь к файлу с комментариями.
fn comments_path() -> std::path::PathBuf {
    std::path::PathBuf::from("recordings/comments.json")
}

/// Загрузить комментарии из JSON-файла. Возвращает пустую map если файл отсутствует.
fn load_comments() -> std::collections::HashMap<String, String> {
    let path = comments_path();
    std::fs::read_to_string(&path)
        .ok()
        .and_then(|s| serde_json::from_str(&s).ok())
        .unwrap_or_default()
}

/// Сохранить комментарии в JSON-файл.
fn save_comments(comments: &std::collections::HashMap<String, String>) {
    let path = comments_path();
    if let Some(dir) = path.parent() {
        std::fs::create_dir_all(dir).unwrap();
    }
    let json = serde_json::to_string_pretty(comments).unwrap();
    std::fs::write(&path, json).unwrap();
}

// ---------------------------------------------------------------------------
// Phase → color mapping
// ---------------------------------------------------------------------------

/// Амплитуда в человекочитаемом формате: 7800 → "7.8k", 350 → "350".
fn format_amp_k(amp: f64) -> String {
    if amp.abs() >= 1000.0 {
        format!("{:.1}k", amp / 1000.0)
    } else {
        format!("{:.0}", amp)
    }
}

// ---------------------------------------------------------------------------
// main
// ---------------------------------------------------------------------------

#[derive(Parser)]
struct ReceiverArgs {
    /// Включить звуковые уведомления записи.
    #[arg(long)]
    sound: bool,
}

fn main() -> eframe::Result {
    let args = ReceiverArgs::parse();
    unsafe { std::env::set_var("RUST_BACKTRACE", "full") };
    if args.sound {
        sound::init();
    }

    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1280.0, 720.0])
            .with_title("Vibrometer"),
        ..Default::default()
    };

    eframe::run_native(
        "Vibrometer",
        options,
        Box::new(|cc| {
            cc.egui_ctx.set_pixels_per_point(2.7);
            Ok(Box::new(VibroApp::new(cc)))
        }),
    )
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use vibro_protocol::Sample;
    use vibro_types::{
        AdcCount,
        SampleRateHz,
    };

    use super::*;

    #[test]
    fn sound_requires_explicit_option() {
        assert!(!ReceiverArgs::try_parse_from(["vibro-receiver"]).unwrap().sound);
        assert!(
            ReceiverArgs::try_parse_from(["vibro-receiver", "--sound"])
                .unwrap()
                .sound
        );

        sound::beep_rec_start();
        sound::beep_rec_stop();
        assert!(!sound::is_enabled());
    }

    fn sample(ch0: i32, ch1: i32, keyphasor: bool) -> Sample {
        Sample {
            ch0:   AdcCount(ch0),
            ch1:   AdcCount(ch1),
            flags: if keyphasor { Sample::KEYPHASOR_FLAG } else { 0 },
            tick:  0,
        }
    }

    #[test]
    fn recording_list_capture_coverage() {
        use vibro_analysis::math::complex::VibroVector;
        use vibro_protocol::{
            CaptureEpoch,
            CaptureEvent,
            CaptureJournalGap,
        };
        use vibro_receiver::recording_file::{
            ReceivedPeriod,
            Recording,
            write_parquet,
        };

        let dir = tempfile::tempdir().unwrap();
        let base = 1_u64 << 32;
        let step = 8_000;
        let selection = Selection { t_from: 0.0, t_to: 0.0005 };
        let rate = SampleRateHz(2000);
        // Пишем файлы в порядке, отличном от порядка показа.
        for (number, coverage) in [(2, Some(false)), (4, Some(true)), (1, None), (3, Some(true))] {
            let start = base + number * 100_000;
            let end = start + 2 * step;
            let filename = format!("{number:03}.parquet");
            let capture = coverage.map(|covered| RecordingCapture {
                periods: vec![ReceivedPeriod {
                    epoch:       Some(CaptureEpoch(1)),
                    sample_rate: rate,
                    pga:         1,
                    ticks:       start..=end,
                }],
                events: if number == 3 {
                    vec![CaptureEvent::JournalGap(CaptureJournalGap {
                        first_tick:          start + step,
                        last_tick:           start + step,
                        omitted_transitions: 1,
                        losses:              Default::default(),
                    })]
                } else {
                    Vec::new()
                },
                frame_gaps: None,
                journal_coverage: covered.then_some(start..end + 1),
                ended_by_disconnect: false,
            });
            write_parquet(
                &dir.path().join(&filename),
                &Recording {
                    ticks_reconstructed: false,
                    samples: (0..3)
                        .map(|i| Sample {
                            tick: start + i * step,
                            ..sample(1, 0, false)
                        })
                        .collect(),
                    sample_rate: rate,
                    pga: 1,
                    capture,
                    kp_ticks: Vec::new(),
                    filename,
                    selection: (number == 3).then(|| selection.clone()),
                },
            );
        }

        let mut shared = Shared::new();
        shared.recordings = load_all_recordings(dir.path());
        let mut app = VibroApp::from_shared(
            Arc::new(Mutex::new(shared)),
            SectionState::default(),
            [("003.parquet".into(), "Пробная запись".into())].into(),
            dir.path().into(),
        );
        assert_eq!(app.view_recording, Some(3));
        app.rec_mean_1x.insert(2, VibroVector::new(2500.0, 0.0));
        let ctx = egui::Context::default();
        let mut render = |events| {
            let mut output = ctx.run_ui(
                egui::RawInput {
                    screen_rect: Some(egui::Rect::from_min_size(
                        egui::Pos2::ZERO,
                        egui::vec2(450.0, 300.0),
                    )),
                    events,
                    ..Default::default()
                },
                |ui| app.show_recording_list(ui),
            );
            output.textures_delta.clear();
            output
        };
        let output = render(Vec::new());
        let rows: Vec<_> = output
            .shapes
            .iter()
            .filter_map(|clipped| {
                let egui::Shape::Text(text) = &clipped.shape else { return None };
                let bounds = text.visual_bounding_rect();
                clipped.clip_rect.contains_rect(bounds).then_some((text.galley.text(), bounds))
            })
            .collect();
        assert_eq!(
            rows.iter().map(|row| row.0).collect::<Vec<_>>(),
            [
                "Recordings:",
                "Live",
                "004 · полное покрытие журнала",
                "003 · неполное покрытие журнала 2.5k 0deg",
                "002 · нет подтверждённого покрытия журнала",
                "001 · покрытие журнала неизвестно",
            ]
        );

        let pos = rows[3].1.center();
        for pressed in [true, false] {
            render(vec![
                egui::Event::PointerMoved(pos),
                egui::Event::PointerButton {
                    pos,
                    button: egui::PointerButton::Primary,
                    pressed,
                    modifiers: egui::Modifiers::NONE,
                },
            ]);
        }
        assert_eq!(app.view_recording, Some(2));
        assert_eq!(app.view_data().unwrap().start_tick(), base + 300_000);
        assert_eq!(app.chart.selection, Some(selection));
        assert_eq!(app.editing_comment, "Пробная запись");
    }

    #[test]
    fn tacho_steps_basic() {
        // Два keyphasor-фронта разделённые 0.1 с → 600 RPM.
        // SYSTIMER_HZ = 16_000_000. 0.1 с = 1_600_000 тиков.
        let start = 1_000_000u64;
        let kp_ticks = vec![start, start + 1_600_000];
        let end = start + 3_200_000;

        let steps = tacho_steps(&kp_ticks, start, end);
        assert_eq!(steps.len(), 1);
        assert!((steps[0].rpm - 600.0).abs() < 0.01);
        assert!((steps[0].t_start - 0.0).abs() < 1e-9);
        assert!((steps[0].t_end - 0.1).abs() < 1e-6);
    }

    #[test]
    fn tacho_steps_empty_without_keyphasor() {
        let steps = tacho_steps(&[], 0, 1_000_000);
        assert!(steps.is_empty());
    }

    #[test]
    fn sample_window_limits_rpm_plot_to_available_ticks() {
        let base = u64::from(u32::MAX) + 1;
        let period = 160_000;
        let ticks: Vec<_> = (0..=6).map(|i| base + i * period).collect();
        let pll = run_pll(&ticks, &PllParams::default_16mhz());
        let (start_tick, end_tick) = (ticks[2], ticks[4]);

        assert!(pll[0].tick < start_tick);
        assert!(pll.last().unwrap().tick > end_tick);
        assert_eq!(
            pll_rpm_in_window(&pll, start_tick, end_tick),
            [(0.0, 6000.0), (0.01, 6000.0), (0.02, 6000.0)]
        );
        assert_eq!(kp_ticks_to_times(&ticks, start_tick, end_tick), [0.0, 0.01, 0.02]);
        assert_eq!(tacho_steps(&ticks, start_tick, end_tick).len(), 2);
    }

    #[test]
    fn continuous_recording_appends_samples_until_stop() {
        let mut shared = Shared::new();
        shared.recording = true;
        shared.record_mode = RecordMode::Continuous;

        crate::recording::process_recording_sample(&mut shared, sample(1, 2, false));
        crate::recording::process_recording_sample(&mut shared, sample(3, 4, true));

        assert_eq!(shared.rec_buf.len(), 2);
        assert!(shared.recording);
    }

    #[test]
    fn revolution_recording_waits_for_keyphasor_and_stops_after_target() {
        let mut shared = Shared::new();
        shared.recording = true;
        shared.record_mode = RecordMode::Revolutions;
        shared.record_revs = 1;
        shared.rec_waiting_kp = true;

        // Сэмпл до первого keyphasor — игнорируется (ждём фронта).
        crate::recording::process_recording_sample(&mut shared, sample(10, 20, false));
        assert!(shared.rec_buf.is_empty());
        assert!(shared.recordings.is_empty());

        // Keyphasor-фронт (приходит как отдельное событие) → начинаем запись.
        crate::recording::process_keyphasor(&mut shared);
        // Сэмплы оборота.
        crate::tcp::receive_samples(
            &mut shared,
            SampleRateHz(2000),
            1,
            vibro_types::PacketSeq(1),
            None,
            0,
            [sample(11, 21, false), sample(12, 22, false)].into_iter(),
        );
        // Следующий keyphasor-фронт → оборот завершён.
        crate::recording::process_keyphasor(&mut shared);

        assert!(!shared.recording);
        assert_eq!(shared.recordings.len(), 1);
        assert_eq!(shared.recordings[0].sample_rate, SampleRateHz(2000));
        assert_eq!(shared.recordings[0].samples.len(), 2);
    }
}
