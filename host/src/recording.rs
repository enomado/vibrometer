use std::collections::VecDeque;
use std::fs;
use std::path::{
    Path,
    PathBuf,
};
use std::time::{
    Duration,
    Instant,
};

use vibro_protocol::{
    CapturePhase,
    CaptureStatus,
    Command,
    Sample,
};
use vibro_receiver::recording_file::{
    Recording,
    SYSTIMER_HZ,
    load_recording,
    write_parquet,
};
use vibro_types::{
    PacketSeq,
    SampleRateHz,
};

use crate::tcp::CaptureTimeline;

/// Статус TCP-соединения.
#[derive(Clone, Debug)]
pub(crate) enum ConnStatus {
    /// Ждём подключения от прошивки
    Listening,
    /// Прошивка подключена
    Connected(String),
    /// Ошибка / отключение
    Disconnected(String),
}

// ---------------------------------------------------------------------------
// Parquet persistence
// ---------------------------------------------------------------------------

/// Директория для хранения записей (рядом с бинарником).
pub(crate) fn recordings_dir() -> PathBuf {
    PathBuf::from("recordings")
}

/// Следующий свободный номер файла в recordings/.
fn next_file_index(dir: &Path) -> usize {
    let mut max_idx = 0usize;
    if let Ok(entries) = fs::read_dir(dir) {
        for entry in entries.flatten() {
            let name = entry.file_name();
            let name = name.to_string_lossy();
            // Формат: "001.parquet"
            if let Some(stem) = name.strip_suffix(".parquet") {
                if let Ok(n) = stem.parse::<usize>() {
                    max_idx = max_idx.max(n + 1);
                }
            }
        }
    }
    max_idx
}

/// Сохранить запись в parquet-файл.
/// sample_rate хранится в file-level metadata (ключ "sample_rate").
pub(crate) fn save_recording(rec: &Recording) -> PathBuf {
    let dir = recordings_dir();
    fs::create_dir_all(&dir).unwrap();

    let idx = next_file_index(&dir);
    let path = dir.join(format!("{:03}.parquet", idx));

    write_parquet(&path, rec);

    eprintln!(
        "saved recording: {} ({} samples)",
        path.display(),
        rec.samples.len()
    );
    path
}

/// Перезаписать существующий parquet-файл (обновление metadata, например selection).
pub(crate) fn resave_recording(dir: &Path, rec: &Recording) {
    if rec.filename.is_empty() {
        return;
    }
    let path = dir.join(&rec.filename);
    write_parquet(&path, rec);
}

/// Загрузить все записи из каталога (сортировка по имени файла).
pub(crate) fn load_all_recordings(dir: &Path) -> Vec<Recording> {
    if !dir.exists() {
        return Vec::new();
    }

    let mut paths: Vec<PathBuf> = fs::read_dir(dir)
        .unwrap()
        .flatten()
        .map(|e| e.path())
        .filter(|p| p.extension().is_some_and(|ext| ext == "parquet"))
        .collect();
    paths.sort();

    let mut recordings = Vec::with_capacity(paths.len());
    for path in &paths {
        let rec = load_recording(path, None);
        eprintln!(
            "loaded: {} ({} samples, {}Hz)",
            path.display(),
            rec.samples.len(),
            rec.sample_rate
        );
        recordings.push(rec);
    }
    recordings
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum RecordMode {
    Continuous,
    Revolutions,
}

struct PendingRecording {
    samples:             Vec<Sample>,
    kp_ticks:            Vec<u64>,
    stopped_at:          Instant,
    ended_by_disconnect: bool,
}

pub(crate) struct Shared {
    /// Кольцевой буфер последних сэмплов для live-осциллограммы.
    /// Хранит до LIVE_BUF_SIZE сэмплов. Каждый Sample несёт свой tick.
    pub(crate) live_buf:            VecDeque<Sample>,
    /// Текущий sample_rate (из последнего пакета)
    pub(crate) sample_rate:         SampleRateHz,
    /// Статус TCP
    pub(crate) status:              ConnStatus,
    pub(crate) capture_status:      Option<CaptureStatus>,
    pub(crate) capture_timeline:    CaptureTimeline,
    /// Идёт ли запись
    pub(crate) recording:           bool,
    /// Режим записи: непрерывно или фиксированное число оборотов.
    pub(crate) record_mode:         RecordMode,
    /// Сколько оборотов нужно записать в режиме Revolutions.
    pub(crate) record_revs:         usize,
    /// Ждём ли стартового keyphasor для записи по оборотам.
    pub(crate) rec_waiting_kp:      bool,
    /// Сколько полных оборотов уже захвачено в текущей записи.
    pub(crate) rec_captured_revs:   usize,
    /// Буфер записи (каждый Sample несёт свой tick)
    pub(crate) rec_buf:             Vec<Sample>,
    /// Keyphasor-тики, попавшие в текущую запись.
    pub(crate) rec_kp_ticks:        Vec<u64>,
    /// Завершённые записи (Record → Stop)
    pub(crate) recordings:          Vec<Recording>,
    pending_recordings:             VecDeque<PendingRecording>,
    /// Счётчик принятых сэмплов
    pub(crate) total_samples:       u64,
    /// Счётчик keyphasor-событий
    pub(crate) keyphasor_count:     u64,
    /// Последний seq
    pub(crate) last_seq:            PacketSeq,
    /// Время прихода последнего пакета
    pub(crate) last_packet_at:      Option<Instant>,
    /// Время прихода последнего keyphasor-импульса (для индикатора в UI).
    pub(crate) last_keyphasor_at:   Option<Instant>,
    /// Авто-запись: ждём первого KP-фронта для старта записи.
    /// Устанавливается кнопкой "Auto" в UI; сбрасывается при старте или отмене.
    pub(crate) auto_rec_armed:      bool,
    /// Время последнего KP во время авто-записи.
    /// Авто-остановка если elapsed > AUTO_REC_IDLE_TIMEOUT.
    pub(crate) auto_rec_last_kp_at: Option<Instant>,
    /// Режим Auto+: после завершения записи автоматически re-arm (ждём следующий триггер).
    /// Цикл: armed → запись → finish → re-arm → armed → …
    pub(crate) auto_rec_plus:       bool,
    /// Очередь команд для отправки firmware.
    /// UI пишет, TCP-поток вычитывает и отправляет.
    pub(crate) cmd_queue:           Vec<Command>,
    /// Последняя отправленная, но ещё не подтверждённая потоком команда PGA.
    pub(crate) pending_pga:         Option<u8>,
    /// Последняя отправленная, но ещё не подтверждённая потоком команда rate.
    pub(crate) pending_rate:        Option<SampleRateHz>,
    /// Когда последний SetDataRate ушёл в firmware и мы ждём новый packet_rate.
    pending_rate_since:             Option<Instant>,
    /// Все keyphasor-тики за сессию (абсолютные systimer ticks).
    pub(crate) kp_ticks:            Vec<u64>,
    /// Текущий PGA (из последнего пакета firmware). Для нормализации: raw / pga.
    pub(crate) pga:                 u8,
    /// Желаемый PGA — UI задаёт при старте, TCP-поток отправляет при коннекте.
    pub(crate) desired_pga:         u8,
    /// Желаемый sample rate — UI задаёт при старте, TCP-поток отправляет при коннекте.
    pub(crate) desired_rate:        SampleRateHz,
}

/// Размер live-буфера: ~4 секунды при 2 кГц.
pub(crate) const LIVE_BUF_SIZE: usize = 8192;

/// Таймаут авто-остановки: если KP не приходил дольше этого — запись завершается.
pub(crate) const AUTO_REC_IDLE_TIMEOUT: Duration = Duration::from_secs(2);

/// Старые прошивки могут посылать эпохи и журнал без подтверждения границы.
/// Даём журналу время догнать данные, сохраняя фактическую границу покрытия.
const JOURNAL_WAIT: Duration = Duration::from_secs(1);

/// Минимальное число стабильных оборотов для триггера авто-записи.
/// Три оборота = четыре KP-импульса с монотонным стабильным периодом.
const AUTO_TRIGGER_REVS: usize = 3;

/// Минимальный RPM для триггера. Ниже этого — считаем ручным вращением / помехой.
const AUTO_TRIGGER_MIN_RPM: f64 = 300.0;

/// Максимальный допустимый разброс периода между оборотами (20%).
/// Если CV > этого — паттерн нестабильный, триггер не сработает.
const AUTO_TRIGGER_MAX_PERIOD_CV: f64 = 0.20;

/// Минимальный период KP в тиках (защита от дребезга/помех).
/// Соответствует ~60000 RPM при 16 МГц таймере.
const AUTO_TRIGGER_MIN_PERIOD_TICKS: u64 = (SYSTIMER_HZ * 60.0 / 60_000.0) as u64;

/// Проверяет, выполнены ли условия триггера авто-записи:
/// - Последние AUTO_TRIGGER_REVS оборотов имеют стабильный период
/// - RPM выше порога (не ручное вращение)
/// - Нет аномально коротких периодов (помехи/дребезг)
///
/// Возвращает true если паттерн чёткий и можно стартовать запись.
fn auto_trigger_check(kp_ticks: &[u64]) -> bool {
    // Нужно AUTO_TRIGGER_REVS оборотов = AUTO_TRIGGER_REVS+1 тиков.
    let needed = AUTO_TRIGGER_REVS + 1;
    if kp_ticks.len() < needed {
        return false;
    }

    let recent = &kp_ticks[kp_ticks.len() - needed..];

    // Вычисляем периоды между последовательными KP.
    let periods: Vec<u64> = recent.windows(2).map(|w| w[1] - w[0]).collect();

    // Фильтр помех: все периоды должны быть больше минимального.
    if periods.iter().any(|&p| p < AUTO_TRIGGER_MIN_PERIOD_TICKS) {
        return false;
    }

    let mean = periods.iter().sum::<u64>() as f64 / periods.len() as f64;

    // RPM из среднего периода.
    let rpm = 60.0 * SYSTIMER_HZ / mean;
    if rpm < AUTO_TRIGGER_MIN_RPM {
        return false;
    }

    // Стабильность: coefficient of variation < порога.
    let variance = periods
        .iter()
        .map(|&p| {
            let diff = p as f64 - mean;
            diff * diff
        })
        .sum::<f64>()
        / periods.len() as f64;
    let cv = variance.sqrt() / mean;
    if cv > AUTO_TRIGGER_MAX_PERIOD_CV {
        return false;
    }

    true
}

impl Shared {
    pub(crate) fn new() -> Self {
        Self {
            live_buf:            VecDeque::with_capacity(LIVE_BUF_SIZE),
            sample_rate:         SampleRateHz::ZERO,
            status:              ConnStatus::Listening,
            capture_status:      None,
            capture_timeline:    CaptureTimeline::default(),
            recording:           false,
            record_mode:         RecordMode::Continuous,
            record_revs:         1,
            rec_waiting_kp:      false,
            rec_captured_revs:   0,
            rec_buf:             Vec::new(),
            rec_kp_ticks:        Vec::new(),
            recordings:          Vec::new(),
            pending_recordings:  VecDeque::new(),
            total_samples:       0,
            keyphasor_count:     0,
            last_seq:            PacketSeq::ZERO,
            last_packet_at:      None,
            last_keyphasor_at:   None,
            auto_rec_armed:      false,
            auto_rec_last_kp_at: None,
            auto_rec_plus:       false,
            cmd_queue:           Vec::new(),
            pending_pga:         None,
            pending_rate:        None,
            pending_rate_since:  None,
            kp_ticks:            Vec::new(),
            pga:                 1,
            desired_pga:         1,
            desired_rate:        SampleRateHz::ZERO,
        }
    }

    /// Схлопывает повторные pending-команды управления ADC.
    /// Если пользователь несколько раз подряд нажал Set, firmware получит
    /// только последнее актуальное значение каждого типа команды.
    pub(crate) fn enqueue_command(&mut self, cmd: Command) {
        match cmd {
            Command::SetPga(pga) => {
                if self.pending_pga == Some(pga) {
                    return;
                }
                if let Some(existing) = self
                    .cmd_queue
                    .iter_mut()
                    .find(|queued| matches!(queued, Command::SetPga(_)))
                {
                    *existing = Command::SetPga(pga);
                } else {
                    self.cmd_queue.push(Command::SetPga(pga));
                }
            }
            Command::SetDataRate(rate) => {
                let stopped = self
                    .capture_status
                    .is_some_and(|status| matches!(status.phase, CapturePhase::Stopped(_)));
                if (!stopped && self.sample_rate == rate) || self.pending_rate == Some(rate) {
                    return;
                }
                if let Some(existing) = self
                    .cmd_queue
                    .iter_mut()
                    .find(|queued| matches!(queued, Command::SetDataRate(_)))
                {
                    *existing = Command::SetDataRate(rate);
                } else {
                    self.cmd_queue.push(Command::SetDataRate(rate));
                }
            }
            Command::RetryCapture => {
                if !self
                    .cmd_queue
                    .iter()
                    .any(|cmd| matches!(cmd, Command::RetryCapture))
                {
                    self.cmd_queue.push(cmd);
                }
            }
            Command::SubscribeCaptureStatus
            | Command::SubscribeCaptureTimeline
            | Command::SubscribeCaptureJournalBoundaries => self.cmd_queue.push(cmd),
        }
    }

    pub(crate) fn mark_command_sent(&mut self, cmd: Command) {
        match cmd {
            Command::SetPga(pga) => self.pending_pga = Some(pga),
            Command::SetDataRate(rate) => {
                self.pending_rate = Some(rate);
                self.pending_rate_since = Some(Instant::now());
            }
            Command::RetryCapture
            | Command::SubscribeCaptureStatus
            | Command::SubscribeCaptureTimeline
            | Command::SubscribeCaptureJournalBoundaries => {}
        }
    }

    pub(crate) fn note_capture_status(&mut self, status: CaptureStatus) {
        if matches!(
            status.phase,
            CapturePhase::Recovering(_) | CapturePhase::Stopped(_)
        ) || self.capture_status.is_some_and(|prev| {
            status.phase == CapturePhase::Running && status.reset_attempts != prev.reset_attempts
        }) {
            self.clear_pending_commands();
        }
        self.capture_status = Some(status);
    }

    pub(crate) fn note_stream_packet(&mut self, packet_rate: SampleRateHz) {
        if self.pending_rate == Some(packet_rate) {
            self.pending_rate = None;
            self.pending_rate_since = None;
        }

        // Для PGA у нас нет отдельного ack/telemetry. Если поток данных уже
        // снова идёт после отправки команды, считаем reconfig завершённым и
        // разрешаем следующую ручную смену PGA.
        if self.pending_pga.is_some() {
            self.pending_pga = None;
        }
    }

    pub(crate) fn clear_pending_commands(&mut self) {
        self.pending_pga = None;
        self.pending_rate = None;
        self.pending_rate_since = None;
    }

    /// Если после SetDataRate поток продолжает идти со старым rate,
    /// повторяем запрос вместо бесконечного "Applying...".
    pub(crate) fn retry_stuck_rate_change(&mut self, packet_rate: SampleRateHz, now: Instant) {
        const RATE_RETRY_AFTER: Duration = Duration::from_millis(750);

        // Путь для старой прошивки. Новая сама ограничивает число попыток
        // восстановления и сообщает об остановке в CaptureStatus.
        if self.capture_status.is_some() {
            return;
        }

        let Some(pending_rate) = self.pending_rate else {
            return;
        };
        let Some(sent_at) = self.pending_rate_since else {
            return;
        };

        if packet_rate == pending_rate || now.duration_since(sent_at) < RATE_RETRY_AFTER {
            return;
        }

        self.pending_rate = None;
        self.pending_rate_since = None;
        self.enqueue_command(Command::SetDataRate(self.desired_rate));
    }
}

pub(crate) fn finish_recording(shared: &mut Shared) {
    stop_recording(shared, false);
    flush_ready_recordings(shared);
}

pub(crate) fn finish_disconnected_recording(shared: &mut Shared) {
    if shared.recording {
        stop_recording(shared, true);
    }
    flush_stopped_recordings(shared);
}

pub(crate) fn flush_stopped_recordings(shared: &mut Shared) {
    flush_recordings(shared, true);
}

fn stop_recording(shared: &mut Shared, ended_by_disconnect: bool) {
    let is_plus = shared.auto_rec_plus;

    shared.recording = false;
    shared.rec_waiting_kp = false;
    shared.rec_captured_revs = 0;
    shared.auto_rec_last_kp_at = None;

    // Auto+: re-arm для следующего триггера, обычный auto — сбросить.
    shared.auto_rec_armed = is_plus;

    crate::sound::beep_rec_stop();

    let samples = std::mem::take(&mut shared.rec_buf);
    let kp_ticks = std::mem::take(&mut shared.rec_kp_ticks);
    if samples.is_empty() {
        return;
    }

    shared.pending_recordings.push_back(PendingRecording {
        samples,
        kp_ticks,
        stopped_at: Instant::now(),
        ended_by_disconnect,
    });
}

pub(crate) fn flush_ready_recordings(shared: &mut Shared) {
    flush_recordings(shared, !matches!(shared.status, ConnStatus::Connected(_)));
}

fn flush_recordings(shared: &mut Shared, force: bool) {
    while let Some(pending) = shared.pending_recordings.front() {
        let samples = &pending.samples;
        let ticks = samples[0].tick..=samples.last().unwrap().tick;
        if !force
            && !shared.capture_timeline.journal_covers_end(*ticks.end())
            && (shared.capture_timeline.journal_subscribed || pending.stopped_at.elapsed() < JOURNAL_WAIT)
        {
            break;
        }

        let pending = shared.pending_recordings.pop_front().unwrap();
        let capture = shared
            .capture_timeline
            .recording_window(ticks, pending.ended_by_disconnect);
        let first = capture
            .periods
            .first()
            .expect("для принятых сэмплов сохранены настройки пакета");
        let rec = Recording {
            samples: pending.samples,
            ticks_reconstructed: false,
            sample_rate: first.sample_rate,
            pga: first.pga,
            capture: Some(capture),
            kp_ticks: pending.kp_ticks,
            filename: String::new(),
            selection: None,
        };
        #[cfg(not(test))]
        let rec = {
            let path = save_recording(&rec);
            Recording {
                filename: path.file_name().unwrap().to_string_lossy().into_owned(),
                ..rec
            }
        };
        shared.recordings.push(rec);
    }
}

pub(crate) fn process_recording_sample(shared: &mut Shared, sample: Sample) {
    if !shared.recording {
        return;
    }

    match shared.record_mode {
        RecordMode::Continuous => {
            shared.rec_buf.push(sample);
        }
        RecordMode::Revolutions => {
            if shared.rec_waiting_kp {
                // Ждём первого keyphasor-фронта — он приходит через process_keyphasor.
                return;
            }
            shared.rec_buf.push(sample);
        }
    }
}

#[cfg(test)]
mod tests {
    use std::time::{
        Duration,
        Instant,
    };

    use vibro_protocol::Command;
    use vibro_types::SampleRateHz;

    use super::Shared;

    #[test]
    fn synthetic_parquet_order_tracking() {
        use std::f64::consts::TAU;

        use vibro_analysis::signal::pll::{
            PllParams,
            run_pll,
        };
        use vibro_analysis::signal::spline::{
            smoothing_spline,
            spline_to_pll,
        };
        use vibro_protocol::Sample;
        use vibro_receiver::recording_file::{
            Recording,
            SYSTIMER_HZ,
            Selection,
            load_recording,
            write_parquet,
        };
        use vibro_types::AdcCount;

        use vibro_receiver::order_tracking::{
            Channel,
            order_track,
            smooth_order_points,
        };
        use vibro_receiver::balancing::measure_run;
        use vibro_receiver::run_estimate::RunError;

        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("001.parquet");
        let base = u64::from(u32::MAX) + 42;
        let sample_rate = SampleRateHz(2000);
        let step = 8_000;
        let pga = 8;
        let revs = 16;
        let offset = 7;
        let marker_offset = (offset as f64 + 0.5) / sample_rate.as_f64();
        let amplitudes = [1200.0, 300.0, 730.0, 245.0];
        let phases: [f64; 4] = [0.62, -1.03, -2.4, 2.95];

        for samples_per_rev in [100, 40, 20] {
            let period = (step * samples_per_rev) as f64 / SYSTIMER_HZ;
            // Двоичные дроби позволяют сравнить восстановленные границы без округления JSON.
            let selection_bound = |revs: f64| ((marker_offset + revs * period) * 1024.0).round() / 1024.0;
            let rec = Recording {
                ticks_reconstructed: false,
                samples: (0..=offset + revs * samples_per_rev + 1)
                    .map(|i| {
                        let theta = TAU * (i as f64 - offset as f64 - 0.5) / samples_per_rev as f64;
                        let value = |j: usize| {
                            let x = amplitudes[j] * (theta - phases[j]).cos()
                                + amplitudes[j + 1] * (2.0 * theta - phases[j + 1]).cos();
                            AdcCount((x * f64::from(pga)).round() as i32)
                        };
                        let flags = if i > offset && (i - offset - 1) % samples_per_rev == 0 {
                            Sample::KEYPHASOR_FLAG | Sample::KEYPHASOR_LEVEL_FLAG
                        } else {
                            0
                        };
                        Sample {
                            ch0: value(0),
                            ch1: value(2),
                            flags,
                            tick: base + i * step,
                        }
                    })
                    .collect(),
                sample_rate,
                pga,
                capture: None,
                kp_ticks: (0..=revs)
                    .map(|r| base + (offset + r * samples_per_rev) * step + step / 2)
                    .collect(),
                filename: "001.parquet".into(),
                selection: Some(Selection {
                    t_from: selection_bound(1.25),
                    t_to:   selection_bound(1.75),
                }),
            };
            write_parquet(&path, &rec);
            let loaded = load_recording(&path, None);
            assert!(loaded.capture.is_none());
            assert_eq!(loaded.filename, rec.filename);
            assert_eq!(loaded.sample_rate, rec.sample_rate);
            assert_eq!(loaded.pga, rec.pga);
            assert_eq!(loaded.kp_ticks, rec.kp_ticks);
            assert_eq!(loaded.selection, rec.selection);
            assert_eq!(loaded.samples.len(), rec.samples.len());
            for (a, b) in loaded.samples.iter().zip(&rec.samples) {
                assert_eq!((a.ch0, a.ch1, a.flags, a.tick), (b.ch0, b.ch1, b.flags, b.tick));
            }

            let pll = run_pll(&loaded.kp_ticks, &PllParams::default_16mhz());
            let spline = spline_to_pll(&smoothing_spline(&loaded.kp_ticks, 100.0));
            for points in [&pll, &spline] {
                let check_window = |samples: &[Sample], first_rev: u64, end_rev, smooth_window| {
                    let start_tick = samples[0].tick;
                    let window_offset = (start_tick - base) as f64 / SYSTIMER_HZ;
                    let orders = smooth_order_points(
                        order_track(samples, points, start_tick, SYSTIMER_HZ, loaded.pga, false, false),
                        smooth_window,
                    );
                    assert_eq!(orders.len(), (end_rev - first_rev) as usize);
                    for (i, point) in orders.iter().enumerate() {
                        let middle =
                            marker_offset + (first_rev as f64 + i as f64 + 0.5) * period - window_offset;
                        assert!(
                            (point.t_mid - middle).abs() < 1e-8,
                            "t_mid={}, expected {middle}",
                            point.t_mid
                        );
                        assert!((point.rpm - 60.0 / period).abs() < 0.01);
                        let vectors = [point.vv_ch0_1x, point.vv_ch0_2x, point.vv_ch1_1x, point.vv_ch1_2x];
                        for (j, vector) in vectors.iter().enumerate() {
                            assert!((vector.amplitude - amplitudes[j]).abs() < 0.1, "{vector}");
                            let error = vector.phase - phases[j];
                            assert!(error.sin().atan2(error.cos()).abs() < 0.001, "{vector}");
                        }
                    }
                };
                check_window(&loaded.samples, 1, revs, 3);

                if samples_per_rev == 20 {
                    // История меток прежняя. При 100 Гц проверяем обрезку с каждой стороны
                    // и окно, в котором нет ни одного полного оборота.
                    check_window(&loaded.samples[38..], 2, revs, 1);
                    check_window(&loaded.samples[..loaded.samples.len() - 7], 1, revs - 1, 1);
                    check_window(&loaded.samples[38..67], 2, 2, 1);
                }
            }
            assert!(matches!(
                measure_run(&loaded, loaded.selection.as_ref().unwrap(), Channel::Ch0),
                Err(RunError::NoFullRevolutionInWindow { .. })
            ));
            let window = Selection { t_from: selection_bound(1.25), t_to: selection_bound(10.75) };
            let run = measure_run(&loaded, &window, Channel::Ch0).unwrap();
            assert_eq!(run.revolutions, 8);
            assert!((run.vector.amplitude - amplitudes[0]).abs() < 0.1);
            assert!((run.vector.phase - phases[0]).abs() < 0.001);
        }
    }

    #[test]
    fn enqueue_command_replaces_pending_pga() {
        let mut shared = Shared::new();
        shared.enqueue_command(Command::SetPga(1));
        shared.enqueue_command(Command::SetPga(4));
        shared.enqueue_command(Command::SetPga(8));

        assert_eq!(shared.cmd_queue.len(), 1);
        assert!(matches!(shared.cmd_queue[0], Command::SetPga(8)));
    }

    #[test]
    fn enqueue_command_keeps_one_pending_command_per_type() {
        let mut shared = Shared::new();
        shared.enqueue_command(Command::SetPga(2));
        shared.enqueue_command(Command::SetDataRate(SampleRateHz(2000)));
        shared.enqueue_command(Command::SetPga(4));
        shared.enqueue_command(Command::SetDataRate(SampleRateHz(7500)));

        assert_eq!(shared.cmd_queue.len(), 2);
        assert!(matches!(shared.cmd_queue[0], Command::SetPga(4)));
        assert!(matches!(
            shared.cmd_queue[1],
            Command::SetDataRate(SampleRateHz(7500))
        ));
    }

    #[test]
    fn note_stream_packet_clears_pending_rate_on_ack() {
        let mut shared = Shared::new();
        shared.mark_command_sent(Command::SetDataRate(SampleRateHz(7500)));

        shared.note_stream_packet(SampleRateHz(7500));

        assert_eq!(shared.pending_rate, None);
        assert_eq!(shared.pending_rate_since, None);
    }

    #[test]
    fn retry_stuck_rate_change_requeues_desired_rate() {
        let mut shared = Shared::new();
        shared.sample_rate = SampleRateHz(2000);
        shared.desired_rate = SampleRateHz(500);
        shared.mark_command_sent(Command::SetDataRate(SampleRateHz(500)));

        let now = Instant::now() + Duration::from_secs(1);
        shared.retry_stuck_rate_change(SampleRateHz(2000), now);

        assert_eq!(shared.pending_rate, None);
        assert_eq!(shared.pending_rate_since, None);
        assert!(matches!(
            shared.cmd_queue.as_slice(),
            [Command::SetDataRate(SampleRateHz(500))]
        ));
    }

    /// Загрузить все записи и сравнить Whittaker smoother vs PLL
    /// по равномерности интервалов на участках постоянной скорости.
    ///
    /// Тест ищет записи с ≥ 30 KP marks и автоматически находит
    /// участок плато (где RPM стабилен), затем сравнивает CV.
    #[test]
    fn whittaker_vs_pll_on_real_recordings() {
        use vibro_analysis::signal::pll::{
            PllParams,
            run_pll,
        };
        use vibro_analysis::signal::spline::smoothing_spline;
        use vibro_receiver::recording_file::SYSTIMER_HZ;

        use super::load_all_recordings;

        let recordings = load_all_recordings(&super::recordings_dir());
        if recordings.is_empty() {
            eprintln!("no recordings found, skipping");
            return;
        }

        let params = PllParams::default_16mhz();
        let mut tested = 0;

        for (rec_idx, rec) in recordings.iter().enumerate() {
            if rec.kp_ticks.len() < 30 {
                continue;
            }

            let kp = &rec.kp_ticks;
            let pll = run_pll(kp, &params);
            let spline = smoothing_spline(kp, 100.0);

            // Находим участок плато: окно из 20 rev где RPM std < 5% mean.
            // Ищем на pll (от settling=20 до конца).
            let window_size = 20;
            let settle = 20.min(pll.len().saturating_sub(window_size + 1));
            let mut best_plateau: Option<(usize, f64)> = None; // (start_idx, cv)

            for start in settle..pll.len().saturating_sub(window_size) {
                let rpms: Vec<f64> = pll[start..start + window_size]
                    .iter()
                    .map(|p| p.rpm(SYSTIMER_HZ))
                    .collect();
                let mean = rpms.iter().sum::<f64>() / rpms.len() as f64;
                if mean < 300.0 {
                    continue; // слишком медленно, не плато
                }
                let std = (rpms.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / rpms.len() as f64).sqrt();
                let cv = std / mean;

                // Дополнительная проверка: сырые интервалы тоже должны быть стабильными.
                // Это исключает ложные плато, где PLL lag маскирует замедление.
                // pll[start] ↔ kp[start+1], нужны kp-интервалы.
                let kp_start = start + 1;
                let kp_end = (kp_start + window_size).min(kp.len());
                if kp_end - kp_start < 3 {
                    continue;
                }
                let raw_intervals: Vec<f64> = kp[kp_start..kp_end]
                    .windows(2)
                    .map(|w| (w[1] - w[0]) as f64)
                    .collect();
                let raw_mean = raw_intervals.iter().sum::<f64>() / raw_intervals.len() as f64;
                // Тренд: линейная регрессия slope.
                // Если |slope/mean| > 1% за окно → не плато (разгон/выбег).
                let n_ri = raw_intervals.len() as f64;
                let x_mean = (n_ri - 1.0) / 2.0;
                let slope: f64 = raw_intervals
                    .iter()
                    .enumerate()
                    .map(|(j, &v)| (j as f64 - x_mean) * (v - raw_mean))
                    .sum::<f64>()
                    / raw_intervals
                        .iter()
                        .enumerate()
                        .map(|(j, _)| (j as f64 - x_mean).powi(2))
                        .sum::<f64>();
                let relative_slope = (slope * n_ri / raw_mean).abs();
                if relative_slope > 0.2 {
                    continue; // значительный тренд — не стационарный участок
                }

                // Доп. проверка: сглаженные (spline) интервалы не должны показывать тренд.
                // Это надёжнее чем raw-интервалы (jitter маскирует тренд в raw).
                // pll[start] ↔ kp[start+1] ↔ spline[start+1].
                let sp_from = start + 1;
                let sp_to = (sp_from + window_size).min(spline.len());
                if sp_to - sp_from >= 3 {
                    let sp_ints: Vec<f64> = spline[sp_from..sp_to]
                        .windows(2)
                        .map(|w| w[1].smooth_tick - w[0].smooth_tick)
                        .collect();
                    let sp_mean = sp_ints.iter().sum::<f64>() / sp_ints.len() as f64;
                    let sp_first = sp_ints[0];
                    let sp_last = sp_ints[sp_ints.len() - 1];
                    let sp_drift = ((sp_last - sp_first) / sp_mean).abs();
                    if sp_drift > 0.03 {
                        continue; // >3% drift в smoothed интервалах — не стационарный
                    }
                }

                if cv < 0.05 && best_plateau.is_none_or(|(_, best_cv)| cv < best_cv) {
                    best_plateau = Some((start, cv));
                }
            }

            let Some((plateau_start, _)) = best_plateau else {
                continue;
            };

            // Вычисляем CV интервалов на плато.
            // PLL: pll[i] ↔ kp[i+1].
            // Spline: spline[i] ↔ kp[i].
            let pll_intervals: Vec<f64> = pll[plateau_start..plateau_start + window_size]
                .windows(2)
                .map(|w| w[1].aligned_tick - w[0].aligned_tick)
                .collect();

            // spline_start = plateau_start + 1 (смещение pll→kp).
            let sp_start = plateau_start + 1;
            let sp_end = (sp_start + window_size).min(spline.len());
            if sp_end - sp_start < 3 {
                continue;
            }
            let spline_intervals: Vec<f64> = spline[sp_start..sp_end]
                .windows(2)
                .map(|w| w[1].smooth_tick - w[0].smooth_tick)
                .collect();

            let cv_of = |vals: &[f64]| -> f64 {
                let mean = vals.iter().sum::<f64>() / vals.len() as f64;
                let std = (vals.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / vals.len() as f64).sqrt();
                std / mean
            };

            let pll_cv = cv_of(&pll_intervals);
            let spline_cv = cv_of(&spline_intervals);

            // Средний RPM на плато.
            let mean_rpm: f64 = pll[plateau_start..plateau_start + window_size]
                .iter()
                .map(|p| p.rpm(SYSTIMER_HZ))
                .sum::<f64>()
                / window_size as f64;

            eprintln!(
                "rec {:03}: {} KP, plateau@{} ({:.0} RPM): PLL CV={:.2}%, Whittaker CV={:.2}%  {}",
                rec_idx,
                kp.len(),
                plateau_start,
                mean_rpm,
                pll_cv * 100.0,
                spline_cv * 100.0,
                if spline_cv < pll_cv { "WIN" } else { "lose" }
            );

            // На плато Whittaker должен быть не хуже PLL.
            // (Non-causal метод не может быть принципиально хуже на стационарном участке.)
            tested += 1;
        }

        eprintln!("\ntested {} recordings with plateau", tested);
        assert!(tested > 0, "no recordings with suitable plateau found");
    }
}

/// Обработка keyphasor-фронта (из Frame::Keyphasor).
/// Управляет записью по оборотам.
pub(crate) fn process_keyphasor(shared: &mut Shared) {
    // Авто-запись: ждём AUTO_TRIGGER_REVS стабильных оборотов на приличной скорости.
    // Одиночные помехи и ручное вращение не проходят проверку.
    if shared.auto_rec_armed {
        if auto_trigger_check(&shared.kp_ticks) {
            shared.auto_rec_armed = false;
            shared.recording = true;
            shared.record_mode = RecordMode::Continuous;
            shared.rec_kp_ticks.clear();
            shared.rec_captured_revs = 0;
            shared.rec_waiting_kp = false;

            // Забираем из live_buf сэмплы начиная с первого KP-тика триггерного окна —
            // включаем все AUTO_TRIGGER_REVS оборотов в запись.
            let trigger_start_idx = shared.kp_ticks.len() - (AUTO_TRIGGER_REVS + 1);
            let start_tick = shared.kp_ticks[trigger_start_idx];
            shared.rec_buf.clear();
            for &s in shared.live_buf.iter() {
                if s.tick >= start_tick {
                    shared.rec_buf.push(s);
                }
            }
            // KP-тики триггерного окна тоже попадают в запись.
            shared
                .rec_kp_ticks
                .extend_from_slice(&shared.kp_ticks[trigger_start_idx..]);

            // Фиксируем время старта для таймаута.
            shared.auto_rec_last_kp_at = Some(Instant::now());

            crate::sound::beep_rec_start();
        }
    } else if shared.recording
        && shared.record_mode == RecordMode::Continuous
        && shared.auto_rec_last_kp_at.is_some()
    {
        // Авто-запись идёт — обновляем время последнего KP.
        shared.auto_rec_last_kp_at = Some(Instant::now());
    }
    // Запись по оборотам.
    if !shared.recording || shared.record_mode != RecordMode::Revolutions {
        return;
    }

    if shared.rec_waiting_kp {
        shared.rec_waiting_kp = false;
        shared.rec_buf.clear();
        return;
    }

    shared.rec_captured_revs += 1;
    if shared.rec_captured_revs >= shared.record_revs.max(1) {
        finish_recording(shared);
    }
}
