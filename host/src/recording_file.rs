use std::borrow::Cow;
use std::fmt;
use std::fs::File;
use std::ops::{
    Range,
    RangeInclusive,
};
use std::path::Path;
use std::sync::Arc;

use anyhow::Context as _;
use arrow::array::{
    ArrayRef,
    Int32Array,
    RecordBatchReader as _,
    UInt8Array,
    UInt64Array,
};
use arrow::datatypes::{
    DataType,
    Field,
    Schema,
};
use arrow::record_batch::RecordBatch;
use parquet::arrow::ArrowWriter;
use parquet::arrow::arrow_reader::ParquetRecordBatchReaderBuilder;
use parquet::file::metadata::KeyValue;
use parquet::file::properties::WriterProperties;
use vibro_protocol::{
    CaptureEpoch,
    CaptureEvent,
    Sample,
};
use vibro_types::{
    AdcCount,
    SampleRateHz,
};

/// Частота SystemTimer на ESP32-C3 (16 МГц).
pub const SYSTIMER_HZ: f64 = 16_000_000.0;

/// Аппаратные тики имеют приоритет. Для старых файлов берём фронты
/// из сэмплов, в том числе из записей, где сохранён только уровень GPIO.
pub fn keyphasor_ticks<'a>(samples: &[Sample], ticks: &'a [u64]) -> Cow<'a, [u64]> {
    if !ticks.is_empty() {
        return Cow::Borrowed(ticks);
    }
    let edges: Vec<_> = samples.iter().filter(|s| s.keyphasor()).map(|s| s.tick).collect();
    if !edges.is_empty() {
        return Cow::Owned(edges);
    }
    let mut prev_level = false;
    Cow::Owned(
        samples
            .iter()
            .filter_map(|s| {
                let level = s.keyphasor_level();
                let edge = level && !prev_level;
                prev_level = level;
                edge.then_some(s.tick)
            })
            .collect(),
    )
}
/// Выделенный пользователем диапазон (секунды).
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Selection {
    pub t_from: f64,
    pub t_to:   f64,
}

#[derive(Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct ReceivedPeriod {
    /// Старые прошивки передают настройки пакета без номера эпохи.
    pub epoch:       Option<CaptureEpoch>,
    pub sample_rate: SampleRateHz,
    pub pga:         u8,
    /// Тики первого и последнего сохранённого сэмпла периода.
    pub ticks:       RangeInclusive<u64>,
}

#[derive(Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct ReceivedFrameGap {
    pub missing_frames: u64,
    /// Тики соседних принятых сэмплов по обе стороны пропуска.
    pub before_tick:    u64,
    pub after_tick:     u64,
}

impl fmt::Display for ReceivedFrameGap {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "Кадров {} · тики соседних сэмплов {}–{}",
            self.missing_frames, self.before_tick, self.after_tick
        )
    }
}

#[derive(Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct RecordingCapture {
    pub periods:             Vec<ReceivedPeriod>,
    /// События в окне сэмплов и последний достоверный переход перед окном.
    /// Диапазоны потерь сохраняются целиком: счётчики относятся ко всему диапазону.
    pub events:              Vec<CaptureEvent>,
    /// Пропуски последовательности кадров данных приёмника.
    /// Отсутствие поля в старой записи означает неизвестное число пропусков.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub frame_gaps:          Option<Vec<ReceivedFrameGap>>,
    /// Полуоткрытый интервал между первой и последней подтверждёнными
    /// границами выгрузки журнала в этом TCP-сеансе. Потери самого журнала
    /// внутри интервала обозначены событиями JournalGap.
    pub journal_coverage:    Option<Range<u64>>,
    /// Поток прервался, пока запись ещё принимала сэмплы.
    pub ended_by_disconnect: bool,
}

/// Запись одного оборота (между двумя keyphasor-фронтами) или непрерывный буфер.
#[derive(Clone)]
pub struct Recording {
    pub samples:             Vec<Sample>,
    /// В Parquet не было колонки `tick`, шкала восстановлена по частоте из метаданных.
    pub ticks_reconstructed: bool,
    /// Частота первого сэмпла. Смены настроек перечислены в capture.periods.
    pub sample_rate:         SampleRateHz,
    /// PGA первого сэмпла (для старых файлов — общее значение из метаданных).
    pub pga:                 u8,
    /// Старые Parquet не содержат сведений о периодах и журнале захвата.
    pub capture:             Option<RecordingCapture>,
    /// Keyphasor-тики, попавшие в эту запись.
    pub kp_ticks:            Vec<u64>,
    /// Имя файла (без пути), например "019.parquet".
    pub filename:            String,
    /// Пользовательское выделение диапазона (секунды).
    pub selection:           Option<Selection>,
}

/// Записать сэмплы и метаданные в Parquet по указанному пути.
pub fn write_parquet(path: &Path, rec: &Recording) {
    let mut fields = vec![
        Field::new("ch0", DataType::Int32, false),
        Field::new("ch1", DataType::Int32, false),
        Field::new("flags", DataType::UInt8, false),
    ];

    let ch0: Int32Array = rec.samples.iter().map(|s| s.ch0.as_i32()).collect();
    let ch1: Int32Array = rec.samples.iter().map(|s| s.ch1.as_i32()).collect();
    let flags: UInt8Array = rec.samples.iter().map(|s| s.flags).collect();
    let mut columns: Vec<ArrayRef> = vec![Arc::new(ch0), Arc::new(ch1), Arc::new(flags)];

    let mut meta = vec![
        KeyValue::new("sample_rate".into(), rec.sample_rate.0.to_string()),
        KeyValue::new("pga".into(), rec.pga.to_string()),
        KeyValue::new("kp_ticks".into(), serde_json::to_string(&rec.kp_ticks).unwrap()),
    ];
    // Обновление выделения в старом Parquet сохраняет источник шкалы времени.
    if rec.ticks_reconstructed {
        if let Some(first) = rec.samples.first() {
            meta.push(KeyValue::new("start_tick".into(), first.tick.to_string()));
        }
    } else {
        fields.push(Field::new("tick", DataType::UInt64, false));
        let ticks: UInt64Array = rec.samples.iter().map(|s| s.tick).collect();
        columns.push(Arc::new(ticks));
    }
    let schema = Arc::new(Schema::new(fields));
    let batch = RecordBatch::try_new(schema.clone(), columns).unwrap();
    if let Some(ref sel) = rec.selection {
        meta.push(KeyValue::new(
            "selection".into(),
            serde_json::to_string(sel).unwrap(),
        ));
    }
    if let Some(capture) = &rec.capture {
        meta.push(KeyValue::new(
            "capture_v1".into(),
            serde_json::to_string(capture).unwrap(),
        ));
    }
    let props = WriterProperties::builder()
        .set_key_value_metadata(Some(meta))
        .build();

    let file = File::create(path).unwrap();
    let mut writer = ArrowWriter::try_new(file, schema, Some(props)).unwrap();
    writer.write(&batch).unwrap();
    writer.close().unwrap();
}

/// Загрузить одну запись из Parquet. CLI задаёт частоту по умолчанию
/// для старых файлов без метаданных sample_rate.
pub fn load_recording(path: &Path, default_rate: Option<SampleRateHz>) -> Recording {
    try_load_recording(path, default_rate).unwrap()
}

pub fn try_load_recording(path: &Path, default_rate: Option<SampleRateHz>) -> anyhow::Result<Recording> {
    read_recording(path, default_rate).with_context(|| format!("не удалось прочитать {}", path.display()))
}

fn read_recording(path: &Path, default_rate: Option<SampleRateHz>) -> anyhow::Result<Recording> {
    let file = File::open(path)?;
    let builder = ParquetRecordBatchReaderBuilder::try_new(file)?;

    let kv = builder.metadata().file_metadata().key_value_metadata();
    let meta = |key: &str| kv?.iter().find(|e| e.key == key)?.value.as_deref();

    let sample_rate = meta("sample_rate")
        .and_then(|v| v.parse::<u16>().ok())
        .map(SampleRateHz)
        .or(default_rate)
        .context("в записи отсутствует частота дискретизации")?;
    let kp_ticks: Vec<u64> = meta("kp_ticks")
        .map(serde_json::from_str)
        .transpose()
        .context("некорректные метки оборота")?
        .unwrap_or_default();
    let pga = meta("pga").and_then(|s| s.parse::<u8>().ok()).unwrap_or(1);
    let selection = meta("selection").and_then(|s| serde_json::from_str(s).ok());
    let capture = meta("capture_v1")
        .map(serde_json::from_str)
        .transpose()
        .context("некорректные метаданные захвата")?;

    // В старых записях без колонки tick используем начало записи и её частоту.
    let legacy_start_tick = meta("start_tick")
        .and_then(|v| v.parse::<u64>().ok())
        .unwrap_or(0);
    let legacy_tick_step = (SYSTIMER_HZ / sample_rate.as_f64()) as u64;
    let reader = builder.build()?;
    let tick_column = reader.schema().column_with_name("tick").map(|(idx, _)| idx);

    let mut samples = Vec::new();
    for batch in reader {
        let batch = batch?;
        let columns = batch.columns();
        let ch0 = columns
            .first()
            .and_then(|c| c.as_any().downcast_ref::<Int32Array>())
            .context("ожидалась колонка ch0 типа Int32")?;
        let ch1 = columns
            .get(1)
            .and_then(|c| c.as_any().downcast_ref::<Int32Array>())
            .context("ожидалась колонка ch1 типа Int32")?;
        let flags = columns
            .get(2)
            .and_then(|c| c.as_any().downcast_ref::<UInt8Array>())
            .context("ожидалась колонка flags типа UInt8")?;
        let ticks = tick_column
            .map(|idx| {
                batch
                    .column(idx)
                    .as_any()
                    .downcast_ref::<UInt64Array>()
                    .context("ожидалась колонка tick типа UInt64")
            })
            .transpose()?;
        let batch_start = samples.len() as u64;
        for i in 0..batch.num_rows() {
            samples.push(Sample {
                ch0:   AdcCount(ch0.value(i)),
                ch1:   AdcCount(ch1.value(i)),
                flags: flags.value(i),
                tick:  ticks.map_or_else(
                    || legacy_start_tick + (batch_start + i as u64) * legacy_tick_step,
                    |ticks| ticks.value(i),
                ),
            });
        }
    }

    let filename = path
        .file_name()
        .context("путь не содержит имени файла")?
        .to_string_lossy()
        .into_owned();
    Ok(Recording {
        samples,
        ticks_reconstructed: tick_column.is_none(),
        sample_rate,
        pga,
        capture,
        kp_ticks,
        filename,
        selection,
    })
}
