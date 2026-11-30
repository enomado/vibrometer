use std::collections::{
    BTreeMap,
    HashSet,
};
use std::fmt;
use std::ops::{
    Range,
    RangeInclusive,
};

use vibro_protocol::{
    CaptureEpoch,
    CaptureEvent,
    CaptureFault,
    CaptureJournalGap,
    CaptureLoss,
    CaptureLossKind,
    CapturePause,
    CaptureState,
    Sample,
};
use vibro_types::{
    Hertz,
    SampleRateHz,
};

use crate::recording_file::{
    ReceivedFrameGap,
    ReceivedPeriod,
    Recording,
    RecordingCapture,
    SYSTIMER_HZ,
};

/// Статус успешной оценки пуска. В старых файлах проверка по журналу невозможна.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CaptureIntegrity {
    Verified,
    Unknown,
}

impl fmt::Display for CaptureIntegrity {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Verified => "Целостность подтверждена",
            Self::Unknown => "Целостность неизвестна (в записи нет журнала захвата)",
        })
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CaptureSettings {
    pub pga:         u8,
    pub sample_rate: SampleRateHz,
}

impl From<&ReceivedPeriod> for CaptureSettings {
    fn from(period: &ReceivedPeriod) -> Self {
        Self {
            pga:         period.pga,
            sample_rate: period.sample_rate,
        }
    }
}

/// Границы, переданные проверке захвата. Выделение на графике может
/// начинаться между тиками, а полные обороты занимают только часть окна.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CaptureWindow {
    pub(crate) recording_start_tick: u64,
    pub(crate) from: f64,
    pub(crate) to: f64,
}

impl fmt::Display for CaptureWindow {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "тики окна {}–{}", self.from, self.to)
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CaptureIssue {
    Transition {
        tick:  u64,
        state: CaptureState,
    },
    PeriodBoundary {
        previous_sample_tick: u64,
        next_sample_tick:     u64,
    },
    EpochSettingsConflict {
        epoch:        CaptureEpoch,
        armed_at:     u64,
        frame_tick:   u64,
        from_frames:  CaptureSettings,
        from_journal: CaptureSettings,
    },
    MissingPeriod,
    Loss(CaptureLoss),
    FrameGap(ReceivedFrameGap),
    JournalGap(CaptureJournalGap),
    IncompleteJournal {
        coverage: Option<Range<u64>>,
    },
    Disconnected {
        last_sample_tick: u64,
    },
    UnorderedSamples {
        previous_tick: u64,
        next_tick:     u64,
    },
    SampleGap {
        previous_tick: u64,
        next_tick:     u64,
    },
    ZeroSampleRate,
}

impl fmt::Display for CaptureIssue {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Transition { tick, state } => {
                match state {
                    CaptureState::Paused(reason) => {
                        let reason = capture_pause_label(*reason);
                        write!(f, "пауза захвата ({reason}), тик {tick}")
                    }
                    CaptureState::Armed { .. } => write!(f, "начало эпохи захвата, тик {tick}"),
                }
            }
            Self::PeriodBoundary { next_sample_tick, .. } => {
                write!(
                    f,
                    "смена эпохи или настроек, первый сэмпл нового периода на тике {next_sample_tick}"
                )
            }
            Self::EpochSettingsConflict {
                epoch,
                armed_at,
                frame_tick,
                from_frames,
                from_journal,
            } => {
                write!(
                    f,
                    "расхождение настроек эпохи {} · кадры с тика {frame_tick}, PGA ×{}, {} Гц · допуск DRDY на тике {armed_at}, PGA ×{}, {} Гц",
                    epoch.0,
                    from_frames.pga,
                    from_frames.sample_rate,
                    from_journal.pga,
                    from_journal.sample_rate
                )
            }
            Self::MissingPeriod => write!(f, "окно не покрыто одним периодом захвата"),
            Self::Loss(loss) => {
                let kind = match loss.kind {
                    CaptureLossKind::SampleQueue => "переполнение очереди сэмплов",
                    CaptureLossKind::KeyphasorQueue => "переполнение очереди меток оборота",
                    CaptureLossKind::SampleSpi => "ошибки чтения RDATA",
                    CaptureLossKind::SampleUntimed => "отсчёты без тика",
                    CaptureLossKind::DrdyTimeout => "таймауты DRDY",
                };
                write!(
                    f,
                    "{kind} ({}) на тиках {}–{}",
                    loss.count, loss.first_tick, loss.last_tick,
                )
            }
            Self::FrameGap(gap) => {
                write!(
                    f,
                    "пропуск кадров данных ({}), тики соседних сэмплов {}–{}",
                    gap.missing_frames, gap.before_tick, gap.after_tick
                )
            }
            Self::JournalGap(gap) => {
                write!(f, "пропуск журнала на тиках {}–{}", gap.first_tick, gap.last_tick)
            }
            Self::IncompleteJournal { coverage: Some(coverage) } => write!(
                f,
                "журнал захвата подтверждён на тиках от {} до {} (верхняя граница исключена)",
                coverage.start, coverage.end
            ),
            Self::IncompleteJournal { coverage: None } => write!(f, "нет подтверждённого интервала журнала захвата"),
            Self::Disconnected { last_sample_tick } => {
                write!(
                    f,
                    "запись прервана обрывом связи, последний сэмпл на тике {last_sample_tick}"
                )
            }
            Self::UnorderedSamples {
                previous_tick,
                next_tick,
            } => {
                write!(
                    f,
                    "тики сэмплов идут не по возрастанию: {previous_tick}, {next_tick}"
                )
            }
            Self::SampleGap {
                previous_tick,
                next_tick,
            } => {
                write!(f, "разрыв между сэмплами на тиках {previous_tick}–{next_tick}")
            }
            Self::ZeroSampleRate => write!(f, "частота дискретизации периода равна нулю"),
        }
    }
}

pub(crate) fn capture_pause_label(pause: CapturePause) -> &'static str {
    match pause {
        CapturePause::Startup => "запуск АЦП",
        CapturePause::Reconfiguration => "смена настроек",
        CapturePause::Retry => "повторный запуск захвата",
        CapturePause::Recovering(fault) | CapturePause::Stopped(fault) => capture_fault_label(fault),
    }
}

pub fn capture_fault_label(fault: CaptureFault) -> &'static str {
    match fault {
        CaptureFault::Spi => "ошибка SPI",
        CaptureFault::DrdyTimeout => "таймаут DRDY",
        CaptureFault::RegisterMismatch => "регистры не совпали",
    }
}

impl CaptureIssue {
    pub(super) fn selection_hint(&self, window: CaptureWindow, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let seconds = |tick: u64| {
            let offset = i128::from(tick) - i128::from(window.recording_start_tick);
            offset as f64 / SYSTIMER_HZ
        };
        match self {
            Self::Transition {
                tick,
                state: CaptureState::Armed { .. },
            } => {
                write!(
                    f,
                    "Выберите окно в пределах одной эпохи по одну сторону от {:.6} с.",
                    seconds(*tick)
                )
            }
            Self::Transition {
                tick,
                state: CaptureState::Paused(_),
            } => {
                write!(
                    f,
                    "Выберите окно до {:.6} с или после возобновления захвата.",
                    seconds(*tick)
                )
            }
            Self::Loss(CaptureLoss {
                first_tick,
                last_tick,
                ..
            })
            | Self::JournalGap(CaptureJournalGap {
                first_tick,
                last_tick,
                ..
            }) => {
                write!(
                    f,
                    "Закончите выделение до {:.6} с или начните его после {:.6} с.",
                    seconds(*first_tick),
                    seconds(*last_tick)
                )
            }
            Self::IncompleteJournal {
                coverage: Some(coverage),
            } => {
                write!(
                    f,
                    "Начните выделение с {:.6} с или позже и закончите до {:.6} с.",
                    seconds(coverage.start),
                    seconds(coverage.end)
                )
            }
            Self::Disconnected { last_sample_tick } => {
                write!(f, "Закончите выделение до {:.6} с.", seconds(*last_sample_tick))
            }
            Self::SampleGap {
                previous_tick,
                next_tick,
            }
            | Self::FrameGap(ReceivedFrameGap {
                before_tick: previous_tick,
                after_tick: next_tick,
                ..
            })
            | Self::PeriodBoundary {
                previous_sample_tick: previous_tick,
                next_sample_tick: next_tick,
            } => {
                write!(
                    f,
                    "Закончите выделение не позднее {:.6} с или начните с {:.6} с или позже.",
                    seconds(*previous_tick),
                    seconds(*next_tick)
                )
            }
            Self::MissingPeriod | Self::ZeroSampleRate => {
                f.write_str("Выберите окно между сэмплами одного периода с известной частотой захвата.")
            }
            Self::EpochSettingsConflict { .. } => f.write_str("Выберите окно в другой эпохе захвата."),
            Self::IncompleteJournal { coverage: None } => {
                f.write_str("Выберите запись с подтверждённым журналом захвата.")
            }
            Self::UnorderedSamples { .. } => f.write_str("Выберите другую запись."),
        }
    }
}

pub(super) fn validate_capture(
    rec: &Recording,
    from: f64,
    to: f64,
) -> Result<(CaptureSettings, CaptureIntegrity), CaptureIssue> {
    let Some(capture) = &rec.capture else {
        return Ok((
            CaptureSettings {
                pga:         rec.pga,
                sample_rate: rec.sample_rate,
            },
            CaptureIntegrity::Unknown,
        ));
    };

    // Крайние сэмплы приняты. Разрыв находится строго между ними.
    if let Some(gap) =
        frame_gaps(capture).find(|gap| (gap.before_tick as f64) < to && gap.after_tick as f64 > from)
    {
        return Err(CaptureIssue::FrameGap(gap.clone()));
    }
    check_events(capture, from, to)?;
    let mut periods = capture
        .periods
        .iter()
        .filter(|period| intersects(*period.ticks.start(), *period.ticks.end(), from, to));
    let period = periods.next().ok_or(CaptureIssue::MissingPeriod)?;
    if let Some(next) = periods.next() {
        return Err(CaptureIssue::PeriodBoundary {
            previous_sample_tick: *period.ticks.end(),
            next_sample_tick: *next.ticks.start(),
        });
    }
    if *period.ticks.start() as f64 > from || (*period.ticks.end() as f64) < to {
        return Err(CaptureIssue::MissingPeriod);
    }

    let last_sample_tick = rec.samples.last().unwrap().tick;
    if capture.ended_by_disconnect && to == last_sample_tick as f64 {
        return Err(CaptureIssue::Disconnected { last_sample_tick });
    }
    if !capture
        .journal_coverage
        .as_ref()
        .is_some_and(|range| range.start as f64 <= from && (range.end as f64) > to)
    {
        return Err(CaptureIssue::IncompleteJournal {
            coverage: capture.journal_coverage.clone(),
        });
    }
    if let Some(epoch) = period.epoch
        && let Some(issue) = epoch_settings_conflicts(capture).remove(&epoch.0)
    {
        return Err(issue);
    }

    let max_step = max_sample_step(period.sample_rate).ok_or(CaptureIssue::ZeroSampleRate)?;
    for pair in rec.samples.windows(2) {
        let previous_tick = pair[0].tick;
        let next_tick = pair[1].tick;
        if next_tick <= previous_tick {
            return Err(CaptureIssue::UnorderedSamples {
                previous_tick,
                next_tick,
            });
        }
        if (previous_tick as f64) < to
            && next_tick as f64 > from
            && (next_tick - previous_tick) as f64 > max_step
        {
            return Err(CaptureIssue::SampleGap {
                previous_tick,
                next_tick,
            });
        }
    }
    Ok((period.into(), CaptureIntegrity::Verified))
}

/// Расхождение хотя бы в одном периоде ставит под сомнение всю эпоху.
/// Допуск может быть сохранён как переход перед началом записи.
pub fn epoch_settings_conflicts(capture: &RecordingCapture) -> BTreeMap<u32, CaptureIssue> {
    let admissions: BTreeMap<_, _> = capture
        .events
        .iter()
        .filter_map(|event| {
            match *event {
                CaptureEvent::Transition {
                    tick,
                    state:
                        CaptureState::Armed {
                            epoch,
                            sample_rate,
                            pga,
                        },
                } => Some((epoch.0, (tick, CaptureSettings { pga, sample_rate }))),
                _ => None,
            }
        })
        .collect();
    let mut conflicts = BTreeMap::new();
    for period in &capture.periods {
        let from_frames = CaptureSettings::from(period);
        if let Some(epoch) = period.epoch
            && let Some(&(armed_at, from_journal)) = admissions.get(&epoch.0)
            && !period.ticks.is_empty()
            && from_frames != from_journal
        {
            conflicts
                .entry(epoch.0)
                .or_insert(CaptureIssue::EpochSettingsConflict {
                    epoch,
                    armed_at,
                    frame_tick: *period.ticks.start(),
                    from_frames,
                    from_journal,
                });
        }
    }
    conflicts
}

fn max_sample_step(sample_rate: SampleRateHz) -> Option<f64> {
    let rate = sample_rate.as_f64();
    // При регулярном DRDY пропуск удваивает интервал. Половина периода
    // оставляет запас на джиттер. По одному интервалу причину не определить.
    (rate > 0.0).then(|| 1.5 * SYSTIMER_HZ / rate)
}

/// Разрезать упорядоченные сэмплы одного периода по превышению интервала.
pub fn sample_chunks(samples: &[Sample], rate: SampleRateHz) -> impl Iterator<Item = &[Sample]> {
    let max_step = max_sample_step(rate);
    samples.chunk_by(move |a, b| max_step.is_none_or(|step| (b.tick - a.tick) as f64 <= step))
}

/// Разбивка одного периода для сводки и графика. Соседние тики разрыва
/// идут вместе с участком после него. Пропуски кадров отмечаются отдельно.
pub fn sample_chunks_with_gaps<'a>(
    samples: &'a [Sample],
    rate: SampleRateHz,
    frame_resumes: &HashSet<u64>,
) -> impl Iterator<Item = (Option<RangeInclusive<u64>>, &'a [Sample])> {
    samples
        .chunk_by(move |_, next| !frame_resumes.contains(&next.tick))
        .flat_map(move |samples| {
            let mut previous_tick = None;
            sample_chunks(samples, rate).map(move |chunk| {
                let gap = previous_tick.map(|tick| tick..=chunk[0].tick);
                previous_tick = Some(chunk.last().unwrap().tick);
                (gap, chunk)
            })
        })
}

pub(crate) fn check_sample_order(samples: &[Sample]) -> Result<(), CaptureIssue> {
    if let Some(pair) = samples.windows(2).find(|w| w[0].tick >= w[1].tick) {
        return Err(CaptureIssue::UnorderedSamples {
            previous_tick: pair[0].tick,
            next_tick:     pair[1].tick,
        });
    }
    Ok(())
}

pub fn samples_in_ticks<'a>(samples: &'a [Sample], ticks: &Range<u64>) -> &'a [Sample] {
    let start = samples.partition_point(|sample| sample.tick < ticks.start);
    let end = samples.partition_point(|sample| sample.tick < ticks.end);
    &samples[start..end]
}

pub(super) struct CaptureSegment<'a> {
    pub samples: &'a [Sample],
    pub settings: CaptureSettings,
    epoch: Option<CaptureEpoch>,
    period_start: u64,
    period_end: u64,
    starts_after_sample_gap: bool,
}

impl CaptureSegment<'_> {
    fn ticks(&self) -> RangeInclusive<u64> {
        self.samples[0].tick..=self.samples.last().unwrap().tick
    }

    pub(super) fn intersects(&self, from: f64, to: f64) -> bool {
        intersects(self.samples[0].tick, self.samples.last().unwrap().tick, from, to)
    }

    /// На входе строго возрастающие тики меток всей записи.
    pub(super) fn keyphasor_ticks<'a>(&self, ticks: &'a [u64]) -> &'a [u64] {
        keyphasor_ticks_in_range(ticks, &self.ticks())
    }
}

/// Срез отсортированных меток между крайними сэмплами участка включительно.
pub(crate) fn keyphasor_ticks_in_range<'a>(ticks: &'a [u64], range: &RangeInclusive<u64>) -> &'a [u64] {
    let from = ticks.partition_point(|tick| tick < range.start());
    let to = ticks.partition_point(|tick| tick <= range.end());
    &ticks[from..to]
}

/// Области поиска между границами покрытия, периода и всеми известными
/// разрывами. Обе границы среза — реально полученные сэмплы.
pub(super) fn verified_segments<'a>(
    samples: &'a [Sample],
    capture: &RecordingCapture,
) -> Result<Vec<CaptureSegment<'a>>, CaptureIssue> {
    verified_segments_with_cuts(samples, capture).map(|(segments, _)| segments)
}

fn verified_segments_with_cuts<'a>(
    samples: &'a [Sample],
    capture: &RecordingCapture,
) -> Result<(Vec<CaptureSegment<'a>>, Vec<CaptureCut>), CaptureIssue> {
    let (Some(first), Some(last), Some(coverage)) =
        (samples.first(), samples.last(), &capture.journal_coverage)
    else {
        return Ok((Vec::new(), Vec::new()));
    };
    check_sample_order(samples)?;
    let search_end = if capture.ended_by_disconnect {
        last.tick
    } else {
        last.tick.saturating_add(1)
    };
    let bounds = coverage.start.max(first.tick)..coverage.end.min(search_end);
    let cuts = capture_cuts(capture, bounds.end);
    let continuous_spans = journal_spans(&cuts, bounds);
    let conflicts = epoch_settings_conflicts(capture);

    let mut segments = Vec::new();
    for (period, bounds) in period_spans(&capture.periods) {
        if period.epoch.is_some_and(|epoch| conflicts.contains_key(&epoch.0))
            || max_sample_step(period.sample_rate).is_none()
        {
            continue;
        }
        let first_span = continuous_spans.partition_point(|span| span.end <= bounds.start);
        for span in continuous_spans[first_span..]
            .iter()
            .take_while(|span| span.start < bounds.end)
        {
            let from = span.start.max(bounds.start);
            let to = span.end.min(bounds.end);
            let samples = samples_in_ticks(samples, &(from..to));
            for (index, samples) in sample_chunks(samples, period.sample_rate).enumerate() {
                segments.push(CaptureSegment {
                    samples,
                    settings: period.into(),
                    epoch: period.epoch,
                    period_start: bounds.start,
                    period_end: bounds.end,
                    starts_after_sample_gap: index > 0,
                });
            }
        }
    }
    Ok((segments, cuts))
}

pub enum VerifiedRangeStart {
    RecordingStart,
    UnconfirmedEdge,
    Boundary(CaptureIssue),
}

impl fmt::Display for VerifiedRangeStart {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::RecordingStart => f.write_str("начало записи подтверждено"),
            Self::UnconfirmedEdge => f.write_str("перед участком есть неподтверждённый край записи"),
            Self::Boundary(issue) => issue.fmt(f),
        }
    }
}

pub enum VerifiedRangeEnd {
    RecordingEnd,
    UnconfirmedEdge,
    Boundary(CaptureIssue),
}

impl fmt::Display for VerifiedRangeEnd {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::RecordingEnd => f.write_str("конец записи подтверждён"),
            Self::UnconfirmedEdge => f.write_str("после участка есть неподтверждённый край записи"),
            Self::Boundary(issue) => issue.fmt(f),
        }
    }
}

pub struct VerifiedCaptureRange {
    pub ticks:         RangeInclusive<u64>,
    pub sample_count:  usize,
    pub sample_rate:   SampleRateHz,
    pub pga:           u8,
    pub start_reasons: Vec<VerifiedRangeStart>,
    pub end_reason:    VerifiedRangeEnd,
}

impl VerifiedCaptureRange {
    pub fn actual_sample_rate(&self) -> Option<Hertz> {
        sample_rate_from_ticks(*self.ticks.start(), *self.ticks.end(), self.sample_count)
    }
}

/// Частота по числу интервалов между строго возрастающими тиками сэмплов.
pub(crate) fn sample_rate_from_ticks(first: u64, last: u64, sample_count: usize) -> Option<Hertz> {
    sample_rate_from_intervals(sample_count.saturating_sub(1), last - first)
}

pub(crate) fn sample_rate_from_intervals(interval_count: usize, elapsed_ticks: u64) -> Option<Hertz> {
    (elapsed_ticks != 0 && interval_count != 0)
        .then(|| Hertz::new(interval_count as f64 * SYSTIMER_HZ / elapsed_ticks as f64))
}

/// Тики первого и последнего сэмплов каждого участка поиска стационарных окон.
pub fn verified_capture_ranges(
    samples: &[Sample],
    capture: &RecordingCapture,
) -> Result<Vec<RangeInclusive<u64>>, CaptureIssue> {
    Ok(verified_segments(samples, capture)?
        .iter()
        .map(CaptureSegment::ticks)
        .collect())
}

/// Границы по крайним сэмплам и настройки каждого участка поиска стационарных окон.
pub fn verified_capture_ranges_with_settings(
    samples: &[Sample],
    capture: &RecordingCapture,
) -> Result<Vec<VerifiedCaptureRange>, CaptureIssue> {
    let (segments, cuts) = verified_segments_with_cuts(samples, capture)?;
    // Для начала участка важен конец разрыва. Вложенный разрыв или
    // несколько событий до первого пригодного сэмпла тоже видны в сводке.
    let mut cuts_by_end: Vec<_> = cuts.iter().collect();
    cuts_by_end.sort_by_key(|cut| (cut.ticks.end, cut.ticks.start));
    let mut cuts_by_end = cuts_by_end.into_iter().peekable();
    let mut previous = None::<&CaptureSegment<'_>>;
    Ok(segments
        .iter()
        .enumerate()
        .map(|(index, segment)| {
            let ticks = segment.ticks();
            let start = *ticks.start();
            let recording_start = samples[0].tick;
            let coverage_start = capture.journal_coverage.as_ref().unwrap().start;
            let mut start_reasons = Vec::new();
            let mut has_epoch_transition = false;
            if start == recording_start {
                start_reasons.push(VerifiedRangeStart::RecordingStart);
            } else if previous.is_none() && coverage_start > recording_start {
                start_reasons.push(VerifiedRangeStart::UnconfirmedEdge);
            }
            while let Some(cut) = cuts_by_end.next_if(|cut| cut.ticks.end <= start) {
                if start > recording_start && cut.ticks.end >= coverage_start {
                    has_epoch_transition |= matches!(
                        cut.issue,
                        CaptureIssue::Transition {
                            state: CaptureState::Armed { epoch, .. },
                            ..
                        } if segment.epoch == Some(epoch)
                    );
                    start_reasons.push(VerifiedRangeStart::Boundary(cut.issue.clone()));
                }
            }
            if let Some(before) = previous {
                let previous_tick = *before.ticks().end();
                if before.period_start != segment.period_start && !has_epoch_transition {
                    start_reasons.push(VerifiedRangeStart::Boundary(CaptureIssue::PeriodBoundary {
                        previous_sample_tick: previous_tick,
                        next_sample_tick:     segment.period_start,
                    }));
                }
                if segment.starts_after_sample_gap {
                    start_reasons.push(VerifiedRangeStart::Boundary(CaptureIssue::SampleGap {
                        previous_tick,
                        next_tick: start,
                    }));
                }
            }
            if start_reasons.is_empty() {
                start_reasons.push(VerifiedRangeStart::UnconfirmedEdge);
            }
            let end_reason = verified_range_end(
                segment,
                segments.get(index + 1),
                &cuts,
                capture,
                samples.last().unwrap().tick,
            );
            previous = Some(segment);
            VerifiedCaptureRange {
                ticks,
                sample_count: segment.samples.len(),
                sample_rate: segment.settings.sample_rate,
                pga: segment.settings.pga,
                start_reasons,
                end_reason,
            }
        })
        .collect())
}

fn verified_range_end(
    segment: &CaptureSegment<'_>,
    next: Option<&CaptureSegment<'_>>,
    cuts: &[CaptureCut],
    capture: &RecordingCapture,
    last_sample_tick: u64,
) -> VerifiedRangeEnd {
    let end = *segment.ticks().end();
    if end == last_sample_tick {
        return VerifiedRangeEnd::RecordingEnd;
    }
    if let Some(next) = next.filter(|next| next.starts_after_sample_gap) {
        return VerifiedRangeEnd::Boundary(CaptureIssue::SampleGap {
            previous_tick: end,
            next_tick:     next.samples[0].tick,
        });
    }

    // Причина конца — первый разрыв после последнего сэмпла до возобновления.
    // Кадровый разрыв начинается сразу после сэмпла, который ещё подтверждён.
    let coverage_end = capture.journal_coverage.as_ref().unwrap().end;
    let next_start = next.map_or(last_sample_tick, |next| next.samples[0].tick);
    let cut_index = cuts.partition_point(|cut| cut.ticks.start <= end);
    if let Some(cut) = cuts.get(cut_index)
        && cut.ticks.start <= next_start
        && cut.ticks.start < coverage_end
    {
        return VerifiedRangeEnd::Boundary(cut.issue.clone());
    }
    if let Some(next) = next {
        return VerifiedRangeEnd::Boundary(CaptureIssue::PeriodBoundary {
            previous_sample_tick: end,
            next_sample_tick:     next.period_start,
        });
    }
    if capture.ended_by_disconnect && last_sample_tick < coverage_end.min(segment.period_end) {
        return VerifiedRangeEnd::Boundary(CaptureIssue::Disconnected { last_sample_tick });
    }
    VerifiedRangeEnd::UnconfirmedEdge
}

/// Непрерывные диапазоны полученных периодов без пересечений.
pub fn period_spans(periods: &[ReceivedPeriod]) -> impl Iterator<Item = (&ReceivedPeriod, Range<u64>)> {
    let mut periods: Vec<_> = periods.iter().filter(|period| !period.ticks.is_empty()).collect();
    periods.sort_by_key(|period| *period.ticks.start());
    let mut previous_end = 0;
    let mut periods = periods.into_iter().peekable();
    std::iter::from_fn(move || {
        let period = periods.next()?;
        let end = period.ticks.end().saturating_add(1);
        let from = (*period.ticks.start()).max(previous_end);
        let to = periods.peek().map_or(end, |next| end.min(*next.ticks.start()));
        previous_end = previous_end.max(end);
        Some((period, from..to))
    })
    .filter(|(_, span)| !span.is_empty())
}

pub struct CaptureCut {
    /// Пустой диапазон означает переход в одном тике.
    pub ticks: Range<u64>,
    pub issue: CaptureIssue,
    pub(crate) pause_end_unknown: Option<UnknownPauseEnd>,
}

#[derive(Clone, Copy)]
pub(crate) enum UnknownPauseEnd {
    OmittedTransitions,
    UnconfirmedTail,
}

fn frame_gaps(capture: &RecordingCapture) -> impl Iterator<Item = &ReceivedFrameGap> {
    capture
        .frame_gaps
        .iter()
        .flatten()
        .filter(|gap| gap.before_tick < gap.after_tick)
}

pub fn frame_gap_resumes(capture: &RecordingCapture) -> HashSet<u64> {
    frame_gaps(capture).map(|gap| gap.after_tick).collect()
}

/// Границы непрерывного захвата по журналу прошивки и счётчику кадров приёмника.
pub fn capture_cuts(capture: &RecordingCapture, end_tick: u64) -> Vec<CaptureCut> {
    let mut cuts = journal_cuts(capture, end_tick);
    cuts.extend(frame_gaps(capture).map(|gap| {
        CaptureCut {
            // journal_spans оперирует целыми тиками и исключает правую границу.
            // Оба сэмпла по краям пропуска остаются в своих участках.
            ticks:             gap.before_tick + 1..gap.after_tick,
            issue:             CaptureIssue::FrameGap(gap.clone()),
            pause_end_unknown: None,
        }
    }));
    cuts.sort_unstable_by_key(|cut| cut.ticks.start);
    cuts
}

/// Известные разрывы и паузы, упорядоченные по начальному тику.
pub fn journal_cuts(capture: &RecordingCapture, end_tick: u64) -> Vec<CaptureCut> {
    let mut cuts = Vec::new();
    let mut transitions = Vec::new();
    for &event in &capture.events {
        match event {
            CaptureEvent::Transition { tick, state } => transitions.push((tick, Some(state))),
            CaptureEvent::Loss(loss) => {
                cuts.push(CaptureCut {
                    ticks:             loss.first_tick..loss.last_tick.saturating_add(1),
                    issue:             CaptureIssue::Loss(loss),
                    pause_end_unknown: None,
                })
            }
            CaptureEvent::JournalGap(gap) => {
                let end = gap.last_tick.saturating_add(1);
                cuts.push(CaptureCut {
                    ticks:             gap.first_tick..end,
                    issue:             CaptureIssue::JournalGap(gap),
                    pause_end_unknown: None,
                });
                if gap.omitted_transitions > 0 {
                    transitions.push((end, None));
                }
            }
        }
    }
    // После пропуска переходов состояние могло смениться. На следующем
    // тике период сэмплов уже можно использовать, если нет новой паузы.
    transitions.sort_by_key(|&(tick, state)| (tick, state.is_some()));
    let mut paused = None;
    for (tick, next_state) in transitions {
        if let Some((start, state)) = paused.take() {
            cuts.push(CaptureCut {
                ticks:             start..tick,
                issue:             CaptureIssue::Transition { tick: start, state },
                pause_end_unknown: next_state.is_none().then_some(UnknownPauseEnd::OmittedTransitions),
            });
        }
        match next_state {
            Some(state @ CaptureState::Paused(_)) => paused = Some((tick, state)),
            Some(state @ CaptureState::Armed { .. }) => {
                cuts.push(CaptureCut {
                    ticks:             tick..tick,
                    issue:             CaptureIssue::Transition { tick, state },
                    pause_end_unknown: None,
                })
            }
            None => {}
        }
    }
    if let Some((start, state)) = paused {
        // Для открытой паузы край записи задаёт длительность только при
        // подтверждённом журнале до этого края.
        let pause_end_unknown = capture
            .journal_coverage
            .as_ref()
            .is_none_or(|coverage| coverage.end < end_tick)
            .then_some(UnknownPauseEnd::UnconfirmedTail);
        cuts.push(CaptureCut {
            ticks: start..end_tick,
            issue: CaptureIssue::Transition { tick: start, state },
            pause_end_unknown,
        });
    }
    cuts.sort_unstable_by_key(|cut| cut.ticks.start);
    cuts
}

/// Пустой разрыв сохраняет тик начала новой эпохи. Непустые диапазоны
/// исключаются из непрерывных участков целиком.
pub fn journal_spans(cuts: &[CaptureCut], bounds: Range<u64>) -> Vec<Range<u64>> {
    let mut spans = Vec::new();
    let mut from = bounds.start;
    for cut in cuts
        .iter()
        .map(|cut| &cut.ticks)
        .take_while(|cut| cut.start < bounds.end)
    {
        if cut.start > from {
            spans.push(from..cut.start);
        }
        from = from.max(cut.end);
    }
    if from < bounds.end {
        spans.push(from..bounds.end);
    }
    spans
}

fn intersects(first: u64, last: u64, from: f64, to: f64) -> bool {
    first as f64 <= to && last as f64 >= from
}

fn check_events(capture: &RecordingCapture, from: f64, to: f64) -> Result<(), CaptureIssue> {
    let mut preceding_transition = None;
    let mut omitted_transitions_through = None;
    for &event in &capture.events {
        match event {
            // Переход в точке начала задаёт состояние внутри окна.
            CaptureEvent::Transition { tick, state } if tick as f64 <= from => {
                if preceding_transition.is_none_or(|(previous, _)| tick >= previous) {
                    preceding_transition = Some((tick, state));
                }
            }
            CaptureEvent::Transition { tick, state } if tick as f64 <= to => {
                return Err(CaptureIssue::Transition { tick, state });
            }
            CaptureEvent::Loss(loss) if intersects(loss.first_tick, loss.last_tick, from, to) => {
                return Err(CaptureIssue::Loss(loss));
            }
            CaptureEvent::JournalGap(gap) if intersects(gap.first_tick, gap.last_tick, from, to) => {
                return Err(CaptureIssue::JournalGap(gap));
            }
            CaptureEvent::JournalGap(gap) if gap.omitted_transitions > 0 && (gap.last_tick as f64) < from => {
                omitted_transitions_through = omitted_transitions_through.max(Some(gap.last_tick));
            }
            _ => {}
        }
    }
    if let Some((tick, state @ CaptureState::Paused(_))) = preceding_transition
        && omitted_transitions_through.is_none_or(|last| last < tick)
    {
        return Err(CaptureIssue::Transition { tick, state });
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn journal_gap_with_omitted_transitions_ends_previous_pause_after_its_last_tick() {
        let mut capture = RecordingCapture {
            periods:             Vec::new(),
            events:              vec![CaptureEvent::Transition {
                tick:  20,
                state: CaptureState::Paused(CapturePause::Retry),
            }],
            frame_gaps:          None,
            journal_coverage:    Some(10..90),
            ended_by_disconnect: false,
        };
        for omitted in [0, 1] {
            capture.events.truncate(1);
            capture.events.push(CaptureEvent::JournalGap(CaptureJournalGap {
                first_tick:          30,
                last_tick:           40,
                omitted_transitions: omitted,
                losses:              Default::default(),
            }));
            let mut expected = vec![10..20];
            if omitted > 0 {
                expected.push(41..90);
            }
            assert_eq!(journal_spans(&journal_cuts(&capture, 90), 10..90), expected);
        }
    }
}
