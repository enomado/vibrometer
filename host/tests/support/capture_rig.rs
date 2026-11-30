use std::f64::consts::TAU;

use vibro_protocol::{
    CaptureEpoch,
    CaptureEvent,
    CaptureFault,
    CaptureJournalGap,
    CaptureLoss,
    CaptureLossKind,
    CaptureLosses,
    CapturePause,
    CaptureState,
    Sample,
};
use vibro_types::{
    AdcCount,
    SampleRateHz,
};

use super::recording_file::{
    ReceivedFrameGap,
    ReceivedPeriod,
    Recording,
    RecordingCapture,
    SYSTIMER_HZ,
    Selection,
};

pub(super) const BASE: u64 = 1 << 32;
pub(super) const REV: u64 = 320_000;
pub(super) const BOUNDARY: u64 = BASE + 12 * REV;
pub(super) const END: u64 = BASE + 24 * REV;

pub(super) fn recording_with_gain_change() -> Recording {
    let periods = vec![
        ReceivedPeriod {
            epoch:       Some(CaptureEpoch(1)),
            sample_rate: SampleRateHz(2000),
            pga:         2,
            ticks:       BASE..=BOUNDARY - 8000,
        },
        ReceivedPeriod {
            epoch:       Some(CaptureEpoch(2)),
            sample_rate: SampleRateHz(1000),
            pga:         8,
            ticks:       BOUNDARY..=END,
        },
    ];
    let samples = periods
        .iter()
        .flat_map(|period| {
            let step = (SYSTIMER_HZ / period.sample_rate.as_f64()) as usize;
            period.ticks.clone().step_by(step).map(move |tick| {
                let angle = TAU * ((tick - BASE) % REV) as f64 / REV as f64;
                let signal = f64::from(period.pga) * 1200.0 * (angle - 0.6).cos();
                Sample {
                    tick,
                    flags: 0,
                    ch0: AdcCount(signal.round() as i32),
                    ch1: AdcCount((signal / 2.0).round() as i32),
                }
            })
        })
        .collect();
    Recording {
        samples,
        ticks_reconstructed: false,
        kp_ticks: (BASE..=END).step_by(REV as usize).collect(),
        pga: periods[0].pga,
        sample_rate: periods[0].sample_rate,
        capture: Some(RecordingCapture {
            periods,
            events: Vec::new(),
            frame_gaps: None,
            journal_coverage: Some(BASE..END + 1),
            ended_by_disconnect: false,
        }),
        filename: "gain-change.parquet".into(),
        selection: None,
    }
}

#[allow(dead_code)] // Общий численный сценарий для панели и balance.
pub(super) fn recording_with_run_sample_rate() -> (Recording, Selection) {
    let mut rec = recording_with_gain_change();
    // Полные обороты занимают BOUNDARY + REV … BOUNDARY + 11 * REV.
    // По одному отсчёту на каждом краю добавляют два интервала. Последний
    // из них удлинён на 4000 тиков, следующий отсчёт остаётся за окном.
    let last = BOUNDARY + 11 * REV + 16_000;
    let index = rec.samples.binary_search_by_key(&last, |sample| sample.tick).unwrap();
    rec.samples[index].tick += 4_000;
    let late = window_between(BOUNDARY + REV - 17_000, last + 9_000);
    (rec, late)
}

#[allow(dead_code)] // Общий сценарий для сводок в панели и CLI.
pub(super) fn recording_for_epoch_settings_conflict_summary(conflict: bool) -> Recording {
    let mut rec = recording_with_gain_change();
    let capture = rec.capture.as_mut().unwrap();
    if conflict {
        capture.events.push(CaptureEvent::Transition {
            tick:  BASE - 8000,
            state: CaptureState::Armed {
                epoch:       CaptureEpoch(1),
                sample_rate: SampleRateHz(3750),
                pga:         4,
            },
        });
    }
    capture.events.push(CaptureEvent::Transition {
        tick:  BOUNDARY,
        state: CaptureState::Armed {
            epoch:       CaptureEpoch(2),
            sample_rate: SampleRateHz(1000),
            pga:         8,
        },
    });
    rec
}

#[allow(dead_code)] // Общая проверка строк панели и CLI.
pub(super) fn assert_epoch_settings_conflict_rows<'a>(rows: impl Iterator<Item = &'a str>, conflict: bool) {
    let mut rows = rows.filter(|row| row.starts_with("Эпоха "));
    let first = rows.next().unwrap();
    let second = rows.next().unwrap();
    assert!(rows.next().is_none());
    assert!(first.starts_with("Эпоха 1 · PGA ×2 · 2000 Гц"), "{first}");
    assert!(second.starts_with("Эпоха 2 · PGA ×8 · 1000 Гц"), "{second}");
    assert!(!second.contains("расхождение настроек эпохи"), "{second}");
    if conflict {
        let armed_at = BASE - 8000;
        assert!(first.contains(&format!(
            "расхождение настроек эпохи 1 · кадры с тика {BASE}, PGA ×2, 2000 Гц · допуск DRDY на тике {armed_at}, PGA ×4, 3750 Гц"
        )), "{first}");
    } else {
        assert!(!first.contains("расхождение настроек эпохи"), "{first}");
        assert!(first.contains("интервал до первого сэмпла неизвестен"), "{first}");
    }
}

pub(super) fn recording_with_epoch_losses() -> Recording {
    let mut rec = recording_with_gain_change();
    let end_first = BOUNDARY - 8000;
    let point_loss = |tick, kind, count| {
        CaptureEvent::Loss(CaptureLoss {
            kind,
            count,
            first_tick: tick,
            last_tick: tick,
        })
    };
    rec.capture.as_mut().unwrap().events = vec![
        point_loss(end_first, CaptureLossKind::SampleQueue, 2),
        point_loss(BOUNDARY - 4000, CaptureLossKind::SampleSpi, 3),
        CaptureEvent::JournalGap(CaptureJournalGap {
            first_tick:          end_first,
            last_tick:           BOUNDARY,
            omitted_transitions: 1,
            losses:              CaptureLosses {
                sample_queue: 7,
                ..CaptureLosses::default()
            },
        }),
        point_loss(BOUNDARY, CaptureLossKind::SampleQueue, 5),
    ];
    rec
}

#[allow(dead_code)] // Общий сценарий для CLI и панели сводки.
pub(super) fn recording_with_epoch_frame_gaps() -> Recording {
    let mut rec = recording_with_gain_change();
    let capture = rec.capture.as_mut().unwrap();
    let unknown_start = END - 64_000;
    let last = &mut capture.periods[1];
    let unknown = ReceivedPeriod {
        epoch: None,
        ticks: unknown_start..=END,
        ..last.clone()
    };
    last.ticks = BOUNDARY..=unknown_start - 16_000;
    capture.periods.push(unknown);
    capture.frame_gaps = Some(
        [
            (2, BASE, BASE + 8_000),
            (5, BOUNDARY - 8_000, BOUNDARY),
            (3, BOUNDARY, BOUNDARY + 16_000),
            (7, unknown_start, unknown_start + 16_000),
        ]
        .map(|(missing_frames, before_tick, after_tick)| {
            ReceivedFrameGap {
                missing_frames,
                before_tick,
                after_tick,
            }
        })
        .into(),
    );
    rec
}

#[allow(dead_code)] // Один оракул для CLI и панели сводки.
pub(super) fn assert_epoch_frame_gap_rows<'a>(rows: impl Iterator<Item = &'a str>) {
    let actual: Vec<_> = rows
        .filter(|row| row.starts_with("Пропуски кадров TCP") || row.starts_with("Пропущено кадров данных"))
        .collect();
    assert_eq!(
        actual,
        [
            "Пропущено кадров данных · 17",
            "Пропуски кадров TCP · эпоха 1 · 2",
            "Пропуски кадров TCP · эпоха 2 · 3",
            "Пропуски кадров TCP без привязки к эпохе · 12",
        ]
    );
}

#[allow(dead_code)] // Общий сценарий для CLI и панели сводки.
pub(super) fn selected_frame_gap_cases() -> [(Recording, u64, u64, &'static str); 8] {
    let rec = recording_with_epoch_frame_gaps();
    let mut legacy = rec.clone();
    legacy.capture.as_mut().unwrap().frame_gaps = None;
    let mut no_gaps = rec.clone();
    no_gaps.capture.as_mut().unwrap().frame_gaps = Some(Vec::new());
    [
        (
            rec.clone(),
            BASE + 4_000,
            BOUNDARY,
            "5 · через края (полные счётчики) 2",
        ),
        (
            rec.clone(),
            BASE + 8_000,
            BOUNDARY - 8_000,
            "0 · через края (полные счётчики) 0",
        ),
        (
            rec.clone(),
            BOUNDARY - 8_000,
            BOUNDARY + 16_000,
            "8 · через края (полные счётчики) 0",
        ),
        (
            rec.clone(),
            BASE + 4_000,
            END - 56_000,
            "8 · через края (полные счётчики) 9",
        ),
        (
            rec.clone(),
            BOUNDARY + 8_000,
            BOUNDARY + 8_000,
            "0 · через края (полные счётчики) 3",
        ),
        (rec, BOUNDARY, BOUNDARY, "0 · через края (полные счётчики) 0"),
        (no_gaps, BASE, END, "0 · через края (полные счётчики) 0"),
        (legacy, BASE, END, "неизвестно"),
    ]
}

#[allow(dead_code)] // Один оракул для CLI и панели сводки.
pub(super) fn assert_selected_frame_gap_row<'a>(rows: impl Iterator<Item = &'a str>, expected: &str) {
    let rows: Vec<_> = rows
        .filter_map(|row| row.strip_prefix("Пропущено кадров TCP в выделении · "))
        .collect();
    assert_eq!(rows, [expected]);
}

pub(super) fn recording_with_epoch_verified_duration() -> Recording {
    let mut rec = recording_with_gain_change();
    let missing_tick = BOUNDARY + 32_000;
    rec.samples.retain(|sample| sample.tick != missing_tick);
    let capture = rec.capture.as_mut().unwrap();
    let second = &mut capture.periods[1];
    second.ticks = BOUNDARY..=END - 16_000;
    let singleton = ReceivedPeriod {
        epoch: Some(CaptureEpoch(3)),
        ticks: END..=END,
        ..second.clone()
    };
    capture.periods.push(singleton);
    capture.frame_gaps = Some(vec![ReceivedFrameGap {
        missing_frames: 1,
        before_tick:    missing_tick - 16_000,
        after_tick:     missing_tick + 16_000,
    }]);
    rec
}

pub(super) fn assert_epoch_verified_duration_rows<'a>(rows: impl Iterator<Item = &'a str>) {
    let epochs: Vec<_> = rows.filter(|row| row.starts_with("Эпоха ")).collect();
    assert_eq!(epochs.len(), 3, "{epochs:?}");
    for (index, (row, expected)) in epochs
        .into_iter()
        .zip([
            "0.239500 с · 100.00 % времени эпохи",
            // 0,239 с между крайними сэмплами за вычетом 0,002 с пропуска кадров.
            "0.237000 с · 99.16 % времени эпохи",
            "0.000000 с · доля времени эпохи неопределённа",
        ])
        .enumerate()
    {
        assert!(row.starts_with(&format!("Эпоха {} ·", index + 1)), "{row}");
        assert!(
            row.contains(&format!("Длительность подтверждённых участков · {expected} ·")),
            "{row}"
        );
    }
}

#[allow(dead_code)] // Общий сценарий для CLI и панели сводки.
pub(super) fn recording_with_epoch_journal_coverage() -> Recording {
    let mut rec = recording_with_epoch_verified_duration();
    let capture = rec.capture.as_mut().unwrap();
    capture.journal_coverage = Some(BASE + 1_916_000..END + 1);
    capture.events.push(CaptureEvent::JournalGap(CaptureJournalGap {
        first_tick:          BASE + 2_000_000,
        last_tick:           BASE + 2_038_319,
        omitted_transitions: 1,
        losses:              CaptureLosses::default(),
    }));
    // Границы метаданных шире интервала между крайними сэмплами.
    capture.periods[0].ticks = BASE - 8000..=BOUNDARY - 4000;
    rec
}

#[allow(dead_code)] // Общий сценарий для CLI и графика.
pub(super) fn selected_journal_coverage_fixture() -> (Recording, [(u64, u64, &'static str); 4]) {
    let mut rec = recording_with_gain_change();
    rec.kp_ticks.clear();
    let capture = rec.capture.as_mut().unwrap();
    capture.journal_coverage = Some(BASE + 16_000..END + 1);
    capture.events.push(CaptureEvent::JournalGap(CaptureJournalGap {
        first_tick:          BASE + 64_000,
        last_tick:           BASE + 95_999,
        omitted_transitions: 1,
        losses:              CaptureLosses::default(),
    }));
    let windows = [
        (BASE + 96_000, BASE + 160_000, "0.004000000 с · 100.00 % окна"),
        (BASE + 32_000, BASE + 160_000, "0.006000000 с · 75.00 % окна"),
        (BASE, BASE + 32_000, "0.001000000 с · 50.00 % окна"),
        (
            BASE + 16_000,
            BASE + 16_000,
            "0.000000000 с · доля окна неопределённа",
        ),
    ];
    (rec, windows)
}

#[allow(dead_code)] // Общий сценарий для CLI и графика.
pub(super) fn selected_longest_unconfirmed_journal_fixture() -> (Recording, [(u64, u64, String); 4]) {
    let mut rec = recording_with_gain_change();
    rec.kp_ticks.clear();
    let capture = rec.capture.as_mut().unwrap();
    for start in [BASE + 32_000, BASE + 80_000] {
        capture.events.push(CaptureEvent::JournalGap(CaptureJournalGap {
            first_tick:          start,
            last_tick:           start + 31_999,
            omitted_transitions: 1,
            losses:              CaptureLosses::default(),
        }));
    }
    let row = |from, to, duration| format!("тики {}–{} · {duration}", BASE + from, BASE + to);
    let windows = [
        (
            BASE + 40_000,
            BASE + 96_000,
            row(40_000, 64_000, "24000 тиков (0.001500000 с)"),
        ),
        (
            BASE + 48_000,
            BASE + 100_000,
            row(80_000, 100_000, "20000 тиков (0.001250000 с)"),
        ),
        (
            BASE + 48_000,
            BASE + 96_000,
            row(48_000, 64_000, "16000 тиков (0.001000000 с)"),
        ),
        (BASE + 64_000, BASE + 80_000, "0 тиков (0.000000000 с)".into()),
    ];
    (rec, windows)
}

#[allow(dead_code)] // Общий сценарий для CLI и графика.
pub(super) fn selected_epoch_journal_coverage_fixture() -> (Recording, u64, u64) {
    let mut rec = recording_with_gain_change();
    let from = BOUNDARY - 72_000;
    let to = BOUNDARY + 64_000;
    rec.selection = Some(window_between(from, to));
    let capture = rec.capture.as_mut().unwrap();
    capture.events.push(CaptureEvent::JournalGap(CaptureJournalGap {
        first_tick:          BOUNDARY - 64_000,
        last_tick:           BOUNDARY - 32_001,
        omitted_transitions: 1,
        losses:              CaptureLosses::default(),
    }));
    (rec, from, to)
}

#[allow(dead_code)] // Численный оракул для панели и CLI.
pub(super) fn assert_selected_epoch_journal_coverage_rows<'a>(rows: impl Iterator<Item = &'a str>) {
    const TOTAL: &str = "Подтверждённое покрытие журнала в выделении · ";
    const EPOCH: &str = "Подтверждённое покрытие журнала в выделении по эпохе · ";
    let mut rows = rows.filter(|row| row.starts_with(TOTAL) || row.starts_with(EPOCH));
    // Общее окно включает 8000 тиков между эпохами, покрытых журналом.
    assert_eq!(
        rows.next(),
        Some("Подтверждённое покрытие журнала в выделении · 0.006500000 с · 76.47 % окна")
    );
    let first = format!(
        "{EPOCH}эпоха 1 · тики {}–{} · 0.002000000 с · 50.00 % части эпохи",
        BOUNDARY - 72_000,
        BOUNDARY - 8_000,
    );
    let second = format!(
        "{EPOCH}эпоха 2 · тики {BOUNDARY}–{} · 0.004000000 с · 100.00 % части эпохи",
        BOUNDARY + 64_000,
    );
    assert_eq!(rows.next(), Some(first.as_str()));
    assert_eq!(rows.next(), Some(second.as_str()));
    assert_eq!(rows.next(), None);
}

#[allow(dead_code)] // Общий оракул для CLI и графика.
pub(super) fn selected_epoch_journal_sample_count_cases()
-> [(Recording, u64, u64, &'static [&'static str]); 3] {
    let (mut rec, from, to) = selected_epoch_journal_coverage_fixture();
    rec.capture.as_mut().unwrap().journal_coverage = Some(BASE..to);
    let legacy = legacy_recording(&rec);
    [
        // Первый отсчёт лежит ровно на левом краю выделения, последний —
        // на правом краю выделения и уже за пределом журнала [BASE, to).
        (
            rec.clone(),
            from,
            to,
            &[
                "Сэмплы в выделении · с подтверждённым журналом 9 · вне покрытия 5",
                "Сэмплы в выделении по эпохе · эпоха 1 · с подтверждённым журналом 5 · вне покрытия 4",
                "Сэмплы в выделении по эпохе · эпоха 2 · с подтверждённым журналом 4 · вне покрытия 1",
            ],
        ),
        (
            rec,
            BOUNDARY + 1,
            BOUNDARY + 15_999,
            &["Сэмплы в выделении · с подтверждённым журналом 0 · вне покрытия 0"],
        ),
        (
            legacy,
            from,
            BOUNDARY - 8000,
            &["Сэмплы в выделении · с подтверждённым журналом 0 · вне покрытия 9"],
        ),
    ]
}

#[allow(dead_code)] // Общий оракул для CLI и графика.
pub(super) fn selected_journal_keyphasor_count_cases() -> [(Recording, u64, u64, &'static str); 3] {
    let mut rec = recording_with_gain_change();
    let capture = rec.capture.as_mut().unwrap();
    capture.journal_coverage = Some(BASE + 32_000..BASE + 144_000);
    capture.events.push(CaptureEvent::JournalGap(CaptureJournalGap {
        first_tick:          BASE + 64_000,
        last_tick:           BASE + 95_999,
        omitted_transitions: 1,
        losses:              CaptureLosses::default(),
    }));
    // Метки лежат на обоих краях выделения, на обеих границах выгрузки
    // и по обе стороны каждого края пробела. Часть меток между сэмплами.
    rec.kp_ticks = [
        15_999, 16_000, 31_999, 32_000, 63_999, 64_000, 95_999, 96_000, 143_999, 144_000, 144_001,
    ]
    .map(|offset| BASE + offset)
    .into();
    for sample in &mut rec.samples {
        if [8_000, 16_000, 48_000, 144_000, 152_000].contains(&(sample.tick - BASE)) {
            sample.flags = Sample::KEYPHASOR_FLAG;
        }
    }
    let mut legacy = legacy_recording(&rec);
    legacy.kp_ticks.clear();
    [
        (rec.clone(), BASE + 16_000, BASE + 144_000, "4 · вне покрытия 5"),
        (rec, BASE + 32_000, BASE + 96_000, "3 · вне покрытия 2"),
        (legacy, BASE + 16_000, BASE + 144_000, "0 · вне покрытия 3"),
    ]
}

#[allow(dead_code)] // Общий оракул для CLI и графика.
pub(super) fn selected_journal_loss_count_cases() -> [(Recording, u64, u64, &'static [&'static str]); 5] {
    let mut rec = recording_with_gain_change();
    let (from, to) = (BASE + 32_000, BASE + 128_000);
    let loss = |kind, count, first_tick, last_tick| {
        CaptureEvent::Loss(CaptureLoss {
            kind,
            count,
            first_tick,
            last_tick,
        })
    };
    rec.capture.as_mut().unwrap().events = vec![
        loss(CaptureLossKind::SampleSpi, 11, from - 8_000, from + 8_000),
        loss(CaptureLossKind::DrdyTimeout, 23, from - 100, to + 100),
        loss(CaptureLossKind::SampleQueue, 101, from - 1, from - 1),
        loss(CaptureLossKind::SampleQueue, 2, from, from),
        loss(CaptureLossKind::SampleSpi, 7, from + 8_000, from + 9_000),
        CaptureEvent::JournalGap(CaptureJournalGap {
            first_tick:          from + 16_000,
            last_tick:           from + 24_000,
            omitted_transitions: 1,
            losses:              CaptureLosses {
                keyphasor_queue: 19,
                ..CaptureLosses::default()
            },
        }),
        loss(CaptureLossKind::SampleQueue, 3, to, to),
        CaptureEvent::JournalGap(CaptureJournalGap {
            first_tick:          to,
            last_tick:           to + 16_000,
            omitted_transitions: 1,
            losses:              CaptureLosses {
                sample_queue: 13,
                sample_untimed: 17,
                ..CaptureLosses::default()
            },
        }),
        loss(CaptureLossKind::SampleQueue, 103, to + 1, to + 1),
    ];
    let legacy = legacy_recording(&rec);
    let mut no_journal = recording_with_gain_change();
    no_journal.capture.as_mut().unwrap().journal_coverage = None;
    let unknown = &["Число потерь в выделении неизвестно"];
    const TITLE: &str = "Потери, учтённые журналом в выделении";
    const BOUNDARY_NOTE: &str = "В скобках указаны полные счётчики интервалов через границы выделения. Их вклад в выделении неизвестен.";
    [
        (
            rec.clone(),
            from,
            to,
            &[
                TITLE,
                BOUNDARY_NOTE,
                "Очередь сэмплов · 5 (13)",
                "Очередь меток оборота · 19",
                "Ошибки RDATA · 7 (11)",
                "Отсчёты без тика · 0 (17)",
                "Таймауты DRDY · 0 (23)",
            ],
        ),
        (
            rec.clone(),
            from,
            from,
            &[
                TITLE,
                BOUNDARY_NOTE,
                "Очередь сэмплов · 2",
                "Очередь меток оборота · 0",
                "Ошибки RDATA · 0 (11)",
                "Отсчёты без тика · 0",
                "Таймауты DRDY · 0 (23)",
            ],
        ),
        (
            rec,
            BASE + REV,
            BASE + 2 * REV,
            &[
                TITLE,
                "Очередь сэмплов · 0",
                "Очередь меток оборота · 0",
                "Ошибки RDATA · 0",
                "Отсчёты без тика · 0",
                "Таймауты DRDY · 0",
            ],
        ),
        (legacy, from, to, unknown),
        (no_journal, from, to, unknown),
    ]
}

#[allow(dead_code)] // Общая проверка строк панели и CLI.
pub(super) fn assert_selected_journal_loss_rows<'a>(rows: impl Iterator<Item = &'a str>, expected: &[&str]) {
    let rows: Vec<_> = rows
        .skip_while(|row| !row.starts_with(expected[0]))
        .take(expected.len())
        .collect();
    assert_eq!(rows, expected);
}

#[allow(dead_code)] // Общая проверка строк CLI и панели сводки.
pub(super) fn assert_epoch_journal_coverage_rows<'a>(rows: impl Iterator<Item = &'a str>) {
    const PREFIX: &str = "Подтверждённое покрытие журнала · ";
    let mut rows = rows.filter(|row| row.starts_with("Эпоха ") || row.starts_with(PREFIX));
    // Из 3 832 000 тиков первой эпохи покрыта половина за вычетом 38 320 тиков.
    // Пропуск TCP во второй эпохе не прерывает покрытие журнала.
    for (index, expected) in [
        "49.00 % времени эпохи",
        "100.00 % времени эпохи",
        "доля времени эпохи неопределённа",
    ]
    .into_iter()
    .enumerate()
    {
        assert!(rows.next().unwrap().starts_with(&format!("Эпоха {} ·", index + 1)));
        assert_eq!(rows.next().and_then(|row| row.strip_prefix(PREFIX)), Some(expected));
    }
    assert!(rows.next().is_none());
}

#[allow(dead_code)] // Общий сценарий для CLI и панели сводки.
pub(super) fn recording_with_epoch_journal_gaps() -> Recording {
    let mut rec = recording_with_gain_change();
    let capture = rec.capture.as_mut().unwrap();
    let [first, second] = capture.periods.as_slice() else {
        unreachable!("синтетическая запись содержит две настройки АЦП");
    };
    let middle_second = BOUNDARY + 6 * REV;
    capture.periods = [
        // Метаданные на стыке шире диапазона реально принятых сэмплов.
        (first, BASE..=BOUNDARY - 4_000),
        (second, BOUNDARY - 3_000..=middle_second - 16_000),
        (second, middle_second..=END),
    ]
    .into_iter()
    .enumerate()
    .map(|(index, (period, ticks))| {
        ReceivedPeriod {
            epoch: Some(CaptureEpoch(index as u32 + 1)),
            ticks,
            ..period.clone()
        }
    })
    .collect();
    capture.events = [
        BASE + 32_000..BASE + 64_000,
        BASE + 96_000..BASE + 128_000,
        BOUNDARY - 40_000..BOUNDARY + 48_000,
    ]
    .map(|gap| {
        CaptureEvent::JournalGap(CaptureJournalGap {
            first_tick:          gap.start,
            last_tick:           gap.end - 1,
            omitted_transitions: 1,
            losses:              CaptureLosses::default(),
        })
    })
    .into();
    rec
}

#[allow(dead_code)] // Общая проверка строк CLI и панели сводки.
pub(super) fn assert_epoch_longest_unconfirmed_journal_rows<'a>(rows: impl Iterator<Item = &'a str>) {
    const PREFIX: &str = "Самый длинный интервал без подтверждённого покрытия журнала в эпохе · ";
    let mut rows = rows.filter(|row| row.starts_with("Эпоха ") || row.starts_with(PREFIX));
    for (index, expected) in [
        format!(
            "тики {}–{} · 32000 тиков (0.002000000 с)",
            BASE + 32_000,
            BASE + 64_000
        ),
        format!(
            "тики {BOUNDARY}–{} · 48000 тиков (0.003000000 с)",
            BOUNDARY + 48_000
        ),
        "0 тиков (0.000000000 с)".into(),
    ]
    .into_iter()
    .enumerate()
    {
        assert!(
            rows.next()
                .unwrap()
                .starts_with(&format!("Эпоха {} ·", index + 1))
        );
        assert_eq!(
            rows.next().and_then(|row| row.strip_prefix(PREFIX)),
            Some(expected.as_str())
        );
    }
    assert!(rows.next().is_none());
}

pub(super) const LONGEST_VERIFIED_BOUNDS: [(u64, u64, &str); 2] = [
    (
        BASE + REV + 8_000,
        BOUNDARY - 8_000,
        "3504000 тиков (0.219000000 с)",
    ),
    (
        BOUNDARY,
        BOUNDARY + 6 * REV - 16_000,
        "1904000 тиков (0.119000000 с)",
    ),
];

pub(super) fn recording_with_epoch_longest_verified_range() -> Recording {
    let mut rec = recording_with_gain_change();
    let gaps = [(BASE + REV, 8_000), (BOUNDARY + 6 * REV, 16_000)];
    rec.samples
        .retain(|sample| gaps.iter().all(|&(missing, _)| sample.tick != missing));
    rec.capture.as_mut().unwrap().frame_gaps = Some(
        gaps.into_iter()
            .map(|(missing, step)| {
                ReceivedFrameGap {
                    missing_frames: 1,
                    before_tick:    missing - step,
                    after_tick:     missing + step,
                }
            })
            .collect(),
    );
    rec
}

pub(super) fn recording_with_capture_pauses() -> Recording {
    let mut rec = recording_with_gain_change();
    let pause = BOUNDARY - 32_000;
    rec.samples
        .retain(|sample| sample.tick < pause || sample.tick >= BOUNDARY);
    let capture = rec.capture.as_mut().unwrap();
    capture.periods[0].ticks = BASE..=pause - 8_000;
    capture.events = vec![
        CaptureEvent::Transition {
            tick:  pause,
            state: CaptureState::Paused(CapturePause::Reconfiguration),
        },
        CaptureEvent::Transition {
            tick:  BOUNDARY,
            state: CaptureState::Armed {
                epoch:       CaptureEpoch(2),
                sample_rate: SampleRateHz(1000),
                pga:         8,
            },
        },
        CaptureEvent::Transition {
            tick:  END - 8_000,
            state: CaptureState::Paused(CapturePause::Reconfiguration),
        },
    ];
    rec
}

#[allow(dead_code)] // Общие сценарии сводки для панели и CLI.
pub(super) fn verified_capture_fraction_cases() -> [(Recording, &'static str); 3] {
    let continuous = |count| {
        let mut rec = recording_with_gain_change();
        rec.samples.truncate(count);
        rec.kp_ticks.clear();
        let last = rec.samples.last().unwrap().tick;
        let capture = rec.capture.as_mut().unwrap();
        capture.periods.truncate(1);
        capture.periods[0].ticks = BASE..=last;
        capture.journal_coverage = Some(BASE..last + 1);
        rec
    };
    [
        (continuous(9), "0.004000 с · 100.00 % времени записи"),
        // Между краями записи 0,480 с. Подтверждено 0,2375 с до паузы и 0,239 с после.
        (
            recording_with_capture_pauses(),
            "0.476500 с · 99.27 % времени записи",
        ),
        (continuous(1), "0.000000 с · доля времени записи неопределённа"),
    ]
}

#[allow(dead_code)] // Общие сценарии сводки для панели и CLI.
pub(super) fn verified_range_start_reason_cases() -> [(Recording, Vec<String>); 3] {
    let mut rec = recording_with_capture_pauses();
    let frame_sample = BASE + 24_000;
    let late_sample = BOUNDARY + 32_000;
    rec.samples
        .retain(|sample| ![frame_sample, late_sample].contains(&sample.tick));
    let capture = rec.capture.as_mut().unwrap();
    capture.frame_gaps = Some(vec![ReceivedFrameGap {
        missing_frames: 1,
        before_tick:    frame_sample - 8_000,
        after_tick:     frame_sample + 8_000,
    }]);
    capture.events.push(CaptureEvent::Loss(CaptureLoss {
        kind:       CaptureLossKind::SampleQueue,
        first_tick: frame_sample,
        last_tick:  frame_sample,
        count:      1,
    }));
    let with_pause = |coverage_start, first_reason: &str| {
        let mut rec = rec.clone();
        rec.capture.as_mut().unwrap().journal_coverage = Some(coverage_start..END + 1);
        let reasons = [
            first_reason.into(),
            format!(
                "переполнение очереди сэмплов (1) на тиках {frame_sample}–{frame_sample} · пропуск кадров данных (1), тики соседних сэмплов {}–{}",
                frame_sample - 8_000,
                frame_sample + 8_000
            ),
            format!(
                "пауза захвата (смена настроек), тик {} · начало эпохи захвата, тик {BOUNDARY}",
                BOUNDARY - 32_000,
            ),
            format!(
                "разрыв между сэмплами на тиках {}–{}",
                late_sample - 16_000,
                late_sample + 16_000
            ),
        ];
        (rec, reasons.map(|reason| format!("Начало участка · {reason}")).into())
    };
    [
        with_pause(BASE, "начало записи подтверждено"),
        with_pause(BASE + 1, "перед участком есть неподтверждённый край записи"),
        (
            recording_with_gain_change(),
            vec![
                "Начало участка · начало записи подтверждено".into(),
                format!(
                    "Начало участка · смена эпохи или настроек, первый сэмпл нового периода на тике {BOUNDARY}"
                ),
            ],
        ),
    ]
}

pub(super) fn verified_range_end_reason_cases() -> [(Recording, Vec<(u64, u64, String)>); 3] {
    let mut rec = recording_with_capture_pauses();
    let missing_frame = BASE + 24_000;
    let missing_sample = BOUNDARY + 32_000;
    rec.samples
        .retain(|sample| ![missing_frame, missing_sample].contains(&sample.tick));
    let capture = rec.capture.as_mut().unwrap();
    capture.events.pop(); // Оставляем паузу между эпохами и штатный конец записи.
    let frame_before = missing_frame - 8_000;
    let frame_after = missing_frame + 8_000;
    capture.frame_gaps = Some(vec![ReceivedFrameGap {
        missing_frames: 1,
        before_tick:    frame_before,
        after_tick:     frame_after,
    }]);
    let sample_before = missing_sample - 16_000;
    let sample_after = missing_sample + 16_000;
    let pause = BOUNDARY - 32_000;
    let local_reasons = vec![
        (
            BASE,
            frame_before,
            format!("пропуск кадров данных (1), тики соседних сэмплов {frame_before}–{frame_after}"),
        ),
        (
            frame_after,
            pause - 8_000,
            format!("пауза захвата (смена настроек), тик {pause}"),
        ),
        (
            BOUNDARY,
            sample_before,
            format!("разрыв между сэмплами на тиках {sample_before}–{sample_after}"),
        ),
        (sample_after, END, "конец записи подтверждён".into()),
    ];

    let mut disconnected = recording_with_gain_change();
    disconnected.capture.as_mut().unwrap().ended_by_disconnect = true;
    let mut unconfirmed = recording_with_gain_change();
    unconfirmed.capture.as_mut().unwrap().journal_coverage = Some(BASE..END - 16_000);
    let terminal = |last, reason| {
        vec![
            (
                BASE,
                BOUNDARY - 8_000,
                format!("смена эпохи или настроек, первый сэмпл нового периода на тике {BOUNDARY}"),
            ),
            (BOUNDARY, last, reason),
        ]
    };
    [
        (rec, local_reasons),
        (
            disconnected,
            terminal(END - 16_000, format!("запись прервана обрывом связи, последний сэмпл на тике {END}")),
        ),
        (
            unconfirmed,
            terminal(END - 32_000, "после участка есть неподтверждённый край записи".into()),
        ),
    ]
}

pub(super) fn assert_verified_range_end_rows<'a>(
    rows: impl Iterator<Item = &'a str>,
    expected: &[(u64, u64, String)],
) {
    let mut rows = rows.filter(|row| {
        (row.as_bytes().first().is_some_and(u8::is_ascii_digit) && row.contains(" · тики сэмплов "))
            || row.starts_with("Конец участка · ")
    });
    for (from, to, reason) in expected {
        let bounds = rows.next().expect("строка границ подтверждённого участка");
        assert!(bounds.contains(&format!(" · тики сэмплов {from}–{to} · ")), "{bounds}");
        assert_eq!(rows.next(), Some(format!("Конец участка · {reason}").as_str()));
    }
    assert_eq!(rows.next(), None);
}

#[allow(dead_code)] // Общий сценарий сводки захвата для панели и CLI.
pub(super) fn verified_range_keyphasor_count_cases() -> [Recording; 2] {
    let mut rec = recording_with_gain_change();
    let missing_tick = BASE + 24_000;
    rec.samples.retain(|sample| sample.tick != missing_tick);
    rec.capture.as_mut().unwrap().frame_gaps = Some(vec![ReceivedFrameGap {
        missing_frames: 1,
        before_tick:    BASE + 16_000,
        after_tick:     BASE + 32_000,
    }]);

    let mut legacy = rec.clone();
    legacy.kp_ticks.clear();
    for sample in &mut legacy.samples {
        if [BASE, BASE + 16_000, END].contains(&sample.tick) {
            sample.flags = Sample::KEYPHASOR_FLAG;
        }
    }
    rec.kp_ticks = vec![
        BASE - 1,
        BASE,
        BASE + 16_000,
        missing_tick,
        BOUNDARY - 1,
        END,
        END + 1,
    ];
    [rec, legacy]
}

#[allow(dead_code)] // Общая проверка строк панели и CLI.
pub(super) fn assert_verified_range_keyphasor_counts<'a>(rows: impl Iterator<Item = &'a str>) {
    let mut rows = rows.filter(|row| {
        row.as_bytes().first().is_some_and(u8::is_ascii_digit) && row.contains(" · тики сэмплов ")
    });
    for (from, to, count) in [
        (BASE, BASE + 16_000, "2"),
        (BASE + 32_000, BOUNDARY - 8_000, "0"),
        (BOUNDARY, END, "1"),
    ] {
        let row = rows.next().expect("строка подтверждённого участка");
        assert!(row.contains(&format!(" · тики сэмплов {from}–{to} · ")), "{row}");
        let (_, counts) = row.split_once(" · меток оборота ").expect("число меток оборота");
        assert_eq!(counts.split(" · ").next(), Some(count), "{row}");
    }
    assert_eq!(rows.next(), None);
}

#[allow(dead_code)] // Сценарий используется в тестах панели и CLI.
pub(super) fn recording_with_epoch_keyphasor_counts() -> Recording {
    let mut rec = recording_with_capture_pauses();
    let before_pause = BOUNDARY - 40_000;
    rec.kp_ticks = vec![
        BASE - 1,
        BASE,
        before_pause,
        BOUNDARY - 32_000,
        BOUNDARY - 1,
        BOUNDARY,
        END,
        END + 1,
    ];
    rec
}

#[allow(dead_code)] // Общий сценарий сводки захвата для CLI и приёмника.
pub(super) fn recording_with_epoch_keyphasor_intervals() -> Recording {
    let mut rec = recording_with_capture_pauses();
    // В первой эпохе пропущена одна метка, во второй две подряд.
    // Оставшийся разрыв между эпохами длиннее обоих максимумов.
    rec.kp_ticks.retain(|&tick| {
        if tick < BOUNDARY {
            tick <= BASE + 4 * REV && tick != BASE + 2 * REV
        } else {
            !(END - 3 * REV..END - REV).contains(&tick)
        }
    });
    let boundary_mark = rec.kp_ticks.partition_point(|&tick| tick < BOUNDARY);
    rec.kp_ticks.insert(boundary_mark, BOUNDARY - 1);

    let periods = &mut rec.capture.as_mut().unwrap().periods;
    let mut last = periods[1].clone();
    periods[1].ticks = BOUNDARY..=END - 16_000;
    last.epoch = Some(CaptureEpoch(3));
    last.ticks = END..=END;
    periods.push(last);
    rec
}

#[allow(dead_code)] // Общий сценарий сводки захвата для CLI и приёмника.
pub(super) fn recording_with_shortest_sample_intervals() -> Recording {
    let mut rec = recording_with_gain_change();
    let boundary = rec.samples.partition_point(|sample| sample.tick < BOUNDARY);
    let first_pair = rec.samples.partition_point(|sample| sample.tick <= BASE + REV);
    rec.samples[first_pair].tick = BASE + REV + 4_000;
    rec.samples[boundary + 1].tick = BOUNDARY + 12_000;
    // На стыке эпох интервал в 1000 тиков короче обоих минимумов.
    rec.samples[boundary - 1].tick = BOUNDARY - 1_000;

    let periods = &mut rec.capture.as_mut().unwrap().periods;
    periods[0].ticks = BASE..=BOUNDARY - 1_000;
    let mut last = periods[1].clone();
    periods[1].ticks = BOUNDARY..=END - 16_000;
    last.epoch = Some(CaptureEpoch(3));
    last.ticks = END..=END;
    periods.push(last);
    rec
}

#[allow(dead_code)] // Общий сценарий сводки захвата для CLI и приёмника.
pub(super) fn recording_with_epoch_saturation_counts() -> Recording {
    let mut rec = recording_with_gain_change();
    let boundary = rec.samples.partition_point(|sample| sample.tick < BOUNDARY);
    let min = -8_388_608;
    let max = 8_388_607;
    rec.samples[0].ch0 = AdcCount(min);
    for (sample, (ch0, ch1)) in rec.samples[boundary - 2..boundary + 2].iter_mut().zip([
        (min + 1, max),
        (max, min + 1),
        (min, max),
        (max - 1, min),
    ]) {
        sample.ch0 = AdcCount(ch0);
        sample.ch1 = AdcCount(ch1);
    }
    // В промежуточной конфигурации DRDY допущен, но ни одного сэмпла не принято.
    let capture = rec.capture.as_mut().unwrap();
    capture.periods[1].epoch = Some(CaptureEpoch(3));
    capture.events = [(BOUNDARY - 4000, 2, 500, 4), (BOUNDARY, 3, 1000, 8)]
        .map(|(tick, epoch, rate, pga)| {
            CaptureEvent::Transition {
                tick,
                state: CaptureState::Armed {
                    epoch: CaptureEpoch(epoch),
                    sample_rate: SampleRateHz(rate),
                    pga,
                },
            }
        })
        .into();
    rec
}

#[allow(dead_code)] // Общий эталон строк эпох для CLI и приёмника.
pub(super) fn assert_epoch_saturation_rows<'a>(rows: impl Iterator<Item = &'a str>) {
    let epochs = rows.filter(|row| row.starts_with("Эпоха ")).collect::<Vec<_>>();
    let expected = [(1, 2, 2, 1), (2, 4, 0, 0), (3, 8, 1, 2)];
    assert_eq!(epochs.len(), expected.len());
    for (row, (epoch, pga, ch0, ch1)) in epochs.into_iter().zip(expected) {
        assert!(row.starts_with(&format!("Эпоха {epoch} · PGA ×{pga} ·")), "{row}");
        assert!(
            row.contains(&format!("· предельные коды ADS1256 · ch0 {ch0} · ch1 {ch1} ·")),
            "{row}"
        );
    }
}

pub(super) fn assert_capture_pause_duration_rows<'a>(rows: impl Iterator<Item = &'a str>) {
    let pause = BOUNDARY - 32_000;
    let tail = END - 8_000;
    assert_eq!(
        rows.collect::<Vec<_>>(),
        [
            format!(
                "тики {pause}–{BOUNDARY} · 0.238000000–0.240000000 с · пауза захвата (смена настроек), тик {pause} · длительность 32000 тиков (0.002000000 с)"
            ),
            format!("0.240000000 с · Допуск DRDY · эпоха 2 · тик {BOUNDARY}"),
            format!(
                "тики {tail}–{END} · 0.479500000–0.480000000 с · пауза захвата (смена настроек), тик {tail} · длительность видимой части 8000 тиков (0.000500000 с)"
            ),
        ],
    );
}

#[allow(dead_code)] // Общий сценарий сводки захвата для CLI и приёмника.
pub(super) fn recording_with_capture_pause_and_gap(omitted_transitions: u64) -> Recording {
    let mut rec = recording_with_capture_pauses();
    let mut losses = CaptureLosses::default();
    losses.record(CaptureLossKind::SampleQueue, 2);
    rec.capture.as_mut().unwrap().events.insert(
        1,
        CaptureEvent::JournalGap(CaptureJournalGap {
            first_tick: BOUNDARY - 32_000,
            last_tick: BOUNDARY - 16_001,
            omitted_transitions,
            losses,
        }),
    );
    rec
}

#[allow(dead_code)] // Общие сценарии для панели и CLI.
pub(super) fn capture_pause_totals_cases() -> [(Recording, &'static [&'static str]); 7] {
    const SUM: &str = "Паузы захвата · смена настроек · известная длительность 40000 тиков (0.002500000 с) · с неизвестным концом 0";
    const CLIPPED: &str = "Паузы захвата · смена настроек · известная длительность 8000 тиков (0.000500000 с) · с неизвестным концом 0";
    const RECOVERING: &str = "Паузы захвата · Восстановление · ошибка SPI · известная длительность 0 тиков (0.000000000 с) · с неизвестным концом 1";
    let mut mixed = recording_with_capture_pause_and_gap(1);
    mixed.capture.as_mut().unwrap().events[0] = CaptureEvent::Transition {
        tick:  BOUNDARY - 32_000,
        state: CaptureState::Paused(CapturePause::Recovering(CaptureFault::Spi)),
    };
    let mut disconnected = recording_with_capture_pauses();
    let capture = disconnected.capture.as_mut().unwrap();
    capture.ended_by_disconnect = true;
    capture.journal_coverage = Some(BASE..END - 4000);
    [
        (recording_with_capture_pauses(), &[SUM]),
        (recording_with_capture_pause_and_gap(0), &[SUM]),
        (
            recording_with_capture_pause_and_gap(1),
            &[
                "Паузы захвата · смена настроек · известная длительность 8000 тиков (0.000500000 с) · с неизвестным концом 1",
            ],
        ),
        (mixed, &[RECOVERING, CLIPPED]),
        (
            disconnected,
            &["Паузы захвата · смена настроек · известная длительность 32000 тиков (0.002000000 с) · с неизвестным концом 1"],
        ),
        (recording_with_gain_change(), &[]),
        (legacy_recording(&recording_with_capture_pauses()), &[]),
    ]
}

fn recording_with_mixed_pause_ends() -> Recording {
    let mut mixed = recording_with_capture_pauses();
    let events = &mut mixed.capture.as_mut().unwrap().events;
    events.insert(
        1,
        CaptureEvent::Transition {
            tick:  BOUNDARY - 24_000,
            state: CaptureState::Paused(CapturePause::Recovering(CaptureFault::Spi)),
        },
    );
    events.insert(2, omitted_gap(BOUNDARY - 16_000, BOUNDARY - 12_001, 1));
    events[4] = CaptureEvent::Transition {
        tick:  END - 8000,
        state: CaptureState::Paused(CapturePause::Stopped(CaptureFault::Spi)),
    };
    mixed
}

#[allow(dead_code)] // Общие сценарии панели захвата и analyze_phase.
pub(super) fn selected_pause_totals_cases() -> [(Recording, u64, u64, &'static [&'static str]); 6] {
    const LEFT: &str =
        "смена настроек · известная длительность 4000 тиков (0.000250000 с) · с неизвестным концом 0";
    const RIGHT: &str =
        "Остановка · ошибка SPI · известная длительность 5000 тиков (0.000312500 с) · с неизвестным концом 0";
    const UNKNOWN: &str = "Восстановление · ошибка SPI · известная длительность 0 тиков (0.000000000 с) · с неизвестным концом 1";
    const NO_PAUSES: &str = "нет пересечений с паузами журнала";
    let mixed = recording_with_mixed_pause_ends();
    let from = BOUNDARY - 28_000;
    let to = END - 3000;
    [
        (mixed.clone(), from, to, &[LEFT, UNKNOWN, RIGHT]),
        (
            recording_with_capture_pauses(),
            from,
            to,
            &["смена настроек · известная длительность 33000 тиков (0.002062500 с) · с неизвестным концом 0"],
        ),
        (mixed.clone(), BOUNDARY - 24_000, BOUNDARY - 24_000, &[UNKNOWN]),
        (mixed.clone(), BOUNDARY - 12_000, BOUNDARY + 1000, &[NO_PAUSES]),
        (recording_with_gain_change(), from, to, &[NO_PAUSES]),
        (
            legacy_recording(&mixed),
            from,
            to,
            &["журнал захвата отсутствует"],
        ),
    ]
}

pub(super) const LONGEST_SELECTED_PAUSE: &str = "Самая длинная пауза с подтверждённым концом в выделении";
pub(super) const NO_SELECTED_CONFIRMED_PAUSE: &str = "В выделении нет пауз с подтверждённым концом";

pub(super) struct LongestPauseCase {
    pub from:  u64,
    pub to:    u64,
    pub pause: Option<std::ops::Range<u64>>,
    pub label: String,
}

pub(super) fn selected_longest_confirmed_pause_fixture() -> (Recording, [LongestPauseCase; 4]) {
    let from = BOUNDARY - 28_000;
    let left_end = BOUNDARY - 24_000;
    let right_start = END - 8_000;
    (
        recording_with_mixed_pause_ends(),
        [
            LongestPauseCase {
                from,
                to: END - 4000,
                pause: Some(from..left_end),
                label: format!(
                    "{LONGEST_SELECTED_PAUSE} · смена настроек · тики {from}–{left_end} · 4000 тиков (0.000250000 с)"
                ),
            },
            LongestPauseCase {
                from,
                to: END - 3000,
                pause: Some(right_start..END - 3000),
                label: format!(
                    "{LONGEST_SELECTED_PAUSE} · Остановка · ошибка SPI · тики {right_start}–{} · 5000 тиков (0.000312500 с)",
                    END - 3000,
                ),
            },
            LongestPauseCase {
                from:  left_end,
                to:    BOUNDARY - 12_000,
                pause: None,
                label: NO_SELECTED_CONFIRMED_PAUSE.into(),
            },
            LongestPauseCase {
                from:  BOUNDARY,
                to:    END - 16_000,
                pause: None,
                label: NO_SELECTED_CONFIRMED_PAUSE.into(),
            },
        ],
    )
}

#[allow(dead_code)] // Общий численный оракул для панели и analyze_phase.
pub(super) fn assert_selected_pause_total_rows<'a>(rows: impl Iterator<Item = &'a str>, expected: &[&str]) {
    let actual: Vec<_> = rows
        .filter_map(|row| row.strip_prefix("Паузы захвата в выделении · "))
        .collect();
    assert_eq!(actual, expected);
}

#[allow(dead_code)] // Общая проверка строк сводки CLI и приёмника.
pub(super) fn capture_unconfirmed_journal_duration_cases() -> [(Recording, &'static str); 3] {
    let full = recording_with_gain_change();
    let mut partial = full.clone();
    let capture = partial.capture.as_mut().unwrap();
    capture.journal_coverage = Some(BASE + 8000..END - 16_000);
    capture.events = [(40_000, 63_999), (32_000, 55_999)]
        .map(|(first, last)| {
            CaptureEvent::JournalGap(CaptureJournalGap {
                first_tick:          BASE + first,
                last_tick:           BASE + last,
                omitted_transitions: 1,
                losses:              CaptureLosses::default(),
            })
        })
        .to_vec();
    capture.events.push(CaptureEvent::Loss(CaptureLoss {
        kind:       CaptureLossKind::SampleSpi,
        first_tick: BASE + 80_000,
        last_tick:  BASE + 88_000,
        count:      2,
    }));
    [
        // 8000 + 32000 (объединение пропусков) + 16000.
        (partial, "56000 тиков (0.003500000 с)"),
        (full.clone(), "0 тиков (0.000000000 с)"),
        (legacy_recording(&full), "3832000 тиков (0.239500000 с)"),
    ]
}

#[allow(dead_code)] // Общая проверка строк сводки CLI и приёмника.
pub(super) fn capture_longest_unconfirmed_journal_range_cases() -> [(Recording, String); 6] {
    let [(partial, _), (full, _), (legacy, _)] = capture_unconfirmed_journal_duration_cases();
    let mut leading = full.clone();
    leading.capture.as_mut().unwrap().journal_coverage = Some(BASE + 40_000..END - 8000);
    let mut trailing = partial.clone();
    trailing.capture.as_mut().unwrap().journal_coverage = Some(BASE + 8000..END - 48_000);
    let mut tied = partial.clone();
    tied.capture.as_mut().unwrap().journal_coverage = Some(BASE + 8000..END - 32_000);
    let interior = format!(
        "тики {}–{} · 32000 тиков (0.002000000 с)",
        BASE + 32_000,
        BASE + 64_000
    );
    [
        (
            leading,
            format!("тики {BASE}–{} · 40000 тиков (0.002500000 с)", BASE + 40_000),
        ),
        (partial, interior.clone()),
        (
            trailing,
            format!("тики {}–{END} · 48000 тиков (0.003000000 с)", END - 48_000),
        ),
        (tied, interior),
        (full, "0 тиков (0.000000000 с)".into()),
        (
            legacy,
            format!("тики {BASE}–{} · 3832000 тиков (0.239500000 с)", BOUNDARY - 8000),
        ),
    ]
}

fn omitted_gap(first_tick: u64, last_tick: u64, omitted_transitions: u64) -> CaptureEvent {
    CaptureEvent::JournalGap(CaptureJournalGap {
        first_tick,
        last_tick,
        omitted_transitions,
        losses: CaptureLosses::default(),
    })
}

#[allow(dead_code)] // Общие сценарии для сводок в панели и CLI.
pub(super) fn capture_omitted_journal_transitions_cases() -> [(Recording, &'static str); 4] {
    let clean = recording_with_gain_change();
    let internal = omitted_gap(BOUNDARY, BOUNDARY + 4000, 3);
    let mut leading = clean.clone();
    leading.capture.as_mut().unwrap().events = vec![
        omitted_gap(BASE - 16_000, BASE - 8000, 11),
        omitted_gap(BASE - 4000, BASE, 7),
        internal,
        omitted_gap(END - 4000, END, 2),
    ];
    let mut trailing = clean.clone();
    trailing.capture.as_mut().unwrap().events = vec![
        omitted_gap(BASE, BASE + 4000, 2),
        internal,
        omitted_gap(END, END + 4000, 13),
        omitted_gap(END + 8000, END + 16_000, 17),
    ];
    [
        (
            leading,
            "учтено в записи 5 · полные счётчики диапазонов через края записи 7",
        ),
        (
            trailing,
            "учтено в записи 5 · полные счётчики диапазонов через края записи 13",
        ),
        (
            clean.clone(),
            "учтено в записи 0 · полные счётчики диапазонов через края записи 0",
        ),
        (legacy_recording(&clean), "число неизвестно"),
    ]
}

#[allow(dead_code)] // Общие сценарии для сводок в панели и CLI.
pub(super) fn selected_omitted_journal_transitions_cases() -> [(Recording, u64, u64, &'static str); 6] {
    let mut rec = recording_with_gain_change();
    let from = BOUNDARY - 4000;
    let to = BOUNDARY + 8000;
    rec.capture.as_mut().unwrap().events.extend([
        omitted_gap(BASE - 4000, BASE, 11),
        omitted_gap(from - 4000, from, 7),
        omitted_gap(from + 2000, BOUNDARY, 3),
        omitted_gap(BOUNDARY + 2000, BOUNDARY + 4000, 5),
        omitted_gap(to, to + 4000, 13),
        omitted_gap(END - 4000, END, 17),
    ]);
    [
        (
            rec.clone(),
            from,
            to,
            "учтено 8 · полные счётчики диапазонов через края 20",
        ),
        (
            rec.clone(),
            from - 4000,
            from,
            "учтено 7 · полные счётчики диапазонов через края 0",
        ),
        (
            rec.clone(),
            BOUNDARY + 2000,
            BOUNDARY + 2000,
            "учтено 0 · полные счётчики диапазонов через края 5",
        ),
        (
            rec.clone(),
            BASE + 8000,
            BASE + 16_000,
            "учтено 0 · полные счётчики диапазонов через края 0",
        ),
        (
            rec.clone(),
            BASE - 4000,
            BASE,
            "учтено 0 · полные счётчики диапазонов через края 11",
        ),
        (legacy_recording(&rec), from, to, "число неизвестно"),
    ]
}

#[allow(dead_code)] // Общая проверка строки CLI и приёмника.
pub(super) fn assert_selected_omitted_journal_transitions_row<'a>(
    rows: impl Iterator<Item = &'a str>,
    expected: &str,
) {
    let actual: Vec<_> = rows
        .filter_map(|row| row.strip_prefix("Пропущено переходов журнала в выделении · "))
        .collect();
    assert_eq!(actual, [expected]);
}

#[allow(dead_code)] // Общая проверка строк сводки CLI и приёмника.
pub(super) fn assert_capture_pause_end<'a>(rows: impl Iterator<Item = &'a str>, omitted_transitions: u64) {
    let pause = BOUNDARY - 32_000;
    let gap_end = BOUNDARY - 16_000;
    let expected = if omitted_transitions > 0 {
        format!(
            "тики {pause}–{gap_end} · 0.238000000–0.239000000 с · пауза захвата (смена настроек), тик {pause} · конец паузы неизвестен (пропущены переходы журнала)"
        )
    } else {
        format!(
            "тики {pause}–{BOUNDARY} · 0.238000000–0.240000000 с · пауза захвата (смена настроек), тик {pause} · длительность 32000 тиков (0.002000000 с)"
        )
    };
    let pause_start = format!("тики {pause}–");
    let rows = rows.collect::<Vec<_>>();
    assert_eq!(
        rows.iter()
            .copied()
            .filter(|line| line.starts_with(&pause_start) && line.contains("· пауза захвата"))
            .collect::<Vec<_>>(),
        [expected]
    );
    assert!(rows.contains(&format!("0.240000000 с · Допуск DRDY · эпоха 2 · тик {BOUNDARY}").as_str()));
}

pub(super) fn window_between(from: u64, to: u64) -> Selection {
    Selection {
        t_from: (from - BASE) as f64 / SYSTIMER_HZ,
        t_to:   (to - BASE) as f64 / SYSTIMER_HZ,
    }
}

#[allow(dead_code)] // Общий сценарий для CLI и панели сводки.
pub(super) fn recording_with_epoch_first_sample_delays() -> Recording {
    let mut rec = recording_with_epoch_interval_stats();
    let capture = rec.capture.as_mut().unwrap();
    let admissions = [
        (BASE - 8_000, &capture.periods[0]),
        (BOUNDARY, &capture.periods[1]),
    ]
    .map(|(tick, period)| {
        CaptureEvent::Transition {
            tick,
            state: CaptureState::Armed {
                epoch:       period.epoch.unwrap(),
                sample_rate: period.sample_rate,
                pga:         period.pga,
            },
        }
    });
    capture.events.splice(..0, admissions);
    rec
}

#[allow(dead_code)] // CLI и панель показывают один и тот же интервал в строке эпохи.
pub(super) fn assert_epoch_first_sample_delay_rows<'a>(rows: impl Iterator<Item = &'a str>) {
    let epochs: Vec<_> = rows.filter(|row| row.starts_with("Эпоха ")).collect();
    assert_eq!(epochs.len(), 4, "{epochs:?}");
    for (epoch, (row, delay)) in epochs
        .into_iter()
        .zip([
            "до первого сэмпла 8000 тиков (0.000500000 с)",
            "до первого сэмпла 0 тиков (0.000000000 с)",
            "интервал до первого сэмпла неизвестен",
            "интервал до первого сэмпла неизвестен",
        ])
        .enumerate()
    {
        assert!(row.starts_with(&format!("Эпоха {} ·", epoch + 1)), "{row}");
        assert!(row.contains(&format!(" · {delay} · ")), "{row}");
    }
}

#[allow(dead_code)] // Общий сценарий сводки захвата для CLI и приёмника.
pub(super) fn recording_with_epoch_interval_stats() -> Recording {
    let mut rec = recording_with_gain_change();
    let sample = rec.samples[0];
    let first_epoch: Vec<u64> = std::iter::once(BASE)
        .chain(
            [8100, 80_000]
                .into_iter()
                .chain((0..98).map(|i| 7998 + i % 5))
                .scan(BASE, |tick, step| {
                    *tick += step;
                    Some(*tick)
                }),
        )
        .collect();
    let second_epoch = [BOUNDARY, BOUNDARY + 15_990, BOUNDARY + 31_994];
    rec.samples = first_epoch
        .iter()
        .chain(&second_epoch)
        .chain([&END])
        .map(|&tick| Sample { tick, ..sample })
        .collect();
    rec.kp_ticks.clear();
    let capture = rec.capture.as_mut().unwrap();
    capture.periods[0].ticks = BASE..=*first_epoch.last().unwrap();
    capture.periods[1].ticks = BOUNDARY..=*second_epoch.last().unwrap();
    capture.periods.push(ReceivedPeriod {
        epoch:       Some(CaptureEpoch(4)),
        sample_rate: SampleRateHz(1000),
        pga:         8,
        ticks:       END..=END,
    });
    capture.events.push(CaptureEvent::Transition {
        tick:  BOUNDARY + REV,
        state: CaptureState::Armed {
            epoch:       CaptureEpoch(3),
            sample_rate: SampleRateHz(1000),
            pga:         8,
        },
    });
    capture.frame_gaps = Some(vec![ReceivedFrameGap {
        missing_frames: 1,
        before_tick:    first_epoch[1],
        after_tick:     first_epoch[2],
    }]);
    rec
}

#[allow(dead_code)] // Общий эталон строк эпох для CLI и приёмника.
pub(super) fn assert_epoch_interval_rows<'a>(rows: impl Iterator<Item = &'a str>) {
    // В первой эпохе подтверждены 792 097 из 872 097 тиков после вычета разрыва.
    let expected = [
        format!(
            "Эпоха 1 · PGA ×2 · 2000 Гц · тики сэмплов {BASE}–{} · интервал до первого сэмпла неизвестен · принято сэмплов 101 · предельные коды ADS1256 · ch0 0 · ch1 0 · принято меток оборота 0 · Длительность подтверждённых участков · 0.049506 с · 90.83 % времени эпохи · Сэмплы в подтверждённых участках · 101 · вне участков · 0 · фактическая частота по подтверждённым участкам 1999.755 Гц · интервалы между сэмплами · p99 8100 тиков (0.000506250 с) · максимум 80000 тиков (0.005000000 с)",
            BASE + 872_097
        ),
        format!(
            "Эпоха 2 · PGA ×8 · 1000 Гц · тики сэмплов {BOUNDARY}–{} · интервал до первого сэмпла неизвестен · принято сэмплов 3 · предельные коды ADS1256 · ch0 0 · ch1 0 · принято меток оборота 0 · Длительность подтверждённых участков · 0.002000 с · 100.00 % времени эпохи · Сэмплы в подтверждённых участках · 3 · вне участков · 0 · фактическая частота по подтверждённым участкам 1000.188 Гц · интервалы между сэмплами · p99 16004 тиков (0.001000250 с) · максимум 16004 тиков (0.001000250 с)",
            BOUNDARY + 31_994
        ),
        format!(
            "Эпоха 3 · PGA ×8 · 1000 Гц · допуск DRDY на тике {} · интервал до первого сэмпла неизвестен · принято сэмплов 0 · предельные коды ADS1256 · ch0 0 · ch1 0 · принято меток оборота 0 · Длительность подтверждённых участков · 0.000000 с · доля времени эпохи неопределённа · Сэмплы в подтверждённых участках · 0 · вне участков · 0 · фактическая частота по подтверждённым участкам неизвестна · интервалы между сэмплами не измерены",
            BOUNDARY + REV
        ),
        format!(
            "Эпоха 4 · PGA ×8 · 1000 Гц · тики сэмплов {END}–{END} · интервал до первого сэмпла неизвестен · принято сэмплов 1 · предельные коды ADS1256 · ch0 0 · ch1 0 · принято меток оборота 0 · Длительность подтверждённых участков · 0.000000 с · доля времени эпохи неопределённа · Сэмплы в подтверждённых участках · 1 · вне участков · 0 · фактическая частота по подтверждённым участкам неизвестна · интервалы между сэмплами не измерены"
        ),
    ];
    let periods: Vec<_> = rows.filter(|row| row.starts_with("Эпоха ")).collect();
    assert_eq!(periods, expected);
}

#[allow(dead_code)] // Общий эталон строк CLI и панели захвата.
pub(super) fn assert_epoch_verified_sample_rate_rows<'a>(rows: impl Iterator<Item = &'a str>, clipped: bool) {
    let frequencies = rows
        .filter(|row| row.starts_with("Эпоха "))
        .map(|row| {
            row.split(" · ")
                .find_map(|part| part.strip_prefix("фактическая частота по подтверждённым участкам "))
                .expect("частота в строке эпохи")
        })
        .collect::<Vec<_>>();
    let expected = if clipped {
        // В первой эпохе подтверждены 98 интервалов на 783 997 тиков.
        // Во второй эпохе из трёх принятых сэмплов подтверждён один.
        ["2000.008 Гц", "неизвестна", "неизвестна", "неизвестна"]
    } else {
        // 99 интервалов на 792 097 тиков в эпохе 1, два на 31 994 в эпохе 2.
        ["1999.755 Гц", "1000.188 Гц", "неизвестна", "неизвестна"]
    };
    assert_eq!(frequencies, expected);
}

#[allow(dead_code)] // Общий сценарий CLI и панели захвата.
pub(super) fn recording_with_epoch_verified_sample_counts() -> Recording {
    let mut rec = recording_with_epoch_interval_stats();
    let capture = rec.capture.as_mut().unwrap();
    // Первый сэмпл за краем журнала. Соседи пропуска кадров (BASE + 8100
    // и BASE + 88_100) подтверждены, первый образует отдельный участок.
    capture.journal_coverage = Some(BASE + 1..END + 1);
    // Два первых сэмпла второй эпохи входят в интервал потерь с обоими краями.
    capture.events.push(CaptureEvent::Loss(CaptureLoss {
        kind:       CaptureLossKind::SampleQueue,
        count:      2,
        first_tick: BOUNDARY,
        last_tick:  BOUNDARY + 15_990,
    }));
    rec
}

#[allow(dead_code)] // Общий эталон строк CLI и панели захвата.
pub(super) fn assert_epoch_verified_sample_count_rows<'a>(rows: impl Iterator<Item = &'a str>) {
    let mut epochs = rows.filter(|row| row.starts_with("Эпоха "));
    for (index, (inside, outside)) in [(100, 1), (1, 2), (0, 0), (1, 0)].into_iter().enumerate() {
        let row = epochs.next().expect("строка эпохи");
        assert!(row.starts_with(&format!("Эпоха {} ·", index + 1)), "{row}");
        let counts = format!(" · Сэмплы в подтверждённых участках · {inside} · вне участков · {outside} · ");
        assert!(row.contains(&counts), "{row}");
    }
    assert_eq!(epochs.next(), None);
}

#[allow(dead_code)] // Сценарий предупреждения в панели и CLI балансировки.
pub(super) fn recording_with_saturated_plateau() -> Recording {
    let mut rec = recording_with_gain_change();
    rec.filename = "032.parquet".into();
    let first = rec.samples.partition_point(|sample| sample.tick < BOUNDARY + REV);
    rec.samples[first].ch1 = AdcCount(8_388_607);
    rec.samples[first + 1].ch1 = AdcCount(-8_388_608);
    rec
}

pub(super) fn recording_with_gain_change_and_lost_mark() -> Recording {
    let mut rec = recording_with_gain_change();
    let lost_tick = BOUNDARY - REV;
    rec.kp_ticks.retain(|&tick| tick != lost_tick);
    rec.capture.as_mut().unwrap().events = vec![
        CaptureEvent::Loss(CaptureLoss {
            kind:       CaptureLossKind::KeyphasorQueue,
            first_tick: lost_tick,
            last_tick:  lost_tick,
            count:      1,
        }),
        CaptureEvent::Transition {
            tick:  BOUNDARY - 1,
            state: CaptureState::Paused(CapturePause::Reconfiguration),
        },
        CaptureEvent::Transition {
            tick:  BOUNDARY,
            state: CaptureState::Armed {
                epoch:       CaptureEpoch(2),
                sample_rate: SampleRateHz(1000),
                pga:         8,
            },
        },
    ];
    rec
}

pub(super) fn legacy_recording(rec: &Recording) -> Recording {
    let mut rec = rec.clone();
    rec.capture = None;
    rec.samples.retain(|sample| sample.tick < BOUNDARY);
    rec.kp_ticks.retain(|tick| *tick < BOUNDARY);
    rec
}
