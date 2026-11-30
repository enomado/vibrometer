use std::path::Path;
use std::process::ExitCode;

use clap::Parser;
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
};
use vibro_receiver::recording_file::{
    self,
    ReceivedFrameGap,
    write_parquet,
};
use vibro_types::SampleRateHz;

use super::super::{
    Cli,
    run,
};

#[allow(dead_code)]
#[path = "../../../tests/support/capture_rig.rs"]
mod capture_rig;

use capture_rig::{
    BASE,
    BOUNDARY,
    END,
    LONGEST_VERIFIED_BOUNDS,
    REV,
    assert_capture_pause_duration_rows,
    assert_capture_pause_end,
    assert_epoch_first_sample_delay_rows,
    assert_epoch_frame_gap_rows,
    assert_epoch_interval_rows,
    assert_epoch_saturation_rows,
    assert_epoch_verified_duration_rows,
    assert_epoch_verified_sample_count_rows,
    legacy_recording,
    recording_with_capture_pause_and_gap,
    recording_with_capture_pauses,
    recording_with_epoch_first_sample_delays,
    recording_with_epoch_frame_gaps,
    recording_with_epoch_interval_stats,
    recording_with_epoch_keyphasor_counts,
    recording_with_epoch_keyphasor_intervals,
    recording_with_epoch_longest_verified_range,
    recording_with_epoch_losses,
    recording_with_epoch_saturation_counts,
    recording_with_epoch_verified_duration,
    recording_with_epoch_verified_sample_counts,
    recording_with_gain_change,
    verified_range_start_reason_cases,
    window_between,
};

#[test]
fn explicit_window_replays_the_second_capture_range() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("001.parquet");
    let mut rec = recording_with_gain_change();
    rec.selection = Some(window_between(BASE, BOUNDARY - 8000));
    write_parquet(&path, &rec);
    let summary = read_capture_summary(dir.path());
    assert!(
        summary.contains(&format!(
            "тики сэмплов {BOUNDARY}–{END} · PGA ×8 · номинал 1000 Гц"
        )),
        "{summary}"
    );

    let analyze = |extra: &[&str]| {
        let cli = Cli::try_parse_from(
            [
                "analyze-phase",
                "1",
                "--dir",
                dir.path().to_str().unwrap(),
                "--channel",
                "ch1",
            ]
            .into_iter()
            .chain(extra.iter().copied()),
        )
        .unwrap();
        let mut buffer = Vec::new();
        let code = run(cli, &mut buffer).unwrap();
        (code, String::from_utf8(buffer).unwrap())
    };
    let (code, saved) = analyze(&[]);
    assert_eq!(code, ExitCode::SUCCESS, "{saved}");
    assert!(
        saved.contains(&format!("тики окна {BASE}–{}", BOUNDARY - 8000)),
        "{saved}"
    );

    let bounds = format!("{BOUNDARY},{END}");
    let (code, explicit) = analyze(&["--window-ticks", &bounds, "--list-revolutions"]);
    assert_eq!(code, ExitCode::SUCCESS, "{explicit}");
    assert!(explicit.contains("Канал ch1"), "{explicit}");
    let (_, value) = explicit.split_once("1× ").unwrap();
    let (amplitude, _) = value.split_once(" ± ").unwrap();
    assert!(
        (amplitude.parse::<f64>().unwrap() - 600.0).abs() < 0.1,
        "{explicit}"
    );
    assert!(explicit.contains("@ 34.4°"), "{explicit}");
    assert!(explicit.contains("3000.0 (3000.0–3000.0) об/мин"), "{explicit}");
    assert!(
        explicit.contains(&format!("Целостность подтверждена · тики окна {BOUNDARY}–{END}")),
        "{explicit}"
    );
    assert_eq!(
        explicit
            .lines()
            .filter(|line| line.trim_start().starts_with("1  оборот "))
            .count(),
        11,
        "{explicit}"
    );

    let gap = BOUNDARY + 6 * REV;
    rec.capture.as_mut().unwrap().frame_gaps = Some(vec![ReceivedFrameGap {
        before_tick:    gap,
        after_tick:     gap + 16_000,
        missing_frames: 1,
    }]);
    write_parquet(&path, &rec);
    let (code, rejected) = analyze(&["--window-ticks", &bounds]);
    assert_eq!(code, ExitCode::FAILURE, "{rejected}");
    assert!(
        rejected.contains("должно целиком находиться в одном подтверждённом участке"),
        "{rejected}"
    );
    assert!(!rejected.contains(" LSB @ "), "{rejected}");
}

#[test]
fn explicit_window_validates_ticks_and_recording_count() {
    for args in [
        &["--window-ticks", "1,2"][..],
        &["1", "--window-ticks", "2,1"][..],
        &["1", "--window-ticks", "1"][..],
        &["1", "--window-ticks", "1,2", "--list-windows"][..],
    ] {
        assert!(Cli::try_parse_from(["analyze-phase"].into_iter().chain(args.iter().copied())).is_err());
    }
    let cli = Cli::try_parse_from(["analyze-phase", "1", "2", "--window-ticks", "1,2"]).unwrap();
    assert_eq!(run(cli, Vec::new()).unwrap(), ExitCode::from(2));
}

#[test]
fn capture_summary_reports_epochs_coverage_and_boundary_losses_without_analysis() {
    let dir = tempfile::tempdir().unwrap();
    let mut rec = recording_with_gain_change();
    rec.kp_ticks.clear();
    rec.selection = Some(window_between(BOUNDARY, END));
    let capture = rec.capture.as_mut().unwrap();
    capture.periods[1].epoch = Some(CaptureEpoch(3));
    capture.events = vec![
        CaptureEvent::Loss(CaptureLoss {
            kind:       CaptureLossKind::SampleQueue,
            first_tick: BASE - 16_000,
            last_tick:  BASE,
            count:      11,
        }),
        CaptureEvent::Loss(CaptureLoss {
            kind:       CaptureLossKind::SampleQueue,
            first_tick: BASE + 8000,
            last_tick:  BASE + 8000,
            count:      2,
        }),
        CaptureEvent::JournalGap(CaptureJournalGap {
            first_tick:          BASE + REV,
            last_tick:           BASE + REV + 8000,
            omitted_transitions: 1,
            losses:              CaptureLosses {
                sample_queue:    3,
                keyphasor_queue: 4,
                sample_spi:      5,
                sample_untimed:  6,
                drdy_timeouts:   7,
            },
        }),
        CaptureEvent::Transition {
            tick:  BOUNDARY - 4000,
            state: CaptureState::Armed {
                epoch:       CaptureEpoch(2),
                sample_rate: SampleRateHz(500),
                pga:         4,
            },
        },
        CaptureEvent::Transition {
            tick:  BOUNDARY,
            state: CaptureState::Armed {
                epoch:       CaptureEpoch(3),
                sample_rate: SampleRateHz(1000),
                pga:         8,
            },
        },
        CaptureEvent::Loss(CaptureLoss {
            kind:       CaptureLossKind::SampleSpi,
            first_tick: END,
            last_tick:  END + 8000,
            count:      13,
        }),
        CaptureEvent::Loss(CaptureLoss {
            kind:       CaptureLossKind::DrdyTimeout,
            first_tick: END + 1,
            last_tick:  END + 1,
            count:      17,
        }),
    ];
    write_parquet(&dir.path().join("001.parquet"), &rec);
    let cli = Cli::try_parse_from([
        "analyze-phase",
        "--dir",
        dir.path().to_str().unwrap(),
        "--capture-summary",
        "--min-revs",
        "0",
        "1",
    ])
    .unwrap();
    let mut out = Vec::new();
    assert_eq!(run(cli, &mut out).unwrap(), ExitCode::SUCCESS);
    let out = String::from_utf8(out).unwrap();
    let expected = [
        "Принято сэмплов · 721".to_string(),
        "неполное покрытие журнала".to_string(),
        "Время без подтверждённого покрытия журнала · 8001 тиков (0.000500062 с)".to_string(),
        format!(
            "Самый длинный интервал без подтверждённого покрытия журнала · тики {}–{} · 8001 тиков (0.000500062 с)",
            BASE + REV,
            BASE + REV + 8001
        ),
        "Пропущено переходов журнала · учтено в записи 1 · полные счётчики диапазонов через края записи 0"
            .to_string(),
        "Подтверждённые тики журнала (верхняя граница исключена)".to_string(),
        format!("[{BASE}, {})", BASE + REV),
        format!("[{}, {})", BASE + REV + 8001, END + 1),
        format!(
            "Эпоха 1 · PGA ×2 · 2000 Гц · тики сэмплов {BASE}–{} · интервал до первого сэмпла неизвестен · принято сэмплов 480 · предельные коды ADS1256 · ch0 0 · ch1 0 · принято меток оборота 0 · Длительность подтверждённых участков · 0.237000 с · 98.96 % времени эпохи · Сэмплы в подтверждённых участках · 476 · вне участков · 4 · фактическая частота по подтверждённым участкам 2000.000 Гц · интервалы между сэмплами · p99 8000 тиков (0.000500000 с) · максимум 8000 тиков (0.000500000 с) · потери по журналу · Очередь сэмплов · 5, Очередь меток оборота · 4, Ошибки RDATA · 5, Отсчёты без тика · 6, Таймауты DRDY · 7",
            BOUNDARY - 8000
        ),
        "Подтверждённое покрытие журнала · 99.79 % времени эпохи".to_string(),
        format!(
            "Самый длинный интервал без подтверждённого покрытия журнала в эпохе · тики {}–{} · 8001 тиков (0.000500062 с)",
            BASE + REV,
            BASE + REV + 8001
        ),
        "Пар соседних меток оборота в эпохе нет".to_string(),
        format!(
            "Минимальный интервал между сэмплами · тики {BASE}–{} · 8000 тиков (0.000500000 с)",
            BASE + 8000
        ),
        format!(
            "Самый длинный подтверждённый участок · тики {}–{} · 3496000 тиков (0.218500000 с)",
            BASE + REV + 16_000,
            BOUNDARY - 8_000
        ),
        format!(
            "Эпоха 2 · PGA ×4 · 500 Гц · допуск DRDY на тике {} · интервал до первого сэмпла неизвестен · принято сэмплов 0 · предельные коды ADS1256 · ch0 0 · ch1 0 · принято меток оборота 0 · Длительность подтверждённых участков · 0.000000 с · доля времени эпохи неопределённа · Сэмплы в подтверждённых участках · 0 · вне участков · 0 · фактическая частота по подтверждённым участкам неизвестна · интервалы между сэмплами не измерены",
            BOUNDARY - 4000
        ),
        "Подтверждённое покрытие журнала · доля времени эпохи неопределённа".to_string(),
        "Самый длинный интервал без подтверждённого покрытия журнала в эпохе · нет принятых сэмплов"
            .to_string(),
        "Пар соседних меток оборота в эпохе нет".to_string(),
        format!(
            "Эпоха 3 · PGA ×8 · 1000 Гц · допуск DRDY на тике {BOUNDARY} · тики сэмплов {BOUNDARY}–{END} · до первого сэмпла 0 тиков (0.000000000 с) · принято сэмплов 241 · предельные коды ADS1256 · ch0 0 · ch1 0 · принято меток оборота 0 · Длительность подтверждённых участков · 0.239000 с · 99.58 % времени эпохи · Сэмплы в подтверждённых участках · 240 · вне участков · 1 · фактическая частота по подтверждённым участкам 1000.000 Гц · интервалы между сэмплами · p99 16000 тиков (0.001000000 с) · максимум 16000 тиков (0.001000000 с)"
        ),
        "Подтверждённое покрытие журнала · 100.00 % времени эпохи".to_string(),
        "Самый длинный интервал без подтверждённого покрытия журнала в эпохе · 0 тиков (0.000000000 с)"
            .to_string(),
        "Пар соседних меток оборота в эпохе нет".to_string(),
        format!(
            "Минимальный интервал между сэмплами · тики {BOUNDARY}–{} · 16000 тиков (0.001000000 с)",
            BOUNDARY + 16_000
        ),
        format!(
            "Самый длинный подтверждённый участок · тики {BOUNDARY}–{} · 3824000 тиков (0.239000000 с)",
            END - 16_000
        ),
        "Принято меток оборота вне границ сэмплов эпох · 0".to_string(),
        "Потери, учтённые журналом в границах записи".to_string(),
        "В скобках указаны счётчики интервалов, пересекающих границы записи. Их вклад неизвестен."
            .to_string(),
        "Очередь сэмплов · 5 (11)".to_string(),
        "Очередь меток оборота · 4".to_string(),
        "Ошибки RDATA · 5 (13)".to_string(),
        "Отсчёты без тика · 6".to_string(),
        "Таймауты DRDY · 7".to_string(),
        "Потери без привязки к эпохе · Очередь сэмплов · 0 (11), Ошибки RDATA · 0 (13)".to_string(),
    ];
    let mut lines = out.lines().map(str::trim);
    assert!(
        lines.next().unwrap().ends_with("Целостность всей записи"),
        "{out}"
    );
    assert_eq!(
        lines
            .take_while(|line| *line != "Число пропущенных кадров данных неизвестно")
            .collect::<Vec<_>>(),
        expected
    );
}

fn read_capture_summary(dir: &Path) -> String {
    let cli = Cli::try_parse_from([
        "analyze-phase",
        "--dir",
        dir.to_str().unwrap(),
        "--capture-summary",
    ])
    .unwrap();
    let mut out = Vec::new();
    assert_eq!(run(cli, &mut out).unwrap(), ExitCode::SUCCESS);
    String::from_utf8(out).unwrap()
}

#[test]
fn capture_epoch_frame_gaps_cli() {
    let dir = tempfile::tempdir().unwrap();
    let rec = recording_with_epoch_frame_gaps();
    write_parquet(&dir.path().join("001.parquet"), &rec);
    let output = read_capture_summary(dir.path());
    assert_epoch_frame_gap_rows(output.lines().map(str::trim));
}

#[test]
fn capture_epoch_journal_coverage_cli() {
    let dir = tempfile::tempdir().unwrap();
    let rec = capture_rig::recording_with_epoch_journal_coverage();
    write_parquet(&dir.path().join("001.parquet"), &rec);
    let output = read_capture_summary(dir.path());
    capture_rig::assert_epoch_journal_coverage_rows(output.lines().map(str::trim));
}

#[test]
fn capture_selected_journal_coverage_cli() {
    let dir = tempfile::tempdir().unwrap();
    let (rec, windows) = capture_rig::selected_journal_coverage_fixture();
    let path = dir.path().join("001.parquet");
    write_parquet(&path, &rec);
    let summarize = |from, to| {
        let ticks = format!("{from},{to}");
        let cli = Cli::try_parse_from([
            "analyze-phase",
            "1",
            "--dir",
            dir.path().to_str().unwrap(),
            "--capture-summary",
            "--window-ticks",
            &ticks,
        ])
        .unwrap();
        let mut out = Vec::new();
        assert_eq!(run(cli, &mut out).unwrap(), ExitCode::SUCCESS);
        String::from_utf8(out).unwrap()
    };
    let check = |out: &str, expected| {
        let rows: Vec<_> = out
            .lines()
            .filter_map(|line| {
                line.trim_start()
                    .strip_prefix("Подтверждённое покрытие журнала в выделении · ")
            })
            .collect();
        assert_eq!(rows, [expected], "{out}");
        assert!(!out.contains("Канал ch0."), "{out}");
    };
    for (from, to, expected) in windows {
        check(&summarize(from, to), expected);
    }
    write_parquet(&path, &legacy_recording(&rec));
    check(&summarize(BASE, BASE + 32_000), "0.000000000 с · 0.00 % окна");
}

#[test]
fn capture_selected_longest_unconfirmed_journal_range_cli() {
    let dir = tempfile::tempdir().unwrap();
    let (rec, windows) = capture_rig::selected_longest_unconfirmed_journal_fixture();
    write_parquet(&dir.path().join("001.parquet"), &rec);
    for (from, to, expected) in windows {
        let ticks = format!("{from},{to}");
        let cli = Cli::try_parse_from([
            "analyze-phase",
            "1",
            "--dir",
            dir.path().to_str().unwrap(),
            "--capture-summary",
            "--window-ticks",
            &ticks,
        ])
        .unwrap();
        let mut out = Vec::new();
        assert_eq!(run(cli, &mut out).unwrap(), ExitCode::SUCCESS);
        let out = String::from_utf8(out).unwrap();
        let rows: Vec<_> = out
            .lines()
            .filter_map(|row| {
                row.trim_start().strip_prefix(
                    "Самый длинный интервал без подтверждённого покрытия журнала в выделении · ",
                )
            })
            .collect();
        assert_eq!(rows, [expected], "{out}");
    }
}

#[test]
fn capture_selected_epoch_journal_coverage_cli() {
    let dir = tempfile::tempdir().unwrap();
    let (rec, from, to) = capture_rig::selected_epoch_journal_coverage_fixture();
    write_parquet(&dir.path().join("001.parquet"), &rec);
    let ticks = format!("{from},{to}");
    let cli = Cli::try_parse_from([
        "analyze-phase",
        "1",
        "--dir",
        dir.path().to_str().unwrap(),
        "--capture-summary",
        "--window-ticks",
        &ticks,
    ])
    .unwrap();
    let mut out = Vec::new();
    assert_eq!(run(cli, &mut out).unwrap(), ExitCode::SUCCESS);
    let out = String::from_utf8(out).unwrap();
    capture_rig::assert_selected_epoch_journal_coverage_rows(out.lines().map(str::trim));
}

#[test]
fn capture_selected_epoch_journal_sample_counts_cli() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("001.parquet");
    for (rec, from, to, expected) in capture_rig::selected_epoch_journal_sample_count_cases() {
        write_parquet(&path, &rec);
        let ticks = format!("{from},{to}");
        let cli = Cli::try_parse_from([
            "analyze-phase",
            "1",
            "--dir",
            dir.path().to_str().unwrap(),
            "--capture-summary",
            "--window-ticks",
            &ticks,
        ])
        .unwrap();
        let mut out = Vec::new();
        assert_eq!(run(cli, &mut out).unwrap(), ExitCode::SUCCESS);
        let out = String::from_utf8(out).unwrap();
        let rows: Vec<_> = out
            .lines()
            .map(str::trim)
            .filter(|row| row.starts_with("Сэмплы в выделении"))
            .collect();
        assert_eq!(rows, expected, "{out}");
    }
}

#[test]
fn capture_selected_journal_keyphasor_counts_cli() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("001.parquet");
    let prefix = "Метки оборота в выделении · с подтверждённым журналом ";
    for (rec, from, to, expected) in capture_rig::selected_journal_keyphasor_count_cases() {
        write_parquet(&path, &rec);
        let ticks = format!("{from},{to}");
        let cli = Cli::try_parse_from([
            "analyze-phase",
            "1",
            "--dir",
            dir.path().to_str().unwrap(),
            "--capture-summary",
            "--window-ticks",
            &ticks,
        ])
        .unwrap();
        let mut out = Vec::new();
        assert_eq!(run(cli, &mut out).unwrap(), ExitCode::SUCCESS);
        let out = String::from_utf8(out).unwrap();
        let rows = out
            .lines()
            .filter_map(|row| row.trim_start().strip_prefix(prefix));
        assert_eq!(rows.collect::<Vec<_>>(), [expected], "{out}");
    }
    assert!(!read_capture_summary(dir.path()).contains(prefix));
}

#[test]
fn capture_selected_journal_loss_counts_cli() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("001.parquet");
    for (rec, from, to, expected) in capture_rig::selected_journal_loss_count_cases() {
        write_parquet(&path, &rec);
        let ticks = format!("{from},{to}");
        let cli = Cli::try_parse_from([
            "analyze-phase",
            "1",
            "--dir",
            dir.path().to_str().unwrap(),
            "--capture-summary",
            "--window-ticks",
            &ticks,
        ])
        .unwrap();
        let mut out = Vec::new();
        assert_eq!(run(cli, &mut out).unwrap(), ExitCode::SUCCESS);
        let out = String::from_utf8(out).unwrap();
        capture_rig::assert_selected_journal_loss_rows(out.lines().map(str::trim), expected);
    }
    assert!(!read_capture_summary(dir.path()).contains("потерь в выделении"));
}

#[test]
fn capture_selected_frame_gaps_cli() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("001.parquet");
    for (rec, from, to, expected) in capture_rig::selected_frame_gap_cases() {
        write_parquet(&path, &rec);
        let cli = Cli::try_parse_from([
            "analyze-phase",
            "1",
            "--dir",
            dir.path().to_str().unwrap(),
            "--capture-summary",
            "--window-ticks",
            &format!("{from},{to}"),
        ])
        .unwrap();
        let mut out = Vec::new();
        assert_eq!(run(cli, &mut out).unwrap(), ExitCode::SUCCESS);
        let out = String::from_utf8(out).unwrap();
        capture_rig::assert_selected_frame_gap_row(out.lines().map(str::trim), expected);
    }
    assert!(!read_capture_summary(dir.path()).contains("Пропущено кадров TCP в выделении"));
}

#[test]
fn capture_selected_omitted_journal_transitions_cli() {
    let dir = tempfile::tempdir().unwrap();
    for (rec, from, to, expected) in capture_rig::selected_omitted_journal_transitions_cases() {
        write_parquet(&dir.path().join("001.parquet"), &rec);
        let cli = Cli::try_parse_from([
            "analyze-phase",
            "1",
            "--dir",
            dir.path().to_str().unwrap(),
            "--capture-summary",
            "--window-ticks",
            &format!("{from},{to}"),
        ])
        .unwrap();
        let mut out = Vec::new();
        assert_eq!(run(cli, &mut out).unwrap(), ExitCode::SUCCESS);
        let out = String::from_utf8(out).unwrap();
        capture_rig::assert_selected_omitted_journal_transitions_row(out.lines().map(str::trim), expected);
    }
    assert!(!read_capture_summary(dir.path()).contains("Пропущено переходов журнала в выделении"));
}

#[test]
fn capture_selected_pause_totals_cli() {
    let dir = tempfile::tempdir().unwrap();
    for (rec, from, to, expected) in capture_rig::selected_pause_totals_cases() {
        write_parquet(&dir.path().join("001.parquet"), &rec);
        let cli = Cli::try_parse_from([
            "analyze-phase",
            "1",
            "--dir",
            dir.path().to_str().unwrap(),
            "--capture-summary",
            "--window-ticks",
            &format!("{from},{to}"),
        ])
        .unwrap();
        let mut out = Vec::new();
        assert_eq!(run(cli, &mut out).unwrap(), ExitCode::SUCCESS);
        let out = String::from_utf8(out).unwrap();
        capture_rig::assert_selected_pause_total_rows(out.lines().map(str::trim), expected);
    }
    assert!(!read_capture_summary(dir.path()).contains("Паузы захвата в выделении"));
}

#[test]
fn capture_selected_longest_confirmed_pause_cli() {
    let dir = tempfile::tempdir().unwrap();
    let (rec, cases) = capture_rig::selected_longest_confirmed_pause_fixture();
    write_parquet(&dir.path().join("001.parquet"), &rec);
    let prefix = capture_rig::LONGEST_SELECTED_PAUSE;
    for case in cases {
        let cli = Cli::try_parse_from([
            "analyze-phase",
            "1",
            "--dir",
            dir.path().to_str().unwrap(),
            "--capture-summary",
            "--window-ticks",
            &format!("{},{}", case.from, case.to),
        ])
        .unwrap();
        let mut out = Vec::new();
        assert_eq!(run(cli, &mut out).unwrap(), ExitCode::SUCCESS);
        let out = String::from_utf8(out).unwrap();
        let actual: Vec<_> = out
            .lines()
            .map(str::trim)
            .filter(|row| row.starts_with(prefix) || *row == capture_rig::NO_SELECTED_CONFIRMED_PAUSE)
            .collect();
        assert_eq!(actual, [case.label.as_str()]);
    }
    assert!(!read_capture_summary(dir.path()).contains(prefix));
}

#[test]
fn capture_epoch_longest_unconfirmed_journal_range_cli() {
    let dir = tempfile::tempdir().unwrap();
    let rec = capture_rig::recording_with_epoch_journal_gaps();
    write_parquet(&dir.path().join("001.parquet"), &rec);
    let output = read_capture_summary(dir.path());
    capture_rig::assert_epoch_longest_unconfirmed_journal_rows(output.lines().map(str::trim));
}

#[test]
fn capture_epoch_verified_duration_cli() {
    let dir = tempfile::tempdir().unwrap();
    let rec = recording_with_epoch_verified_duration();
    write_parquet(&dir.path().join("001.parquet"), &rec);
    let output = read_capture_summary(dir.path());
    assert_epoch_verified_duration_rows(output.lines().map(str::trim));
}

#[test]
fn capture_epoch_verified_sample_rate_cli() {
    let dir = tempfile::tempdir().unwrap();
    for (rec, clipped) in [
        (recording_with_epoch_interval_stats(), false),
        (recording_with_epoch_verified_sample_counts(), true),
    ] {
        write_parquet(&dir.path().join("001.parquet"), &rec);
        let output = read_capture_summary(dir.path());
        capture_rig::assert_epoch_verified_sample_rate_rows(output.lines().map(str::trim), clipped);
    }
}

#[test]
fn capture_epoch_settings_conflict_summary_cli() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("001.parquet");
    for conflict in [true, false] {
        let rec = capture_rig::recording_for_epoch_settings_conflict_summary(conflict);
        write_parquet(&path, &rec);
        let output = read_capture_summary(dir.path());
        capture_rig::assert_epoch_settings_conflict_rows(output.lines().map(str::trim), conflict);
    }
}

#[test]
fn capture_epoch_verified_sample_counts_cli() {
    let dir = tempfile::tempdir().unwrap();
    let rec = recording_with_epoch_verified_sample_counts();
    write_parquet(&dir.path().join("001.parquet"), &rec);
    let output = read_capture_summary(dir.path());
    assert_epoch_verified_sample_count_rows(output.lines().map(str::trim));
}

#[test]
fn capture_epoch_longest_verified_range_cli() {
    let dir = tempfile::tempdir().unwrap();
    let rec = recording_with_epoch_longest_verified_range();
    write_parquet(&dir.path().join("001.parquet"), &rec);
    let output = read_capture_summary(dir.path());
    let mut rows = output
        .lines()
        .map(str::trim)
        .filter(|row| row.starts_with("Эпоха ") || row.starts_with("Самый длинный подтверждённый участок"));
    for (index, (from, to, duration)) in LONGEST_VERIFIED_BOUNDS.into_iter().enumerate() {
        let epoch = rows.next().unwrap();
        assert!(epoch.starts_with(&format!("Эпоха {} ·", index + 1)), "{epoch}");
        let want = format!("Самый длинный подтверждённый участок · тики {from}–{to} · {duration}");
        assert_eq!(rows.next(), Some(want.as_str()), "{output}");
    }
    assert_eq!(rows.next(), None, "{output}");
}

#[test]
fn capture_epoch_first_sample_delay_cli() {
    let dir = tempfile::tempdir().unwrap();
    let rec = recording_with_epoch_first_sample_delays();
    write_parquet(&dir.path().join("001.parquet"), &rec);
    let output = read_capture_summary(dir.path());
    assert_epoch_first_sample_delay_rows(output.lines().map(str::trim));
}

#[test]
fn capture_epoch_losses_cli() {
    let dir = tempfile::tempdir().unwrap();
    let rec = recording_with_epoch_losses();
    write_parquet(&dir.path().join("001.parquet"), &rec);
    let out = read_capture_summary(dir.path());
    let mut rows = out.lines().map(str::trim);
    let epochs: Vec<_> = rows.clone().filter(|row| row.starts_with("Эпоха ")).collect();
    assert_eq!(epochs.len(), 2, "{out}");
    for (epoch, row) in epochs.iter().enumerate() {
        let count = [2, 5][epoch];
        assert!(row.starts_with(&format!("Эпоха {} ·", epoch + 1)), "{row}");
        assert!(
            row.ends_with(&format!(" · потери по журналу · Очередь сэмплов · {count}")),
            "{row}"
        );
    }

    let header = "Потери, учтённые журналом в границах записи";
    assert!(rows.any(|row| row == header), "{out}");
    assert_eq!(
        rows.take(6).collect::<Vec<_>>(),
        [
            "Очередь сэмплов · 14",
            "Очередь меток оборота · 0",
            "Ошибки RDATA · 3",
            "Отсчёты без тика · 0",
            "Таймауты DRDY · 0",
            "Потери без привязки к эпохе · Очередь сэмплов · 7, Ошибки RDATA · 3",
        ],
        "{out}"
    );
}

#[test]
fn verified_capture_fraction_cli() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("001.parquet");
    for (rec, expected) in capture_rig::verified_capture_fraction_cases() {
        write_parquet(&path, &rec);
        let out = read_capture_summary(dir.path());
        let expected = format!("Длительность подтверждённых участков · {expected}");
        assert!(out.lines().any(|line| line.trim() == expected), "{out}");
    }
}

#[test]
fn capture_epoch_interval_stats_uses_measured_steps_within_each_epoch() {
    let dir = tempfile::tempdir().unwrap();
    write_parquet(
        &dir.path().join("001.parquet"),
        &recording_with_epoch_interval_stats(),
    );
    let out = read_capture_summary(dir.path());
    assert_epoch_interval_rows(out.lines().map(str::trim));
}

#[test]
fn capture_epoch_keyphasor_counts_cli() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("001.parquet");
    let rec = recording_with_epoch_keyphasor_counts();
    write_parquet(&path, &rec);
    let out = read_capture_summary(dir.path());
    let epochs: Vec<_> = out
        .lines()
        .map(str::trim)
        .filter(|row| row.starts_with("Эпоха "))
        .collect();
    assert_eq!(epochs.len(), 2, "{out}");
    for (i, row) in epochs.iter().enumerate() {
        assert!(row.starts_with(&format!("Эпоха {} ·", i + 1)), "{row}");
        assert!(row.contains("· принято меток оборота 2 ·"), "{row}");
    }
    assert!(
        out.contains("Принято меток оборота вне границ сэмплов эпох · 2"),
        "{out}"
    );

    write_parquet(&path, &legacy_recording(&rec));
    let out = read_capture_summary(dir.path());
    assert!(
        out.contains("Число меток оборота по эпохам и между ними неизвестно"),
        "{out}"
    );
    assert!(!out.contains("принято меток оборота"), "{out}");
}

#[test]
fn capture_epoch_keyphasor_max_interval_cli() {
    let dir = tempfile::tempdir().unwrap();
    write_parquet(
        &dir.path().join("001.parquet"),
        &recording_with_epoch_keyphasor_intervals(),
    );
    let out = read_capture_summary(dir.path());
    let mut rows = out
        .lines()
        .map(str::trim)
        .filter(|row| {
            !row.starts_with("Минимальный интервал между сэмплами")
                && !row.starts_with("Самый длинный подтверждённый участок")
        })
        .skip_while(|row| !row.starts_with("Эпоха "));
    for (epoch, count, expected) in [
        (
            1,
            4,
            format!(
                "Максимальный интервал между метками оборота · тики {}–{} · 640000 тиков (0.040000000 с)",
                BASE + REV,
                BASE + 3 * REV,
            ),
        ),
        (
            2,
            10,
            format!(
                "Максимальный интервал между метками оборота · тики {}–{} · 960000 тиков (0.060000000 с)",
                END - 4 * REV,
                END - REV,
            ),
        ),
        (3, 1, "Пар соседних меток оборота в эпохе нет".into()),
    ] {
        let row = rows.next().unwrap();
        assert!(row.starts_with(&format!("Эпоха {epoch} ·")), "{row}");
        assert!(
            row.contains(&format!("· принято меток оборота {count} ·")),
            "{row}"
        );
        assert_eq!(rows.next(), Some(expected.as_str()), "{out}");
    }
    assert_eq!(
        rows.next(),
        Some("Принято меток оборота вне границ сэмплов эпох · 1")
    );
}

#[test]
fn shortest_sample_interval_cli() {
    let dir = tempfile::tempdir().unwrap();
    write_parquet(
        &dir.path().join("001.parquet"),
        &capture_rig::recording_with_shortest_sample_intervals(),
    );
    let out = read_capture_summary(dir.path());
    let mut rows = out
        .lines()
        .map(str::trim)
        .filter(|row| row.starts_with("Эпоха ") || row.starts_with("Минимальный интервал между сэмплами"));
    for (epoch, from, to, duration) in [
        (1, BASE + REV, BASE + REV + 4_000, "4000 тиков (0.000250000 с)"),
        (2, BOUNDARY, BOUNDARY + 12_000, "12000 тиков (0.000750000 с)"),
    ] {
        assert!(
            rows.next().unwrap().starts_with(&format!("Эпоха {epoch} ·")),
            "{out}"
        );
        assert_eq!(
            rows.next().unwrap(),
            format!("Минимальный интервал между сэмплами · тики {from}–{to} · {duration}"),
        );
    }
    let singleton = rows.next().unwrap();
    assert!(singleton.starts_with("Эпоха 3 ·"), "{singleton}");
    assert!(singleton.contains("· принято сэмплов 1 ·"), "{singleton}");
    assert!(
        singleton.ends_with("· интервалы между сэмплами не измерены"),
        "{singleton}"
    );
    assert_eq!(rows.next(), None, "{out}");
}

#[test]
fn capture_epoch_saturation_counts_cli() {
    let dir = tempfile::tempdir().unwrap();
    write_parquet(
        &dir.path().join("001.parquet"),
        &recording_with_epoch_saturation_counts(),
    );
    let out = read_capture_summary(dir.path());
    assert_epoch_saturation_rows(out.lines().map(str::trim));
}

#[test]
fn capture_sample_gaps_reports_unlogged_gap_within_its_epoch() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("001.parquet");
    let mut rec = recording_with_gain_change();
    // 12 000 тиков — ровно 1,5 периода при 2 кГц. Пропуск одного
    // отсчёта там же даёт 16 000 тиков, обычный шаг следующей эпохи.
    rec.samples[1].tick = BASE + 12_000;
    let previous_tick = BASE + 40_000;
    let next_tick = BASE + 56_000;
    let end_of_first_epoch = BOUNDARY - 32_000;
    rec.samples.retain(|sample| {
        sample.tick != BASE + 48_000 && !(end_of_first_epoch + 1..BOUNDARY).contains(&sample.tick)
    });
    let capture = rec.capture.as_mut().unwrap();
    capture.periods[0].ticks = BASE..=end_of_first_epoch;
    capture.frame_gaps = Some(Vec::new());
    write_parquet(&path, &rec);

    let out = read_capture_summary(dir.path());
    let heading = "Разрывы между сэмплами · 1";
    let mut lines = out.lines().map(str::trim).skip_while(|line| *line != heading);
    assert_eq!(lines.next(), Some(heading), "{out}");
    let row = format!(
        "тики соседних сэмплов {previous_tick}–{next_tick} · 0.002500000–0.003500000 с от начала записи · длительность 0.001000000 с"
    );
    assert_eq!(lines.next(), Some(row.as_str()));
    assert!(out.contains("В границах записи нет событий журнала"), "{out}");
    assert!(out.contains("Пропущено кадров данных · 0"), "{out}");

    // Тот же интервал с известным пропуском кадров имеет свою отметку.
    rec.capture.as_mut().unwrap().frame_gaps = Some(vec![ReceivedFrameGap {
        missing_frames: 1,
        before_tick:    previous_tick,
        after_tick:     next_tick,
    }]);
    write_parquet(&path, &rec);
    let out = read_capture_summary(dir.path());
    assert!(out.contains("Разрывы между сэмплами · 0"), "{out}");
    assert!(out.contains("Пропущено кадров данных · 1"), "{out}");
    assert!(!out.contains(&row), "{out}");
}

#[test]
fn capture_epoch_verified_sample_counts_legacy_cli() {
    let dir = tempfile::tempdir().unwrap();
    let mut rec = legacy_recording(&recording_with_gain_change());
    rec.kp_ticks.clear();
    write_parquet(&dir.path().join("001.parquet"), &rec);
    let out = read_capture_summary(dir.path());
    let lines: Vec<_> = out.lines().skip(1).map(str::trim).collect();
    let longest = format!(
        "Самый длинный интервал без подтверждённого покрытия журнала · тики {BASE}–{} · 3832000 тиков (0.239500000 с)",
        BOUNDARY - 8000
    );
    assert_eq!(
        lines,
        [
            "Принято сэмплов · 480",
            "Журнал захвата отсутствует · покрытие журнала неизвестно · число потерь неизвестно",
            "Время без подтверждённого покрытия журнала · 3832000 тиков (0.239500000 с)",
            &longest,
            "Пропущено переходов журнала · число неизвестно",
            "Число пропущенных кадров данных неизвестно",
            "Число меток оборота по эпохам и между ними неизвестно",
            "Длительность подтверждённых участков неизвестна · в записи нет журнала захвата",
            "Число сэмплов в подтверждённых участках и вне их неизвестно",
        ]
    );
}

#[test]
fn verified_ranges_splits_at_the_frame_gap_and_epoch_and_measures_actual_rate() {
    let dir = tempfile::tempdir().unwrap();
    let mut rec = recording_with_gain_change();
    rec.kp_ticks.clear();
    rec.selection = Some(window_between(BASE + 64_000, BASE + 111_904));
    let offsets = [
        0, 8016, 16_032, 24_048, 35_056, 43_072, 51_088, 64_000, 79_968, 95_936, 111_904, 176_000, 191_968,
    ];
    rec.samples.truncate(offsets.len());
    for (sample, offset) in rec.samples.iter_mut().zip(offsets) {
        sample.tick = BASE + offset;
    }
    let capture = rec.capture.as_mut().unwrap();
    capture.periods[0].ticks = BASE..=BASE + 51_088;
    capture.periods[1].ticks = BASE + 64_000..=BASE + 191_968;
    capture.events.push(CaptureEvent::Transition {
        tick:  BASE + 64_000,
        state: CaptureState::Armed {
            epoch:       CaptureEpoch(2),
            sample_rate: SampleRateHz(1000),
            pga:         8,
        },
    });
    capture.journal_coverage = Some(BASE + 1..BASE + 191_968);
    // Разность тиков соседей меньше порога разрыва по номинальной частоте.
    // Первую эпоху делит именно счётчик кадров.
    capture.frame_gaps = Some(vec![ReceivedFrameGap {
        missing_frames: 1,
        before_tick:    BASE + 24_048,
        after_tick:     BASE + 35_056,
    }]);
    write_parquet(&dir.path().join("001.parquet"), &rec);

    let out = read_capture_summary(dir.path());
    let rows = out
        .lines()
        .map(str::trim)
        .skip_while(|line| !line.starts_with("Длительность подтверждённых участков"))
        .filter(|line| !line.starts_with("Начало участка · ") && !line.starts_with("Конец участка · "))
        .take(7)
        .collect::<Vec<_>>();
    assert_eq!(
        rows,
        [
            "Длительность подтверждённых участков · 0.004998 с · 41.66 % времени записи".to_string(),
            "Сэмплы в подтверждённых участках · 11 · вне участков · 2".to_string(),
            "Непрерывные подтверждённые участки · 4".to_string(),
            format!(
                "0.000501–0.001503 с · тики сэмплов {}–{} · PGA ×2 · номинал 2000 Гц · фактически 1996.008 Гц · меток оборота 0 · сэмплов 3",
                BASE + 8016,
                BASE + 24_048
            ),
            format!(
                "0.002191–0.003193 с · тики сэмплов {}–{} · PGA ×2 · номинал 2000 Гц · фактически 1996.008 Гц · меток оборота 0 · сэмплов 3",
                BASE + 35_056,
                BASE + 51_088
            ),
            format!(
                "0.004000–0.006994 с · тики сэмплов {}–{} · PGA ×8 · номинал 1000 Гц · фактически 1002.004 Гц · меток оборота 0 · сэмплов 4",
                BASE + 64_000,
                BASE + 111_904
            ),
            format!(
                "0.011000–0.011000 с · тики сэмплов {tick}–{tick} · PGA ×8 · номинал 1000 Гц · фактическая частота неизвестна · меток оборота 0 · сэмплов 1",
                tick = BASE + 176_000
            ),
        ]
    );
}

#[test]
fn verified_range_start_reason_cli() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("001.parquet");
    for (rec, expected) in verified_range_start_reason_cases() {
        write_parquet(&path, &rec);
        let out = read_capture_summary(dir.path());
        let rows: Vec<_> = out
            .lines()
            .map(str::trim)
            .filter(|row| row.starts_with("Начало участка · "))
            .collect();
        assert_eq!(rows, expected);
    }
}

#[test]
fn capture_verified_range_end_reason_cli() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("001.parquet");
    for (rec, expected) in capture_rig::verified_range_end_reason_cases() {
        write_parquet(&path, &rec);
        let out = read_capture_summary(dir.path());
        capture_rig::assert_verified_range_end_rows(out.lines().map(str::trim), &expected);
    }
}

#[test]
fn verified_range_keyphasor_count_cli() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("001.parquet");
    for rec in capture_rig::verified_range_keyphasor_count_cases() {
        write_parquet(&path, &rec);
        let out = read_capture_summary(dir.path());
        capture_rig::assert_verified_range_keyphasor_counts(out.lines().map(str::trim));
    }
}

#[test]
fn capture_edges_reports_unconfirmed_ticks_and_the_last_sample_on_disconnect() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("001.parquet");
    let mut rec = recording_with_gain_change();
    let left_end = BASE + 8000;
    let right_start = END - 16_000;
    rec.capture.as_mut().unwrap().journal_coverage = Some(left_end..right_start);
    write_parquet(&path, &rec);

    let out = read_capture_summary(dir.path());
    let edge_rows = out
        .lines()
        .map(str::trim)
        .filter(|line| line.starts_with("Покрытие журнала не подтверждено"))
        .collect::<Vec<_>>();
    assert_eq!(
        edge_rows,
        [
            format!(
                "Покрытие журнала не подтверждено · тики [{BASE}, {left_end}) · 0.000000000–0.000500000 с от начала записи (верхняя граница исключена)"
            ),
            format!(
                "Покрытие журнала не подтверждено · тики [{right_start}, {}) · 0.479000000–0.480000062 с от начала записи (верхняя граница исключена)",
                END + 1
            ),
        ]
    );
    assert!(!out.contains("обрывом связи"), "{out}");
    assert!(
        out.contains("Сэмплы в подтверждённых участках · 718 · вне участков · 3"),
        "{out}"
    );

    rec.capture.as_mut().unwrap().journal_coverage = Some(BASE..END + 1);
    for (ended_by_disconnect, (inside, outside)) in [(true, (720, 1)), (false, (721, 0))] {
        rec.capture.as_mut().unwrap().ended_by_disconnect = ended_by_disconnect;
        write_parquet(&path, &rec);
        let out = read_capture_summary(dir.path());
        assert!(!out.contains("Покрытие журнала не подтверждено"), "{out}");
        let disconnect = format!(
            "запись прервана обрывом связи, последний сэмпл на тике {END} (0.480000000 с от начала записи)"
        );
        assert_eq!(out.contains(&disconnect), ended_by_disconnect, "{out}");
        assert!(
            out.contains(&format!(
                "Сэмплы в подтверждённых участках · {inside} · вне участков · {outside}"
            )),
            "{out}"
        );
    }
}

#[test]
fn capture_timeline_orders_events_and_clips_gaps_to_the_recording() {
    let dir = tempfile::tempdir().unwrap();
    let mut rec = recording_with_gain_change();
    rec.kp_ticks.clear();
    rec.selection = Some(window_between(BOUNDARY, END));
    let recovering = BOUNDARY - 32_000;
    rec.samples
        .retain(|sample| sample.tick < recovering || sample.tick >= BOUNDARY);
    let capture = rec.capture.as_mut().unwrap();
    capture.periods[0].ticks = BASE..=recovering - 8000;
    capture.events = vec![
        CaptureEvent::Transition {
            tick:  BOUNDARY,
            state: CaptureState::Armed {
                epoch:       CaptureEpoch(2),
                sample_rate: SampleRateHz(1000),
                pga:         8,
            },
        },
        CaptureEvent::JournalGap(CaptureJournalGap {
            first_tick:          END - 16_000,
            last_tick:           END + 16_000,
            omitted_transitions: 0,
            losses:              CaptureLosses::default(),
        }),
        CaptureEvent::Loss(CaptureLoss {
            kind:       CaptureLossKind::SampleSpi,
            first_tick: recovering - 8000,
            last_tick:  recovering - 1,
            count:      1,
        }),
        CaptureEvent::Transition {
            tick:  END + 32_000,
            state: CaptureState::Paused(CapturePause::Reconfiguration),
        },
        CaptureEvent::Transition {
            tick:  recovering,
            state: CaptureState::Paused(CapturePause::Recovering(CaptureFault::Spi)),
        },
        CaptureEvent::JournalGap(CaptureJournalGap {
            first_tick:          BASE - 16_000,
            last_tick:           BASE + 15_999,
            omitted_transitions: 2,
            losses:              CaptureLosses::default(),
        }),
    ];
    write_parquet(&dir.path().join("001.parquet"), &rec);

    let out = read_capture_summary(dir.path());
    let (_, timeline) = out
        .split_once("Хронология журнала захвата (секунды от начала записи)\n")
        .unwrap();
    assert_eq!(
        timeline.lines().map(str::trim).collect::<Vec<_>>(),
        [
            format!(
                "тики {BASE}–{} · 0.000000000–0.001000000 с · пропуск журнала на тиках {}–{} · пропущено переходов 2 · длительность 16000 тиков (0.001000000 с)",
                BASE + 16_000,
                BASE - 16_000,
                BASE + 15_999
            ),
            format!(
                "тики {}–{recovering} · 0.237500000–0.238000000 с · ошибки чтения RDATA (1) на тиках {}–{} · длительность 8000 тиков (0.000500000 с)",
                recovering - 8000,
                recovering - 8000,
                recovering - 1
            ),
            format!(
                "тики {recovering}–{BOUNDARY} · 0.238000000–0.240000000 с · Восстановление · пауза захвата (ошибка SPI), тик {recovering} · длительность 32000 тиков (0.002000000 с)"
            ),
            format!("0.240000000 с · Допуск DRDY · эпоха 2 · тик {BOUNDARY}"),
            format!(
                "тики {}–{END} · 0.479000000–0.480000000 с · пропуск журнала на тиках {}–{} · пропущено переходов 0 · длительность 16000 тиков (0.001000000 с)",
                END - 16_000,
                END - 16_000,
                END + 16_000
            ),
        ]
    );
}

#[test]
fn capture_pause_duration_cli() {
    let dir = tempfile::tempdir().unwrap();
    let rec = recording_with_capture_pauses();
    write_parquet(&dir.path().join("001.parquet"), &rec);
    let out = read_capture_summary(dir.path());
    let (_, timeline) = out
        .split_once("Хронология журнала захвата (секунды от начала записи)\n")
        .unwrap();
    assert_capture_pause_duration_rows(timeline.lines().map(str::trim));
}

#[test]
fn capture_pause_unknown_end_cli() {
    let dir = tempfile::tempdir().unwrap();
    for omitted in [0, 1] {
        let rec = recording_with_capture_pause_and_gap(omitted);
        write_parquet(&dir.path().join("001.parquet"), &rec);
        let out = read_capture_summary(dir.path());
        let (_, timeline) = out
            .split_once("Хронология журнала захвата (секунды от начала записи)\n")
            .unwrap();
        assert_capture_pause_end(timeline.lines().map(str::trim), omitted);
    }
}

#[test]
fn capture_pause_totals_cli() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("001.parquet");
    for (rec, expected) in capture_rig::capture_pause_totals_cases() {
        write_parquet(&path, &rec);
        let out = read_capture_summary(dir.path());
        let rows: Vec<_> = out
            .lines()
            .map(str::trim)
            .filter(|row| row.starts_with("Паузы захвата · "))
            .collect();
        assert_eq!(rows, expected);
    }
}

#[test]
fn capture_unconfirmed_journal_duration_cli() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("001.parquet");
    for (rec, expected) in capture_rig::capture_unconfirmed_journal_duration_cases() {
        write_parquet(&path, &rec);
        let out = read_capture_summary(dir.path());
        let rows: Vec<_> = out
            .lines()
            .filter_map(|line| line.strip_prefix("  Время без подтверждённого покрытия журнала · "))
            .collect();
        assert_eq!(rows, [expected], "{out}");
    }
}

#[test]
fn capture_longest_unconfirmed_journal_range_cli() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("001.parquet");
    for (rec, expected) in capture_rig::capture_longest_unconfirmed_journal_range_cases() {
        write_parquet(&path, &rec);
        let out = read_capture_summary(dir.path());
        let rows: Vec<_> = out
            .lines()
            .filter_map(|line| {
                line.strip_prefix("  Самый длинный интервал без подтверждённого покрытия журнала · ")
            })
            .collect();
        assert_eq!(rows, [expected], "{out}");
    }
}

#[test]
fn capture_omitted_journal_transitions_cli() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("001.parquet");
    for (rec, expected) in capture_rig::capture_omitted_journal_transitions_cases() {
        write_parquet(&path, &rec);
        let out = read_capture_summary(dir.path());
        let rows: Vec<_> = out
            .lines()
            .filter_map(|row| row.strip_prefix("  Пропущено переходов журнала · "))
            .collect();
        assert_eq!(rows, [expected], "{out}");
    }
}

#[test]
fn capture_summary_frame_gaps_keep_counts_separate_from_rdata_losses() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("001.parquet");
    let mut rec = recording_with_gain_change();
    let capture = rec.capture.as_mut().unwrap();
    capture.events.push(CaptureEvent::Loss(CaptureLoss {
        kind:       CaptureLossKind::SampleSpi,
        first_tick: BASE + 8000,
        last_tick:  BASE + 8000,
        count:      3,
    }));
    let gaps = vec![
        ReceivedFrameGap {
            missing_frames: 5,
            before_tick:    BASE,
            after_tick:     BASE + 8000,
        },
        ReceivedFrameGap {
            missing_frames: 2,
            before_tick:    BOUNDARY,
            after_tick:     BOUNDARY + 16_000,
        },
    ];
    for (gaps, expected) in [
        (
            Some(gaps),
            vec![
                "Пропущено кадров данных · 7".to_string(),
                format!("Кадров 5 · тики соседних сэмплов {BASE}–{}", BASE + 8000),
                format!(
                    "Кадров 2 · тики соседних сэмплов {BOUNDARY}–{}",
                    BOUNDARY + 16_000
                ),
            ],
        ),
        (Some(Vec::new()), vec!["Пропущено кадров данных · 0".to_string()]),
        (
            None,
            vec!["Число пропущенных кадров данных неизвестно".to_string()],
        ),
    ] {
        rec.capture.as_mut().unwrap().frame_gaps = gaps;
        write_parquet(&path, &rec);
        let out = read_capture_summary(dir.path());
        let lines: Vec<_> = out.lines().map(str::trim).collect();
        assert!(lines.contains(&"Ошибки RDATA · 3"), "{out}");
        let frame_rows: Vec<_> = lines
            .into_iter()
            .filter(|line| {
                line.starts_with("Кадров ")
                    || line.starts_with("Пропущено кадров данных")
                    || line.starts_with("Число пропущенных кадров данных")
            })
            .collect();
        assert_eq!(frame_rows, expected);
    }
}
