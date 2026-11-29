use std::process::ExitCode;

use clap::Parser;
use vibro_protocol::{
    CaptureEpoch,
    CaptureEvent,
    CaptureJournalGap,
    CaptureLoss,
    CaptureLossKind,
    CaptureLosses,
    CaptureState,
};
use vibro_receiver::recording_file::{
    self,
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
    REV,
    legacy_recording,
    recording_with_gain_change,
    window_between,
};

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
        "Подтверждённые тики журнала (верхняя граница исключена)".to_string(),
        format!("[{BASE}, {})", BASE + REV),
        format!("[{}, {})", BASE + REV + 8001, END + 1),
        format!(
            "Эпоха 1 · PGA ×2 · 2000 Гц · тики сэмплов {BASE}–{} · принято сэмплов 480",
            BOUNDARY - 8000
        ),
        format!(
            "Эпоха 2 · PGA ×4 · 500 Гц · допуск DRDY на тике {} · принято сэмплов 0",
            BOUNDARY - 4000
        ),
        format!(
            "Эпоха 3 · PGA ×8 · 1000 Гц · допуск DRDY на тике {BOUNDARY} · тики сэмплов {BOUNDARY}–{END} · принято сэмплов 241"
        ),
        "Потери, учтённые журналом в границах записи".to_string(),
        "В скобках указаны счётчики интервалов, пересекающих границы записи. Их вклад неизвестен."
            .to_string(),
        "Очередь сэмплов · 5 (11)".to_string(),
        "Очередь меток оборота · 4".to_string(),
        "Ошибки RDATA · 5 (13)".to_string(),
        "Отсчёты без тика · 6".to_string(),
        "Таймауты DRDY · 7".to_string(),
    ];
    let mut lines = out.lines().map(str::trim);
    assert!(
        lines.next().unwrap().ends_with("Целостность всей записи"),
        "{out}"
    );
    assert_eq!(lines.collect::<Vec<_>>(), expected);
}

#[test]
fn capture_summary_marks_missing_journal_on_legacy_parquet() {
    let dir = tempfile::tempdir().unwrap();
    let mut rec = legacy_recording(&recording_with_gain_change());
    rec.kp_ticks.clear();
    write_parquet(&dir.path().join("001.parquet"), &rec);
    let cli = Cli::try_parse_from([
        "analyze-phase",
        "--dir",
        dir.path().to_str().unwrap(),
        "--capture-summary",
    ])
    .unwrap();
    let mut out = Vec::new();
    assert_eq!(run(cli, &mut out).unwrap(), ExitCode::SUCCESS);
    let out = String::from_utf8(out).unwrap();
    let lines: Vec<_> = out.lines().skip(1).map(str::trim).collect();
    assert_eq!(
        lines,
        [
            "Принято сэмплов · 480",
            "Журнал захвата отсутствует · покрытие журнала неизвестно · число потерь неизвестно",
        ]
    );
}
