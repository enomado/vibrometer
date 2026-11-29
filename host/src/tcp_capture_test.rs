use std::time::Duration;

use heapless::spsc::Queue;
use vibro_protocol::{
    CaptureFault,
    CaptureJournalGap,
    CaptureLoss,
    CaptureLossKind,
    CaptureLosses,
    CapturePause,
    CapturePhase,
    CaptureState,
    Frame,
    KpEvent,
    MAX_PACKED_BATCH_SIZE,
};

use super::tests::{
    read_command,
    send_frame,
};
use super::*;

// Сетевой сценарий подаёт результаты readback. Операции регистров
// симулируются отдельно в tcp_commands.
#[allow(dead_code)]
#[path = "../../firmware/src/ads1256_settings.rs"]
mod ads1256_settings;
#[allow(dead_code)]
#[path = "../../firmware/src/capture_control.rs"]
mod capture_control;
#[path = "../../firmware/src/capture_stream.rs"]
mod capture_stream;

use self::capture_control::{
    CaptureControl,
    CaptureWork,
};
use self::capture_stream::CapturePackets;

#[test]
fn timeline_keeps_periods_and_both_queue_losses_with_tcp_backlog() {
    const OLD_COUNT: usize = MAX_BATCH_SIZE + 6;
    const BASE: u64 = 1 << 32;
    let mut sample_queue = Queue::<_, { OLD_COUNT + 1 }>::new();
    let mut kp_queue = Queue::<_, 4>::new();
    let (mut sample_tx, mut sample_rx) = sample_queue.split();
    let (mut kp_tx, mut kp_rx) = kp_queue.split();
    let mut control = CaptureControl::new(BASE);
    control.complete(CaptureWork::STARTUP, Ok(false), BASE + 100);

    let old_tick = |index: usize| BASE + (index as u64 + 1) * 32_000;
    let old_last = old_tick(OLD_COUNT - 1);
    let change_tick = old_last + 96_000;
    let old_marks = [old_last - 160_000, old_last - 120_000, old_last - 80_000];
    let dropped_marks = [old_last - 40_000, old_last + 40_000];
    for (index, tick) in (0..OLD_COUNT + 2).map(old_tick).enumerate() {
        let sample = control.config().unwrap().sample(tick, AdcCount(index as i32), 0);
        let enqueued = sample_tx.enqueue(sample).is_ok();
        assert_eq!(enqueued, index < OLD_COUNT);
        control.sample_read(enqueued, tick);
        // Потери двух источников перемежаются по тикам.
        for kp_tick in old_marks
            .into_iter()
            .chain(dropped_marks)
            .filter(|&kp_tick| (tick - 32_000..tick).contains(&kp_tick))
        {
            let enqueued = kp_tx.enqueue(KpEvent { tick: kp_tick }).is_ok();
            assert_eq!(enqueued, old_marks.contains(&kp_tick));
            control.keyphasor_received(enqueued, kp_tick);
        }
    }

    // Один кадр снят с SPSC перед задержкой отправки TCP. В очереди
    // остаются старые сэмплы, за которыми встанут две новые эпохи.
    let mut packets = CapturePackets::new();
    let mut old_packed = [0; MAX_PACKED_BATCH_SIZE];
    let (old_epoch, old_batch) = packets
        .next_packet(|| sample_rx.dequeue(), &mut old_packed)
        .unwrap();
    let first_mark = kp_rx.dequeue().unwrap();

    let work = control.command(Command::SetPga(8), change_tick).unwrap();
    control.complete(work, Ok(true), change_tick + 1_000);
    // Период с PGA 8 и 500 SPS успевает открыться и закрыться без сэмплов.
    let work = control
        .command(Command::SetDataRate(SampleRateHz(2000)), change_tick + 2_000)
        .unwrap();
    control.complete(work, Ok(false), change_tick + 3_000);
    let before_reset = [change_tick + 11_000, change_tick + 19_000];
    let after_reset = [change_tick + 38_000, change_tick + 46_000];
    for tick in before_reset {
        sample_tx
            .enqueue(control.config().unwrap().sample(tick, AdcCount(17), 0))
            .ok()
            .unwrap();
        control.sample_read(true, tick);
    }
    control.sample_read_failed(change_tick + 27_000);
    let mark_during_pause = change_tick + 28_000;
    kp_tx
        .enqueue(KpEvent {
            tick: mark_during_pause,
        })
        .unwrap();
    control.keyphasor_received(true, mark_during_pause);
    let reset = control.next_reset().unwrap();
    control.complete(reset, Ok(false), change_tick + 30_000);
    for tick in after_reset {
        sample_tx
            .enqueue(control.config().unwrap().sample(tick, AdcCount(18), 0))
            .ok()
            .unwrap();
        control.sample_read(true, tick);
    }
    let status = control.status();
    assert_eq!(status.phase, CapturePhase::Running);
    assert_eq!(
        status.losses,
        CaptureLosses {
            sample_queue:    2,
            keyphasor_queue: 2,
            sample_spi:      1,
            sample_untimed:  1,
            drdy_timeouts:   0,
        }
    );

    let listener = TcpListener::bind(("127.0.0.1", 0)).unwrap();
    let mut firmware = TcpStream::connect(listener.local_addr().unwrap()).unwrap();
    firmware.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
    let (mut stream, _) = listener.accept().unwrap();
    let shared = Mutex::new(Shared::new());
    shared.lock().unwrap().recording = true;

    std::thread::scope(|scope| {
        let session =
            scope.spawn(|| receive_session(&mut stream, &shared, &egui::Context::default(), "test"));
        assert!(matches!(
            read_command(&mut firmware),
            Command::SubscribeCaptureStatus
        ));
        assert!(matches!(
            read_command(&mut firmware),
            Command::SubscribeCaptureTimeline
        ));
        assert!(matches!(read_command(&mut firmware), Command::SetPga(1)));
        // Все паузы прошли между снимками статуса, а новые события
        // могут прийти до кадра с прежней конфигурацией.
        send_frame(&mut firmware, Frame::CaptureStatus(status));
        for event in std::iter::from_fn(|| control.take_event()).take(8) {
            send_frame(&mut firmware, Frame::CaptureEvent(event));
        }
        for kp in std::iter::once(first_mark).chain(std::iter::from_fn(|| kp_rx.dequeue())) {
            send_frame(&mut firmware, Frame::Keyphasor(kp));
        }
        send_frame(&mut firmware, Frame::CaptureData(old_epoch, old_batch));
        for event in std::iter::from_fn(|| control.take_event()) {
            send_frame(&mut firmware, Frame::CaptureEvent(event));
        }
        let mut packed = [0; MAX_PACKED_BATCH_SIZE];
        while let Some((epoch, packet)) = packets.next_packet(|| sample_rx.dequeue(), &mut packed) {
            send_frame(&mut firmware, Frame::CaptureData(epoch, packet));
        }
        drop(firmware);
        assert!(session.join().unwrap().is_err()); // EOF после кадров.
    });

    let sh = shared.into_inner().unwrap();
    assert_eq!(sh.capture_status, Some(status));
    assert_eq!(
        sh.rec_buf.iter().map(|sample| sample.tick).collect::<Vec<_>>(),
        (0..OLD_COUNT)
            .map(old_tick)
            .chain(before_reset)
            .chain(after_reset)
            .collect::<Vec<_>>(),
    );
    assert_eq!(sh.kp_ticks, [old_marks.as_slice(), &[mark_during_pause]].concat());
    assert_eq!(
        sh.capture_timeline.periods,
        [
            ReceivedPeriod {
                epoch:       CaptureEpoch(1),
                sample_rate: SampleRateHz(500),
                pga:         1,
                ticks:       old_tick(0)..=old_last,
            },
            ReceivedPeriod {
                epoch:       CaptureEpoch(3),
                sample_rate: SampleRateHz(2000),
                pga:         8,
                ticks:       before_reset[0]..=before_reset[1],
            },
            ReceivedPeriod {
                epoch:       CaptureEpoch(4),
                sample_rate: SampleRateHz(2000),
                pga:         8,
                ticks:       after_reset[0]..=after_reset[1],
            },
        ]
    );

    let pause = |tick, reason| {
        CaptureEvent::Transition {
            tick,
            state: CaptureState::Paused(reason),
        }
    };
    let armed = |tick, epoch, rate, pga| {
        CaptureEvent::Transition {
            tick,
            state: CaptureState::Armed {
                epoch: CaptureEpoch(epoch),
                sample_rate: SampleRateHz(rate),
                pga,
            },
        }
    };
    let loss = |kind, first_tick, last_tick, count| {
        CaptureEvent::Loss(CaptureLoss {
            kind,
            first_tick,
            last_tick,
            count,
        })
    };
    assert_eq!(
        sh.capture_timeline.events,
        [
            pause(BASE, CapturePause::Startup),
            armed(BASE + 100, 1, 500, 1),
            loss(
                CaptureLossKind::SampleQueue,
                old_last + 32_000,
                old_last + 64_000,
                2
            ),
            loss(
                CaptureLossKind::KeyphasorQueue,
                dropped_marks[0],
                dropped_marks[1],
                2
            ),
            pause(change_tick, CapturePause::Reconfiguration),
            loss(
                CaptureLossKind::SampleUntimed,
                change_tick + 1_000,
                change_tick + 1_000,
                1
            ),
            armed(change_tick + 1_000, 2, 500, 8),
            pause(change_tick + 2_000, CapturePause::Reconfiguration),
            armed(change_tick + 3_000, 3, 2000, 8),
            loss(
                CaptureLossKind::SampleSpi,
                change_tick + 27_000,
                change_tick + 27_000,
                1
            ),
            pause(change_tick + 27_000, CapturePause::Recovering(CaptureFault::Spi)),
            armed(change_tick + 30_000, 4, 2000, 8),
        ]
    );
}

#[test]
fn journal_summarizes_losses_and_missing_transitions_when_full() {
    let mut control = CaptureControl::new(0);
    for tick in 1..=100 {
        control.discard_edge(tick);
    }
    control.complete(CaptureWork::STARTUP, Ok(false), 101);

    let events: Vec<_> = std::iter::from_fn(|| control.take_event()).collect();
    assert_eq!(events.len(), 65);
    assert_eq!(
        events[64],
        CaptureEvent::JournalGap(CaptureJournalGap {
            first_tick:          64,
            last_tick:           101,
            omitted_transitions: 1,
            losses:              CaptureLosses {
                sample_untimed: 37,
                ..CaptureLosses::default()
            },
        })
    );
    assert_eq!(control.status().losses.sample_untimed, 100);

    // События снова записываются. Таймаут означает отсутствие фронтов и
    // учитывается отдельно, поскольку число ненаблюдавшихся конверсий неизвестно.
    let watchdog_tick = 320_101;
    assert!(control.check_drdy(watchdog_tick, false));
    assert_eq!(
        control.take_event(),
        Some(CaptureEvent::Loss(CaptureLoss {
            kind:       CaptureLossKind::DrdyTimeout,
            first_tick: watchdog_tick,
            last_tick:  watchdog_tick,
            count:      1,
        }))
    );
    assert_eq!(
        control.take_event(),
        Some(CaptureEvent::Transition {
            tick:  watchdog_tick,
            state: CaptureState::Paused(CapturePause::Recovering(CaptureFault::DrdyTimeout)),
        })
    );
    assert_eq!(control.take_event(), None);
}
