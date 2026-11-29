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
    PackedPacket,
    Packet,
};
use vibro_receiver::recording_file::{
    Recording,
    load_recording,
    write_parquet,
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
    CaptureJournalItem,
    CaptureWork,
};
use self::capture_stream::CapturePackets;

fn wait_for_receiver(shared: &Mutex<Shared>, ready: impl Fn(&Shared) -> bool) {
    let deadline = Instant::now() + Duration::from_secs(2);
    while !ready(&shared.lock().unwrap()) {
        assert!(Instant::now() < deadline, "TCP-приёмник не обработал кадр");
        std::thread::sleep(Duration::from_millis(1));
    }
}

fn read_subscription(firmware: &mut TcpStream) {
    assert!(matches!(read_command(firmware), Command::SubscribeCaptureStatus));
    assert!(matches!(
        read_command(firmware),
        Command::SubscribeCaptureTimeline
    ));
    assert!(matches!(
        read_command(firmware),
        Command::SubscribeCaptureJournalBoundaries
    ));
    assert!(matches!(read_command(firmware), Command::SetPga(1)));
}

fn through_parquet(recording: &Recording) -> Recording {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("capture.parquet");
    write_parquet(&path, recording);
    load_recording(&path, None)
}

#[test]
fn parquet_keeps_capture_boundaries_and_losses_with_tcp_backlog() {
    const OLD_COUNT: usize = MAX_BATCH_SIZE + 6;
    const BASE: u64 = 1 << 32;
    let mut sample_queue = Queue::<_, { OLD_COUNT + 1 }>::new();
    let mut kp_queue = Queue::<_, 4>::new();
    let (mut sample_tx, mut sample_rx) = sample_queue.split();
    let (mut kp_tx, mut kp_rx) = kp_queue.split();
    let mut control = CaptureControl::new(BASE);
    let startup = control.take_event().unwrap();
    let first_boundary = BASE + 1;
    assert!(matches!(
        control.take_journal_item(true, || first_boundary),
        Some(CaptureJournalItem::Boundary(tick)) if tick == first_boundary
    ));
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
    let skipped_samples = old_batch.samples.len() / PACKED_CH0_SAMPLE_SIZE;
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
    // Один свёрнутый диапазон потерь пересекает правую границу записи.
    let late_loss_ticks = [after_reset[0] + 4_000, after_reset[1] + 4_000];
    for tick in late_loss_ticks {
        control.keyphasor_received(false, tick);
    }
    let next_tick = after_reset[1] + 8_000;
    control.discard_edge(next_tick - 1);
    let status = control.status();
    assert_eq!(status.phase, CapturePhase::Running);
    assert_eq!(
        status.losses,
        CaptureLosses {
            sample_queue:    2,
            keyphasor_queue: 4,
            sample_spi:      1,
            sample_untimed:  2,
            drdy_timeouts:   0,
        }
    );

    let listener = TcpListener::bind(("127.0.0.1", 0)).unwrap();
    let mut firmware = TcpStream::connect(listener.local_addr().unwrap()).unwrap();
    firmware.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
    let (mut stream, _) = listener.accept().unwrap();
    let shared = Mutex::new(Shared::new());

    std::thread::scope(|scope| {
        let session =
            scope.spawn(|| receive_session(&mut stream, &shared, &egui::Context::default(), "test"));
        read_subscription(&mut firmware);
        send_frame(&mut firmware, Frame::CaptureJournalSubscribed);
        send_frame(&mut firmware, Frame::CaptureEvent(startup));
        send_frame(&mut firmware, Frame::CaptureJournalBefore(first_boundary));
        // Все паузы прошли между снимками статуса, а новые события
        // могут прийти до кадра с прежней конфигурацией.
        send_frame(&mut firmware, Frame::CaptureStatus(status));
        for event in std::iter::from_fn(|| control.take_event()).take(7) {
            send_frame(&mut firmware, Frame::CaptureEvent(event));
        }
        send_frame(&mut firmware, Frame::CaptureData(old_epoch, old_batch));
        wait_for_receiver(&shared, |sh| sh.total_samples == skipped_samples as u64);
        shared.lock().unwrap().recording = true;
        for kp in std::iter::once(first_mark).chain(std::iter::from_fn(|| kp_rx.dequeue())) {
            send_frame(&mut firmware, Frame::Keyphasor(kp));
        }
        let mut packed = [0; MAX_PACKED_BATCH_SIZE];
        while let Some((epoch, packet)) = packets.next_packet(|| sample_rx.dequeue(), &mut packed) {
            send_frame(&mut firmware, Frame::CaptureData(epoch, packet));
        }
        wait_for_receiver(&shared, |sh| sh.total_samples == (OLD_COUNT + 4) as u64);
        finish_recording(&mut shared.lock().unwrap());
        assert!(shared.lock().unwrap().recordings.is_empty());

        // До границы может оставаться журнал, в том числе о паузе внутри записи.
        let CaptureJournalItem::Event(event) = control.take_journal_item(true, || next_tick).unwrap() else {
            panic!("ожидалось событие перед подтверждением журнала");
        };
        send_frame(&mut firmware, Frame::CaptureEvent(event));
        for event in std::iter::from_fn(|| control.take_event()) {
            send_frame(&mut firmware, Frame::CaptureEvent(event));
        }
        let config = control.config().unwrap();
        sample_tx
            .enqueue(config.sample(next_tick, AdcCount(19), 0))
            .ok()
            .unwrap();
        let (epoch, packet) = packets.next_packet(|| sample_rx.dequeue(), &mut packed).unwrap();
        send_frame(&mut firmware, Frame::CaptureJournalBefore(after_reset[1]));
        send_frame(&mut firmware, Frame::CaptureData(epoch, packet));
        wait_for_receiver(&shared, |sh| sh.total_samples == (OLD_COUNT + 5) as u64);
        assert!(shared.lock().unwrap().recordings.is_empty());
        let CaptureJournalItem::Boundary(tick) = control.take_journal_item(true, || next_tick + 1).unwrap()
        else {
            panic!("пустой журнал должен подтвердить границу");
        };
        send_frame(&mut firmware, Frame::CaptureJournalBefore(tick));
        wait_for_receiver(&shared, |sh| sh.recordings.len() == 1);
        drop(firmware);
        assert!(session.join().unwrap().is_err()); // EOF после кадров.
    });

    let sh = shared.into_inner().unwrap();
    assert_eq!(sh.capture_status, Some(status));
    let recording = through_parquet(&sh.recordings[0]);
    assert_eq!((recording.sample_rate, recording.pga), (SampleRateHz(500), 1));
    assert_eq!(
        recording
            .samples
            .iter()
            .map(|sample| sample.tick)
            .collect::<Vec<_>>(),
        (skipped_samples..OLD_COUNT)
            .map(old_tick)
            .chain(before_reset)
            .chain(after_reset)
            .collect::<Vec<_>>(),
    );
    assert_eq!(sh.kp_ticks, [old_marks.as_slice(), &[mark_during_pause]].concat());
    assert_eq!(recording.kp_ticks, sh.kp_ticks);
    let capture = recording.capture.unwrap();
    assert!(!capture.ended_by_disconnect);
    assert_eq!(capture.journal_coverage, Some(first_boundary..next_tick + 1));
    assert_eq!(
        capture.periods,
        [
            ReceivedPeriod {
                epoch:       Some(CaptureEpoch(1)),
                sample_rate: SampleRateHz(500),
                pga:         1,
                ticks:       old_tick(skipped_samples)..=old_last,
            },
            ReceivedPeriod {
                epoch:       Some(CaptureEpoch(3)),
                sample_rate: SampleRateHz(2000),
                pga:         8,
                ticks:       before_reset[0]..=before_reset[1],
            },
            ReceivedPeriod {
                epoch:       Some(CaptureEpoch(4)),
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
        capture.events,
        [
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
            loss(
                CaptureLossKind::KeyphasorQueue,
                late_loss_ticks[0],
                late_loss_ticks[1],
                2
            ),
        ]
    );
}

#[test]
fn parquet_keeps_frame_sequence_gaps_separate_from_adc_losses() {
    const BASE: u64 = 1 << 32;
    let rate = SampleRateHz(2000);
    let sample = |tick| {
        Sample {
            tick,
            ch0: AdcCount(17),
            ch1: AdcCount::ZERO,
            flags: 0,
        }
    };
    let first_samples = [sample(BASE), sample(BASE + 8_000)];
    let data = |seq, samples| {
        Frame::Data(Packet {
            seq: PacketSeq(seq),
            sample_rate: rate,
            pga: 1,
            samples,
        })
    };
    let packed = |seq, tick| {
        PackedPacket {
            seq:         PacketSeq(seq),
            sample_rate: rate,
            pga:         1,
            base_tick:   tick,
            samples:     &[0, 0, 17, 0, 0, 0],
        }
    };
    let loss = CaptureEvent::Loss(CaptureLoss {
        kind:       CaptureLossKind::SampleQueue,
        first_tick: BASE + 16_000,
        last_tick:  BASE + 16_000,
        count:      1,
    });
    let listener = TcpListener::bind(("127.0.0.1", 0)).unwrap();
    let mut firmware = TcpStream::connect(listener.local_addr().unwrap()).unwrap();
    firmware.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
    let (mut stream, _) = listener.accept().unwrap();
    let shared = Mutex::new(Shared::new());

    std::thread::scope(|scope| {
        let session =
            scope.spawn(|| receive_session(&mut stream, &shared, &egui::Context::default(), "test"));
        read_subscription(&mut firmware);
        send_frame(&mut firmware, Frame::CaptureJournalSubscribed);
        send_frame(
            &mut firmware,
            Frame::DataPacked(packed(u32::MAX - 8, BASE - 24_000)),
        );
        wait_for_receiver(&shared, |sh| sh.total_samples == 1);
        shared.lock().unwrap().recording = true;

        // Первый обнаруженный пропуск начался до записи.
        send_frame(&mut firmware, data(u32::MAX - 5, &first_samples));
        send_frame(&mut firmware, Frame::CaptureEvent(loss));
        send_frame(
            &mut firmware,
            Frame::CaptureData(CaptureEpoch(1), packed(u32::MAX - 3, BASE + 32_000)),
        );
        // Пустой кадр продвигает seq, но правую границу даёт только следующий сэмпл.
        send_frame(&mut firmware, data(u32::MAX - 1, &[]));
        send_frame(&mut firmware, Frame::DataPacked(packed(1, BASE + 72_000)));
        send_frame(&mut firmware, Frame::DataPacked(packed(2, BASE + 80_000)));
        wait_for_receiver(&shared, |sh| sh.total_samples == 6);
        finish_recording(&mut shared.lock().unwrap());
        send_frame(&mut firmware, Frame::DataPacked(packed(4, BASE + 96_000)));
        send_frame(&mut firmware, Frame::CaptureJournalBefore(BASE + 96_001));
        wait_for_receiver(&shared, |sh| sh.recordings.len() == 1);
        drop(firmware);
        assert!(session.join().unwrap().is_err());
    });

    let sh = shared.into_inner().unwrap();
    let mut rec = through_parquet(&sh.recordings[0]);
    assert_eq!(
        rec.samples.iter().map(|sample| sample.tick).collect::<Vec<_>>(),
        [BASE, BASE + 8_000, BASE + 32_000, BASE + 72_000, BASE + 80_000]
    );
    let capture = rec.capture.as_mut().unwrap();
    assert_eq!(capture.events, [loss]);
    assert_eq!(
        capture.frame_gaps.as_deref(),
        Some(
            [
                ReceivedFrameGap {
                    missing_frames: 1,
                    before_tick:    BASE + 8_000,
                    after_tick:     BASE + 32_000,
                },
                ReceivedFrameGap {
                    missing_frames: 3,
                    before_tick:    BASE + 32_000,
                    after_tick:     BASE + 72_000,
                },
            ]
            .as_slice(),
        ),
    );

    // Старый capture_v1 содержит журнал, но не содержит поля frame_gaps.
    capture.frame_gaps = None;
    let legacy = through_parquet(&rec);
    assert_eq!(legacy.capture, rec.capture);
}

#[test]
fn parquet_keeps_disconnected_tcp_sessions_separate() {
    let listener = TcpListener::bind(("127.0.0.1", 0)).unwrap();
    let shared = Mutex::new(Shared::new());
    let tick = 5_000_000;
    let epoch = CaptureEpoch(1);
    let gap = CaptureEvent::JournalGap(CaptureJournalGap {
        first_tick:          tick - 1,
        last_tick:           tick,
        omitted_transitions: 1,
        losses:              CaptureLosses {
            sample_queue: 2,
            ..CaptureLosses::default()
        },
    });
    for pga in [1, 8] {
        let mut firmware = TcpStream::connect(listener.local_addr().unwrap()).unwrap();
        firmware.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
        let (mut stream, _) = listener.accept().unwrap();
        shared.lock().unwrap().recording = true;

        std::thread::scope(|scope| {
            let session =
                scope.spawn(|| receive_session(&mut stream, &shared, &egui::Context::default(), "test"));
            read_subscription(&mut firmware);
            send_frame(&mut firmware, Frame::CaptureJournalSubscribed);
            if pga == 1 {
                send_frame(
                    &mut firmware,
                    Frame::CaptureEvent(CaptureEvent::Transition {
                        tick:  tick - 2,
                        state: CaptureState::Paused(CapturePause::Startup),
                    }),
                );
                send_frame(&mut firmware, Frame::CaptureEvent(gap));
                send_frame(&mut firmware, Frame::Keyphasor(KpEvent { tick }));
            }
            send_frame(
                &mut firmware,
                Frame::CaptureData(
                    epoch,
                    PackedPacket {
                        seq: PacketSeq(1),
                        sample_rate: SampleRateHz(500),
                        pga,
                        base_tick: tick,
                        samples: &[0, 0, pga, 0, 0, 0],
                    },
                ),
            );
            drop(firmware);
            assert!(session.join().unwrap().is_err());
        });
    }

    let sh = shared.into_inner().unwrap();
    assert_eq!(sh.recordings.len(), 2);
    assert_eq!(sh.live_buf.len(), 1);
    assert!(sh.kp_ticks.is_empty());
    for (index, pga) in [1, 8].into_iter().enumerate() {
        let rec = through_parquet(&sh.recordings[index]);
        assert_eq!(rec.pga, pga);
        assert_eq!(rec.samples.len(), 1);
        assert_eq!(rec.samples[0].tick, tick);
        assert_eq!(rec.samples[0].ch0, AdcCount(i32::from(pga)));
        let capture = rec.capture.unwrap();
        assert!(capture.ended_by_disconnect);
        assert_eq!(capture.frame_gaps, Some(Vec::new()));
        assert_eq!(capture.journal_coverage, None);
        assert_eq!(
            capture.periods,
            [ReceivedPeriod {
                epoch: Some(epoch),
                sample_rate: SampleRateHz(500),
                pga,
                ticks: tick..=tick,
            }]
        );
        if index == 0 {
            assert_eq!(capture.events, [gap]);
            assert_eq!(rec.kp_ticks, [tick]);
        } else {
            assert!(capture.events.is_empty());
            assert!(rec.kp_ticks.is_empty());
        }
    }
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
