use std::collections::VecDeque;
use std::pin::pin;
use std::task::{
    Context,
    Poll,
    Waker,
};

use vibro_protocol::{
    CaptureEvent,
    CaptureFault,
    CapturePause,
    CapturePhase,
    CaptureState,
    Command,
    Frame,
    FrameOwned,
    MAX_BATCH_SIZE,
    MAX_PACKED_BATCH_SIZE,
    PACKED_CH0_SAMPLE_SIZE,
    PackedPacketOwned,
};
use vibro_types::{
    AdcCount,
    SampleRateHz,
};

// Проверяем разбор TCP и решение о перенастройке на тех же модулях, что и прошивка.
#[path = "../../firmware/src/ads1256_settings.rs"]
mod ads1256_settings;
#[path = "../../firmware/src/capture_control.rs"]
mod capture_control;
#[path = "../../firmware/src/capture_stream.rs"]
mod capture_stream;
#[path = "../../firmware/src/command_rx.rs"]
mod command_rx;
use ads1256_settings::{
    Ads1256Settings,
    ConfigurationIo,
    REG_ADCON,
    REG_DRATE,
    REG_MUX,
    REG_STATUS,
    Reconfiguration,
    encode_pga,
};
use capture_control::{
    CaptureControl,
    CaptureJournalItem,
    CaptureWork,
};
use capture_stream::{
    CaptureConfig,
    CapturePackets,
    CapturedSample,
};
use command_rx::{
    CommandFrameError,
    CommandRx,
};

const PGA: [u8; 6] = [0, 0, 0, 2, 0, 8];
const RATE: [u8; 7] = [0, 0, 0, 3, 1, 0xd0, 0x0f];

#[test]
fn checks_every_wire_gain_before_pausing_capture() {
    let settings = Ads1256Settings {
        pga: 8,
        ..Ads1256Settings::STARTUP
    };
    for gain in u8::MIN..=u8::MAX {
        let supported = [1, 2, 4, 8, 16, 32, 64];
        let code = supported.iter().position(|&v| v == gain);
        assert_eq!(encode_pga(gain), code.map(|i| i as u8));
        let decision = match (gain, code) {
            (_, None) => Reconfiguration::Unsupported,
            (8, _) => Reconfiguration::Unchanged,
            _ => {
                Reconfiguration::Apply(Ads1256Settings {
                    pga: gain,
                    ..settings
                })
            }
        };
        assert_eq!(
            Reconfiguration::for_command(Command::SetPga(gain), settings, true),
            decision
        );
    }
}

#[test]
fn checks_rate_command_before_pausing_capture() {
    let settings = Ads1256Settings {
        pga: 8,
        ..Ads1256Settings::STARTUP
    };
    let change_rate = |rate| {
        Reconfiguration::Apply(Ads1256Settings {
            rate: SampleRateHz(rate),
            ..settings
        })
    };
    for (rate, expected) in [
        (0, Reconfiguration::Unsupported),
        (500, Reconfiguration::Unchanged),
        (501, Reconfiguration::Unsupported),
        (7500, change_rate(7500)),
        (30000, change_rate(30000)),
    ] {
        let cmd = Command::SetDataRate(SampleRateHz(rate));
        assert_eq!(Reconfiguration::for_command(cmd, settings, true), expected);
    }
}

fn recv(
    receiver: &mut CommandRx,
    read: impl FnOnce(&mut [u8]) -> usize,
) -> Option<Result<Command, CommandFrameError>> {
    let mut receive = pin!(receiver.try_recv_command(async |free| read(free)));
    let Poll::Ready(frame) = receive.as_mut().poll(&mut Context::from_waker(Waker::noop())) else {
        panic!("чтение доступных байтов не должно блокироваться");
    };
    frame
}

fn feed(receiver: &mut CommandRx, chunk: &[u8]) -> Option<Result<Command, CommandFrameError>> {
    recv(receiver, |free| {
        free[..chunk.len()].copy_from_slice(chunk);
        chunk.len()
    })
}

#[test]
fn drains_two_commands_from_one_tcp_read_in_order() {
    let mut receiver = CommandRx::new();
    let chunk = [PGA.as_slice(), RATE.as_slice()].concat();
    assert!(matches!(
        feed(&mut receiver, &chunk),
        Some(Ok(Command::SetPga(8)))
    ));

    let next = recv(&mut receiver, |_| panic!("в сокете больше нет байтов"));
    assert!(matches!(next, Some(Ok(Command::SetDataRate(SampleRateHz(2000))))));
    assert!(feed(&mut receiver, &[]).is_none());
}

#[test]
fn keeps_partial_command_until_next_tcp_read() {
    for split in 1..RATE.len() {
        let mut receiver = CommandRx::new();
        let chunk = [PGA.as_slice(), &RATE[..split]].concat();
        assert!(matches!(
            feed(&mut receiver, &chunk),
            Some(Ok(Command::SetPga(8)))
        ));
        assert!(feed(&mut receiver, &[]).is_none());
        assert!(matches!(
            feed(&mut receiver, &RATE[split..]),
            Some(Ok(Command::SetDataRate(SampleRateHz(2000))))
        ));
        assert!(feed(&mut receiver, &[]).is_none());
    }
}

#[test]
fn skips_bad_payload_without_dropping_the_next_command() {
    let mut receiver = CommandRx::new();
    let chunk = [[0, 0, 0, 1, 0].as_slice(), PGA.as_slice()].concat();
    assert!(matches!(
        feed(&mut receiver, &chunk),
        Some(Err(CommandFrameError::Decode(
            postcard::Error::DeserializeUnexpectedEnd
        )))
    ));

    let next = recv(&mut receiver, |_| panic!("следующая команда уже в буфере"));
    assert!(matches!(next, Some(Ok(Command::SetPga(8)))));
}

#[test]
fn resets_buffer_after_invalid_length() {
    let mut receiver = CommandRx::new();
    for len in [0_u32, 253] {
        assert!(matches!(
            feed(&mut receiver, &len.to_be_bytes()),
            Some(Err(CommandFrameError::InvalidLength(value))) if value == len as usize
        ));
        assert!(matches!(feed(&mut receiver, &PGA), Some(Ok(Command::SetPga(8)))));
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum Fault {
    DrdyHigh,
    CalibrationTimeout,
    UnexpectedReset,
    RegisterMismatch(u8),
}

#[derive(Default)]
struct Ads1256Model {
    registers:        [u8; 4],
    fault:            Option<Fault>,
    reset_fault:      Option<Fault>,
    resets:           u8,
    pending_discards: usize,
}

impl ConfigurationIo for Ads1256Model {
    type Error = Fault;

    async fn reset(&mut self) -> Result<(), Fault> {
        self.resets += 1;
        if let Some(fault) = self.reset_fault {
            return Err(fault);
        }
        self.registers = [0, 0x01, 0x20, 0xf0];
        Ok(())
    }

    async fn wait_before_configure(&mut self) -> Result<(), Fault> {
        Ok(())
    }

    fn check_register(&mut self, reg: u8, value: u8, mask: u8, write: bool) -> Result<(), Fault> {
        let actual = &mut self.registers[reg as usize];
        if write {
            *actual = value;
        }
        if *actual & mask != value {
            return Err(Fault::RegisterMismatch(reg));
        }
        Ok(())
    }

    async fn self_calibrate(&mut self, _: SampleRateHz) -> Result<(), Fault> {
        match self.fault.take() {
            Some(Fault::CalibrationTimeout) => return Err(Fault::CalibrationTimeout),
            Some(Fault::UnexpectedReset) => {
                self.registers[REG_ADCON as usize] = 0;
                self.registers[REG_DRATE as usize] = 0x92;
            }
            Some(Fault::RegisterMismatch(reg)) => self.registers[reg as usize] ^= 0x02,
            Some(Fault::DrdyHigh) => panic!("сценарий DRDY HIGH задаётся при RESET"),
            None => {}
        }
        Ok(())
    }

    fn discard_pending(&mut self) -> Result<bool, Fault> {
        self.pending_discards += 1;
        Ok(true)
    }
}

impl Fault {
    fn capture_fault(self) -> CaptureFault {
        match self {
            Self::DrdyHigh | Self::CalibrationTimeout => CaptureFault::DrdyTimeout,
            Self::UnexpectedReset | Self::RegisterMismatch(_) => CaptureFault::RegisterMismatch,
        }
    }
}

fn running_capture() -> CaptureControl {
    let mut capture = CaptureControl::new(0);
    capture.complete(CaptureWork::STARTUP, Ok(false), 0);
    capture.sample_read(true, 0);
    capture
}

fn apply(
    capture: &mut CaptureControl,
    adc: &mut Ads1256Model,
    work: CaptureWork,
    tick: u64,
) -> Result<CaptureConfig, Fault> {
    let mut future = pin!(work.verify(adc));
    let Poll::Ready(result) = future.as_mut().poll(&mut Context::from_waker(Waker::noop())) else {
        panic!("операции модели завершаются сразу");
    };
    capture.complete(work, result.map_err(Fault::capture_fault), tick);
    result.map(|_| capture.config().expect("подтверждённая конфигурация"))
}

fn configure(
    capture: &mut CaptureControl,
    adc: &mut Ads1256Model,
    cmd: Command,
) -> Result<CaptureConfig, Fault> {
    let work = capture.command(cmd, 1).expect("ожидалась перенастройка");
    apply(capture, adc, work, 2)
}

fn next_frame(
    queue: &mut VecDeque<CapturedSample>,
    packets: &mut CapturePackets,
) -> Option<PackedPacketOwned> {
    let mut packed = [0; MAX_PACKED_BATCH_SIZE];
    let (_, packet) = packets.next_packet(|| queue.pop_front(), &mut packed)?;
    let mut wire = [0; 4096];
    let payload = postcard::to_slice(&Frame::DataPacked(packet), &mut wire).unwrap();
    let FrameOwned::DataPacked(decoded) = postcard::from_bytes(payload).unwrap() else {
        panic!("ожидался DataPacked");
    };
    Some(decoded)
}

fn assert_frame(frame: PackedPacketOwned, rate: u16, gain: u8, expected: impl Iterator<Item = (u64, i32)>) {
    assert_eq!((frame.sample_rate, frame.pga), (SampleRateHz(rate), gain));
    let mut tick = frame.base_tick;
    let decoded = frame.samples.chunks_exact(PACKED_CH0_SAMPLE_SIZE).map(|s| {
        tick += u64::from(u16::from_be_bytes([s[4], s[5]]));
        assert_eq!(s[3], 2);
        let sign = (s[0] as i8 >> 7) as u8;
        (tick, i32::from_be_bytes([sign, s[0], s[1], s[2]]))
    });
    assert_eq!(decoded.collect::<Vec<_>>(), expected.collect::<Vec<_>>());
}

#[test]
fn backlog_keeps_capture_settings_across_two_commands() {
    const INITIAL: usize = 4095; // 4096 слотов SPSC, один резервируется очередью.
    let initial = CaptureConfig::STARTUP;
    let initial_values = (0..INITIAL).map(|i| (1_000_000 + i as u64 * 32_000, -(i as i32)));
    let mut queue: VecDeque<_> = initial_values
        .clone()
        .map(|(t, v)| initial.sample(t, AdcCount(v), 2))
        .collect();
    let mut packets = CapturePackets::new();
    let mut capture = running_capture();
    let mut adc = Ads1256Model::default();
    let gained = configure(&mut capture, &mut adc, Command::SetPga(8)).unwrap();
    let first = next_frame(&mut queue, &mut packets).unwrap();
    assert_eq!(first.seq.as_u32(), 1);
    assert_frame(first, 500, 1, initial_values.clone().take(MAX_BATCH_SIZE));

    let last_old = initial_values.clone().last().unwrap().0;
    let gained_values = [(last_old + 48_000, 8), (last_old + 80_000, -8)];
    queue.extend(gained_values.map(|(t, v)| gained.sample(t, AdcCount(v), 2)));
    let faster = configure(&mut capture, &mut adc, Command::SetDataRate(SampleRateHz(2000))).unwrap();
    let faster_values = [
        (last_old + 104_000, 20),
        (last_old + 112_000, 21),
        (last_old + 177_536, -22),
    ];
    queue.extend(faster_values.map(|(t, v)| faster.sample(t, AdcCount(v), 2)));

    for (i, start) in (MAX_BATCH_SIZE..INITIAL).step_by(MAX_BATCH_SIZE).enumerate() {
        let frame = next_frame(&mut queue, &mut packets).unwrap();
        assert_eq!(frame.seq.as_u32(), i as u32 + 2);
        assert_frame(
            frame,
            500,
            1,
            initial_values.clone().skip(start).take(MAX_BATCH_SIZE),
        );
    }
    assert_frame(
        next_frame(&mut queue, &mut packets).unwrap(),
        500,
        8,
        gained_values.into_iter(),
    );
    assert_frame(
        next_frame(&mut queue, &mut packets).unwrap(),
        2000,
        8,
        faster_values.into_iter().take(2),
    );
    assert_frame(
        next_frame(&mut queue, &mut packets).unwrap(),
        2000,
        8,
        faster_values.into_iter().skip(2),
    );
    assert!(next_frame(&mut queue, &mut packets).is_none());
}

#[test]
fn return_to_same_settings_starts_a_new_packet_even_with_a_short_gap() {
    let initial = CaptureConfig::STARTUP;
    let mut capture = running_capture();
    let mut adc = Ads1256Model::default();
    configure(&mut capture, &mut adc, Command::SetPga(8)).unwrap();
    let returned = configure(&mut capture, &mut adc, Command::SetPga(1)).unwrap();
    let mut queue = VecDeque::from([
        initial.sample(1_000_000, AdcCount(1), 2),
        returned.sample(1_032_000, AdcCount(2), 2),
    ]);
    let mut packets = CapturePackets::new();
    assert_frame(
        next_frame(&mut queue, &mut packets).unwrap(),
        500,
        1,
        [(1_000_000, 1)].into_iter(),
    );
    assert_frame(
        next_frame(&mut queue, &mut packets).unwrap(),
        500,
        1,
        [(1_032_000, 2)].into_iter(),
    );
}

#[test]
fn calibration_timeout_and_wrong_readback_leave_only_the_confirmed_backlog() {
    for (fault, expected) in [
        (Fault::CalibrationTimeout, Fault::CalibrationTimeout),
        (Fault::UnexpectedReset, Fault::RegisterMismatch(REG_ADCON)),
    ] {
        let initial = CaptureConfig::STARTUP;
        let mut capture = running_capture();
        let mut adc = Ads1256Model {
            fault: Some(fault),
            ..Ads1256Model::default()
        };
        let mut queue = VecDeque::from([initial.sample(1_000_000, AdcCount(1), 2)]);
        let mut packets = CapturePackets::new();

        assert!(matches!(configure(&mut capture, &mut adc, Command::SetPga(8)), Err(err) if err == expected));
        if fault == Fault::CalibrationTimeout {
            assert_eq!(
                adc.registers[REG_ADCON as usize], 3,
                "WREG успел изменить физический PGA"
            );
        }
        assert_eq!(adc.pending_discards, 0);
        assert_frame(
            next_frame(&mut queue, &mut packets).unwrap(),
            500,
            1,
            [(1_000_000, 1)].into_iter(),
        );
        assert!(next_frame(&mut queue, &mut packets).is_none());

        // Повтор прежнего PGA запускает полную настройку, пока захват на паузе.
        let restored = configure(&mut capture, &mut adc, Command::SetPga(1)).unwrap();
        assert_eq!(adc.pending_discards, 1);
        queue.push_back(restored.sample(20_000_000, AdcCount(-2), 2));
        assert_frame(
            next_frame(&mut queue, &mut packets).unwrap(),
            500,
            1,
            [(20_000_000, -2)].into_iter(),
        );
    }
}

#[test]
fn spi_fault_preserves_backlog_and_keyphasor_until_verified_reset() {
    let mut capture = running_capture();
    let mut adc = Ads1256Model::default();
    configure(&mut capture, &mut adc, Command::SetPga(8)).unwrap();
    let before = configure(&mut capture, &mut adc, Command::SetDataRate(SampleRateHz(2000))).unwrap();
    let mut queue = VecDeque::from([before.sample(8_000, AdcCount(17), 2)]);
    capture.sample_read(true, 8_000);
    capture.sample_read(false, 16_000); // SPSC переполнена.
    capture.sample_read_failed(24_000); // RDATA не вернул сэмпл.
    capture.discard_edge(24_001);
    assert!(capture.config().is_none());
    assert_eq!(
        capture.status().phase,
        CapturePhase::Recovering(CaptureFault::Spi)
    );

    let mut marks = VecDeque::new();
    for (tick, enqueued) in [(32_000, true), (40_000, false), (48_000, true)] {
        if enqueued {
            marks.push_back(tick);
        }
        capture.keyphasor_received(enqueued, tick);
    }
    for tick in [56_000, 64_000] {
        let reset = capture.next_reset().unwrap();
        adc.fault = Some(Fault::UnexpectedReset);
        assert!(matches!(
            apply(&mut capture, &mut adc, reset, tick),
            Err(Fault::RegisterMismatch(REG_ADCON))
        ));
        assert!(capture.config().is_none());
    }
    assert_eq!(
        capture.status().phase,
        CapturePhase::Stopped(CaptureFault::RegisterMismatch)
    );
    assert_eq!(capture.status().since_tick, 64_000);
    assert!(capture.next_reset().is_none());
    assert!(capture.command(Command::SetPga(3), 72_000).is_none());
    assert_eq!(adc.resets, 2);
    assert_eq!(
        adc.pending_discards, 2,
        "readback блокирует допуск перед отбрасыванием отсчёта"
    );

    let retry = capture.command(Command::RetryCapture, 72_000).unwrap();
    let after = apply(&mut capture, &mut adc, retry, 80_000).unwrap();
    queue.push_back(after.sample(88_000, AdcCount(-17), 2));
    capture.sample_read(true, 88_000);
    assert_eq!(capture.status().phase, CapturePhase::Running);
    assert_eq!(adc.resets, 3);
    assert_eq!(capture.status().reset_attempts, 3);
    let losses = capture.status().losses;
    assert_eq!(losses.sample_queue, 1);
    assert_eq!(losses.sample_spi, 1);
    assert_eq!(losses.sample_untimed, 4);
    assert_eq!(losses.drdy_timeouts, 0);
    assert_eq!(losses.keyphasor_queue, 1);
    assert_eq!(marks, [32_000, 48_000]);

    let mut packets = CapturePackets::new();
    assert_frame(
        next_frame(&mut queue, &mut packets).unwrap(),
        2000,
        8,
        [(8_000, 17)].into_iter(),
    );
    assert_frame(
        next_frame(&mut queue, &mut packets).unwrap(),
        2000,
        8,
        [(88_000, -17)].into_iter(),
    );
    assert!(next_frame(&mut queue, &mut packets).is_none());
}

#[test]
fn drdy_stuck_high_respects_low_rate_deadline_and_reset_budget() {
    let mut capture = running_capture();
    let mut adc = Ads1256Model::default();
    configure(&mut capture, &mut adc, Command::SetDataRate(SampleRateHz(5))).unwrap();
    capture.sample_read(true, 100);
    let deadline = 100 + 12_800_000;
    assert!(!capture.check_drdy(deadline - 1, false));
    assert!(!capture.check_drdy(deadline, true));
    assert!(capture.check_drdy(deadline, false));
    assert!(capture.config().is_none());

    adc.reset_fault = Some(Fault::DrdyHigh);
    for step in 1..=2 {
        let work = capture.next_reset().unwrap();
        assert!(matches!(
            apply(&mut capture, &mut adc, work, deadline + step),
            Err(Fault::DrdyHigh)
        ));
    }
    assert_eq!(
        capture.status().phase,
        CapturePhase::Stopped(CaptureFault::DrdyTimeout)
    );
    assert!(capture.next_reset().is_none());
    assert!(!capture.check_drdy(deadline * 2, false));
    assert_eq!(adc.resets, 2);
    assert_eq!(capture.status().losses.drdy_timeouts, 3);
    assert_eq!(capture.status().losses.sample_spi, 0);
}

#[test]
fn readback_alone_does_not_renew_the_retry_budget() {
    let mut capture = running_capture();
    let mut adc = Ads1256Model::default();
    capture.sample_read_failed(100);
    for tick in [200, 300] {
        let reset = capture.next_reset().unwrap();
        apply(&mut capture, &mut adc, reset, tick).unwrap();
        assert_eq!(
            capture.status().phase,
            CapturePhase::Recovering(CaptureFault::Spi)
        );
        assert!(capture.next_reset().is_none());
        capture.sample_read_failed(tick + 10);
    }
    assert_eq!(capture.status().phase, CapturePhase::Stopped(CaptureFault::Spi));
    assert!(capture.next_reset().is_none());
    assert_eq!(adc.resets, 2);
    assert_eq!(capture.status().losses.sample_spi, 3);
    // Отказ на первом RDATA закрывает период даже при том же статусе Recovering.
    let pauses: Vec<_> = std::iter::from_fn(|| capture.take_journal_item(false, || unreachable!()))
        .filter_map(|item| {
            match item {
                CaptureJournalItem::Event(CaptureEvent::Transition {
                    tick,
                    state: CaptureState::Paused(reason),
                }) => Some((tick, reason)),
                _ => None,
            }
        })
        .collect();
    assert_eq!(
        pauses,
        [
            (0, CapturePause::Startup),
            (100, CapturePause::Recovering(CaptureFault::Spi)),
            (210, CapturePause::Recovering(CaptureFault::Spi)),
            (310, CapturePause::Stopped(CaptureFault::Spi)),
        ]
    );
    assert!(matches!(
        capture.take_journal_item(true, || 311),
        Some(CaptureJournalItem::Boundary(311))
    ));
}

#[test]
fn reset_requires_readback_of_every_register_before_automatic_resume() {
    for reg in [REG_STATUS, REG_MUX, REG_ADCON, REG_DRATE] {
        let mut capture = CaptureControl::new(0);
        let mut adc = Ads1256Model {
            fault: Some(Fault::RegisterMismatch(reg)),
            ..Ads1256Model::default()
        };
        assert!(matches!(
            apply(&mut capture, &mut adc, CaptureWork::STARTUP, 100),
            Err(Fault::RegisterMismatch(actual)) if actual == reg
        ));
        assert!(capture.config().is_none());
        assert_eq!(adc.pending_discards, 0);

        let reset = capture.next_reset().unwrap();
        let config = apply(&mut capture, &mut adc, reset, 200).unwrap();
        capture.sample_read(true, 32_200);
        assert_eq!(config.settings(), Ads1256Settings::STARTUP);
        assert_eq!(capture.status().phase, CapturePhase::Running);
        assert_eq!(capture.status().reset_attempts, 1);
        assert_eq!(adc.pending_discards, 1);
        assert_eq!(adc.resets, 2);
    }
}
