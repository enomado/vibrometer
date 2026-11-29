use std::collections::VecDeque;
use std::pin::pin;
use std::task::{
    Context,
    Poll,
    Waker,
};

use vibro_protocol::{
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
#[path = "../../firmware/src/capture_stream.rs"]
mod capture_stream;
#[path = "../../firmware/src/command_rx.rs"]
mod command_rx;
use ads1256_settings::{
    Ads1256Settings,
    ConfigurationIo,
    REG_ADCON,
    REG_DRATE,
    Reconfiguration,
    encode_pga,
};
use capture_stream::{
    CaptureConfig,
    CapturePackets,
    CaptureState,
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
    CalibrationTimeout,
    UnexpectedReset,
    RegisterMismatch(u8),
}

#[derive(Default)]
struct Ads1256Model {
    registers:        [u8; 4],
    fault:            Option<Fault>,
    pending_discards: usize,
}

impl ConfigurationIo for Ads1256Model {
    type Error = Fault;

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
            Some(fault) => panic!("неожиданный сценарий {fault:?}"),
            None => {}
        }
        Ok(())
    }

    fn discard_pending(&mut self) -> Result<(), Fault> {
        self.pending_discards += 1;
        Ok(())
    }
}

fn configure(
    capture: &mut CaptureState,
    adc: &mut Ads1256Model,
    cmd: Command,
) -> Result<CaptureConfig, Fault> {
    let Reconfiguration::Apply(requested) = capture.plan(cmd) else {
        panic!("ожидалась перенастройка {cmd:?}");
    };
    let mut future = pin!(requested.apply(adc));
    let Poll::Ready(result) = future.as_mut().poll(&mut Context::from_waker(Waker::noop())) else {
        panic!("операции модели завершаются сразу");
    };
    capture.complete(requested, result)
}

fn next_frame(
    queue: &mut VecDeque<CapturedSample>,
    packets: &mut CapturePackets,
) -> Option<PackedPacketOwned> {
    let mut packed = [0; MAX_PACKED_BATCH_SIZE];
    let packet = packets.next_packet(|| queue.pop_front(), &mut packed)?;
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
    let mut capture = CaptureState::new(initial);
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
    let mut capture = CaptureState::new(initial);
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
        let mut capture = CaptureState::new(initial);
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
