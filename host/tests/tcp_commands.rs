use std::pin::pin;
use std::task::{
    Context,
    Poll,
    Waker,
};

use vibro_protocol::Command;
use vibro_types::SampleRateHz;

// Проверяем разбор TCP и решение о перенастройке на тех же модулях, что и прошивка.
#[path = "../../firmware/src/ads1256_settings.rs"]
mod ads1256_settings;
#[path = "../../firmware/src/command_rx.rs"]
mod command_rx;
use ads1256_settings::{
    Reconfiguration,
    encode_pga,
};
use command_rx::{
    CommandFrameError,
    CommandRx,
};

const PGA: [u8; 6] = [0, 0, 0, 2, 0, 8];
const RATE: [u8; 7] = [0, 0, 0, 3, 1, 0xd0, 0x0f];

#[test]
fn checks_every_wire_gain_before_pausing_capture() {
    for gain in u8::MIN..=u8::MAX {
        let supported = [1, 2, 4, 8, 16, 32, 64];
        let code = supported.iter().position(|&v| v == gain);
        assert_eq!(encode_pga(gain), code.map(|i| i as u8));
        let decision = match (gain, code) {
            (_, None) => Reconfiguration::Unsupported,
            (8, _) => Reconfiguration::Unchanged,
            _ => Reconfiguration::Apply,
        };
        assert_eq!(
            Reconfiguration::for_command(Command::SetPga(gain), 8, SampleRateHz(500)),
            decision
        );
    }
}

#[test]
fn checks_rate_command_before_pausing_capture() {
    for (rate, expected) in [
        (0, Reconfiguration::Unsupported),
        (500, Reconfiguration::Unchanged),
        (501, Reconfiguration::Unsupported),
        (7500, Reconfiguration::Apply),
        (30000, Reconfiguration::Apply),
    ] {
        let cmd = Command::SetDataRate(SampleRateHz(rate));
        assert_eq!(Reconfiguration::for_command(cmd, 8, SampleRateHz(500)), expected);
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
