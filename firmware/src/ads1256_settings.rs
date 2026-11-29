use vibro_protocol::Command;
use vibro_types::SampleRateHz;

pub(crate) fn encode_pga(gain: u8) -> Option<u8> {
    match gain {
        1 | 2 | 4 | 8 | 16 | 32 | 64 => Some(gain.trailing_zeros() as u8),
        _ => None,
    }
}

pub(crate) fn drate_from_sps(sps: u16) -> Option<u8> {
    match sps {
        30000 => Some(0xF0),
        15000 => Some(0xE0),
        7500 => Some(0xD0),
        3750 => Some(0xC0),
        2000 => Some(0xB0),
        1000 => Some(0xA1),
        500 => Some(0x92),
        100 => Some(0x82),
        60 => Some(0x72),
        50 => Some(0x63),
        30 => Some(0x53),
        25 => Some(0x43),
        15 => Some(0x33),
        10 => Some(0x20),
        5 => Some(0x13),
        _ => None,
    }
}

#[derive(Debug, Eq, PartialEq)]
pub(crate) enum Reconfiguration {
    Apply,
    Unchanged,
    Unsupported,
}

impl Reconfiguration {
    /// Решение принимается до остановки DRDY и прерывания метки оборота.
    pub(crate) fn for_command(cmd: Command, gain: u8, rate: SampleRateHz) -> Self {
        match cmd {
            Command::SetPga(v) if encode_pga(v).is_none() => Self::Unsupported,
            Command::SetDataRate(v) if drate_from_sps(v.0).is_none() => Self::Unsupported,
            Command::SetPga(v) if v == gain => Self::Unchanged,
            Command::SetDataRate(v) if v == rate => Self::Unchanged,
            Command::SetPga(_) | Command::SetDataRate(_) => Self::Apply,
        }
    }
}
