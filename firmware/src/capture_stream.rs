use vibro_protocol::packing::pack_sample_ch0;
use vibro_protocol::{
    CaptureEpoch,
    MAX_PACKED_BATCH_SIZE,
    PACKED_CH0_SAMPLE_SIZE,
    PackedPacket,
};
use vibro_types::{
    AdcCount,
    PacketSeq,
};

use super::ads1256_settings::Ads1256Settings;

/// Снимок подтверждённых настроек. Эпоха отделяет также возврат к прежним
/// настройкам, если между двумя паузами в очередь не попало ни одного сэмпла.
#[derive(Clone, Copy, Eq, PartialEq)]
pub(crate) struct CaptureConfig {
    settings: Ads1256Settings,
    epoch:    CaptureEpoch,
}

impl CaptureConfig {
    pub(crate) const STARTUP: Self = Self::new(Ads1256Settings::STARTUP);

    pub(crate) const fn new(settings: Ads1256Settings) -> Self {
        Self {
            settings,
            epoch: CaptureEpoch(0),
        }
    }

    pub(crate) fn sample(self, tick: u64, ch0: AdcCount, flags: u8) -> CapturedSample {
        CapturedSample {
            tick,
            ch0,
            flags,
            config: self,
        }
    }

    pub(crate) fn settings(self) -> Ads1256Settings {
        self.settings
    }

    pub(crate) fn epoch(self) -> CaptureEpoch {
        self.epoch
    }

    pub(crate) fn next(self, settings: Ads1256Settings) -> Self {
        Self {
            settings,
            epoch: CaptureEpoch(self.epoch.0.wrapping_add(1)),
        }
    }
}

/// Штатный захват передаёт один канал. Отсутствие ch1 оставляет место для
/// конфигурации и номера эпохи без увеличения статической очереди.
#[derive(Clone, Copy)]
pub struct CapturedSample {
    tick:   u64,
    ch0:    AdcCount,
    config: CaptureConfig,
    flags:  u8,
}

/// Читает SPSC по порядку. Сэмпл за границей пакета остаётся здесь до следующего
/// пакета, в том числе если сокет успел переподключиться.
pub(crate) struct CapturePackets {
    pending: Option<CapturedSample>,
    seq:     PacketSeq,
}

impl CapturePackets {
    pub(crate) fn new() -> Self {
        Self {
            pending: None,
            seq:     PacketSeq(0),
        }
    }

    pub(crate) fn next_packet<'a>(
        &mut self,
        mut dequeue: impl FnMut() -> Option<CapturedSample>,
        packed: &'a mut [u8; MAX_PACKED_BATCH_SIZE],
    ) -> Option<(CaptureEpoch, PackedPacket<'a>)> {
        let first = self.pending.take().or_else(&mut dequeue)?;
        pack_sample_ch0(&mut packed[..PACKED_CH0_SAMPLE_SIZE], first.ch0, first.flags, 0);
        let mut len = PACKED_CH0_SAMPLE_SIZE;
        let mut prev_tick = first.tick;
        for slot in packed[len..].chunks_exact_mut(PACKED_CH0_SAMPLE_SIZE) {
            let Some(sample) = dequeue() else { break };
            if sample.config != first.config {
                self.pending = Some(sample);
                break;
            }
            let Ok(dt) = u16::try_from(sample.tick.wrapping_sub(prev_tick)) else {
                self.pending = Some(sample);
                break;
            };
            pack_sample_ch0(slot, sample.ch0, sample.flags, dt);
            prev_tick = sample.tick;
            len += PACKED_CH0_SAMPLE_SIZE;
        }

        self.seq = PacketSeq(self.seq.as_u32().wrapping_add(1));
        let packet = PackedPacket {
            seq:         self.seq,
            sample_rate: first.config.settings.rate,
            pga:         first.config.settings.pga,
            base_tick:   first.tick,
            samples:     &packed[..len],
        };
        Some((first.config.epoch(), packet))
    }
}
