use crate::{
    MAX_PACKED_BATCH_SIZE,
    PACKED_CH0_SAMPLE_SIZE,
    Sample,
};

/// Упаковать начало батча и вернуть его базовый тик, байты и оставшиеся сэмплы.
/// При длинном интервале следующий пакет начинает отсчёт с абсолютного тика
/// первого оставшегося сэмпла. Пустой вход не создаёт пакет.
pub fn pack_samples_ch0<'samples, 'packed>(
    samples: &'samples [Sample],
    packed: &'packed mut [u8; MAX_PACKED_BATCH_SIZE],
) -> Option<(u64, &'packed [u8], &'samples [Sample])> {
    let base_tick = samples.first()?.tick;
    let mut prev_tick = base_tick;
    let mut count = 0;

    for (sample, slot) in samples
        .iter()
        .zip(packed.chunks_exact_mut(PACKED_CH0_SAMPLE_SIZE))
    {
        let Ok(dt) = u16::try_from(sample.tick.wrapping_sub(prev_tick)) else {
            break;
        };

        slot[..3].copy_from_slice(&sample.ch0.as_i32().to_be_bytes()[1..]);
        slot[3] = sample.flags;
        slot[4..].copy_from_slice(&dt.to_be_bytes());
        prev_tick = sample.tick;
        count += 1;
    }

    Some((
        base_tick,
        &packed[..count * PACKED_CH0_SAMPLE_SIZE],
        &samples[count..],
    ))
}
