use std::f64::consts::TAU;

use vibro_protocol::Sample;
use vibro_types::{
    AdcCount,
    SampleRateHz,
};

use super::Recording;

/// Груз на роторе: масса и угол от метки против вращения.
#[derive(Clone, Copy)]
pub(super) struct Mass {
    pub grams:     f64,
    pub angle_deg: f64,
}

/// Стенд из геометрии, без формул приёмника.
///
/// Метка проходит датчик keyphasor в момент, когда угол поворота ротора ψ
/// кратен 2π; ψ растёт по вращению. Точка ротора на угле β против вращения
/// находится в пространстве на ψ − β, центробежная сила груза направлена туда же.
/// Датчик вибрации стоит на угле `sensor_deg` и видит проекцию силы
/// с коэффициентом `gain` и запаздыванием системы `lag_deg`.
#[derive(Clone, Copy)]
pub(super) struct Rig {
    pub gain:       f64,
    pub sensor_deg: f64,
    pub lag_deg:    f64,
}

impl Rig {
    pub(super) fn displacement(&self, masses: &[Mass], psi: f64) -> f64 {
        masses
            .iter()
            .map(|m| {
                let force_dir = psi - m.angle_deg.to_radians();
                self.gain
                    * m.grams
                    * (force_dir - self.sensor_deg.to_radians() - self.lag_deg.to_radians()).cos()
            })
            .sum()
    }

    pub(super) fn recording(&self, masses: &[Mass], pga: u8, name: &str) -> Recording {
        recording(pga, name, 5, |psi| [self.displacement(masses, psi), 0.0])
    }
}

/// При 2 кГц и 3000 об/мин получаем 40 сэмплов на оборот.
/// Метка оборота в середине интервала между сэмплами.
pub(super) fn recording(pga: u8, name: &str, offset: usize, signal: impl Fn(f64) -> [f64; 2]) -> Recording {
    let base = u64::from(u32::MAX) + 1000;
    let step = 8_000; // 2 кГц при 16 МГц
    let spr = 40; // 3000 об/мин
    let revs = 30;
    let samples = (0..offset + revs * spr)
        .map(|i| {
            let psi = TAU * (i as f64 - offset as f64 - 0.5) / spr as f64;
            let [ch0, ch1] = signal(psi).map(|v| AdcCount((v * f64::from(pga)).round() as i32));
            Sample {
                ch0,
                ch1,
                flags: 0,
                tick: base + i as u64 * step,
            }
        })
        .collect();
    Recording {
        samples,
        ticks_reconstructed: false,
        sample_rate: SampleRateHz(2000),
        pga,
        capture: None,
        kp_ticks: (0..revs)
            .map(|r| base + (offset + r * spr) as u64 * step - step / 2)
            .collect(),
        filename: name.into(),
        selection: None,
    }
}
