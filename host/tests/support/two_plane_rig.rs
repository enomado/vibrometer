use std::f64::consts::TAU;
use std::path::Path;

use vibro_receiver::recording_file::{
    Recording,
    Selection,
    write_parquet,
};

use super::rig::{
    Mass,
    Rig,
    recording,
};

pub(super) const UNBALANCE: [Mass; 2] = [
    Mass {
        grams:     4.0,
        angle_deg: 200.0,
    },
    Mass {
        grams:     2.5,
        angle_deg: 315.0,
    },
];
pub(super) const TRIALS: [Mass; 2] = [
    Mass {
        grams:     3.0,
        angle_deg: 60.0,
    },
    Mass {
        grams:     3.5,
        angle_deg: 110.0,
    },
];
pub(super) const INSTALLED: [Mass; 2] = [
    Mass {
        grams:     3.5,
        angle_deg: 20.0,
    },
    Mass {
        grams:     2.0,
        angle_deg: 135.0,
    },
];

/// Отдельные коэффициент и фаза для пути от каждой плоскости к каждой опоре.
pub(super) struct TwoPlaneRig([[Rig; 2]; 2]);

impl TwoPlaneRig {
    pub(super) fn new() -> Self {
        Self([
            [
                Rig {
                    gain:       150.0,
                    sensor_deg: 70.0,
                    lag_deg:    35.0,
                },
                Rig {
                    gain:       85.0,
                    sensor_deg: 70.0,
                    lag_deg:    132.0,
                },
            ],
            [
                Rig {
                    gain:       55.0,
                    sensor_deg: 250.0,
                    lag_deg:    65.0,
                },
                Rig {
                    gain:       130.0,
                    sensor_deg: 250.0,
                    lag_deg:    14.0,
                },
            ],
        ])
    }

    pub(super) fn nearly_singular() -> Self {
        let [first, _] = Self::new().0;
        Self([
            first,
            [
                first[0],
                Rig {
                    gain: first[1].gain * 1.01,
                    ..first[1]
                },
            ],
        ])
    }

    pub(super) fn run(
        &self,
        extra: [Option<Mass>; 2],
        moved_sensor: bool,
        number: u32,
        iq_scatter: [f64; 2],
    ) -> Vec<Recording> {
        let signal = |support: [Rig; 2], scatter: f64, psi: f64| {
            let mean: f64 = support
                .into_iter()
                .zip(UNBALANCE)
                .zip(extra)
                .map(|((rig, unbalance), load)| {
                    rig.displacement(&[unbalance], psi)
                        + load.map_or(0.0, |mass| rig.displacement(&[mass], psi))
                })
                .sum();
            // Два полных оборота внутри выделения имеют отклонения ±A.
            // Средний 1× сохраняется, а выборочное СКО равно A·√(2/(n−1)).
            let delta = match psi.div_euclid(TAU) as i64 {
                19 => scatter,
                20 => -scatter,
                _ => 0.0,
            };
            // Нуль синуса у метки уменьшает влияние интерполяции соседних сэмплов.
            mean + delta * psi.sin()
        };
        let [first, second] = self.0;
        let [scatter_first, scatter_second] = iq_scatter;
        let mut recordings = if moved_sensor {
            vec![
                recording(8, &format!("{number:03}.parquet"), 5, |psi| {
                    [signal(first, scatter_first, psi), 0.0]
                }),
                // Другое начало записи и другой PGA. Фазы по-прежнему связаны общей меткой.
                recording(4, &format!("{:03}.parquet", number + 1), 16, |psi| {
                    [signal(second, scatter_second, psi), 0.0]
                }),
            ]
        } else {
            vec![recording(8, &format!("{number:03}.parquet"), 5, |psi| {
                [
                    signal(first, scatter_first, psi),
                    signal(second, scatter_second, psi),
                ]
            })]
        };
        for (i, rec) in recordings.iter_mut().enumerate() {
            rec.selection = Some(Selection {
                t_from: [0.30, 0.34][i],
                t_to:   0.56,
            });
        }
        recordings
    }

    pub(super) fn write_runs(
        &self,
        dir: &Path,
        moved_sensor: bool,
        iq_scatter: [[f64; 2]; 4],
    ) -> Vec<Recording> {
        [
            [None, None],
            [Some(TRIALS[0]), None],
            [None, Some(TRIALS[1])],
            INSTALLED.map(Some),
        ]
        .into_iter()
        .zip([30, 32, 34, 36])
        .zip(iq_scatter)
        .flat_map(|((load, num), scatter)| self.run(load, moved_sensor, num, scatter))
        .inspect(|rec| write_parquet(&dir.join(&rec.filename), rec))
        .collect()
    }
}
