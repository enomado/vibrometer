//! Порядковый анализ по оборотам: IQ-демодуляция 1×/2× между выровненными
//! метками оборота и усреднение векторов. Общий тракт для окна приёмника,
//! балансировки и CLI.

use std::f64::consts::TAU;

use vibro_analysis::math::complex::VibroVector;
use vibro_analysis::signal::pll::PllPoint;
use vibro_protocol::Sample;
use vibro_types::{
    AdcCount,
    SampleCount,
};

// Предельные 24-битные коды ADS1256 после расширения знака (таблица 16).
const ADS1256_MIN_CODE: i32 = -8_388_608;
const ADS1256_MAX_CODE: i32 = 8_388_607;

pub(crate) fn is_ads1256_saturated(raw: AdcCount) -> bool {
    matches!(raw.as_i32(), ADS1256_MIN_CODE | ADS1256_MAX_CODE)
}

pub(crate) fn ads1256_headroom_lsb(raw: AdcCount) -> u32 {
    let code = raw.as_i32();
    code.abs_diff(ADS1256_MIN_CODE)
        .min(code.abs_diff(ADS1256_MAX_CODE))
}

/// Результат IQ-демодуляции в одной точке (один оборот).
pub struct OrderPoint {
    /// Время середины оборота (секунды от start_tick).
    pub t_mid:     f64,
    /// 1× вибровектор ch0.
    pub vv_ch0_1x: VibroVector,
    /// 1× вибровектор ch1.
    pub vv_ch1_1x: VibroVector,
    /// 2× вибровектор ch0.
    pub vv_ch0_2x: VibroVector,
    /// 2× вибровектор ch1.
    pub vv_ch1_2x: VibroVector,
    /// RPM этого оборота (из PLL smooth_period).
    pub rpm:       f64,
    /// Границы полного оборота в секундах от start_tick.
    pub t_from:    f64,
    pub t_to:      f64,
    /// Число отсчётов, вошедших в суммы IQ этого оборота.
    pub(crate) iq_sample_count: SampleCount,
    saturated_ch0: SampleCount,
    saturated_ch1: SampleCount,
}

fn snap_roundoff_tick(tick: f64) -> f64 {
    // PLL и сплайн считают границы в f64, а DRDY фиксируется на целом тике.
    // Допуск 10⁻⁴ тика устраняет дрожание при округлении около целого тика.
    // Более крупный дробный сдвиг участвует в расчёте фазы.
    let nearest = tick.round();
    if (tick - nearest).abs() <= 1e-4 {
        nearest
    } else {
        tick
    }
}

/// IQ-демодуляция 1x/2x по оборотам целиком внутри окна сэмплов.
///
/// Границы оборота выравниваются до целого тика в пределах погрешности округления.
/// Для каждого полуоткрытого оборота:
///   I = (1/N) · Σ x[n] · cos(θ[n])
///   Q = (1/N) · Σ x[n] · sin(θ[n])
///   amplitude = 2·√(I²+Q²)    (×2 т.к. ‹cos²θ› = 0.5)
///   phase     = atan2(Q, I)
pub fn order_track(
    samples: &[Sample],
    pll: &[PllPoint],
    start_tick: u64,
    systimer_hz: f64,
    pga: u8,
    invert_ch0: bool,
    velocity_sensor: bool,
) -> Vec<OrderPoint> {
    if pll.len() < 2 || samples.len() < 4 || pga == 0 {
        return Vec::new();
    }

    let pga_f = pga as f64;
    let mut results = Vec::with_capacity(pll.len());
    let first_sample_tick = samples[0].tick as f64;
    let last_sample_tick = samples.last().unwrap().tick as f64;

    // Курсор сэмплов движется вперёд по мере обхода оборотов.
    let mut si = 0;

    for w in pll.windows(2) {
        let tick_from = snap_roundoff_tick(w[0].aligned_tick);
        let tick_to = snap_roundoff_tick(w[1].aligned_tick);

        // На неполном обороте суммы IQ теряют ортогональность гармоник.
        if tick_from < first_sample_tick || tick_to > last_sample_tick || tick_to <= tick_from {
            continue;
        }

        let mut i0_1x = 0.0f64;
        let mut q0_1x = 0.0f64;
        let mut i1_1x = 0.0f64;
        let mut q1_1x = 0.0f64;
        let mut i0_2x = 0.0f64;
        let mut q0_2x = 0.0f64;
        let mut i1_2x = 0.0f64;
        let mut q1_2x = 0.0f64;
        let mut n = 0usize;
        let mut saturated_ch0 = 0;
        let mut saturated_ch1 = 0;

        // Пропускаем сэмплы до начала этого оборота.
        while si < samples.len() && (samples[si].tick as f64) < tick_from {
            si += 1;
        }

        // Итерируем только сэмплы внутри [tick_from, tick_to).
        let mut j = si;
        while j < samples.len() {
            let s = &samples[j];
            let t = s.tick as f64;
            if t >= tick_to {
                break;
            }
            // Фаза линейна между выровненными метками. Целое число
            // предыдущих оборотов на IQ-сумму не влияет.
            let theta = TAU * (t - tick_from) / (tick_to - tick_from);
            let x0_raw = s.ch0.as_f64() / pga_f;
            let x0 = if invert_ch0 { -x0_raw } else { x0_raw };
            let x1 = s.ch1.as_f64() / pga_f;
            let (sin1, cos1) = theta.sin_cos();
            let (sin2, cos2) = (2.0 * theta).sin_cos();

            i0_1x += x0 * cos1;
            q0_1x += x0 * sin1;
            i1_1x += x1 * cos1;
            q1_1x += x1 * sin1;
            i0_2x += x0 * cos2;
            q0_2x += x0 * sin2;
            i1_2x += x1 * cos2;
            q1_2x += x1 * sin2;
            saturated_ch0 += usize::from(is_ads1256_saturated(s.ch0));
            saturated_ch1 += usize::from(is_ads1256_saturated(s.ch1));
            n += 1;
            j += 1;
        }
        si = j;

        if n < 4 {
            continue;
        }
        let c = n as f64;
        let iq_to_vv = |i: f64, q: f64| VibroVector::new(2.0 * ((i / c).hypot(q / c)), (q / c).atan2(i / c));

        let mut vv_ch0_1x = iq_to_vv(i0_1x, q0_1x);
        let mut vv_ch1_1x = iq_to_vv(i1_1x, q1_1x);
        let mut vv_ch0_2x = iq_to_vv(i0_2x, q0_2x);
        let mut vv_ch1_2x = iq_to_vv(i1_2x, q1_2x);

        // Velocity transducer: velocity опережает displacement на π/2,
        // плюс зеркало направления отсчёта фазы.
        // Коррекция: corrected = −phase + π/2.
        if velocity_sensor {
            let correct =
                |vv: VibroVector| VibroVector::new(vv.amplitude, -vv.phase + std::f64::consts::FRAC_PI_2);
            vv_ch0_1x = correct(vv_ch0_1x);
            vv_ch1_1x = correct(vv_ch1_1x);
            vv_ch0_2x = correct(vv_ch0_2x);
            vv_ch1_2x = correct(vv_ch1_2x);
        }

        results.push(OrderPoint {
            t_mid: (tick_from.midpoint(tick_to) - start_tick as f64) / systimer_hz,
            rpm: w[0].rpm(systimer_hz),
            t_from: (tick_from - start_tick as f64) / systimer_hz,
            t_to: (tick_to - start_tick as f64) / systimer_hz,
            vv_ch0_1x,
            vv_ch1_1x,
            vv_ch0_2x,
            vv_ch1_2x,
            iq_sample_count: SampleCount(n),
            saturated_ch0: SampleCount(saturated_ch0),
            saturated_ch1: SampleCount(saturated_ch1),
        });
    }

    results
}

/// Скользящее среднее 1x/2x-векторов по IQ.
///
/// window: количество оборотов для усреднения. 1 = без усреднения.
/// Усреднение происходит в пространстве IQ (Re/Im), а не по амплитуде/фазе —
/// это корректное усреднение комплексных сигналов, не смещает фазу при переходах 0°/360°.
pub fn smooth_order_points(pts: Vec<OrderPoint>, window: usize) -> Vec<OrderPoint> {
    if window <= 1 || pts.len() < 2 {
        return pts;
    }
    let n = pts.len();
    let mut out = Vec::with_capacity(n);

    for i in 0..n {
        // Симметричное окно вокруг точки i.
        let half = window / 2;
        let from = i.saturating_sub(half);
        let to = (i + window - half).min(n);
        let count = (to - from) as f64;

        let mut i0_1x = 0.0f64;
        let mut q0_1x = 0.0f64;
        let mut i1_1x = 0.0f64;
        let mut q1_1x = 0.0f64;
        let mut i0_2x = 0.0f64;
        let mut q0_2x = 0.0f64;
        let mut i1_2x = 0.0f64;
        let mut q1_2x = 0.0f64;

        for p in &pts[from..to] {
            i0_1x += p.vv_ch0_1x.amplitude * p.vv_ch0_1x.phase.cos();
            q0_1x += p.vv_ch0_1x.amplitude * p.vv_ch0_1x.phase.sin();
            i1_1x += p.vv_ch1_1x.amplitude * p.vv_ch1_1x.phase.cos();
            q1_1x += p.vv_ch1_1x.amplitude * p.vv_ch1_1x.phase.sin();
            i0_2x += p.vv_ch0_2x.amplitude * p.vv_ch0_2x.phase.cos();
            q0_2x += p.vv_ch0_2x.amplitude * p.vv_ch0_2x.phase.sin();
            i1_2x += p.vv_ch1_2x.amplitude * p.vv_ch1_2x.phase.cos();
            q1_2x += p.vv_ch1_2x.amplitude * p.vv_ch1_2x.phase.sin();
        }

        let avg =
            |i: f64, q: f64| VibroVector::new((i / count).hypot(q / count), (q / count).atan2(i / count));

        out.push(OrderPoint {
            t_mid:         pts[i].t_mid,
            rpm:           pts[i].rpm,
            t_from:        pts[i].t_from,
            t_to:          pts[i].t_to,
            vv_ch0_1x:     avg(i0_1x, q0_1x),
            vv_ch1_1x:     avg(i1_1x, q1_1x),
            vv_ch0_2x:     avg(i0_2x, q0_2x),
            vv_ch1_2x:     avg(i1_2x, q1_2x),
            iq_sample_count: pts[i].iq_sample_count,
            saturated_ch0: pts[i].saturated_ch0,
            saturated_ch1: pts[i].saturated_ch1,
        });
    }
    out
}

/// Канал АЦП в сэмпле: `ch0` = AIN0–AIN1, `ch1` = AIN2–AIN3.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Channel {
    Ch0,
    Ch1,
}

impl OrderPoint {
    /// Предельные сырые отсчёты в полуоткрытых границах этого оборота.
    pub(crate) fn saturated_samples(&self, channel: Channel) -> SampleCount {
        match channel {
            Channel::Ch0 => self.saturated_ch0,
            Channel::Ch1 => self.saturated_ch1,
        }
    }

    /// 1× вибровектор оборота для выбранного канала.
    pub fn vv_1x(&self, channel: Channel) -> VibroVector {
        match channel {
            Channel::Ch0 => self.vv_ch0_1x,
            Channel::Ch1 => self.vv_ch1_1x,
        }
    }
}

#[cfg(test)]
mod tests {
    use vibro_analysis::signal::pll::{
        PllParams,
        run_pll,
    };

    use super::*;
    use crate::recording_file::SYSTIMER_HZ;

    const START_TICK: u64 = 1 << 32;
    const SAMPLES_PER_REV: usize = 40;
    const SAMPLE_TICKS: u64 = 8_000;
    const REV_TICKS: u64 = SAMPLE_TICKS * SAMPLES_PER_REV as u64;
    const AMPLITUDE: f64 = 1_000_000.0;
    const PHASE: f64 = 0.63;

    fn synthetic_3000_rpm() -> (Vec<Sample>, Vec<PllPoint>) {
        let samples = (0..=4 * SAMPLES_PER_REV)
            .map(|i| {
                let theta = TAU * (i % SAMPLES_PER_REV) as f64 / SAMPLES_PER_REV as f64;
                Sample {
                    tick:  START_TICK + i as u64 * SAMPLE_TICKS,
                    ch0:   AdcCount((AMPLITUDE * (theta - PHASE).cos()).round() as i32),
                    ch1:   AdcCount(0),
                    flags: 0,
                }
            })
            .collect();
        let markers: Vec<_> = (0..=4).map(|r| START_TICK + r * REV_TICKS).collect();
        let pll = run_pll(&markers, &PllParams::default_16mhz());
        (samples, pll)
    }

    #[test]
    fn coincident_sample_belongs_to_the_following_revolution() {
        let (mut samples, pll) = synthetic_3000_rpm();
        // Импульс в ch1 отмечает сэмпл на общей границе первых двух оборотов.
        samples[2 * SAMPLES_PER_REV].ch1 = AdcCount(20_000);

        for offset in [0.0, -5e-5, 5e-5] {
            let mut shifted = pll.clone();
            shifted[1].aligned_tick += offset;
            let orders = order_track(&samples, &shifted, START_TICK, SYSTIMER_HZ, 1, false, false);
            assert_eq!(orders.len(), 3, "сдвиг {offset} тика");
            assert_eq!(orders[0].vv_ch1_1x.amplitude, 0.0, "сдвиг {offset} тика");
            assert_eq!(orders[1].vv_ch1_1x.amplitude, 1_000.0, "сдвиг {offset} тика");
            assert_eq!(orders[1].vv_ch1_1x.phase, 0.0, "сдвиг {offset} тика");
            assert_eq!(orders[2].vv_ch1_1x.amplitude, 0.0, "сдвиг {offset} тика");
            for order in orders {
                let vector = order.vv_ch0_1x;
                assert_eq!(order.rpm, 3000.0);
                assert!(
                    (vector.amplitude - AMPLITUDE).abs() < 1.0,
                    "{vector}, сдвиг {offset}"
                );
                assert!((vector.phase - PHASE).abs() < 1e-6, "{vector}, сдвиг {offset}");
            }
        }
    }

    #[test]
    fn roundoff_at_sample_window_edges_keeps_full_revolutions() {
        let (samples, mut pll) = synthetic_3000_rpm();
        let samples = &samples[SAMPLES_PER_REV..];
        pll.first_mut().unwrap().aligned_tick -= 5e-5;
        pll.last_mut().unwrap().aligned_tick += 5e-5;
        let orders = order_track(samples, &pll, samples[0].tick, SYSTIMER_HZ, 1, false, false);
        assert_eq!(orders.len(), 3);
        assert_eq!(orders.first().unwrap().t_from, 0.0);
        assert_eq!(orders.last().unwrap().t_to, 3.0 * REV_TICKS as f64 / SYSTIMER_HZ);
    }

    #[test]
    fn fractional_marker_shift_changes_phase_as_predicted() {
        let (samples, pll) = synthetic_3000_rpm();
        // Оставляем сэмплы после последней границы, чтобы проверить оба знака сдвига.
        let pll = &pll[..pll.len() - 1];
        let reference = order_track(&samples, pll, START_TICK, SYSTIMER_HZ, 1, false, false);
        for offset in [-0.25, 0.25] {
            let mut shifted = pll.to_vec();
            for point in &mut shifted {
                point.aligned_tick += offset;
            }
            let orders = order_track(&samples, &shifted, START_TICK, SYSTIMER_HZ, 1, false, false);
            assert_eq!(orders.len(), reference.len());
            let expected_phase_change = -TAU * offset / REV_TICKS as f64;
            for (order, reference) in orders.iter().zip(&reference) {
                let vector = order.vv_ch0_1x;
                assert!((vector.amplitude - reference.vv_ch0_1x.amplitude).abs() < 1e-8);
                let phase_change = vector.phase - reference.vv_ch0_1x.phase;
                assert!(
                    (phase_change - expected_phase_change).abs() < 1e-12,
                    "сдвиг фазы {phase_change:e}"
                );
            }
        }
    }
}
