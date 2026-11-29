//! Порядковый анализ по оборотам: IQ-демодуляция 1×/2× между выровненными
//! метками оборота и усреднение векторов. Общий тракт для окна приёмника,
//! балансировки и CLI.

use vibro_analysis::math::complex::VibroVector;
use vibro_analysis::signal::pll::{
    PllPoint,
    interpolate_phase,
};
use vibro_protocol::Sample;

// ---------------------------------------------------------------------------
// IQ demodulation: 1x extraction with EMA low-pass filter
// ---------------------------------------------------------------------------

/// Результат IQ-демодуляции в одной точке (один оборот).
pub struct OrderPoint {
    /// Время середины оборота (секунды от start_tick).
    pub t_mid:     f64,
    /// 1x вибровектор ch0 (после LPF).
    pub vv_ch0_1x: VibroVector,
    /// 1x вибровектор ch1 (после LPF).
    pub vv_ch1_1x: VibroVector,
    /// 2x вибровектор ch0 (после LPF).
    pub vv_ch0_2x: VibroVector,
    /// 2x вибровектор ch1 (после LPF).
    pub vv_ch1_2x: VibroVector,
    /// RPM этого оборота (из PLL smooth_period).
    pub rpm:       f64,
}

/// IQ-демодуляция 1x/2x по оборотам целиком внутри окна сэмплов.
///
/// Для каждого оборота [pll[i].aligned_tick, pll[i+1].aligned_tick):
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
    if pll.len() < 2 || samples.len() < 4 {
        return Vec::new();
    }

    let pga_f = pga as f64;
    let mut results = Vec::with_capacity(pll.len());
    let first_sample_tick = samples[0].tick as f64;
    let last_sample_tick = samples.last().unwrap().tick as f64;

    // Курсор сэмплов движется вперёд по мере обхода оборотов.
    let mut si = 0;

    for w in pll.windows(2) {
        let tick_from = w[0].aligned_tick;
        let tick_to = w[1].aligned_tick;

        // На неполном обороте суммы IQ теряют ортогональность гармоник.
        if tick_from < first_sample_tick || tick_to > last_sample_tick {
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
            let theta = interpolate_phase(pll, s.tick, systimer_hz).1;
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
            n += 1;
            j += 1;
        }
        si = j;

        if n == 0 {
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
            vv_ch0_1x,
            vv_ch1_1x,
            vv_ch0_2x,
            vv_ch1_2x,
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
            t_mid:     pts[i].t_mid,
            rpm:       pts[i].rpm,
            vv_ch0_1x: avg(i0_1x, q0_1x),
            vv_ch1_1x: avg(i1_1x, q1_1x),
            vv_ch0_2x: avg(i0_2x, q0_2x),
            vv_ch1_2x: avg(i1_2x, q1_2x),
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
    /// 1× вибровектор оборота для выбранного канала.
    pub fn vv_1x(&self, channel: Channel) -> VibroVector {
        match channel {
            Channel::Ch0 => self.vv_ch0_1x,
            Channel::Ch1 => self.vv_ch1_1x,
        }
    }
}

/// Среднее 1x вибровектора канала по order_points в диапазоне [t_from, t_to].
/// Усреднение в IQ-пространстве (корректно для фазы).
/// Возвращает None если в диапазоне нет точек.
pub fn mean_1x_in_range(pts: &[OrderPoint], channel: Channel, t_from: f64, t_to: f64) -> Option<VibroVector> {
    let mut i_acc = 0.0f64;
    let mut q_acc = 0.0f64;
    let mut count = 0u32;
    for p in pts {
        if p.t_mid >= t_from && p.t_mid <= t_to {
            let vv = p.vv_1x(channel);
            i_acc += vv.amplitude * vv.phase.cos();
            q_acc += vv.amplitude * vv.phase.sin();
            count += 1;
        }
    }
    if count == 0 {
        return None;
    }
    let n = count as f64;
    Some(VibroVector::new(
        (i_acc / n).hypot(q_acc / n),
        (q_acc / n).atan2(i_acc / n),
    ))
}
