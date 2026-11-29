use std::sync::{
    Arc,
    Mutex,
};

use vibro_analysis::math::complex::VibroVector;
use vibro_analysis::signal::average::time_synchronous_average;
use vibro_analysis::signal::fft::{
    Spectrum,
    compute_spectrum,
};
use vibro_analysis::signal::goertzel::vibro_goertzel_hanning;
use vibro_analysis::signal::keyphasor::{
    correct_phase,
    rpm_from_keyphasor,
};
use vibro_protocol::Sample;
use vibro_types::{
    Hertz,
    Rpm,
    SampleIndex,
    SampleRateHz,
};

use crate::recording::Shared;

/// Результат FFT-анализа последнего блока (обновляется по кнопке или автоматически).
pub(crate) struct FftResult {
    pub(crate) spectrum_ch0:  Spectrum,
    pub(crate) spectrum_ch1:  Spectrum,
    /// Оценка RPM для текущего блока.
    pub(crate) rpm_estimated: Rpm,
    /// Источник оценки RPM/фазы: keyphasor или спектр.
    pub(crate) rpm_source:    &'static str,
    /// Вибровектор 1x ch0
    pub(crate) vv_ch0_1x:     VibroVector,
    /// Вибровектор 1x ch1
    pub(crate) vv_ch1_1x:     VibroVector,
}

pub(crate) fn keyphasor_indices(samples: &[Sample]) -> Vec<SampleIndex> {
    samples
        .iter()
        .enumerate()
        .filter_map(|(idx, sample)| sample.keyphasor().then_some(SampleIndex(idx)))
        .collect()
}

pub(crate) fn analyze_block(
    samples: &[Sample],
    sample_rate: SampleRateHz,
    pga: u8,
    rpm_search_min: Rpm,
    rpm_search_max: Rpm,
) -> Option<(Rpm, &'static str, VibroVector, VibroVector)> {
    if sample_rate.as_f64() < 1.0 || samples.len() < 64 {
        return None;
    }

    // Нормализация на PGA: raw / pga → LSB при PGA=1.
    let pga_f = pga as f64;
    let ch0: Vec<f64> = samples.iter().map(|s| s.ch0.as_f64() / pga_f).collect();
    let ch1: Vec<f64> = samples.iter().map(|s| s.ch1.as_f64() / pga_f).collect();
    let kp_indices = keyphasor_indices(samples);
    let sample_rate_hz = sample_rate.as_hz();

    if kp_indices.len() >= 3 {
        let rpm = rpm_from_keyphasor(&kp_indices, sample_rate_hz);
        let f_rot = rpm.as_hz();
        let points_per_rev = ((sample_rate_hz.as_f64() / f_rot.as_f64()).round() as usize).max(32);

        let tsa_ch0 = time_synchronous_average(&ch0, &kp_indices, points_per_rev);
        let tsa_ch1 = time_synchronous_average(&ch1, &kp_indices, points_per_rev);
        let virtual_sample_rate = Hertz::new(f_rot.as_f64() * points_per_rev as f64);

        let sp0 = compute_spectrum(&tsa_ch0.samples, virtual_sample_rate);
        let sp1 = compute_spectrum(&tsa_ch1.samples, virtual_sample_rate);

        Some((rpm, "tsa", sp0.vibro_at(f_rot), sp1.vibro_at(f_rot)))
    } else if kp_indices.len() >= 2 {
        let rpm = rpm_from_keyphasor(&kp_indices, sample_rate_hz);
        let f_rot = rpm.as_hz();
        let kp_sample = kp_indices[0];

        let vv_ch0 = correct_phase(
            vibro_goertzel_hanning(&ch0, f_rot, sample_rate_hz),
            kp_sample,
            f_rot,
            sample_rate_hz,
        );
        let vv_ch1 = correct_phase(
            vibro_goertzel_hanning(&ch1, f_rot, sample_rate_hz),
            kp_sample,
            f_rot,
            sample_rate_hz,
        );

        Some((rpm, "keyphasor", vv_ch0, vv_ch1))
    } else {
        let sp0 = compute_spectrum(&ch0, sample_rate_hz);
        let sp1 = compute_spectrum(&ch1, sample_rate_hz);
        let rpm = sp0.estimate_rpm(rpm_search_min, rpm_search_max);
        let f_rot = rpm.as_hz();
        Some((rpm, "spectrum", sp0.vibro_at(f_rot), sp1.vibro_at(f_rot)))
    }
}

/// Диапазон выбора в записи (секунды). None = весь диапазон.
pub(crate) type RecRange = Option<(f64, f64)>;

pub(crate) fn current_view_samples(
    shared: &Arc<Mutex<Shared>>,
    view_recording: Option<usize>,
    range: RecRange,
) -> Option<(Vec<Sample>, SampleRateHz, u8)> {
    let sh = shared.lock().unwrap();

    match view_recording {
        None => {
            let sample_rate = sh.sample_rate;
            if sample_rate.as_f64() < 1.0 {
                return None;
            }
            Some((sh.live_buf.iter().copied().collect(), sample_rate, sh.pga))
        }
        Some(idx) => {
            let rec = sh.recordings.get(idx)?;
            let sample_rate = rec.sample_rate;
            if sample_rate.as_f64() < 1.0 {
                return None;
            }
            let samples = match range {
                Some((from_s, to_s)) => {
                    let sr = sample_rate.as_f64();
                    let from_idx = (from_s * sr).round() as usize;
                    let to_idx = ((to_s * sr).round() as usize).min(rec.samples.len());
                    if from_idx < to_idx {
                        rec.samples[from_idx..to_idx].to_vec()
                    } else {
                        rec.samples.clone()
                    }
                }
                None => rec.samples.clone(),
            };
            Some((samples, sample_rate, rec.pga))
        }
    }
}

pub(crate) fn current_measurement(
    shared: &Arc<Mutex<Shared>>,
    view_recording: Option<usize>,
    rpm_search_min: Rpm,
    rpm_search_max: Rpm,
    range: RecRange,
) -> Option<(Rpm, &'static str, [VibroVector; 2])> {
    let (samples, sample_rate, pga) = current_view_samples(shared, view_recording, range)?;
    let (rpm, source, vv_ch0, vv_ch1) =
        analyze_block(&samples, sample_rate, pga, rpm_search_min, rpm_search_max)?;
    Some((rpm, source, [vv_ch0, vv_ch1]))
}
