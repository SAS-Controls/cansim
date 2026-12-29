//! Virtual-microphone acoustics and breech backpressure metrics.

use crate::gas::{spl_db, P_AMB, P_REF_SPL};

#[derive(Clone, Debug, Default)]
pub struct Trace {
    pub t: Vec<f64>,
    pub p_mic: Vec<f64>,
    pub p_breech: Vec<f64>,
    pub v_exit: Vec<f64>,
}

#[derive(Clone, Debug, Default)]
pub struct Metrics {
    /// Positive peak overpressure, max(p - p_amb, 0). Primary blast metric.
    pub peak_overpressure_pa: f64,
    pub peak_spl_db: f64,
    /// Peak-to-peak / max absolute swing, max(|p - p_amb|).
    pub peak_swing_pa: f64,
    pub peak_swing_db: f64,
    pub a_sel_db: f64,
    /// Instantaneous A-weighted peak, dB re 20 µPa. See [`a_weighted_peak_db`].
    pub peak_a_db: f64,
    pub exit_jet_peak_mps: f64,
    pub breech_impulse_pa_s: f64,
    pub peak_breech_pa: f64,
}

impl Trace {
    pub fn push(&mut self, t: f64, p_mic: f64, p_breech: f64, v_exit: f64) {
        self.t.push(t);
        self.p_mic.push(p_mic);
        self.p_breech.push(p_breech);
        self.v_exit.push(v_exit);
    }

    pub fn metrics(&self) -> Metrics {
        if self.t.is_empty() {
            return Metrics::default();
        }
        let mut peak_op: f64 = 0.0;
        let mut peak_swing: f64 = 0.0;
        let mut peak_br = P_AMB;
        let mut jet: f64 = 0.0;
        for i in 0..self.t.len() {
            let dp = self.p_mic[i] - P_AMB;
            peak_op = peak_op.max(dp.max(0.0));
            peak_swing = peak_swing.max(dp.abs());
            peak_br = peak_br.max(self.p_breech[i]);
            jet = jet.max(self.v_exit[i]);
        }
        let impulse = integrate_positive(&self.t, &self.p_breech);
        Metrics {
            peak_overpressure_pa: peak_op,
            peak_spl_db: spl_db(peak_op),
            peak_swing_pa: peak_swing,
            peak_swing_db: spl_db(peak_swing),
            a_sel_db: a_weighted_sel(&self.t, &self.p_mic),
            peak_a_db: a_weighted_peak_db(&self.t, &self.p_mic),
            exit_jet_peak_mps: jet,
            breech_impulse_pa_s: impulse,
            peak_breech_pa: peak_br,
        }
    }
}

fn integrate_positive(t: &[f64], p: &[f64]) -> f64 {
    let mut acc = 0.0;
    for i in 1..t.len() {
        let dt = (t[i] - t[i - 1]).max(0.0);
        let a = (p[i - 1] - P_AMB).max(0.0);
        let b = (p[i] - P_AMB).max(0.0);
        acc += 0.5 * (a + b) * dt;
    }
    acc
}

/// Resample to 48 kHz and apply IEC 61672 A-weighting.
pub fn resample_overpressure(t: &[f64], p: &[f64], fs: f64) -> Vec<f64> {
    if t.len() < 2 {
        return Vec::new();
    }
    let t0 = t[0];
    let t1 = *t.last().unwrap();
    let n = (((t1 - t0) * fs).ceil() as usize).clamp(8, 400_000);
    let mut x = vec![0.0; n];
    let mut j = 0;
    for i in 0..n {
        let ti = t0 + i as f64 / fs;
        while j + 1 < t.len() && t[j + 1] < ti {
            j += 1;
        }
        let p_i = if j + 1 < t.len() {
            let u = ((ti - t[j]) / (t[j + 1] - t[j]).max(1e-12)).clamp(0.0, 1.0);
            p[j] * (1.0 - u) + p[j + 1] * u
        } else {
            p[j]
        };
        x[i] = p_i - P_AMB;
    }
    x
}

/// A-weighted sound exposure level, dB re (20 µPa)²·s.
pub fn a_weighted_sel(t: &[f64], p: &[f64]) -> f64 {
    if t.len() < 4 {
        return 0.0;
    }
    let fs = 48_000.0;
    let mut x = resample_overpressure(t, p, fs);
    a_weight_inplace(&mut x, fs);
    let mut energy = 0.0;
    for v in &x {
        energy += v * v / fs;
    }
    let pref2 = P_REF_SPL * P_REF_SPL;
    10.0 * (energy / pref2).max(1e-30).log10()
}

/// Instantaneous A-weighted peak level, dB(A) re 20 µPa.
///
/// The waveform is resampled to 48 kHz, passed through the IEC 61672
/// A-weighting filter, and the largest absolute sample is converted with
/// `20 log10(|p|_peak / 20 µPa)`. This is a peak reading, not Fast (125 ms)
/// or Impulse (35 ms) time-weighted RMS. Blast peaks are shorter than those
/// windows, so a meter on Fast or Impulse would read lower.
pub fn a_weighted_peak_db(t: &[f64], p: &[f64]) -> f64 {
    if t.len() < 4 {
        return 0.0;
    }
    let fs = 48_000.0;
    let mut x = resample_overpressure(t, p, fs);
    a_weight_inplace(&mut x, fs);
    let mut peak: f64 = 0.0;
    for v in &x {
        peak = peak.max(v.abs());
    }
    spl_db(peak)
}

/// IEC 61672 A-weighting magnitude at frequency `f`, relative to 1 kHz.
pub fn a_weight_gain_db(f: f64) -> f64 {
    let f2 = f * f;
    let f1 = 20.598997;
    let f2p = 107.65265;
    let f3 = 737.86223;
    let f4 = 12194.217;
    let ra = (f4 * f4 * f2 * f2)
        / ((f2 + f1 * f1) * ((f2 + f2p * f2p) * (f2 + f3 * f3)).sqrt() * (f2 + f4 * f4));
    let f = 1000.0;
    let f2 = f * f;
    let ra1000 = (f4 * f4 * f2 * f2)
        / ((f2 + f1 * f1) * ((f2 + f2p * f2p) * (f2 + f3 * f3)).sqrt() * (f2 + f4 * f4));
    20.0 * (ra / ra1000).log10()
}

/// Apply IEC 61672 A-weighting in place with a bilinear biquad cascade.
pub fn a_weight_inplace(x: &mut [f64], fs: f64) {
    // Analog A-weighting:
    // H(s) = K s^4 / ((s+ω1)^2 (s+ω2)(s+ω3)(s+ω4)^2)
    // with K chosen so |H(j 2π 1000)| = 1.
    let f1 = 20.598997;
    let f2 = 107.65265;
    let f3 = 737.86223;
    let f4 = 12194.217;
    let w1 = 2.0 * std::f64::consts::PI * f1;
    let w2 = 2.0 * std::f64::consts::PI * f2;
    let w3 = 2.0 * std::f64::consts::PI * f3;
    let w4 = 2.0 * std::f64::consts::PI * f4;

    // Two zeros at DC with poles at ω1: s^2 / (s+ω1)^2
    biquad_inplace(x, bilinear_hp2(w1, fs));
    // Zero at DC with pole at ω2: s / (s+ω2)
    biquad_inplace(x, bilinear_hp1(w2, fs));
    // Zero at DC with pole at ω3: s / (s+ω3)
    biquad_inplace(x, bilinear_hp1(w3, fs));
    // Two poles at ω4: 1 / (s+ω4)^2, then gain.
    biquad_inplace(x, bilinear_lp2(w4, fs));

    let g = a_weight_linear_gain();
    for v in x.iter_mut() {
        *v *= g;
    }
}

fn a_weight_linear_gain() -> f64 {
    // |s^4 / ((s+ω1)^2 (s+ω2)(s+ω3)(s+ω4)^2)| at 1 kHz, inverted, times
    // the analog high-frequency gain ω4² that the last stage omitted...
    // The cascade above is s^4 / ((s+ω1)^2 (s+ω2)(s+ω3)(s+ω4)^2) times ω4²
    // because bilinear_lp2 implements ω4² / (s+ω4)^2 so the analog prototype
    // stays well scaled. Restore the IEC normalisation at 1 kHz.
    let f = 1000.0;
    let w = 2.0 * std::f64::consts::PI * f;
    let f1 = 20.598997;
    let f2 = 107.65265;
    let f3 = 737.86223;
    let f4 = 12194.217;
    let w1 = 2.0 * std::f64::consts::PI * f1;
    let w2 = 2.0 * std::f64::consts::PI * f2;
    let w3 = 2.0 * std::f64::consts::PI * f3;
    let w4 = 2.0 * std::f64::consts::PI * f4;
    let s2 = w * w;
    let mag = (s2 * s2)
        / ((s2 + w1 * w1) * (s2 + w2 * w2).sqrt() * (s2 + w3 * w3).sqrt() * (s2 + w4 * w4));
    // bilinear_lp2 contributes ω4² in the numerator.
    let mag = mag * (w4 * w4);
    1.0 / mag.max(1e-18)
}

#[derive(Clone, Copy)]
struct Biquad {
    b0: f64,
    b1: f64,
    b2: f64,
    a1: f64,
    a2: f64,
}

fn bilinear_hp2(w: f64, fs: f64) -> Biquad {
    // s^2 / (s+w)^2
    let k = 2.0 * fs;
    let n0 = k * k;
    let n1 = -2.0 * k * k;
    let n2 = k * k;
    let d0 = k * k + 2.0 * k * w + w * w;
    let d1 = -2.0 * k * k + 2.0 * w * w;
    let d2 = k * k - 2.0 * k * w + w * w;
    Biquad {
        b0: n0 / d0,
        b1: n1 / d0,
        b2: n2 / d0,
        a1: d1 / d0,
        a2: d2 / d0,
    }
}

fn bilinear_hp1(w: f64, fs: f64) -> Biquad {
    // s / (s+w)
    let k = 2.0 * fs;
    let n0 = k;
    let n1 = -k;
    let d0 = k + w;
    let d1 = -k + w;
    Biquad {
        b0: n0 / d0,
        b1: n1 / d0,
        b2: 0.0,
        a1: d1 / d0,
        a2: 0.0,
    }
}

fn bilinear_lp2(w: f64, fs: f64) -> Biquad {
    // w^2 / (s+w)^2, with the pole prewarped so the digital corner stays at w.
    let k = w / (w / (2.0 * fs)).tan();
    let ww = w * w;
    let n0 = ww;
    let n1 = 2.0 * ww;
    let n2 = ww;
    let d0 = k * k + 2.0 * k * w + ww;
    let d1 = -2.0 * k * k + 2.0 * ww;
    let d2 = k * k - 2.0 * k * w + ww;
    Biquad {
        b0: n0 / d0,
        b1: n1 / d0,
        b2: n2 / d0,
        a1: d1 / d0,
        a2: d2 / d0,
    }
}

fn biquad_inplace(x: &mut [f64], q: Biquad) {
    let mut x1 = 0.0;
    let mut x2 = 0.0;
    let mut y1 = 0.0;
    let mut y2 = 0.0;
    for v in x.iter_mut() {
        let xn = *v;
        let yn = q.b0 * xn + q.b1 * x1 + q.b2 * x2 - q.a1 * y1 - q.a2 * y2;
        x2 = x1;
        x1 = xn;
        y2 = y1;
        y1 = yn;
        *v = yn;
    }
}

/// Measure the digital A-weighting gain of a sine at `freq`.
pub fn a_weight_filter_gain_db(freq: f64, fs: f64) -> f64 {
    let n = (fs * 0.25) as usize;
    let skip = n / 4;
    let mut x: Vec<f64> = (0..n)
        .map(|i| (2.0 * std::f64::consts::PI * freq * i as f64 / fs).sin())
        .collect();
    a_weight_inplace(&mut x, fs);
    let mut acc = 0.0;
    let mut count = 0.0f64;
    for v in x.iter().skip(skip) {
        acc += v * v;
        count += 1.0;
    }
    let rms = (acc / count.max(1.0)).sqrt();
    20.0 * (rms / (0.5f64.sqrt())).max(1e-18).log10()
}

#[derive(Clone, Debug, Default)]
pub struct CompareDelta {
    pub peak_spl_db: f64,
    pub a_sel_db: f64,
    pub breech_impulse_pa_s: f64,
    pub exit_jet_peak_mps: f64,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn positive_peak_ignores_late_negative_dip() {
        let mut tr = Trace::default();
        tr.push(0.0, P_AMB, P_AMB, 0.0);
        tr.push(0.0004, P_AMB + 1800.0, P_AMB, 100.0);
        tr.push(0.0015, P_AMB - 56000.0, P_AMB, 10.0);
        let m = tr.metrics();
        assert!((m.peak_overpressure_pa - 1800.0).abs() < 1.0);
        assert!((m.peak_swing_pa - 56000.0).abs() < 1.0);
        assert!(m.peak_spl_db < m.peak_swing_db);
        assert!(m.peak_a_db.is_finite());
    }

    #[test]
    fn a_weighting_matches_iec_table() {
        let fs = 48_000.0;
        let g1k = a_weight_filter_gain_db(1000.0, fs);
        assert!(g1k.abs() < 0.35, "1 kHz gain {g1k:.3} dB, expected 0");
        let g100 = a_weight_filter_gain_db(100.0, fs);
        let e100 = a_weight_gain_db(100.0);
        assert!(
            (g100 - e100).abs() < 1.0,
            "100 Hz gain {g100:.2} dB, IEC {e100:.2} dB"
        );
        let g10k = a_weight_filter_gain_db(10_000.0, fs);
        let e10k = a_weight_gain_db(10_000.0);
        assert!(
            (g10k - e10k).abs() < 1.5,
            "10 kHz gain {g10k:.2} dB, IEC {e10k:.2} dB"
        );
        assert!(e100 < -19.0 && e100 > -20.0);
    }
}

impl CompareDelta {
    pub fn b_minus_a(a: &Metrics, b: &Metrics) -> Self {
        Self {
            peak_spl_db: b.peak_spl_db - a.peak_spl_db,
            a_sel_db: b.a_sel_db - a.a_sel_db,
            breech_impulse_pa_s: b.breech_impulse_pa_s - a.breech_impulse_pa_s,
            exit_jet_peak_mps: b.exit_jet_peak_mps - a.exit_jet_peak_mps,
        }
    }
}
