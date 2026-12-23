//! Virtual-microphone acoustics and breech backpressure metrics.

use crate::gas::{spl_db, P_AMB};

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

/// Resample to 48 kHz, apply a simple A-weighting IIR cascade, return SEL.
fn a_weighted_sel(t: &[f64], p: &[f64]) -> f64 {
    if t.len() < 4 {
        return 0.0;
    }
    let fs = 48_000.0;
    let t0 = t[0];
    let t1 = *t.last().unwrap();
    let n = (((t1 - t0) * fs).ceil() as usize).clamp(8, 200_000);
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
    a_weight_inplace(&mut x, fs);
    let mut energy = 0.0;
    for v in &x {
        energy += v * v / fs;
    }
    let pref2 = 20.0e-6 * 20.0e-6;
    10.0 * (energy / pref2).max(1e-30).log10()
}

fn a_weight_inplace(x: &mut [f64], fs: f64) {
    // Bilinear-ish one-pole cascade approximating A-weighting poles/zeros.
    let poles = [20.6, 107.7, 737.9, 12194.0];
    // High-pass-ish stages
    for &f in &poles[..3] {
        let a = (-2.0 * std::f64::consts::PI * f / fs).exp();
        let mut y = 0.0;
        let mut xp = 0.0;
        for v in x.iter_mut() {
            let inp = *v;
            y = a * y + inp - xp;
            xp = inp;
            *v = y;
        }
    }
    // Gentle low-pass near 12 kHz
    let a = (-2.0 * std::f64::consts::PI * poles[3] / fs).exp();
    let mut y = 0.0;
    for v in x.iter_mut() {
        y = (1.0 - a) * *v + a * y;
        *v = y * 1.2589; // +2 dB A-weight gain approx
    }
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
