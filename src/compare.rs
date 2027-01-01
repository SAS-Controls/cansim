//! Time-aligned comparison of saved and live suppressor simulations.
//!
//! Two runs can have different frame counts and slightly different timestamps.
//! Playback, stepping, and live matching all look up frames by physical time
//! `t` so both cans stay on the same instant.

use crate::ammo::AmmoPreset;
use crate::metrics::{CompareDelta, Metrics};
use crate::sim::{Quality, SimConfig, SimMode, SimResult};
use crate::viz::CutawayFrame;

/// Seconds closer than this count as the same recorded instant.
const TIME_EPS: f64 = 1.0e-9;

/// Index of the frame whose timestamp is nearest to `t`.
///
/// Empty input returns 0. Times past either end clamp to the first or last
/// frame. Ties keep the earlier frame so a live clock does not jump ahead.
pub fn frame_index_at_time(times: &[f64], t: f64) -> usize {
    if times.is_empty() {
        return 0;
    }
    if !t.is_finite() {
        return 0;
    }
    let mut best = 0usize;
    let mut best_dt = (times[0] - t).abs();
    for (i, &ti) in times.iter().enumerate().skip(1) {
        let dt = (ti - t).abs();
        if dt + TIME_EPS < best_dt {
            best = i;
            best_dt = dt;
        }
    }
    best
}

/// Frame timestamps from a result, in recorded order.
pub fn frame_times(result: &SimResult) -> Vec<f64> {
    result.frames.iter().map(|f| f.t).collect()
}

/// Nearest recorded frame on `result` at physical time `t`.
pub fn frame_at_time<'a>(result: &'a SimResult, t: f64) -> Option<&'a CutawayFrame> {
    if result.frames.is_empty() {
        return None;
    }
    let times = frame_times(result);
    result.frames.get(frame_index_at_time(&times, t))
}

/// Sorted unique timestamps from one or two runs, used as the shared timeline.
pub fn merged_timeline(a: &[f64], b: &[f64]) -> Vec<f64> {
    let mut times: Vec<f64> = a
        .iter()
        .chain(b.iter())
        .copied()
        .filter(|t| t.is_finite())
        .collect();
    times.sort_by(|x, y| x.partial_cmp(y).unwrap_or(std::cmp::Ordering::Equal));
    times.dedup_by(|x, y| (*x - *y).abs() <= 1.0e-7);
    times
}

/// Shared playback timeline for two finished results.
pub fn timeline_for_results(a: &SimResult, b: Option<&SimResult>) -> Vec<f64> {
    let ta = frame_times(a);
    match b {
        Some(b) => merged_timeline(&ta, &frame_times(b)),
        None => ta,
    }
}

/// Latest physical time covered by either run.
pub fn timeline_end(times: &[f64]) -> f64 {
    times.last().copied().unwrap_or(0.0)
}

/// Index on a shared timeline nearest to `t`.
pub fn timeline_index_at_time(times: &[f64], t: f64) -> usize {
    frame_index_at_time(times, t)
}

/// Acoustic and backpressure deltas, Can B minus Can A.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MetricDeltas {
    pub peak_spl_db: f64,
    pub peak_overpressure_pa: f64,
    pub a_sel_db: f64,
    pub breech_impulse_pa_s: f64,
    pub peak_breech_pa: f64,
    pub exit_jet_peak_mps: f64,
}

impl MetricDeltas {
    pub fn b_minus_a(a: &Metrics, b: &Metrics) -> Self {
        Self {
            peak_spl_db: b.peak_spl_db - a.peak_spl_db,
            peak_overpressure_pa: b.peak_overpressure_pa - a.peak_overpressure_pa,
            a_sel_db: b.a_sel_db - a.a_sel_db,
            breech_impulse_pa_s: b.breech_impulse_pa_s - a.breech_impulse_pa_s,
            peak_breech_pa: b.peak_breech_pa - a.peak_breech_pa,
            exit_jet_peak_mps: b.exit_jet_peak_mps - a.exit_jet_peak_mps,
        }
    }

    pub fn as_compare_delta(&self) -> CompareDelta {
        CompareDelta {
            peak_spl_db: self.peak_spl_db,
            a_sel_db: self.a_sel_db,
            breech_impulse_pa_s: self.breech_impulse_pa_s,
            exit_jet_peak_mps: self.exit_jet_peak_mps,
        }
    }
}

/// One setting that differs between the two cans.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SettingMismatch {
    pub label: &'static str,
    pub a: String,
    pub b: String,
}

impl SettingMismatch {
    pub fn badge(&self) -> String {
        format!("{}: {} vs {}", self.label, self.a, self.b)
    }
}

/// Settings that should match before a delta is treated as a fair ranking.
pub fn setting_mismatches(a: &SimConfig, b: &SimConfig) -> Vec<SettingMismatch> {
    let mut out = Vec::new();
    if a.ammo != b.ammo {
        out.push(SettingMismatch {
            label: "cartridge",
            a: a.ammo.label().into(),
            b: b.ammo.label().into(),
        });
    } else if a.ammo == AmmoPreset::Custom {
        let same_custom = match (&a.custom, &b.custom) {
            (Some(ca), Some(cb)) => {
                (ca.peak_pressure_pa - cb.peak_pressure_pa).abs() < 1.0
                    && (ca.gas_temp_k - cb.gas_temp_k).abs() < 0.5
                    && (ca.bore_diameter_m - cb.bore_diameter_m).abs() < 1.0e-6
            }
            (None, None) => true,
            _ => false,
        };
        if !same_custom {
            out.push(SettingMismatch {
                label: "custom load",
                a: "Can A".into(),
                b: "Can B".into(),
            });
        }
    }
    if (a.barrel_in - b.barrel_in).abs() > 0.05 {
        out.push(SettingMismatch {
            label: "barrel",
            a: format!("{:.1} in", a.barrel_in),
            b: format!("{:.1} in", b.barrel_in),
        });
    }
    if a.mode != b.mode {
        out.push(SettingMismatch {
            label: "mode",
            a: mode_short(a.mode).into(),
            b: mode_short(b.mode).into(),
        });
    }
    if a.quality != b.quality {
        out.push(SettingMismatch {
            label: "preset",
            a: a.quality.label().into(),
            b: b.quality.label().into(),
        });
    }
    if a.simulate_bullet != b.simulate_bullet {
        out.push(SettingMismatch {
            label: "bullet",
            a: bullet_label(a.simulate_bullet).into(),
            b: bullet_label(b.simulate_bullet).into(),
        });
    }
    if (a.mic_distance_m - b.mic_distance_m).abs() > 5.0e-4 {
        out.push(SettingMismatch {
            label: "mic distance",
            a: format!("{:.0} mm", a.mic_distance_m * 1000.0),
            b: format!("{:.0} mm", b.mic_distance_m * 1000.0),
        });
    }
    if (a.mic_angle_deg - b.mic_angle_deg).abs() > 0.5 {
        out.push(SettingMismatch {
            label: "mic angle",
            a: format!("{:.0}°", a.mic_angle_deg),
            b: format!("{:.0}°", b.mic_angle_deg),
        });
    }
    out
}

/// Short mismatch summary for a status badge. Empty when the setups match.
pub fn mismatch_badge(mismatches: &[SettingMismatch]) -> Option<String> {
    if mismatches.is_empty() {
        None
    } else {
        let labels: Vec<&str> = mismatches.iter().map(|m| m.label).collect();
        Some(format!("Settings differ: {}", labels.join(", ")))
    }
}

/// Caption for one compare panel: role, can name, cartridge, mode, preset, time.
pub fn slot_caption(role: &str, name: &str, cfg: &SimConfig, t_s: f64, saved: bool) -> String {
    let source = if saved { "saved" } else { "live" };
    format!(
        "{role}  {name}  {}  {}  {}  {source}  t = {:.2} ms",
        cfg.ammo.label(),
        mode_short(cfg.mode),
        cfg.quality.label(),
        t_s * 1.0e3
    )
}

fn mode_short(mode: SimMode) -> &'static str {
    match mode {
        SimMode::Axisymmetric => "2D Axi",
        SimMode::Full3D => "3D",
    }
}

fn bullet_label(on: bool) -> &'static str {
    if on {
        "bullet on"
    } else {
        "gas-only"
    }
}

/// Pair of loaded sessions ready for a saved-versus-saved comparison.
#[derive(Clone, Debug)]
pub struct LoadedCompare {
    pub a_name: String,
    pub b_name: String,
    pub config_a: SimConfig,
    pub config_b: SimConfig,
    pub result_a: SimResult,
    pub result_b: SimResult,
    pub deltas: MetricDeltas,
    pub mismatches: Vec<SettingMismatch>,
    pub timeline: Vec<f64>,
}

/// Build a comparison from two already-loaded cans, using Can A of each file
/// unless the second file is itself a Compare run and `prefer_b` is set.
pub fn compare_loaded_cans(
    name_a: impl Into<String>,
    config_a: SimConfig,
    result_a: SimResult,
    name_b: impl Into<String>,
    config_b: SimConfig,
    result_b: SimResult,
) -> LoadedCompare {
    let deltas = MetricDeltas::b_minus_a(&result_a.metrics, &result_b.metrics);
    let mismatches = setting_mismatches(&config_a, &config_b);
    let timeline = timeline_for_results(&result_a, Some(&result_b));
    LoadedCompare {
        a_name: name_a.into(),
        b_name: name_b.into(),
        config_a,
        config_b,
        result_a,
        result_b,
        deltas,
        mismatches,
        timeline,
    }
}

/// Fast check used by `--self-test`.
pub fn self_test_compare() -> Result<(), String> {
    let saved = [0.0, 0.00040, 0.00080, 0.00120];
    if frame_index_at_time(&saved, 0.00055) != 1 {
        return Err("saved baseline frame did not match the live timestamp".into());
    }
    let merged = merged_timeline(&[0.0, 0.0004, 0.0008], &[0.0, 0.0003, 0.0008, 0.0011]);
    if merged.len() != 5 {
        return Err(format!(
            "merged timeline length {}, expected 5",
            merged.len()
        ));
    }
    let mut a = Metrics::default();
    a.peak_spl_db = 162.4;
    a.peak_overpressure_pa = 2400.0;
    a.peak_breech_pa = 180_000.0;
    let mut b = a.clone();
    b.peak_spl_db = 159.1;
    b.peak_overpressure_pa = 1800.0;
    b.peak_breech_pa = 195_000.0;
    let d = MetricDeltas::b_minus_a(&a, &b);
    if (d.peak_spl_db + 3.3).abs() > 1e-9 {
        return Err("peak dB delta changed".into());
    }
    if d.peak_spl_db >= 0.0 {
        return Err("quieter Can B should report a negative peak SPL delta".into());
    }
    let mut cfg_a = SimConfig::default();
    cfg_a.mode = SimMode::Axisymmetric;
    let mut cfg_b = SimConfig::default();
    cfg_b.mode = SimMode::Full3D;
    cfg_b.quality = Quality::Fast;
    if setting_mismatches(&cfg_a, &cfg_b).len() < 2 {
        return Err("mode and preset mismatch was not flagged".into());
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::metrics::Trace;
    use crate::viz::CutawayFrame;

    fn frame_at(t: f64) -> CutawayFrame {
        CutawayFrame {
            nz: 1,
            nr: 1,
            z0: 0.0,
            dz: 0.002,
            dr: 0.002,
            solid: vec![false],
            rho: vec![1.2],
            p: vec![101325.0],
            u: vec![0.0],
            v: vec![0.0],
            speed: vec![0.0],
            mach: vec![0.0],
            temp: vec![300.0],
            t,
            bullet_nose_m: None,
            bullet_len_m: 0.0,
            bullet_radius_m: 0.0,
        }
    }

    fn result_with_times(name: &str, times: &[f64], spl: f64, op: f64, breech: f64) -> SimResult {
        let mut trace = Trace::default();
        for &t in times {
            trace.push(t, 101_325.0 + op, breech, 100.0);
        }
        let mut metrics = trace.metrics();
        metrics.peak_spl_db = spl;
        metrics.peak_overpressure_pa = op;
        metrics.peak_breech_pa = breech;
        SimResult {
            name: name.into(),
            frames: times.iter().copied().map(frame_at).collect(),
            preview: crate::mesh::Mask2D {
                nz: 1,
                nr: 1,
                dz: 0.002,
                dr: 0.002,
                z0: 0.0,
                solid: vec![false],
            },
            trace,
            metrics,
            steps: times.len(),
            t_end: times.last().copied().unwrap_or(0.0),
            wall_s: 0.1,
            notes: "test".into(),
            mic_z: 0.18,
            mic_r: 0.035,
            wall: None,
            volumes: None,
            solved_slice_angle_deg: 0.0,
            blast_z0: f32::NAN,
            body_shell_r: 0.0,
            backend: "CPU".into(),
            farfield: crate::farfield::FarFieldReport::default(),
            bare: None,
            bare_delta: None,
            afterburn: None,
        }
    }

    #[test]
    fn nearest_frame_matches_live_timestamp_across_uneven_counts() {
        let saved = [0.0, 0.00040, 0.00080, 0.00120];
        let live_t = 0.00055;
        let idx = frame_index_at_time(&saved, live_t);
        assert_eq!(idx, 1, "0.55 ms is nearer to the 0.40 ms saved frame");
        assert_eq!(frame_index_at_time(&saved, 0.00080), 2);
        assert_eq!(frame_index_at_time(&saved, -1.0), 0);
        assert_eq!(frame_index_at_time(&saved, 0.010), 3);
        assert_eq!(frame_index_at_time(&[], 0.001), 0);
    }

    #[test]
    fn merged_timeline_keeps_both_clocks_and_drops_duplicates() {
        let a = [0.0, 0.0004, 0.0008];
        let b = [0.0, 0.0003, 0.0006, 0.0008, 0.0011];
        let merged = merged_timeline(&a, &b);
        assert_eq!(merged.len(), 6);
        assert!((merged[1] - 0.0003).abs() < 1e-12);
        assert!((timeline_end(&merged) - 0.0011).abs() < 1e-12);
        let idx = timeline_index_at_time(&merged, 0.0006);
        assert!((merged[idx] - 0.0006).abs() < 1e-12);
    }

    #[test]
    fn frame_at_time_picks_each_can_independently() {
        let a = result_with_times("a", &[0.0, 0.0005, 0.0010], 160.0, 2000.0, 180_000.0);
        let b = result_with_times(
            "b",
            &[0.0, 0.00025, 0.00050, 0.00075, 0.00100],
            157.0,
            1400.0,
            190_000.0,
        );
        let fa = frame_at_time(&a, 0.00050).unwrap();
        let fb = frame_at_time(&b, 0.00050).unwrap();
        assert!((fa.t - 0.00050).abs() < 1e-12);
        assert!((fb.t - 0.00050).abs() < 1e-12);
        let fb_live = frame_at_time(&b, 0.00062).unwrap();
        assert!((fb_live.t - 0.00050).abs() < 1e-12 || (fb_live.t - 0.00075).abs() < 1e-12);
        let pair = compare_loaded_cans(
            "a.stl",
            SimConfig::default(),
            a,
            "b.stl",
            SimConfig::default(),
            b,
        );
        assert_eq!(pair.timeline.len(), 5);
        assert!(pair.mismatches.is_empty());
    }

    #[test]
    fn metric_deltas_report_quieter_and_backpressure() {
        let mut a = Metrics::default();
        a.peak_spl_db = 162.4;
        a.peak_overpressure_pa = 2400.0;
        a.a_sel_db = 140.0;
        a.breech_impulse_pa_s = 12.0;
        a.peak_breech_pa = 180_000.0;
        a.exit_jet_peak_mps = 220.0;
        let mut b = a.clone();
        b.peak_spl_db = 159.1;
        b.peak_overpressure_pa = 1800.0;
        b.a_sel_db = 137.5;
        b.breech_impulse_pa_s = 13.4;
        b.peak_breech_pa = 195_000.0;
        b.exit_jet_peak_mps = 190.0;
        let d = MetricDeltas::b_minus_a(&a, &b);
        assert!((d.peak_spl_db + 3.3).abs() < 1e-9);
        assert!((d.peak_overpressure_pa + 600.0).abs() < 1e-9);
        assert!((d.peak_breech_pa - 15_000.0).abs() < 1e-9);
        assert!(d.peak_spl_db < 0.0, "negative dB means Can B is quieter");
        let compact = d.as_compare_delta();
        assert!((compact.peak_spl_db - d.peak_spl_db).abs() < 1e-12);
    }

    #[test]
    fn mismatched_cartridge_mode_and_preset_are_flagged() {
        let mut a = SimConfig::default();
        a.mode = SimMode::Axisymmetric;
        let mut b = SimConfig::default();
        b.ammo = AmmoPreset::Nato556;
        b.mode = SimMode::Full3D;
        b.quality = Quality::Fast;
        b.barrel_in = 10.0;
        let flags = setting_mismatches(&a, &b);
        let labels: Vec<&str> = flags.iter().map(|m| m.label).collect();
        assert!(labels.contains(&"cartridge"));
        assert!(labels.contains(&"mode"));
        assert!(labels.contains(&"preset"));
        assert!(labels.contains(&"barrel"));
        let badge = mismatch_badge(&flags).unwrap();
        assert!(badge.contains("cartridge"));
        assert!(mismatch_badge(&[]).is_none());
        assert!(setting_mismatches(&a, &a).is_empty());
    }

    #[test]
    fn slot_caption_includes_name_settings_and_timestamp() {
        let mut cfg = SimConfig::default();
        cfg.mode = SimMode::Axisymmetric;
        let text = slot_caption("Baseline", "V21_Slim.stl", &cfg, 0.00042, true);
        assert!(text.contains("Baseline"));
        assert!(text.contains("V21_Slim.stl"));
        assert!(text.contains(".22 LR"));
        assert!(text.contains("2D Axi"));
        let mut cfg3 = SimConfig::default();
        cfg3.mode = SimMode::Full3D;
        let text3 = slot_caption("Candidate", "V22.stl", &cfg3, 0.00042, false);
        assert!(text3.contains("3D"));
        assert!(text.contains("Standard"));
        assert!(text.contains("saved"));
        assert!(text.contains("0.42 ms"));
    }
}
