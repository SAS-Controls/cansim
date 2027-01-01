//! A finished 3D run must keep frames across the simulated time and record the mic.

use cansim::sim::{run_simulation, Quality, SimConfig, SimMode};
use std::path::Path;
use std::sync::atomic::AtomicBool;
use std::sync::Arc;

#[test]
fn fast_3d_frames_span_the_solve_and_mic_is_live() {
    let path = Path::new("testdata/V21_Slim_CF_30mm_180mm_9baffle_PRINT_threads_up.stl");
    let mut cfg = SimConfig::default();
    cfg.mode = SimMode::Full3D;
    cfg.quality = Quality::Fast;
    cfg.include_bare_baseline = false;
    cfg.simulate_bullet = true;
    let stop = Arc::new(AtomicBool::new(false));
    let result = run_simulation(path, &cfg, stop, |_| {}).expect("3D proxy run");

    let t_sim = result
        .trace
        .t
        .last()
        .copied()
        .unwrap_or(0.0)
        .max(result.frames.last().map(|f| f.t).unwrap_or(0.0));
    let t0 = result.frames.first().map(|f| f.t).unwrap_or(0.0);
    let t1 = result.frames.last().map(|f| f.t).unwrap_or(0.0);
    assert!(
        result.frames.len() >= 8,
        "expected a frame sequence, got {}",
        result.frames.len()
    );
    assert!(
        t1 - t0 >= 0.90 * t_sim,
        "frames cover {:.3} ms of {:.3} ms simulated",
        (t1 - t0) * 1e3,
        t_sim * 1e3
    );
    assert!(
        t_sim >= 0.90 * result.t_end,
        "solve ended at {:.3} ms of planned {:.3} ms",
        t_sim * 1e3,
        result.t_end * 1e3
    );

    let swing = result
        .trace
        .p_mic
        .iter()
        .map(|p| (p - 101_325.0).abs())
        .fold(0.0, f64::max);
    assert!(
        swing > 1.0,
        "near mic stayed flat, swing {swing} Pa, notes {}",
        result.notes
    );
    assert!(
        result.metrics.peak_swing_pa > 1.0,
        "metrics swing {}",
        result.metrics.peak_swing_pa
    );
    assert!(
        result.farfield.mic_1m.peak_spl_db > 1.0,
        "1 m peak {} dB",
        result.farfield.mic_1m.peak_spl_db
    );
    assert!(
        result.notes.contains("frames"),
        "notes should report the frame span: {}",
        result.notes
    );
}

#[test]
fn gpu_max_cell_floor_matches_v0225_rimfire() {
    // v0.2.25 3D Max on the RTX 2000 Ada ran FTN.6 Rimfire Elite at dx = 0.36 mm.
    let (floor, _) = cansim::sim::quality_3d_dx_limits(true, Quality::Max);
    assert!(
        floor <= 0.00036 + 1.0e-9,
        "GPU Max floor {floor} is coarser than the v0.2.25 0.36 mm Rimfire grid"
    );
}
