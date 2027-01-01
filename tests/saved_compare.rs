use cansim::compare::{
    compare_loaded_cans, frame_at_time, frame_index_at_time, merged_timeline, setting_mismatches,
    MetricDeltas,
};
use cansim::session::{load_session, save_session, SavedCan, SavedSession};
use cansim::sim::SimConfig;
use std::fs;

#[test]
fn loading_two_saved_sessions_compares_metrics_and_time() {
    let dir = std::env::temp_dir();
    let path_a = dir.join("cansim_itest_saved_a.cansim");
    let path_b = dir.join("cansim_itest_saved_b.cansim");

    let session_a = tiny_session("baseline.stl", 0.00040, 162.4, 2400.0, 180_000.0);
    let mut session_b = tiny_session("candidate.stl", 0.00055, 159.1, 1800.0, 195_000.0);
    session_b.config.ammo = cansim::ammo::AmmoPreset::Nato556;
    save_session(&path_a, &session_a).expect("save A");
    save_session(&path_b, &session_b).expect("save B");

    let loaded_a = load_session(&path_a).expect("open A");
    let loaded_b = load_session(&path_b).expect("open B");
    assert!(!loaded_a.compare);
    assert!(!loaded_b.compare);

    let pair = compare_loaded_cans(
        loaded_a.a.stl_name.clone(),
        loaded_a.config.clone(),
        loaded_a.a.result.clone(),
        loaded_b.a.stl_name.clone(),
        loaded_b.config.clone(),
        loaded_b.a.result.clone(),
    );
    assert_eq!(pair.a_name, "baseline.stl");
    assert_eq!(pair.b_name, "candidate.stl");
    assert!((pair.deltas.peak_spl_db + 3.3).abs() < 1e-9);
    assert!((pair.deltas.peak_overpressure_pa + 600.0).abs() < 1e-6);
    assert!((pair.deltas.peak_breech_pa - 15_000.0).abs() < 1e-6);
    assert!(!pair.mismatches.is_empty());
    assert!(setting_mismatches(&pair.config_a, &pair.config_b)
        .iter()
        .any(|m| m.label == "cartridge"));

    let live_t = 0.00050;
    let fa = frame_at_time(&pair.result_a, live_t).expect("baseline frame");
    let fb = frame_at_time(&pair.result_b, live_t).expect("candidate frame");
    assert!((fa.t - 0.00040).abs() < 1e-12);
    assert!((fb.t - 0.00055).abs() < 1e-12);

    let times_a = [0.0, 0.00040, 0.00080];
    let times_b = [0.0, 0.00025, 0.00055, 0.00090];
    let timeline = merged_timeline(&times_a, &times_b);
    assert_eq!(frame_index_at_time(&times_a, 0.00050), 1);
    assert_eq!(frame_index_at_time(&times_b, 0.00050), 2);
    assert!(timeline.windows(2).all(|w| w[0] <= w[1]));

    let d = MetricDeltas::b_minus_a(&pair.result_a.metrics, &pair.result_b.metrics);
    assert!(d.peak_spl_db < 0.0);

    let _ = fs::remove_file(&path_a);
    let _ = fs::remove_file(&path_b);
}

fn tiny_session(name: &str, t: f64, spl: f64, op: f64, breech: f64) -> SavedSession {
    let mut trace = cansim::metrics::Trace::default();
    trace.push(0.0, 101_325.0, 101_325.0, 0.0);
    trace.push(t, 101_325.0 + op, breech, 180.0);
    let mut metrics = trace.metrics();
    metrics.peak_spl_db = spl;
    metrics.peak_overpressure_pa = op;
    metrics.peak_breech_pa = breech;
    let frame = cansim::viz::CutawayFrame {
        nz: 2,
        nr: 2,
        z0: 0.0,
        dz: 0.002,
        dr: 0.002,
        solid: vec![false, true, false, true],
        rho: vec![1.2; 4],
        p: vec![101325.0; 4],
        u: vec![0.0; 4],
        v: vec![0.0; 4],
        speed: vec![0.0; 4],
        mach: vec![0.0; 4],
        temp: vec![300.0; 4],
        t,
        bullet_nose_m: None,
        bullet_len_m: 0.0,
        bullet_radius_m: 0.0,
    };
    let result = cansim::sim::SimResult {
        name: name.into(),
        frames: vec![frame],
        preview: cansim::mesh::Mask2D {
            nz: 2,
            nr: 2,
            dz: 0.002,
            dr: 0.002,
            z0: 0.0,
            solid: vec![false, true, false, true],
        },
        trace,
        metrics,
        steps: 2,
        t_end: t,
        wall_s: 0.2,
        notes: "saved compare fixture".into(),
        mic_z: 0.18,
        mic_r: 0.035,
        wall: Some(std::sync::Arc::new(cansim::walls::WallOverlay {
            z0: 0.0,
            dz: 0.0002,
            dr: 0.0002,
            nz: 2,
            nr: 2,
            solid: vec![false, true, false, true],
            outline: Vec::new(),
            barrel: Vec::new(),
            breech_z: 0.0,
            muzzle_z: 0.16,
            barrel_od: 0.0,
        })),
        volumes: None,
        solved_slice_angle_deg: 0.0,
        blast_z0: f32::NAN,
        body_shell_r: 0.0,
        backend: "CPU".into(),
        farfield: cansim::farfield::FarFieldReport::default(),
        bare: None,
        bare_delta: None,
        afterburn: None,
    };
    SavedSession {
        config: SimConfig::default(),
        config_b: None,
        compare: false,
        a: SavedCan {
            stl_name: name.into(),
            bbox_min: [0.0; 3],
            bbox_max: [0.03, 0.03, 0.16],
            length: 0.16,
            od: 0.03,
            axis_index: 2,
            breech_at_input_max: false,
            flipped_by_user: false,
            barrel_insert_m: 0.0,
            result,
        },
        b: None,
        delta: None,
    }
}
