use cansim::metrics::{Metrics, Trace};
use cansim::sim::SimResult;
use cansim::viz::{CutawayFrame, VolumeSnap};
use std::sync::Arc;

fn tiny_snap() -> VolumeSnap {
    let nx = 5;
    let ny = 5;
    let nz = 3;
    let n = nx * ny * nz;
    let mut p = vec![0.0f32; n];
    let mut u = vec![0.0f32; n];
    let mut v = vec![0.0f32; n];
    for k in 0..nz {
        for j in 0..ny {
            for i in 0..nx {
                let id = (k * ny + j) * nx + i;
                // +X and +Y halves differ so 0° and 90° cuts are not the same.
                p[id] = if i > 2 {
                    2.0e5
                } else if j > 2 {
                    1.5e5
                } else {
                    1.0e5
                };
                u[id] = if i > 2 { 80.0 } else { 10.0 };
                v[id] = if j > 2 { 60.0 } else { 8.0 };
            }
        }
    }
    VolumeSnap {
        nx,
        ny,
        nz,
        dx: 0.002,
        origin: [-0.004, -0.004, 0.0],
        t: 0.0004,
        gamma: 1.4,
        solid: vec![false; n],
        active: vec![true; n],
        rho: vec![1.2; n],
        p,
        u,
        v,
        w: vec![20.0; n],
        blast_z0: f32::NAN,
        body_shell_r: 0.0,
        bullet_nose_m: Some(0.012),
        bullet_len_m: 0.010,
        bullet_radius_m: 0.0028,
    }
}

fn dummy_frame(snap: &VolumeSnap) -> CutawayFrame {
    snap.cut(0.0)
}

fn result_with_volumes(snap: VolumeSnap) -> SimResult {
    let frame = dummy_frame(&snap);
    SimResult {
        name: "tiny".into(),
        frames: vec![frame],
        preview: cansim::mesh::Mask2D {
            nz: 2,
            nr: 2,
            dz: 0.002,
            dr: 0.002,
            z0: 0.0,
            solid: vec![false, true, false, true],
        },
        trace: Trace::default(),
        metrics: Metrics::default(),
        steps: 1,
        t_end: 0.0004,
        wall_s: 0.1,
        notes: "synthetic".into(),
        mic_z: 0.05,
        mic_r: 0.035,
        wall: None,
        volumes: Some(Arc::new(vec![snap])),
        solved_slice_angle_deg: 0.0,
        blast_z0: f32::NAN,
        body_shell_r: 0.0,
        backend: "CPU".into(),
        farfield: cansim::farfield::FarFieldReport::default(),
        bare: None,
        bare_delta: None,
        afterburn: None,
    }
}

#[test]
fn three_d_result_reslices_without_a_new_solve() {
    let snap = tiny_snap();
    let mut result = result_with_volumes(snap);
    assert!(result.can_reslice_3d());
    let before = result.frames[0].p.clone();
    assert!(result.reslice_3d(90.0));
    assert!((result.solved_slice_angle_deg - 90.0).abs() < 0.1);
    assert_ne!(result.frames[0].p, before);
    assert_eq!(result.frames[0].bullet_nose_m, Some(0.012));
    assert!((result.frames[0].t - 0.0004).abs() < 1e-12);
}

#[test]
fn two_d_result_cannot_reslice() {
    let snap = tiny_snap();
    let mut result = result_with_volumes(snap);
    result.volumes = None;
    assert!(!result.can_reslice_3d());
    assert!(!result.reslice_3d(45.0));
    assert!((result.solved_slice_angle_deg - 0.0).abs() < 0.1);
}
