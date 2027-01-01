//! Bullet Z convention: solvers, GPU mask, recorded frames, and the copper overlay
//! all treat `bullet_nose` as the tip and occupy `[nose - length, nose]`.

use cansim::ammo::{AmmoPreset, BlastDrive};
use cansim::axi::AxiSolver;
use cansim::bullet::{spec_for, BulletSpec};
use cansim::euler3d::Euler3D;
use cansim::mesh::{Grid3, Mask2D};
use cansim::metrics::{Metrics, Trace};
use cansim::sim::SimResult;
use cansim::viz::{CutawayFrame, VolumeSnap};
use std::sync::Arc;

fn drive() -> BlastDrive {
    BlastDrive::from_preset(AmmoPreset::Lr22Standard, 16.0)
}

fn empty_mask() -> Mask2D {
    let nz = 48;
    let nr = 12;
    Mask2D {
        nz,
        nr,
        dz: 0.0005,
        dr: 0.0005,
        z0: 0.0,
        solid: vec![false; nz * nr],
    }
}

fn empty_grid() -> Grid3 {
    let nx = 10;
    let ny = 10;
    let nz = 36;
    Grid3 {
        nx,
        ny,
        nz,
        dx: 0.001,
        origin: [-0.005, -0.005, 0.0],
        solid: vec![false; nx * ny * nz],
    }
}

fn assert_span_eq(label: &str, solver: (f64, f64), drawn: (f32, f32)) {
    assert!(
        (solver.0 - drawn.0 as f64).abs() < 1e-6,
        "{label}: z_base solver {:.6} vs renderer {:.6}",
        solver.0,
        drawn.0
    );
    assert!(
        (solver.1 - drawn.1 as f64).abs() < 1e-6,
        "{label}: z_tip solver {:.6} vs renderer {:.6}",
        solver.1,
        drawn.1
    );
}

fn mask_z_span_2d(solver: &AxiSolver) -> (f64, f64) {
    let f = &solver.field;
    let mut z_min = f64::INFINITY;
    let mut z_max = f64::NEG_INFINITY;
    for iz in 0..f.nz {
        let z = f.z0 + (iz as f64 + 0.5) * f.dz;
        for ir in 0..f.nr {
            if f.bullet[iz * f.nr + ir] {
                z_min = z_min.min(z);
                z_max = z_max.max(z);
            }
        }
    }
    (z_min, z_max)
}

fn mask_z_span_3d(field: &cansim::euler3d::Field3D) -> (f64, f64) {
    let mut z_min = f64::INFINITY;
    let mut z_max = f64::NEG_INFINITY;
    for k in 0..field.nz {
        let z = field.origin[2] + (k as f64 + 0.5) * field.dx;
        for j in 0..field.ny {
            for i in 0..field.nx {
                if field.bullet[field.idx(i, j, k)] {
                    z_min = z_min.min(z);
                    z_max = z_max.max(z);
                }
            }
        }
    }
    (z_min, z_max)
}

fn assert_mask_inside_span(label: &str, mask: (f64, f64), span: (f64, f64), dx: f64) {
    assert!(
        mask.0.is_finite() && mask.1.is_finite(),
        "{label}: bullet mask is empty"
    );
    assert!(
        mask.0 + 1e-9 >= span.0 - 0.51 * dx,
        "{label}: mask base {:.6} sits aft of z_base {:.6}",
        mask.0,
        span.0
    );
    assert!(
        mask.1 - 1e-9 <= span.1 + 0.51 * dx,
        "{label}: mask tip {:.6} sits ahead of z_tip {:.6}",
        mask.1,
        span.1
    );
}

#[test]
fn bullet_z_span_uses_nose_as_the_tip() {
    let spec = spec_for(&drive());
    let nose = 0.030;
    let (base, tip) = spec.z_span(nose);
    assert!((tip - nose).abs() < 1e-12);
    assert!((base - (nose - spec.length_m)).abs() < 1e-12);
    assert!(spec.contains(nose - 0.5 * spec.length_m, 0.0, nose));
    assert!(!spec.contains(nose + 0.001, 0.0, nose));
    assert!(!spec.contains(base - 0.001, 0.0, nose));
}

#[test]
fn two_d_solver_and_renderer_share_bullet_z_span() {
    let mask = empty_mask();
    let drive = drive();
    let spec = spec_for(&drive);
    let mut solver = AxiSolver::new(&mask, drive, 0.040, 0.012, 0.050, 0.020);
    solver.enable_bullet(spec);
    solver.step(2.0e-6).unwrap();

    let span = solver.bullet_z_span().expect("2D bullet span");
    let mut frame = CutawayFrame::from_axi(&solver.field, solver.gamma, solver.t);
    frame.set_bullet(solver.bullet_pose());
    let drawn = frame.drawn_bullet_z_span().expect("2D drawn span");
    assert_span_eq("2D", span, drawn);
    assert_mask_inside_span("2D", mask_z_span_2d(&solver), span, solver.field.dz);
}

#[test]
fn three_d_cpu_solver_and_renderer_share_bullet_z_span() {
    let grid = empty_grid();
    let drive = drive();
    let spec = spec_for(&drive);
    let mut solver = Euler3D::new(&grid, drive, 0.040, 0.012, [0.0, 0.02, 0.030]);
    solver.enable_bullet(spec);
    solver.step(2.0e-6).unwrap();

    let span = solver.bullet_z_span().expect("3D CPU bullet span");
    let mut frame = CutawayFrame::from_3d_cut(&solver.field, solver.gamma, solver.t, false);
    frame.set_bullet(solver.bullet_pose());
    let drawn = frame.drawn_bullet_z_span().expect("3D CPU drawn span");
    assert_span_eq("3D CPU", span, drawn);
    assert_mask_inside_span(
        "3D CPU",
        mask_z_span_3d(&solver.field),
        span,
        solver.field.dx,
    );
}

#[test]
fn three_d_gpu_shader_uses_the_same_nose_tip_span() {
    let src = include_str!("../src/shaders/euler3d.wgsl");
    assert!(
        src.contains("let bullet_base = params.bullet_nose_z - params.bullet_len;"),
        "GPU shader must place the bullet base one length aft of the nose tip"
    );
    assert!(
        src.contains("if (z < bullet_base || z > params.bullet_nose_z)"),
        "GPU shader must occupy [z_base, z_tip] with z_tip = bullet_nose_z"
    );

    let spec = spec_for(&drive());
    let nose = 0.027f32;
    let gpu_span = (nose - spec.length_m as f32, nose);
    let cpu_span = spec.z_span(nose as f64);
    assert_span_eq("3D GPU shader", cpu_span, gpu_span);

    // Solver3D uses the GPU backend when an adapter is present and the CPU
    // backend otherwise. Either way the recorded pose and mask must match.
    let grid = empty_grid();
    let drive = drive();
    let mut solver = cansim::euler3d_gpu::Solver3D::new(
        &grid,
        drive,
        0.040,
        0.012,
        [0.0, 0.02, 0.030],
        &[],
    );
    solver.enable_bullet(spec);
    solver.step(2.0e-6).expect("3D step");
    solver.sync_host_field();
    let span = solver.bullet_z_span().expect("3D solver bullet span");
    let mut frame = CutawayFrame::from_3d_cut(solver.field(), solver.gamma(), solver.t(), false);
    frame.set_bullet(solver.bullet_pose());
    let drawn = frame.drawn_bullet_z_span().expect("3D drawn span");
    let label = solver.backend_label();
    assert_span_eq(&label, span, drawn);
    assert_mask_inside_span(&label, mask_z_span_3d(solver.field()), span, solver.field().dx);
}

fn snap_with_bullet(t: f64, nose: f32) -> VolumeSnap {
    let nx = 5;
    let ny = 5;
    let nz = 8;
    let n = nx * ny * nz;
    VolumeSnap {
        nx,
        ny,
        nz,
        dx: 0.002,
        origin: [-0.004, -0.004, 0.0],
        t,
        gamma: 1.4,
        solid: vec![false; n],
        active: vec![true; n],
        rho: vec![1.2; n],
        p: vec![1.0e5; n],
        u: vec![10.0; n],
        v: vec![8.0; n],
        w: vec![20.0; n],
        blast_z0: f32::NAN,
        body_shell_r: 0.0,
        bullet_nose_m: Some(nose),
        bullet_len_m: 0.012,
        bullet_radius_m: 0.0027,
    }
}

fn frame_at(t: f64, nose: f32) -> CutawayFrame {
    let mut frame = snap_with_bullet(t, nose).cut(0.0);
    frame.t = t;
    frame.set_bullet(Some((nose, 0.012, 0.0027)));
    frame
}

fn result_with(frames: Vec<CutawayFrame>, volumes: Vec<VolumeSnap>) -> SimResult {
    SimResult {
        name: "align".into(),
        frames,
        preview: Mask2D {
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
        volumes: Some(Arc::new(volumes)),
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
fn reslice_keeps_copper_bullet_on_the_snapshot_solid_body() {
    // Playback frame at 0.14 ms has already advanced the nose. The nearest
    // stored volume is the 0.10 ms snapshot, whose solid bullet is still aft.
    // The copper overlay must follow that snapshot, otherwise a bullet-length
    // blue ghost sits behind the drawn silhouette.
    let early = snap_with_bullet(0.00010, 0.020);
    let late = snap_with_bullet(0.00020, 0.040);
    let frames = vec![
        frame_at(0.00010, 0.020),
        frame_at(0.00014, 0.032),
        frame_at(0.00020, 0.040),
    ];
    let mut result = result_with(frames, vec![early, late]);
    assert!(result.reslice_3d(30.0));

    let mid = &result.frames[1];
    let drawn = mid.drawn_bullet_z_span().expect("re-sliced copper span");
    let spec = BulletSpec {
        diameter_m: 0.0054,
        length_m: 0.012,
        speed_mps: 0.0,
    };
    let solver = spec.z_span(0.020);
    assert_span_eq("re-slice", solver, drawn);
    assert!(
        (mid.bullet_nose_m.unwrap() - 0.020).abs() < 1e-6,
        "re-sliced overlay must use the snapshot nose, got {:?}",
        mid.bullet_nose_m
    );
}
