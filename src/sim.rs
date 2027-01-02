//! Simulation orchestration for 2D axisymmetric and 3D modes.

use crate::ammo::{AmmoPreset, BlastDrive};
use crate::axi::AxiSolver;
use crate::baseline::{BareBaseline, BareDelta};
use crate::farfield::{
    blast_surface, sample_surface_3d, sample_surface_axi, FarFieldReport,
    SurfaceHistory, SurfacePanel,
};
use crate::mesh::{
    extract_cutaway_angled, make_domain, plane_angle_for, voxelize, LoadedCan, OrientOptions,
    SliceMode,
};
use crate::metrics::{CompareDelta, Metrics, Trace};
use crate::stl::load_stl;
use crate::viz::CutawayFrame;
use rayon::prelude::*;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::Instant;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SimMode {
    Axisymmetric,
    Full3D,
}

impl SimMode {
    pub fn label(self) -> &'static str {
        match self {
            SimMode::Axisymmetric => "2D Axisymmetric",
            SimMode::Full3D => "Full 3D",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Quality {
    Fast,
    Standard,
    High,
    Ultra,
    Max,
}

impl Quality {
    pub fn label(self) -> &'static str {
        match self {
            Quality::Fast => "Fast",
            Quality::Standard => "Standard",
            Quality::High => "High",
            Quality::Ultra => "Ultra",
            Quality::Max => "Max",
        }
    }
}

#[derive(Clone, Debug)]
pub struct SimConfig {
    pub mode: SimMode,
    pub quality: Quality,
    pub slice: SliceMode,
    /// Plane-cut angle around the bore, 0°–359°. Older sessions default to 0°.
    pub slice_angle_deg: f64,
    pub ammo: AmmoPreset,
    pub barrel_in: f64,
    pub custom: Option<BlastDrive>,
    pub mic_distance_m: f64,
    pub mic_angle_deg: f64,
    pub orient: OrientOptions,
    pub t_end_override: Option<f64>,
    pub max_steps: Option<usize>,
    /// Rigid bullet that plugs the bore. On by default.
    pub simulate_bullet: bool,
    /// Thread engagement in metres. Negative means auto-detect from the STL.
    /// Zero seats the stub flush on the rear face.
    pub barrel_insert_m: f64,
    /// Can B thread engagement in Compare. Negative means auto-detect.
    pub barrel_insert_b_m: f64,
    /// Solve or attach a cached bare-muzzle baseline with the same load.
    pub include_bare_baseline: bool,
    /// Afterburn and first-round pop. Off by default so older runs stay unchanged.
    pub afterburn: bool,
    /// First shot, follow-up, or both. Used only when `afterburn` is true.
    pub afterburn_mode: crate::afterburn::AfterburnMode,
    pub afterburn_t_ignite_k: f64,
    pub afterburn_t_sustain_k: f64,
    pub afterburn_strain_a: f64,
    /// Extra far-field receivers. Empty by default so 1 m and ear stay unchanged.
    pub receivers: Vec<crate::farfield::ReceiverSpec>,
}

impl Default for SimConfig {
    fn default() -> Self {
        Self {
            mode: SimMode::Full3D,
            quality: Quality::Standard,
            slice: SliceMode::OpenClip,
            slice_angle_deg: 0.0,
            ammo: AmmoPreset::Lr22Standard,
            barrel_in: 16.0,
            custom: None,
            mic_distance_m: 0.035,
            mic_angle_deg: 90.0,
            orient: OrientOptions::default(),
            t_end_override: None,
            max_steps: None,
            simulate_bullet: true,
            barrel_insert_m: -1.0,
            barrel_insert_b_m: -1.0,
            include_bare_baseline: true,
            afterburn: false,
            afterburn_mode: crate::afterburn::AfterburnMode::First,
            afterburn_t_ignite_k: crate::afterburn::T_IGNITE_K,
            afterburn_t_sustain_k: crate::afterburn::T_SUSTAIN_K,
            afterburn_strain_a: crate::afterburn::STRAIN_A,
            receivers: Vec::new(),
        }
    }
}

impl SimConfig {
    pub fn drive(&self) -> BlastDrive {
        if self.ammo == AmmoPreset::Custom {
            if let Some(c) = &self.custom {
                return c.clone();
            }
        }
        BlastDrive::from_preset(self.ammo, self.barrel_in)
    }

    pub fn slice_angle(&self) -> f32 {
        plane_angle_for(self.slice, self.slice_angle_deg as f32)
    }
}

#[derive(Clone, Debug)]
pub struct SimResult {
    pub name: String,
    pub frames: Vec<CutawayFrame>,
    pub preview: crate::mesh::Mask2D,
    pub trace: Trace,
    pub metrics: Metrics,
    pub steps: usize,
    pub t_end: f64,
    pub wall_s: f64,
    pub notes: String,
    pub mic_z: f64,
    pub mic_r: f64,
    /// High-resolution STL wall mask for display. Solver grid is unchanged.
    pub wall: Option<std::sync::Arc<crate::walls::WallOverlay>>,
    /// Lightweight 3D snapshots for live re-slice. Not written to `.cansim`.
    pub volumes: Option<std::sync::Arc<Vec<crate::viz::VolumeSnap>>>,
    /// Slice angle used for the stored fluid frames.
    pub solved_slice_angle_deg: f32,
    /// Axial start of the 3D muzzle blast zone. `NAN` for 2D runs.
    pub blast_z0: f32,
    /// Live shell radius around the tube behind `blast_z0`.
    pub body_shell_r: f32,
    /// `GPU: <adapter>` or `CPU`.
    pub backend: String,
    /// Kirchhoff far-field levels at 1 m and the shooter's ear.
    pub farfield: FarFieldReport,
    /// Bare-muzzle baseline for this load, when requested.
    pub bare: Option<BareBaseline>,
    /// Quieter-than-bare deltas. Positive means this can is quieter.
    pub bare_delta: Option<BareDelta>,
    /// First-round pop report when afterburn mode is Both.
    pub afterburn: Option<crate::afterburn::AfterburnReport>,
}

impl SimResult {
    /// True when this result kept 3D volume snapshots and can change slice
    /// angle during playback without solving again.
    pub fn can_reslice_3d(&self) -> bool {
        self.volumes
            .as_ref()
            .is_some_and(|volumes| !volumes.is_empty())
            && !self.frames.is_empty()
    }

    /// Re-cut stored 3D snapshots onto `angle_deg`. Returns false when this
    /// result only has a 2D slice and a new solve is required.
    pub fn reslice_3d(&mut self, angle_deg: f32) -> bool {
        if !self.can_reslice_3d() {
            return false;
        }
        let angle = crate::mesh::clamp_slice_angle_deg(angle_deg);
        if (self.solved_slice_angle_deg - angle).abs() <= 0.5 {
            return true;
        }
        let Some(volumes) = self.volumes.clone() else {
            return false;
        };
        self.frames.par_iter_mut().for_each(|frame| {
            let snap = nearest_volume(&volumes, frame.t);
            let t = frame.t;
            // The cut carries the snapshot's bullet pose so the copper overlay
            // sits on the solid body in that same volume, even when snapshots
            // are strided and the nearest volume is a neighbouring instant.
            let mut cut = snap.cut(angle);
            cut.t = t;
            *frame = cut;
        });
        self.solved_slice_angle_deg = angle;
        true
    }
}

fn nearest_volume<'a>(volumes: &'a [crate::viz::VolumeSnap], t: f64) -> &'a crate::viz::VolumeSnap {
    let mut best = 0usize;
    let mut best_dt = (volumes[0].t - t).abs();
    for (i, snap) in volumes.iter().enumerate().skip(1) {
        let dt = (snap.t - t).abs();
        if dt < best_dt {
            best = i;
            best_dt = dt;
        }
    }
    &volumes[best]
}

#[derive(Clone, Debug)]
pub struct CompareResult {
    pub a: SimResult,
    pub b: SimResult,
    pub delta: CompareDelta,
}

pub struct Progress {
    pub t: f64,
    pub t_end: f64,
    pub step: usize,
    pub frame: Option<CutawayFrame>,
    pub mic_p: f64,
    pub breech_p: f64,
}

pub fn load_can(path: &Path, orient: &OrientOptions) -> Result<LoadedCan, String> {
    let mesh = load_stl(path).map_err(|e| format!("STL read failed: {e}"))?;
    Ok(LoadedCan::from_mesh(mesh, orient))
}

pub fn preview_can(can: &LoadedCan, cfg: &SimConfig) -> crate::mesh::Mask2D {
    let insert = crate::mesh::resolve_barrel_insert_m(can, cfg.barrel_insert_m);
    crate::mesh::preview_mask_seated_angled(
        can,
        cfg.drive().bore_radius() as f32,
        cfg.slice,
        insert,
        cfg.slice_angle(),
    )
}

/// Slice used for the crisp display wall. 3D fluid frames are a midplane cut,
/// so Open clips and azimuthal average still draw the matching STL center plane.
pub fn wall_slice_for(mode: SimMode, slice: SliceMode) -> SliceMode {
    if mode == SimMode::Full3D {
        if slice == SliceMode::Angle90 {
            SliceMode::Angle90
        } else {
            SliceMode::Angle0
        }
    } else {
        slice
    }
}

/// Active-cell budget used to size a 3D Cartesian grid.
pub fn quality_3d_active_budget(gpu: bool, quality: Quality) -> f32 {
    match (gpu, quality) {
        (true, Quality::Fast) => 420_000.0,
        (true, Quality::Standard) => 1_100_000.0,
        (true, Quality::High) => 4_000_000.0,
        (true, Quality::Ultra) => 10_000_000.0,
        (true, Quality::Max) => 18_000_000.0,
        (false, Quality::Fast) => 180_000.0,
        (false, Quality::Standard) => 340_000.0,
        (false, Quality::High) => 620_000.0,
        (false, Quality::Ultra) => 860_000.0,
        (false, Quality::Max) => 1_200_000.0,
    }
}

/// Cell-size floor and ceiling for a 3D quality preset, in metres.
pub fn quality_3d_dx_limits(gpu: bool, quality: Quality) -> (f32, f32) {
    if gpu {
        match quality {
            Quality::Fast => (0.00095, 0.0026),
            Quality::Standard => (0.00075, 0.0022),
            Quality::High => (0.00050, 0.0018),
            Quality::Ultra => (0.00040, 0.0015),
            Quality::Max => (0.00032, 0.0014),
        }
    } else {
        match quality {
            Quality::Fast => (0.00115, 0.0028),
            Quality::Standard => (0.00100, 0.0024),
            Quality::High => (0.00088, 0.0020),
            Quality::Ultra => (0.00080, 0.0018),
            Quality::Max => (0.00070, 0.0016),
        }
    }
}

/// Allocated Cartesian cells for `dx`, matching `voxelize`.
pub fn cartesian_cells(domain: &crate::mesh::Domain, dx: f32) -> usize {
    let dx = dx.max(1.0e-6);
    let nx = (((domain.x1 - domain.x0) / dx).ceil() as usize).max(4);
    let ny = (((domain.y1 - domain.y0) / dx).ceil() as usize).max(4);
    let nz = (((domain.z1 - domain.z0) / dx).ceil() as usize).max(8);
    nx.saturating_mul(ny).saturating_mul(nz)
}

/// Grow `dx` until the allocated 3D grid fits `max_cells`. GPU safety wins over
/// the quality ceiling so a small adapter coarsens instead of failing.
pub fn clamp_dx_to_cell_limit(
    dx: f32,
    domain: &crate::mesh::Domain,
    max_cells: usize,
) -> f32 {
    if max_cells == 0 {
        return dx;
    }
    let mut dx = dx.max(1.0e-6);
    for _ in 0..48 {
        if cartesian_cells(domain, dx) <= max_cells {
            return dx;
        }
        dx *= 1.035;
    }
    dx
}

fn dx_for(
    cfg: &SimConfig,
    can: &LoadedCan,
    domain: &crate::mesh::Domain,
    r_max: f32,
    z_span: f32,
    active_vol: f32,
    gpu: bool,
    gpu_max_cells: Option<usize>,
) -> f32 {
    let dx = match (cfg.mode, cfg.quality) {
        (SimMode::Axisymmetric, Quality::Fast) => 0.00050,
        (SimMode::Axisymmetric, Quality::Standard) => 0.00035,
        (SimMode::Axisymmetric, Quality::High) => 0.00025,
        (SimMode::Axisymmetric, Quality::Ultra) => 0.00022,
        (SimMode::Axisymmetric, Quality::Max) => 0.00020,
        (SimMode::Full3D, q) => {
            let budget = quality_3d_active_budget(gpu, q);
            let vol = if active_vol > 0.0 {
                active_vol
            } else {
                (2.0 * r_max) * (2.0 * r_max) * z_span
            };
            let dx = (vol / budget).cbrt();
            let (lo, hi) = quality_3d_dx_limits(gpu, q);
            dx.clamp(lo, hi)
        }
    }
    .max(can.length / 900.0);
    if cfg.mode == SimMode::Full3D {
        if let Some(max_cells) = gpu_max_cells {
            return clamp_dx_to_cell_limit(dx, domain, max_cells);
        }
    }
    dx
}

fn mic_zr(cfg: &SimConfig, muzzle_z: f64) -> (f64, f64) {
    let ang = cfg.mic_angle_deg.to_radians();
    let z = muzzle_z + cfg.mic_distance_m * ang.cos();
    let r = (cfg.mic_distance_m * ang.sin()).abs().max(0.004);
    (z, r)
}

pub fn run_simulation(
    path: &Path,
    cfg: &SimConfig,
    stop: Arc<AtomicBool>,
    on_progress: impl FnMut(Progress),
) -> Result<SimResult, String> {
    run_simulation_paused(
        path,
        cfg,
        stop,
        Arc::new(AtomicBool::new(false)),
        on_progress,
    )
}

/// Same solve as [`run_simulation`], but `pause` holds the step loop until it is cleared.
/// `stop` still ends the run and keeps the frames collected so far.
pub fn run_simulation_paused(
    path: &Path,
    cfg: &SimConfig,
    stop: Arc<AtomicBool>,
    pause: Arc<AtomicBool>,
    mut on_progress: impl FnMut(Progress),
) -> Result<SimResult, String> {
    let can = load_can(path, &cfg.orient)?;
    let mut cfg_run = cfg.clone();
    if cfg_run.afterburn {
        // The afterburn scalars are transported by the axisymmetric solver.
        cfg_run.mode = SimMode::Axisymmetric;
    }
    let cfg = &cfg_run;
    let insert_m = crate::mesh::resolve_barrel_insert_m(&can, cfg.barrel_insert_m) as f64;
    let ahead = crate::farfield::exit_ahead_of_bare_muzzle_m(can.length as f64, insert_m);
    let mut result = if cfg.afterburn && cfg.afterburn_mode == crate::afterburn::AfterburnMode::Both {
        let mut first_cfg = cfg.clone();
        first_cfg.afterburn_mode = crate::afterburn::AfterburnMode::First;
        let mut follow_cfg = cfg.clone();
        follow_cfg.afterburn_mode = crate::afterburn::AfterburnMode::Follow;
        follow_cfg.include_bare_baseline = false;
        let first = run_simulation_can(
            &can,
            &first_cfg,
            stop.clone(),
            pause.clone(),
            &mut on_progress,
            ahead,
        )?;
        let follow = run_simulation_can(&can, &follow_cfg, stop.clone(), pause.clone(), |_| {}, ahead)?;
        let mut result = first;
        result.afterburn = Some(crate::afterburn::AfterburnReport {
            mode: crate::afterburn::AfterburnMode::Both.to_u8(),
            first_near_spl_db: result.metrics.peak_spl_db,
            first_near_a_db: result.metrics.peak_a_db,
            follow_near_spl_db: follow.metrics.peak_spl_db,
            follow_near_a_db: follow.metrics.peak_a_db,
            pop_near_spl_db: result.metrics.peak_spl_db - follow.metrics.peak_spl_db,
            pop_near_a_db: result.metrics.peak_a_db - follow.metrics.peak_a_db,
            first_m1_a_db: result.farfield.mic_1m.peak_a_db,
            follow_m1_a_db: follow.farfield.mic_1m.peak_a_db,
            pop_m1_a_db: result.farfield.mic_1m.peak_a_db - follow.farfield.mic_1m.peak_a_db,
        });
        result.notes.push_str(&format!(
            " | afterburn both | first {:.1} dB(A) | follow {:.1} dB(A) | pop {:+.1} dB(A)",
            result.metrics.peak_a_db,
            follow.metrics.peak_a_db,
            result.metrics.peak_a_db - follow.metrics.peak_a_db
        ));
        result
    } else {
        let mut result = run_simulation_can(&can, cfg, stop.clone(), pause.clone(), on_progress, ahead)?;
        if cfg.afterburn {
            result.notes.push_str(&format!(
                " | afterburn {}",
                cfg.afterburn_mode.cli_name()
            ));
        }
        result
    };
    if cfg.include_bare_baseline {
        if stop.load(Ordering::Relaxed) {
            if let Some(bare) = crate::baseline::cached_baseline(cfg) {
                result.bare_delta = Some(BareDelta::from_pair(
                    &result.metrics,
                    &result.farfield,
                    &bare,
                ));
                result.bare = Some(bare);
            }
        } else if let Err(e) = attach_bare_baseline(&mut result, cfg, stop.clone()) {
            if e != crate::baseline::BARE_STOPPED {
                return Err(e);
            }
        }
    }
    Ok(result)
}

/// Solve a can that is already loaded. `exit_ahead_of_bare_muzzle_m` is the
/// can length minus barrel insertion for a suppressor and 0 for a bare
/// muzzle, so the ear stays fixed on the rifle.
fn wait_while_paused(pause: &AtomicBool, stop: &AtomicBool) {
    while pause.load(Ordering::Relaxed) && !stop.load(Ordering::Relaxed) {
        std::thread::sleep(std::time::Duration::from_millis(40));
    }
}

pub fn run_simulation_can(
    can: &LoadedCan,
    cfg: &SimConfig,
    stop: Arc<AtomicBool>,
    pause: Arc<AtomicBool>,
    mut on_progress: impl FnMut(Progress),
    exit_ahead_of_bare_muzzle_m: f64,
) -> Result<SimResult, String> {
    let t0 = Instant::now();
    let drive = cfg.drive();
    let preview = preview_can(can, cfg);
    let muzzle_z = can.bbox.max[2] as f64;
    let insert_m = crate::mesh::resolve_barrel_insert_m(can, cfg.barrel_insert_m);
    // Barrel muzzle, blast-chamber inlet, and bullet start sit at the end of the threads.
    let breech_z = crate::mesh::barrel_muzzle_z(&can, insert_m) as f64;
    let (mic_z, mic_r) = mic_zr(cfg, muzzle_z);
    let bullet = crate::bullet::spec_for(&drive);
    let stub = if cfg.simulate_bullet {
        0.014f32.max(bullet.length_m as f32 + 0.004)
    } else {
        0.014f32
    };
    let muzzle_zf = can.bbox.max[2];
    let z_blast = crate::mesh::blast_zone_start_z(muzzle_zf, cfg.mic_distance_m as f32);
    let shell_r = crate::mesh::body_shell_radius_m(can.outer_radius_m() * 2.0);
    let exterior = match cfg.mode {
        SimMode::Axisymmetric => ((mic_z as f32 - muzzle_zf) + 0.035).max(0.070),
        // Keep only the outflow room past the mic / muzzle, not a 70 mm air box.
        SimMode::Full3D => ((mic_z as f32 - muzzle_zf) + 0.026).max(0.036),
    };
    let r_can = can.outer_radius_m() + 0.008;
    let r_vis = match (cfg.mode, cfg.quality) {
        (SimMode::Axisymmetric, Quality::Fast) => 0.064,
        (SimMode::Axisymmetric, Quality::Standard) => 0.082,
        (SimMode::Axisymmetric, Quality::High) => 0.096,
        (SimMode::Axisymmetric, Quality::Ultra) => 0.104,
        (SimMode::Axisymmetric, Quality::Max) => 0.112,
        (SimMode::Full3D, _) => shell_r + 0.004,
    };
    let r_max = match cfg.mode {
        SimMode::Axisymmetric => r_vis.max(mic_r as f32 + 0.024),
        // Symmetric box so 360° re-slice stays clean. Sized for the mic plus a
        // modest non-reflecting buffer; body exterior cells are masked later.
        SimMode::Full3D => r_vis.max(mic_r as f32 + 0.014).max(0.030),
    };
    // Voxelize only the can neighbourhood; 2D exterior air is padded afterwards.
    let r_vox = match cfg.mode {
        SimMode::Axisymmetric => r_can,
        SimMode::Full3D => r_max,
    };
    let domain = make_domain(&can, stub, exterior, r_vox);
    let z_span = domain.z1 - domain.z0;
    let gpu_ready = cfg.mode == SimMode::Full3D && crate::euler3d_gpu::gpu_available();
    let gpu_max_cells = if gpu_ready {
        crate::euler3d_gpu::gpu_max_grid_cells()
    } else {
        None
    };
    let active_vol = if cfg.mode == SimMode::Full3D {
        crate::mesh::active_domain_volume(r_max, domain.z0, domain.z1, shell_r, z_blast)
    } else {
        0.0
    };
    let mut dx = dx_for(
        cfg,
        &can,
        &domain,
        r_max,
        z_span,
        active_vol,
        gpu_ready,
        gpu_max_cells,
    );
    let mut grid = voxelize(&can, &domain, dx, drive.bore_radius() as f32);
    if let Some(max_cells) = gpu_max_cells {
        let mut guard = 0u32;
        while grid.solid.len() > max_cells && guard < 24 {
            dx *= 1.035;
            grid = voxelize(&can, &domain, dx, drive.bore_radius() as f32);
            guard += 1;
        }
    }
    crate::mesh::seat_barrel_insert(&mut grid, &can, drive.bore_radius() as f32, insert_m);
    let active_mask = if cfg.mode == SimMode::Full3D {
        crate::mesh::body_exterior_active(&grid, shell_r, z_blast)
    } else {
        Vec::new()
    };
    // The solver must never run on an inside-out solid mask.
    if grid.solid.first().copied().unwrap_or(true) {
        return Err("3D solid mask inverted: domain corner is not fluid".into());
    }
    let path_m = (can.length + stub + exterior) as f64;
    let mut t_end = cfg.t_end_override.unwrap_or_else(|| {
        let base = drive.t_end(path_m);
        if cfg.simulate_bullet {
            (base + bullet.uncork_time()).min(0.0045)
        } else {
            base
        }
    });
    // Keep solving until the blast has crossed the Kirchhoff surface.
    let c_amb = crate::farfield::c_amb();
    let r_surf = (r_max as f64 - (3.0 * dx as f64).max(0.004)).max(0.012);
    let uncork = if cfg.simulate_bullet {
        bullet.uncork_time()
    } else {
        0.0
    };
    let surface_need = uncork + (r_surf + 0.040) / c_amb + 2.4 * drive.tau_s;
    if t_end < surface_need {
        t_end = surface_need.min(0.008);
    }
    let snap_every_t = t_end / 100.0;
    let (surf_panels, surf_r, surf_z0, surf_z1) = blast_surface(
        muzzle_z,
        r_max as f64,
        domain.z0 as f64,
        domain.z1 as f64,
        dx as f64,
        cfg.mode == SimMode::Axisymmetric,
    );
    let mut surf_hist = SurfaceHistory::default();
    let record_dt = 1.0 / 48_000.0;

    let mut frames = Vec::new();
    let mut trace = Trace::default();
    let mut steps = 0usize;
    let mut last_snap = 0.0f64;
    let t_solved;
    let mut stopped_early = false;
    let mut volumes: Vec<crate::viz::VolumeSnap> = Vec::new();
    let mut volume_stride = 1usize;
    let mut volume_i = 1usize;
    let mut backend_used = if cfg.mode == SimMode::Full3D {
        crate::euler3d_gpu::backend_label()
    } else {
        "CPU".into()
    };

    match cfg.mode {
        SimMode::Axisymmetric => {
            let mut mask = extract_cutaway_angled(&grid, cfg.slice, cfg.slice_angle());
            let nr_need = ((r_max / dx).ceil() as usize).max(mask.nr);
            mask = crate::mesh::extend_mask_radius(&mask, nr_need);
            let mic_r = mic_r.min((mask.nr as f64 - 1.5) * mask.dr as f64);
            let mut solver = AxiSolver::new(&mask, drive.clone(), muzzle_z, breech_z, mic_z, mic_r);
            if cfg.simulate_bullet {
                solver.enable_bullet(bullet);
            }
            solver.prime_inlet();
            if cfg.afterburn {
                let follow = matches!(cfg.afterburn_mode, crate::afterburn::AfterburnMode::Follow);
                solver.enable_afterburn(
                    crate::afterburn::PropellantClass::for_ammo(cfg.ammo),
                    follow,
                    can.bbox.min[2] as f64,
                    can.bbox.max[2] as f64,
                    can.outer_radius_m() as f64,
                    crate::afterburn::AfterburnParams {
                        t_ignite_k: cfg.afterburn_t_ignite_k,
                        t_sustain_k: cfg.afterburn_t_sustain_k,
                        strain_a: cfg.afterburn_strain_a,
                    },
                );
            }
            {
                let mut frame = CutawayFrame::from_axi(&solver.field, solver.gamma, solver.t);
                frame.set_bullet(solver.bullet_pose());
                record_axi(&solver.field, &surf_panels, solver.t, &mut surf_hist);
                on_progress(Progress {
                    t: solver.t,
                    t_end,
                    step: 0,
                    frame: Some(frame.clone()),
                    mic_p: solver.mic_pressure(),
                    breech_p: solver.breech_pressure(),
                });
                frames.push(frame);
            }
            while solver.t < t_end {
                wait_while_paused(&pause, &stop);
                if stop.load(Ordering::Relaxed) {
                    stopped_early = true;
                    break;
                }
                if let Some(max) = cfg.max_steps {
                    if steps >= max {
                        stopped_early = true;
                        break;
                    }
                }
                let dt = solver.cfl_dt().min(t_end - solver.t).max(1e-12);
                if dt < 1e-11 {
                    return Err("axisymmetric CFL timestep collapsed".into());
                }
                solver.step(dt)?;
                steps += 1;
                if steps > 400_000 {
                    return Err("axisymmetric step limit exceeded".into());
                }
                if steps % 4 == 0 {
                    trace.push(
                        solver.t,
                        solver.mic_pressure(),
                        solver.breech_pressure(),
                        solver.muzzle_speed(),
                    );
                }
                if surf_hist.t.last().copied().unwrap_or(-1.0) + record_dt <= solver.t {
                    record_axi(&solver.field, &surf_panels, solver.t, &mut surf_hist);
                }
                if solver.t - last_snap >= snap_every_t || solver.t >= t_end {
                    let mut frame = CutawayFrame::from_axi(&solver.field, solver.gamma, solver.t);
                    frame.set_bullet(solver.bullet_pose());
                    on_progress(Progress {
                        t: solver.t,
                        t_end,
                        step: steps,
                        frame: Some(frame.clone()),
                        mic_p: solver.mic_pressure(),
                        breech_p: solver.breech_pressure(),
                    });
                    frames.push(frame);
                    last_snap = solver.t;
                } else if steps % 20 == 0 {
                    on_progress(Progress {
                        t: solver.t,
                        t_end,
                        step: steps,
                        frame: None,
                        mic_p: solver.mic_pressure(),
                        breech_p: solver.breech_pressure(),
                    });
                }
            }
            t_solved = solver.t;
            stopped_early |= t_solved + 1.0e-9 < t_end;
            if frames.last().map(|f| f.t).unwrap_or(-1.0) + 1.0e-12 < t_solved {
                let mut frame = CutawayFrame::from_axi(&solver.field, solver.gamma, solver.t);
                frame.set_bullet(solver.bullet_pose());
                frames.push(frame);
            }
        }
        SimMode::Full3D => {
            let mic_r = mic_r.min((r_max as f64) - 1.5 * dx as f64);
            let mic_z = mic_z.min(domain.z1 as f64 - 1.5 * dx as f64);
            let mic = [mic_r, 0.0, mic_z];
            let mut solver = crate::euler3d_gpu::Solver3D::new(
                &grid,
                drive.clone(),
                muzzle_z,
                breech_z,
                mic,
                &active_mask,
            );
            if cfg.simulate_bullet {
                solver.enable_bullet(bullet);
            }
            let _backend = solver.backend_label();
            let slice_angle = cfg.slice_angle();
            volume_stride = crate::viz::volume_snap_stride(solver.field().w.len(), 110);
            {
                solver.sync_host_field();
                record_3d(solver.field(), &surf_panels, solver.t(), &mut surf_hist);
                let mut frame = CutawayFrame::from_3d_cut_angle(
                    solver.field(),
                    solver.gamma(),
                    solver.t(),
                    slice_angle,
                );
                frame.set_bullet(solver.bullet_pose());
                volumes.push(
                    crate::viz::VolumeSnap::from_field(solver.field(), solver.gamma(), solver.t())
                        .with_blast_mask(z_blast, shell_r)
                        .with_bullet(solver.bullet_pose()),
                );
                on_progress(Progress {
                    t: solver.t(),
                    t_end,
                    step: 0,
                    frame: Some(frame.clone()),
                    mic_p: solver.mic_pressure(),
                    breech_p: solver.breech_pressure(),
                });
                frames.push(frame);
            }
            while solver.t() < t_end {
                wait_while_paused(&pause, &stop);
                if stop.load(Ordering::Relaxed) {
                    stopped_early = true;
                    break;
                }
                if let Some(max) = cfg.max_steps {
                    if steps >= max {
                        stopped_early = true;
                        break;
                    }
                }
                let dt = solver.cfl_dt().min(t_end - solver.t()).max(1e-12);
                if dt < 1e-11 {
                    return Err("3D CFL timestep collapsed".into());
                }
                solver.step(dt)?;
                steps += 1;
                if steps > 400_000 {
                    return Err("3D step limit exceeded".into());
                }
                if steps % 2 == 0 {
                    trace.push(
                        solver.t(),
                        solver.mic_pressure(),
                        solver.breech_pressure(),
                        solver.muzzle_speed(),
                    );
                }
                if surf_hist.t.last().copied().unwrap_or(-1.0) + record_dt <= solver.t() {
                    solver.sync_host_field();
                    record_3d(solver.field(), &surf_panels, solver.t(), &mut surf_hist);
                }
                if solver.t() - last_snap >= snap_every_t || solver.t() >= t_end {
                    solver.sync_host_field();
                    let mut frame = CutawayFrame::from_3d_cut_angle(
                        solver.field(),
                        solver.gamma(),
                        solver.t(),
                        slice_angle,
                    );
                    frame.set_bullet(solver.bullet_pose());
                    if volume_i % volume_stride == 0 || solver.t() >= t_end {
                        volumes.push(
                            crate::viz::VolumeSnap::from_field(
                                solver.field(),
                                solver.gamma(),
                                solver.t(),
                            )
                            .with_blast_mask(z_blast, shell_r)
                            .with_bullet(solver.bullet_pose()),
                        );
                    }
                    volume_i += 1;
                    on_progress(Progress {
                        t: solver.t(),
                        t_end,
                        step: steps,
                        frame: Some(frame.clone()),
                        mic_p: solver.mic_pressure(),
                        breech_p: solver.breech_pressure(),
                    });
                    frames.push(frame);
                    last_snap = solver.t();
                } else if steps % 8 == 0 {
                    on_progress(Progress {
                        t: solver.t(),
                        t_end,
                        step: steps,
                        frame: None,
                        mic_p: solver.mic_pressure(),
                        breech_p: solver.breech_pressure(),
                    });
                }
            }
            t_solved = solver.t();
            stopped_early |= t_solved + 1.0e-9 < t_end;
            // A stop between snapshot times must still leave a frame at the end of the solve.
            if frames.last().map(|f| f.t).unwrap_or(-1.0) + 1.0e-12 < t_solved {
                solver.sync_host_field();
                let mut frame = CutawayFrame::from_3d_cut_angle(
                    solver.field(),
                    solver.gamma(),
                    solver.t(),
                    slice_angle,
                );
                frame.set_bullet(solver.bullet_pose());
                frames.push(frame);
            }
            backend_used = solver.backend_label();
        }
    }

    if surf_hist.t.is_empty() {
        return Err("Run stopped before far-field samples were collected".into());
    }

    if trace.t.is_empty() {
        return Err("Run stopped before far-field samples were collected".into());
    }
    let metrics = trace.metrics();
    let frame_t0_ms = frames.first().map(|f| f.t).unwrap_or(0.0) * 1000.0;
    let frame_t1_ms = frames.last().map(|f| f.t).unwrap_or(0.0) * 1000.0;
    let frame_count = frames.len();
    // Display mask only. Built after the solve so the CFD grid and step loop stay unchanged.
    // 3D uses the same crisp STL cutaway as 2D; the fluid slice stays on the matching midplane.
    let wall = Some(std::sync::Arc::new(
        crate::walls::build_wall_overlay_angled(
            &can,
            wall_slice_for(cfg.mode, cfg.slice),
            drive.bore_radius() as f32,
            insert_m,
            cfg.slice_angle(),
        ),
    ));
    let slice_note = format!(" | slice {:.0}°", cfg.slice_angle());
    let volume_note = if cfg.mode == SimMode::Full3D && volume_stride > 1 {
        format!(" | 3D re-slice uses every {volume_stride} frame")
    } else {
        String::new()
    };
    Ok(SimResult {
        name: can.name.clone(),
        frames,
        preview,
        trace,
        metrics,
        steps,
        t_end,
        wall_s: t0.elapsed().as_secs_f64(),
        notes: {
            let stop_note = if stopped_early {
                format!(" | stopped before {:.2} ms", t_end * 1000.0)
            } else {
                String::new()
            };
            format!(
                "{} | {} | dx={:.2} mm | steps={} | t={:.2} ms | {frame_count} frames {frame_t0_ms:.2}-{frame_t1_ms:.2} ms | {backend_used}{slice_note}{volume_note}{stop_note}",
                cfg.mode.label(),
                cfg.quality.label(),
                dx * 1000.0,
                steps,
                t_solved * 1000.0
            )
        },
        mic_z,
        mic_r,
        wall,
        volumes: if volumes.is_empty() {
            None
        } else {
            Some(std::sync::Arc::new(volumes))
        },
        solved_slice_angle_deg: cfg.slice_angle(),
        blast_z0: if cfg.mode == SimMode::Full3D {
            z_blast
        } else {
            f32::NAN
        },
        body_shell_r: if cfg.mode == SimMode::Full3D {
            shell_r
        } else {
            0.0
        },
        backend: backend_used,
        farfield: {
            let bullet = if cfg.simulate_bullet {
                Some(crate::farfield::BulletPassage {
                    speed_mps: bullet.speed_mps,
                    exit_time_s: bullet.uncork_time(),
                })
            } else {
                None
            };
            crate::farfield::propagate_receivers(
                &surf_panels,
                &surf_hist,
                muzzle_z,
                cfg.barrel_in,
                exit_ahead_of_bare_muzzle_m,
                surf_r,
                surf_z0,
                surf_z1,
                &cfg.receivers,
                bullet,
            )
        },
        bare: None,
        bare_delta: None,
        afterburn: None,
    })
}

fn record_axi(field: &crate::axi::Field2D, panels: &[SurfacePanel], t: f64, hist: &mut SurfaceHistory) {
    let (p, un) = sample_surface_axi(field, panels);
    hist.push(t, p, un);
}

fn record_3d(
    field: &crate::euler3d::Field3D,
    panels: &[SurfacePanel],
    t: f64,
    hist: &mut SurfaceHistory,
) {
    let (p, un) = sample_surface_3d(field, panels);
    hist.push(t, p, un);
}

fn attach_bare_baseline(
    result: &mut SimResult,
    cfg: &SimConfig,
    stop: Arc<AtomicBool>,
) -> Result<(), String> {
    let bare = crate::baseline::bare_baseline(cfg, stop, |_| {})?;
    result.bare_delta = Some(BareDelta::from_pair(
        &result.metrics,
        &result.farfield,
        &bare,
    ));
    result.bare = Some(bare);
    Ok(())
}

pub fn run_compare(
    a: &Path,
    b: &Path,
    cfg: &SimConfig,
    stop: Arc<AtomicBool>,
    mut on_progress: impl FnMut(&str, Progress),
) -> Result<CompareResult, String> {
    let ra = run_simulation(a, cfg, stop.clone(), |p| on_progress("A", p))?;
    let mut cfg_b = cfg.clone();
    cfg_b.barrel_insert_m = cfg.barrel_insert_b_m;
    let rb = run_simulation(b, &cfg_b, stop, |p| on_progress("B", p))?;
    let delta = CompareDelta::b_minus_a(&ra.metrics, &rb.metrics);
    Ok(CompareResult {
        a: ra,
        b: rb,
        delta,
    })
}

pub fn default_testdata() -> (PathBuf, PathBuf) {
    (
        PathBuf::from("testdata/V21_Slim_CF_30mm_180mm_9baffle_PRINT_threads_up.stl"),
        PathBuf::from("testdata/V22_Scorpius_CF_30mm_180mm_PRINT_threads_up.stl"),
    )
}

/// Rebuild the crisp STL wall overlay for a finished run at `angle_deg`.
pub fn rebuild_display_wall(
    can: &LoadedCan,
    cfg: &SimConfig,
    insert_m: f32,
    angle_deg: f32,
) -> crate::walls::WallOverlay {
    crate::walls::build_wall_overlay_angled(
        can,
        wall_slice_for(cfg.mode, cfg.slice),
        cfg.drive().bore_radius() as f32,
        insert_m,
        angle_deg,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::Domain;

    fn box_domain() -> Domain {
        Domain {
            x0: -0.049,
            y0: -0.049,
            z0: -0.014,
            x1: 0.049,
            y1: 0.049,
            z1: 0.216,
        }
    }

    #[test]
    fn seated_v21_ear_station_uses_can_length_minus_insert() {
        let path = default_testdata().0;
        if !path.exists() {
            return;
        }
        let can = load_can(&path, &OrientOptions::default()).expect("V21");
        let insert = crate::mesh::detect_barrel_insert_m(&can) as f64;
        assert!(insert > 0.010, "V21 should auto-detect a threaded insert, got {insert}");
        let ahead = crate::farfield::exit_ahead_of_bare_muzzle_m(can.length as f64, insert);
        assert!((ahead - (can.length as f64 - insert)).abs() < 1e-9);
        let seated = crate::farfield::observer_ear(can.length as f64, 16.0, ahead);
        let uncorrected = crate::farfield::observer_ear(can.length as f64, 16.0, can.length as f64);
        assert!(
            (uncorrected.z - seated.z + insert).abs() < 1e-9,
            "seated ear should sit one insert closer to the can face"
        );
    }

    #[test]
    fn max_quality_is_finer_than_ultra_on_gpu_3d() {
        assert_eq!(Quality::Max.label(), "Max");
        assert!(quality_3d_active_budget(true, Quality::High) >= 4_000_000.0);
        assert!(quality_3d_active_budget(true, Quality::Ultra) >= 10_000_000.0);
        assert!(quality_3d_active_budget(true, Quality::Max) >= 18_000_000.0);
        assert!(quality_3d_dx_limits(true, Quality::High).0 <= 0.00050 + 1e-9);
        assert!(quality_3d_dx_limits(true, Quality::Ultra).0 <= 0.00040 + 1e-9);
        assert!(quality_3d_dx_limits(true, Quality::Max).0 <= 0.00032 + 1e-9);
        assert!(quality_3d_dx_limits(true, Quality::Fast).0 >= 0.00095 - 1e-9);
        assert!(quality_3d_dx_limits(true, Quality::Standard).0 >= 0.00075 - 1e-9);
        assert!(quality_3d_active_budget(false, Quality::Max) > quality_3d_active_budget(false, Quality::Ultra));
        assert!(quality_3d_dx_limits(false, Quality::Max).0 < quality_3d_dx_limits(false, Quality::Ultra).0);
    }

    #[test]
    fn gpu_cell_limit_coarsens_dx_instead_of_over_allocating() {
        let domain = box_domain();
        let fine = 0.00032;
        let fine_cells = cartesian_cells(&domain, fine);
        assert!(
            fine_cells > 4_000_000,
            "0.32 mm box should exceed a laptop GPU budget, got {fine_cells}"
        );
        let max_cells = 3_200_000;
        let clamped = clamp_dx_to_cell_limit(fine, &domain, max_cells);
        assert!(clamped > fine, "clamp must coarsen dx, {clamped} vs {fine}");
        let fitted = cartesian_cells(&domain, clamped);
        assert!(
            fitted <= max_cells,
            "clamped grid {fitted} still exceeds {max_cells} at dx={clamped}"
        );
    }
}
