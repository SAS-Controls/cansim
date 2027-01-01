//! Far-field blast levels from a Kirchhoff / Ffowcs Williams–Hawkings surface.
//!
//! The CFD domain only reaches a few tens of millimetres past the muzzle, so
//! the 1 m and shooter's-ear microphones sit outside the mesh. CanSim records
//! pressure and normal velocity on a closed surface around the muzzle blast
//! and carries that data outward with the stationary-surface Kirchhoff
//! integral (the linear Ffowcs Williams–Hawkings surface terms). Quadrupole
//! volume sources outside the surface are neglected, which is the usual
//! permeable-surface approximation once the surface sits in the weak-shock
//! near field.
//!
//! Observer positions:
//! - 1 m, MIL-STD-1474E / SAAMI Z299.6: 1.00 m from the blast exit (can face
//!   or bare muzzle), 90° to the bore, at bore height.
//! - Shooter's ear, SAAMI Z299.6 long-gun user's ear: 0.152 m from the bore
//!   on the ejection-port side, at bore height, 0.305 m behind the breech
//!   face. The breech is one barrel length behind the bare muzzle, so the
//!   ear sits `barrel_length + 0.305 m` behind the bare muzzle. A suppressor
//!   moves the blast exit forward by the can length minus the barrel insertion
//!   depth, because the barrel already occupies the rear threads. The ear stays
//!   fixed relative to the rifle.

use crate::axi::Field2D;
use crate::euler3d::Field3D;
use crate::gas::{sound_speed, spl_db, Prim, GAMMA_AIR, P_AMB, RHO_AMB, T_AMB, R_AIR};
use crate::metrics::{a_weighted_peak_db, a_weighted_sel};
use rayon::prelude::*;

/// Ambient speed of sound used for retarded time, m/s.
pub fn c_amb() -> f64 {
    sound_speed(RHO_AMB, P_AMB, GAMMA_AIR)
}

/// SAAMI Z299.6 user's-ear offset from the bore, metres.
pub const EAR_LATERAL_M: f64 = 0.152;
/// SAAMI Z299.6 user's-ear station behind the breech face, metres.
pub const EAR_BEHIND_BREECH_M: f64 = 0.305;
/// MIL-STD-1474E / SAAMI muzzle microphone range, metres.
pub const MIC_1M: f64 = 1.0;

const INCH_M: f64 = 0.0254;

/// One panel of the closed recording surface.
#[derive(Clone, Copy, Debug)]
pub struct SurfacePanel {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub nx: f64,
    pub ny: f64,
    pub nz: f64,
    pub area: f64,
}

/// Time history of overpressure and outward normal velocity on the surface.
#[derive(Clone, Debug, Default)]
pub struct SurfaceHistory {
    pub t: Vec<f64>,
    /// `p[sample][panel]` overpressure, Pa.
    pub p: Vec<Vec<f64>>,
    /// `un[sample][panel]` outward normal velocity, m/s.
    pub un: Vec<Vec<f64>>,
}

impl SurfaceHistory {
    pub fn push(&mut self, t: f64, p: Vec<f64>, un: Vec<f64>) {
        self.t.push(t);
        self.p.push(p);
        self.un.push(un);
    }

    pub fn n_panels(&self) -> usize {
        self.p.first().map(|r| r.len()).unwrap_or(0)
    }
}

/// Standard observer in CanSim coordinates: +Z downrange, muzzle at `muzzle_z`.
#[derive(Clone, Copy, Debug)]
pub struct Observer {
    pub name: &'static str,
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

/// 1 m beside the blast exit, 90° to the bore, at bore height.
pub fn observer_1m(muzzle_z: f64) -> Observer {
    Observer {
        name: "1 m",
        x: MIC_1M,
        y: 0.0,
        z: muzzle_z,
    }
}

/// SAAMI Z299.6 long-gun user's-ear microphone.
///
/// How far the blast exit sits ahead of the bare muzzle, metres.
///
/// A flush rear face uses the full can length. Thread insertion seats the
/// barrel inside the can, so the exit is only `can_length - insert` past the
/// bare muzzle. Using the full length puts the ear about one thread-depth
/// too far back.
pub fn exit_ahead_of_bare_muzzle_m(can_length_m: f64, barrel_insert_m: f64) -> f64 {
    (can_length_m - barrel_insert_m.max(0.0)).max(0.0)
}

/// `exit_ahead_of_bare_muzzle_m` is 0 for a bare barrel and the can length
/// minus barrel insertion when a suppressor is fitted, so the ear stays put
/// on the rifle.
pub fn observer_ear(muzzle_z: f64, barrel_in: f64, exit_ahead_of_bare_muzzle_m: f64) -> Observer {
    let barrel_m = barrel_in.clamp(3.0, 20.0) * INCH_M;
    let behind_exit = barrel_m + EAR_BEHIND_BREECH_M + exit_ahead_of_bare_muzzle_m.max(0.0);
    Observer {
        name: "ear",
        x: EAR_LATERAL_M,
        y: 0.0,
        z: muzzle_z - behind_exit,
    }
}

/// Distance from the blast exit to the ear, metres.
pub fn ear_range_m(barrel_in: f64, exit_ahead_of_bare_muzzle_m: f64) -> f64 {
    let o = observer_ear(0.0, barrel_in, exit_ahead_of_bare_muzzle_m);
    (o.x * o.x + o.z * o.z).sqrt()
}

/// Peak and A-weighted levels at one far-field observer.
#[derive(Clone, Debug, Default)]
pub struct FarMic {
    pub peak_overpressure_pa: f64,
    pub peak_spl_db: f64,
    pub peak_a_db: f64,
    pub a_sel_db: f64,
    pub t: Vec<f64>,
    pub p: Vec<f64>,
}

impl FarMic {
    pub fn from_waveform(t: Vec<f64>, p_abs: Vec<f64>) -> Self {
        let mut peak: f64 = 0.0;
        for &p in &p_abs {
            peak = peak.max((p - P_AMB).max(0.0));
        }
        Self {
            peak_overpressure_pa: peak,
            peak_spl_db: spl_db(peak),
            peak_a_db: a_weighted_peak_db(&t, &p_abs),
            a_sel_db: a_weighted_sel(&t, &p_abs),
            t,
            p: p_abs,
        }
    }
}

/// Far-field report attached to every finished run.
#[derive(Clone, Debug, Default)]
pub struct FarFieldReport {
    pub mic_1m: FarMic,
    pub mic_ear: FarMic,
    pub ear_behind_exit_m: f64,
    pub ear_lateral_m: f64,
    pub surface_radius_m: f64,
    pub surface_z0: f64,
    pub surface_z1: f64,
    /// True when the surface pulse had not finished, or the observer peak
    /// sat on the last samples of the reconstructed window.
    pub too_short: bool,
    pub warning: String,
}

/// Closed cylinder around the muzzle blast, inset from the CFD boundary.
pub fn blast_surface(
    muzzle_z: f64,
    r_max: f64,
    z_domain0: f64,
    z_domain1: f64,
    dx: f64,
    axisymmetric: bool,
) -> (Vec<SurfacePanel>, f64, f64, f64) {
    let margin = (3.0 * dx).max(0.004);
    let radius = (r_max - margin).max(0.012);
    let z0 = (muzzle_z - 0.018).max(z_domain0 + margin);
    let z1 = (muzzle_z + 0.028).min(z_domain1 - margin);
    let z1 = if z1 > z0 + 0.012 { z1 } else { z0 + 0.012 };
    let panels = if axisymmetric {
        axi_cylinder(z0, z1, radius, dx)
    } else {
        cart_cylinder(z0, z1, radius, dx)
    };
    (panels, radius, z0, z1)
}

fn axi_cylinder(z0: f64, z1: f64, radius: f64, dx: f64) -> Vec<SurfacePanel> {
    let mut panels = Vec::new();
    let dz = dx.max(0.0004);
    let dr = dx.max(0.0004);
    // Rear cap, outward normal −Z.
    let mut r = 0.5 * dr;
    while r < radius {
        let r_in = (r - 0.5 * dr).max(0.0);
        let r_out = (r + 0.5 * dr).min(radius);
        let area = std::f64::consts::PI * (r_out * r_out - r_in * r_in);
        panels.push(SurfacePanel {
            x: r,
            y: 0.0,
            z: z0,
            nx: 0.0,
            ny: 0.0,
            nz: -1.0,
            area,
        });
        r += dr;
    }
    // Cylinder, outward normal +R. Axisymmetric panels already include 2πr.
    let mut z = z0 + 0.5 * dz;
    while z < z1 {
        let area = 2.0 * std::f64::consts::PI * radius * dz;
        panels.push(SurfacePanel {
            x: radius,
            y: 0.0,
            z,
            nx: 1.0,
            ny: 0.0,
            nz: 0.0,
            area,
        });
        z += dz;
    }
    // Front cap, outward normal +Z.
    let mut r = 0.5 * dr;
    while r < radius {
        let r_in = (r - 0.5 * dr).max(0.0);
        let r_out = (r + 0.5 * dr).min(radius);
        let area = std::f64::consts::PI * (r_out * r_out - r_in * r_in);
        panels.push(SurfacePanel {
            x: r,
            y: 0.0,
            z: z1,
            nx: 0.0,
            ny: 0.0,
            nz: 1.0,
            area,
        });
        r += dr;
    }
    panels
}

fn cart_cylinder(z0: f64, z1: f64, radius: f64, dx: f64) -> Vec<SurfacePanel> {
    let mut panels = Vec::new();
    let ds = (dx * 1.15).max(0.0012);
    let n_theta = ((2.0 * std::f64::consts::PI * radius) / ds).round() as usize;
    let n_theta = n_theta.clamp(16, 72);
    let n_z = (((z1 - z0) / ds).round() as usize).clamp(6, 48);
    let dth = 2.0 * std::f64::consts::PI / n_theta as f64;
    let dz = (z1 - z0) / n_z as f64;
    for iz in 0..n_z {
        let z = z0 + (iz as f64 + 0.5) * dz;
        for it in 0..n_theta {
            let th = (it as f64 + 0.5) * dth;
            let (s, c) = th.sin_cos();
            panels.push(SurfacePanel {
                x: radius * c,
                y: radius * s,
                z,
                nx: c,
                ny: s,
                nz: 0.0,
                area: radius * dth * dz,
            });
        }
    }
    // Caps as polar patches.
    let n_r = ((radius / ds).round() as usize).clamp(3, 16);
    let dr = radius / n_r as f64;
    for cap in 0..2 {
        let (z, nz) = if cap == 0 { (z0, -1.0) } else { (z1, 1.0) };
        for ir in 0..n_r {
            let r0 = ir as f64 * dr;
            let r1 = r0 + dr;
            let r = 0.5 * (r0 + r1);
            let n_th = if ir == 0 {
                1
            } else {
                ((2.0 * std::f64::consts::PI * r) / ds).round() as usize
            }
            .clamp(1, n_theta);
            let dth_c = 2.0 * std::f64::consts::PI / n_th as f64;
            let area = 0.5 * (r1 * r1 - r0 * r0) * dth_c;
            for it in 0..n_th {
                let th = (it as f64 + 0.5) * dth_c;
                let (s, c) = th.sin_cos();
                panels.push(SurfacePanel {
                    x: r * c,
                    y: r * s,
                    z,
                    nx: 0.0,
                    ny: 0.0,
                    nz,
                    area,
                });
            }
        }
    }
    panels
}

/// Sample overpressure and outward normal velocity on every panel.
pub fn sample_surface_axi(field: &Field2D, panels: &[SurfacePanel]) -> (Vec<f64>, Vec<f64>) {
    let mut p = Vec::with_capacity(panels.len());
    let mut un = Vec::with_capacity(panels.len());
    for panel in panels {
        let w = sample_axi(field, panel.z, panel.x);
        p.push(w.p - P_AMB);
        // Axisymmetric: u is axial (+Z), v is radial.
        un.push(w.v * panel.nx + w.u * panel.nz);
    }
    (p, un)
}

pub fn sample_surface_3d(field: &Field3D, panels: &[SurfacePanel]) -> (Vec<f64>, Vec<f64>) {
    let mut p = Vec::with_capacity(panels.len());
    let mut un = Vec::with_capacity(panels.len());
    for panel in panels {
        let w = field.sample(panel.x, panel.y, panel.z);
        p.push(w.p - P_AMB);
        un.push(w.u * panel.nx + w.v * panel.ny + w.w * panel.nz);
    }
    (p, un)
}

fn sample_axi(field: &Field2D, z: f64, r: f64) -> Prim {
    let fz = ((z - field.z0) / field.dz - 0.5).clamp(0.0, (field.nz as f64) - 1.001);
    let fr = (r / field.dr - 0.5).clamp(0.0, (field.nr as f64) - 1.001);
    let iz = fz.floor() as usize;
    let ir = fr.floor() as usize;
    let tz = fz - iz as f64;
    let tr = fr - ir as f64;
    let iz1 = (iz + 1).min(field.nz - 1);
    let ir1 = (ir + 1).min(field.nr - 1);
    let w00 = fluid_or_ambient(field, iz, ir);
    let w10 = fluid_or_ambient(field, iz1, ir);
    let w01 = fluid_or_ambient(field, iz, ir1);
    let w11 = fluid_or_ambient(field, iz1, ir1);
    let lerp = |a: Prim, b: Prim, t: f64| Prim {
        rho: a.rho + (b.rho - a.rho) * t,
        u: a.u + (b.u - a.u) * t,
        v: a.v + (b.v - a.v) * t,
        w: a.w + (b.w - a.w) * t,
        p: a.p + (b.p - a.p) * t,
    };
    let a = lerp(w00, w10, tz);
    let b = lerp(w01, w11, tz);
    lerp(a, b, tr)
}

fn fluid_or_ambient(field: &Field2D, iz: usize, ir: usize) -> Prim {
    let id = field.idx(iz, ir);
    if field.solid[id] {
        Prim::ambient()
    } else {
        field.w[id]
    }
}

/// Kirchhoff / linear FW-H pressure at one observer.
///
/// Stationary surface, quiescent medium:
/// `4π p' = ∫ [ (ρ0 / r) u̇_n + (cosθ / r) ((1/c) ṗ + p/r) ]_ret dS`
pub fn kirchhoff_waveform(
    panels: &[SurfacePanel],
    hist: &SurfaceHistory,
    observer: Observer,
    c: f64,
    t_end: f64,
    dt_out: f64,
) -> (Vec<f64>, Vec<f64>) {
    if hist.t.len() < 4 || panels.is_empty() {
        return (Vec::new(), Vec::new());
    }
    let n = panels.len();
    let nt = hist.t.len();
    let mut dpdt = vec![vec![0.0; n]; nt];
    let mut dundt = vec![vec![0.0; n]; nt];
    for i in 0..nt {
        let (i0, i1, _) = if i == 0 {
            (0, 1, 0.0)
        } else if i + 1 == nt {
            (nt - 2, nt - 1, 0.0)
        } else {
            (i - 1, i + 1, 0.0)
        };
        let dt = (hist.t[i1] - hist.t[i0]).max(1e-12);
        for k in 0..n {
            dpdt[i][k] = (hist.p[i1][k] - hist.p[i0][k]) / dt;
            dundt[i][k] = (hist.un[i1][k] - hist.un[i0][k]) / dt;
        }
    }

    let t0 = hist.t[0];
    let n_out = (((t_end - t0) / dt_out).ceil() as usize).clamp(8, 80_000);
    let mut t_out = Vec::with_capacity(n_out);
    let mut p_out = Vec::with_capacity(n_out);
    let four_pi = 4.0 * std::f64::consts::PI;

    // Precompute panel-observer geometry.
    let geom: Vec<(f64, f64)> = panels
        .iter()
        .map(|p| {
            let dx = observer.x - p.x;
            let dy = observer.y - p.y;
            let dz = observer.z - p.z;
            let r = (dx * dx + dy * dy + dz * dz).sqrt().max(1e-6);
            let cos_th = (p.nx * dx + p.ny * dy + p.nz * dz) / r;
            (r, cos_th)
        })
        .collect();

    let samples: Vec<(f64, f64)> = (0..n_out)
        .into_par_iter()
        .map(|i| {
            let t = t0 + i as f64 * dt_out;
            let mut acc = 0.0;
            for (k, panel) in panels.iter().enumerate() {
                let (r, cos_th) = geom[k];
                let tau = t - r / c;
                if tau < hist.t[0] || tau > *hist.t.last().unwrap() {
                    continue;
                }
                let (p, dp, dun) = interp_panel(hist, &dpdt, &dundt, k, tau);
                acc += panel.area
                    * ((RHO_AMB / r) * dun + (cos_th / r) * (dp / c + p / r));
            }
            (t, P_AMB + acc / four_pi)
        })
        .collect();
    for (t, p) in samples {
        t_out.push(t);
        p_out.push(p);
    }
    (t_out, p_out)
}

fn interp_panel(
    hist: &SurfaceHistory,
    dpdt: &[Vec<f64>],
    dundt: &[Vec<f64>],
    k: usize,
    tau: f64,
) -> (f64, f64, f64) {
    let mut j = 0usize;
    while j + 1 < hist.t.len() && hist.t[j + 1] < tau {
        j += 1;
    }
    if j + 1 >= hist.t.len() {
        let last = hist.t.len() - 1;
        return (hist.p[last][k], dpdt[last][k], dundt[last][k]);
    }
    let u = ((tau - hist.t[j]) / (hist.t[j + 1] - hist.t[j]).max(1e-12)).clamp(0.0, 1.0);
    let p = hist.p[j][k] * (1.0 - u) + hist.p[j + 1][k] * u;
    let dp = dpdt[j][k] * (1.0 - u) + dpdt[j + 1][k] * u;
    let dun = dundt[j][k] * (1.0 - u) + dundt[j + 1][k] * u;
    (p, dp, dun)
}

/// True when the surface peak itself is still in the last samples.
///
/// A suppressor can keep venting after the blast peak, so a late amplitude
/// that is merely a fraction of the peak is not treated as an unfinished run.
pub fn surface_pulse_unfinished(hist: &SurfaceHistory) -> bool {
    if hist.p.len() < 8 {
        return true;
    }
    let mut peak: f64 = 0.0;
    let mut peak_i = 0usize;
    for (i, row) in hist.p.iter().enumerate() {
        for &v in row {
            let a = v.abs();
            if a > peak {
                peak = a;
                peak_i = i;
            }
        }
    }
    if peak < 20.0 {
        return true;
    }
    peak_i + 1 >= hist.p.len() * 92 / 100
}

/// Peak sits in the last 6% of the observer window.
pub fn observer_peak_at_end(mic: &FarMic) -> bool {
    if mic.t.len() < 8 {
        return true;
    }
    let mut ip = 0usize;
    let mut peak = 0.0;
    for (i, &p) in mic.p.iter().enumerate() {
        let op = (p - P_AMB).max(0.0);
        if op > peak {
            peak = op;
            ip = i;
        }
    }
    ip + 1 >= mic.t.len() * 94 / 100
}

/// Propagate a finished surface recording to 1 m and the shooter's ear.
pub fn propagate_run(
    panels: &[SurfacePanel],
    hist: &SurfaceHistory,
    muzzle_z: f64,
    barrel_in: f64,
    exit_ahead_of_bare_muzzle_m: f64,
    radius: f64,
    z0: f64,
    z1: f64,
) -> FarFieldReport {
    let c = c_amb();
    let ear = observer_ear(muzzle_z, barrel_in, exit_ahead_of_bare_muzzle_m);
    let m1 = observer_1m(muzzle_z);
    let r_max = MIC_1M.max(ear_range_m(barrel_in, exit_ahead_of_bare_muzzle_m));
    let t_last = hist.t.last().copied().unwrap_or(0.0);
    let t_obs_end = t_last + (r_max + radius) / c + 0.0004;
    let dt_out = 1.0 / 48_000.0;
    let (t1, p1) = kirchhoff_waveform(panels, hist, m1, c, t_obs_end, dt_out);
    let (te, pe) = kirchhoff_waveform(panels, hist, ear, c, t_obs_end, dt_out);
    let mic_1m = FarMic::from_waveform(t1, p1);
    let mic_ear = FarMic::from_waveform(te, pe);
    let unfinished = surface_pulse_unfinished(hist);
    let late_peak = observer_peak_at_end(&mic_1m) || observer_peak_at_end(&mic_ear);
    let too_short = unfinished || late_peak;
    let warning = if too_short {
        "Far-field peak may be incomplete: the run ended before the blast finished crossing the recording surface or arriving at 1 m / the ear. Lengthen the run.".into()
    } else {
        String::new()
    };
    FarFieldReport {
        mic_1m,
        mic_ear,
        ear_behind_exit_m: muzzle_z - ear.z,
        ear_lateral_m: EAR_LATERAL_M,
        surface_radius_m: radius,
        surface_z0: z0,
        surface_z1: z1,
        too_short,
        warning,
    }
}

/// Build a spherical-wave surface history for the analytic monopole test.
pub fn spherical_pulse_history(
    radius: f64,
    n_theta: usize,
    n_phi: usize,
    t_end: f64,
    dt: f64,
    amp: f64,
    sigma: f64,
    t_peak: f64,
) -> (Vec<SurfacePanel>, SurfaceHistory) {
    let mut panels = Vec::new();
    let dth = std::f64::consts::PI / n_theta as f64;
    let dph = 2.0 * std::f64::consts::PI / n_phi as f64;
    for i in 0..n_theta {
        let th = (i as f64 + 0.5) * dth;
        let (st, ct) = th.sin_cos();
        for j in 0..n_phi {
            let ph = (j as f64 + 0.5) * dph;
            let (sp, cp) = ph.sin_cos();
            let nx = st * cp;
            let ny = st * sp;
            let nz = ct;
            panels.push(SurfacePanel {
                x: radius * nx,
                y: radius * ny,
                z: radius * nz,
                nx,
                ny,
                nz,
                area: radius * radius * st * dth * dph,
            });
        }
    }
    let c = c_amb();
    let mut hist = SurfaceHistory::default();
    let n = (t_end / dt).ceil() as usize;
    for i in 0..n {
        let t = i as f64 * dt;
        let mut p = Vec::with_capacity(panels.len());
        let mut un = Vec::with_capacity(panels.len());
        // Outgoing Gaussian: f(τ) = amp * exp(-((τ-t_peak)/σ)^2)
        // p = f(t - r/c) / r
        let tau = t - radius / c;
        let g = (-((tau - t_peak) / sigma).powi(2)).exp();
        let f = amp * g;
        let df = f * (-2.0 * (tau - t_peak) / (sigma * sigma));
        let press = f / radius;
        // ρ ∂u/∂t = −∂p/∂r; integrate for an outgoing wave.
        // u = f/(ρ c r) + F/(ρ r²), F = ∫ f dt.
        let integ = amp * sigma * 0.5 * std::f64::consts::PI.sqrt()
            * (1.0 + erf_approx((tau - t_peak) / sigma));
        let ur = press / (RHO_AMB * c) + integ / (RHO_AMB * radius * radius);
        let _ = df;
        for _ in &panels {
            p.push(press);
            un.push(ur);
        }
        hist.push(t, p, un);
    }
    (panels, hist)
}

fn erf_approx(x: f64) -> f64 {
    // Abramowitz and Stegun 7.1.26
    let sign = if x < 0.0 { -1.0 } else { 1.0 };
    let x = x.abs();
    let t = 1.0 / (1.0 + 0.3275911 * x);
    let y = 1.0
        - (((((1.061405429 * t - 1.453152027) * t) + 1.421413741) * t - 0.284496736) * t
            + 0.254829592)
            * t
            * (-x * x).exp();
    sign * y
}

/// Unused import guard: T_AMB and R_AIR document the ambient state.
#[allow(dead_code)]
fn _ambient_state() -> (f64, f64) {
    (T_AMB, R_AIR)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn kirchhoff_spherical_pulse_keeps_inverse_r_and_arrival() {
        let radius = 0.08;
        let amp = 40.0; // Pa·m, so surface peak is 500 Pa
        let sigma = 4.0e-5;
        let t_peak = 2.0e-4;
        let (panels, hist) = spherical_pulse_history(
            radius, 18, 36, 0.0012, 1.0 / 96_000.0, amp, sigma, t_peak,
        );
        let c = c_amb();
        let r1 = 1.0;
        let r2 = 2.0;
        let obs1 = Observer {
            name: "1m",
            x: r1,
            y: 0.0,
            z: 0.0,
        };
        let obs2 = Observer {
            name: "2m",
            x: r2,
            y: 0.0,
            z: 0.0,
        };
        let t_end = 0.0012 + r2 / c + 0.0004;
        let (t_a, p_a) = kirchhoff_waveform(&panels, &hist, obs1, c, t_end, 1.0 / 96_000.0);
        let (t_b, p_b) = kirchhoff_waveform(&panels, &hist, obs2, c, t_end, 1.0 / 96_000.0);
        let (ta, pa) = peak_op(&t_a, &p_a);
        let (tb, pb) = peak_op(&t_b, &p_b);
        let expect_a = amp / r1;
        let expect_b = amp / r2;
        assert!(
            (pa / expect_a - 1.0).abs() < 0.18,
            "1 m peak {pa:.2} Pa, expected {expect_a:.2} Pa"
        );
        assert!(
            (pb / expect_b - 1.0).abs() < 0.18,
            "2 m peak {pb:.2} Pa, expected {expect_b:.2} Pa"
        );
        let ratio = pa / pb.max(1e-9);
        assert!(
            (ratio - 2.0).abs() < 0.35,
            "1/r ratio {ratio:.3}, expected ~2"
        );
        let t_expect_a = t_peak + r1 / c;
        let t_expect_b = t_peak + r2 / c;
        assert!(
            (ta - t_expect_a).abs() < 4.0e-5,
            "1 m arrival {ta:.6} s, expected {t_expect_a:.6} s"
        );
        assert!(
            (tb - t_expect_b).abs() < 4.0e-5,
            "2 m arrival {tb:.6} s, expected {t_expect_b:.6} s"
        );
        let delay = tb - ta;
        assert!(
            (delay - (r2 - r1) / c).abs() < 4.0e-5,
            "delay {delay:.6} s, expected {:.6} s",
            (r2 - r1) / c
        );
    }

    fn peak_op(t: &[f64], p: &[f64]) -> (f64, f64) {
        let mut ip = 0usize;
        let mut peak = 0.0;
        for (i, &v) in p.iter().enumerate() {
            let op = (v - P_AMB).max(0.0);
            if op > peak {
                peak = op;
                ip = i;
            }
        }
        (t[ip], peak)
    }

    #[test]
    fn ear_station_follows_barrel_length() {
        let o16 = observer_ear(0.0, 16.0, 0.0);
        let behind = -o16.z;
        let expect = 16.0 * INCH_M + EAR_BEHIND_BREECH_M;
        assert!((behind - expect).abs() < 1e-9);
        assert!((o16.x - EAR_LATERAL_M).abs() < 1e-12);
        let o_can = observer_ear(0.18, 16.0, 0.18);
        assert!((0.18 - o_can.z - (expect + 0.18)).abs() < 1e-9);
    }

    #[test]
    fn ear_station_subtracts_barrel_insertion_from_can_length() {
        // 180 mm can, 15 mm thread engagement: the blast exit is 165 mm
        // ahead of the bare muzzle, not the full 180 mm. The old station
        // sat 15 mm too far back.
        let insert = 0.015;
        let length = 0.180;
        let ahead = exit_ahead_of_bare_muzzle_m(length, insert);
        assert!((ahead - 0.165).abs() < 1e-12);
        let muzzle_z = length;
        let seated = observer_ear(muzzle_z, 16.0, ahead);
        let uncorrected = observer_ear(muzzle_z, 16.0, length);
        assert!(
            (uncorrected.z - seated.z + insert).abs() < 1e-12,
            "uncorrected ear z {}, seated {}",
            uncorrected.z,
            seated.z
        );
        let bare = observer_ear(0.0, 16.0, 0.0);
        // Seated can: ear stays on the rifle, 15 mm closer to the can face
        // than a flush mount of the same overall length.
        let flush = observer_ear(muzzle_z, 16.0, length);
        assert!((flush.z - seated.z + insert).abs() < 1e-12);
        assert!((bare.z - (-(16.0 * INCH_M + EAR_BEHIND_BREECH_M))).abs() < 1e-12);
        assert_eq!(exit_ahead_of_bare_muzzle_m(0.0, 0.0), 0.0);
        assert_eq!(exit_ahead_of_bare_muzzle_m(0.10, 0.20), 0.0);
    }
}
