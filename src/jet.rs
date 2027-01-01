//! NASA TMR axisymmetric free-jet check for the axisymmetric Euler solver.
//!
//! CanSim has no turbulence model. These runs measure how far the inviscid
//! jet stays from the Bridges and Wernet PIV centerline. They are a report,
//! not a pass/fail gate.

use crate::ammo::{AmmoPreset, BlastDrive};
use crate::axi::AxiSolver;
use crate::mesh::Mask2D;

/// One centerline sample from a TMR line file.
#[derive(Clone, Copy, Debug)]
pub struct CenterlinePoint {
    pub x_over_d: f64,
    pub u_over_uj: f64,
}

pub fn load_centerline(text: &str) -> Vec<CenterlinePoint> {
    let mut out = Vec::new();
    let mut best: Option<(f64, f64, f64)> = None;
    let flush = |best: &mut Option<(f64, f64, f64)>, out: &mut Vec<CenterlinePoint>| {
        if let Some((x, _, u)) = best.take() {
            if !out.iter().any(|p: &CenterlinePoint| (p.x_over_d - x).abs() < 1.0e-6) {
                out.push(CenterlinePoint {
                    x_over_d: x,
                    u_over_uj: u,
                });
            }
        }
    };
    for line in text.lines() {
        if line.starts_with("ZONE") {
            flush(&mut best, &mut out);
            continue;
        }
        let mut it = line.split_whitespace();
        let (Some(x), Some(y), Some(u)) = (it.next(), it.next(), it.next()) else {
            continue;
        };
        let (Ok(x), Ok(y), Ok(u)) = (x.parse::<f64>(), y.parse::<f64>(), u.parse::<f64>()) else {
            continue;
        };
        if best.map(|b| y.abs() < b.1.abs()).unwrap_or(true) {
            best = Some((x, y, u));
        }
    }
    flush(&mut best, &mut out);
    out
}

pub struct JetCase {
    pub name: &'static str,
    pub mach: f64,
    pub t_jet_k: f64,
    pub data: &'static str,
}

pub const COLD: JetCase = JetCase {
    name: "cold subsonic M=0.51",
    mach: 0.51,
    t_jet_k: 288.15,
    data: include_str!("../testdata/tmr/ARN-jet-lines-expt.dat"),
};

pub const HOT: JetCase = JetCase {
    name: "hot subsonic",
    mach: 0.376,
    t_jet_k: 288.15 * 1.76,
    data: include_str!("../testdata/tmr/ARN-jet-lines-expt-hot.dat"),
};

pub const NEAR_SONIC: JetCase = JetCase {
    name: "near-sonic M=0.985",
    mach: 0.985,
    t_jet_k: 288.15,
    data: include_str!("../testdata/tmr/ARN-jet-lines-expt-hi.dat"),
};

/// Run a free jet and return centerline u/Uj at the requested x/D stations.
pub fn run_jet(case: &JetCase, dx: f64, baffle_drag: bool, steps: usize) -> Vec<(f64, f64)> {
    let radius = 0.0254;
    let diameter = 2.0 * radius;
    let length = 12.0 * diameter;
    let r_max = 4.0 * diameter;
    let nz = (length / dx).ceil() as usize;
    let nr = (r_max / dx).ceil() as usize;
    let mask = Mask2D {
        nz,
        nr,
        dz: dx as f32,
        dr: dx as f32,
        z0: 0.0,
        solid: vec![false; nz * nr],
    };
    let c = (1.4 * 287.05 * case.t_jet_k).sqrt();
    let uj = case.mach * c;
    let mut drive = BlastDrive::from_preset(AmmoPreset::Custom, 16.0);
    drive.bore_diameter_m = diameter;
    drive.peak_pressure_pa = crate::gas::P_AMB;
    drive.gas_temp_k = case.t_jet_k;
    drive.jet_speed_mps = uj;
    drive.tau_s = 1.0e6;
    drive.gamma = 1.4;
    let mut solver = AxiSolver::new(&mask, drive, length, 0.0, length * 0.5, radius);
    solver.baffle_drag_enabled = baffle_drag;
    solver.prime_inlet();
    for w in &mut solver.field.w {
        // Hold the jet column at the inlet state so the free jet starts formed.
        let _ = w;
    }
    for iz in 0..nz {
        for ir in 0..nr {
            let r = (ir as f64 + 0.5) * dx;
            let id = solver.field.idx(iz, ir);
            if r <= radius {
                let p = crate::gas::P_AMB;
                let rho = p / (287.05 * case.t_jet_k);
                solver.field.w[id].rho = rho;
                solver.field.w[id].u = uj;
                solver.field.w[id].p = p;
            }
        }
    }
    // Hold the inlet plane at the jet state. The blast decay law is not a jet BC.
    let jet_rho = crate::gas::P_AMB / (287.05 * case.t_jet_k);
    for _ in 0..steps {
        let dt = solver.cfl_dt();
        if solver.step(dt).is_err() {
            break;
        }
        for ir in 0..nr {
            let r = (ir as f64 + 0.5) * dx;
            let id = solver.field.idx(0, ir);
            if r <= radius {
                solver.field.w[id].rho = jet_rho;
                solver.field.w[id].u = uj;
                solver.field.w[id].v = 0.0;
                solver.field.w[id].p = crate::gas::P_AMB;
            }
        }
    }
    let mut out = Vec::new();
    for x_d in [2.0, 5.0, 10.0] {
        let z = x_d * diameter;
        let u = solver.field.sample(z, 0.0).u;
        out.push((x_d, u / uj.max(1.0)));
    }
    out
}

pub fn centerline_error(case: &JetCase, computed: &[(f64, f64)]) -> f64 {
    let exp = load_centerline(case.data);
    let mut err = 0.0;
    let mut n = 0.0;
    for (x, u) in computed {
        if let Some(p) = exp.iter().find(|p| (p.x_over_d - *x).abs() < 0.05) {
            err += (u - p.u_over_uj).abs();
            n += 1.0;
        }
    }
    if n > 0.0 {
        err / n
    } else {
        f64::NAN
    }
}
