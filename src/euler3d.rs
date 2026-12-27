//! Full 3D Cartesian immersed-boundary compressible Euler solver.

use crate::ammo::BlastDrive;
use crate::bullet::{blend_fluid, clamp_fluid, BulletSpec};
use crate::gas::{sound_speed, stabilize_si, Cons, Prim, P_AMB, RHO_AMB};
use crate::mesh::Grid3;
use crate::solver::{
    add_half, farfield_ghost, hllc_flux, reflect_moving_wall, reflect_wall, slope, Limiter, CFL,
};
use rayon::prelude::*;

#[derive(Clone, Debug)]
pub struct Field3D {
    pub nx: usize,
    pub ny: usize,
    pub nz: usize,
    pub dx: f64,
    pub origin: [f64; 3],
    pub solid: Vec<bool>,
    pub static_solid: Vec<bool>,
    pub bullet: Vec<bool>,
    /// False for unused exterior air along the suppressor body.
    pub active: Vec<bool>,
    pub bullet_speed: f64,
    pub w: Vec<Prim>,
}

impl Field3D {
    #[inline]
    pub fn idx(&self, i: usize, j: usize, k: usize) -> usize {
        (k * self.ny + j) * self.nx + i
    }

    pub fn from_grid(grid: &Grid3) -> Self {
        let n = grid.nx * grid.ny * grid.nz;
        Self {
            nx: grid.nx,
            ny: grid.ny,
            nz: grid.nz,
            dx: grid.dx as f64,
            origin: [
                grid.origin[0] as f64,
                grid.origin[1] as f64,
                grid.origin[2] as f64,
            ],
            solid: grid.solid.clone(),
            static_solid: grid.solid.clone(),
            bullet: vec![false; n],
            active: vec![true; n],
            bullet_speed: 0.0,
            w: vec![Prim::ambient(); n],
        }
    }

    pub fn set_active_mask(&mut self, active: Vec<bool>) {
        if active.len() != self.w.len() {
            return;
        }
        self.active = active;
        for (id, live) in self.active.iter().enumerate() {
            if !*live {
                self.w[id] = Prim::ambient();
            }
        }
    }

    #[inline]
    pub fn is_live(&self, id: usize) -> bool {
        self.active.get(id).copied().unwrap_or(true) && !self.solid[id]
    }

    pub fn sample(&self, x: f64, y: f64, z: f64) -> Prim {
        self.sample_trilinear(x, y, z).0
    }

    /// Fluid-only trilinear sample. Solid and inactive neighbours are dropped
    /// so walls and the masked body exterior never bleed into the mic reading.
    pub fn sample_trilinear(&self, x: f64, y: f64, z: f64) -> (Prim, bool) {
        sample_field_trilinear(self, x, y, z)
    }

    pub fn any_bad(&self) -> bool {
        self.w
            .iter()
            .zip(self.solid.iter())
            .zip(self.active.iter())
            .any(|((w, s), live)| {
                *live && !*s && (!w.rho.is_finite() || !w.p.is_finite() || w.rho <= 0.0 || w.p <= 0.0)
            })
    }
}

pub fn sample_field_trilinear(field: &Field3D, x: f64, y: f64, z: f64) -> (Prim, bool) {
    let fx = (x - field.origin[0]) / field.dx - 0.5;
    let fy = (y - field.origin[1]) / field.dx - 0.5;
    let fz = (z - field.origin[2]) / field.dx - 0.5;
    let i0 = fx.floor() as isize;
    let j0 = fy.floor() as isize;
    let k0 = fz.floor() as isize;
    let tx = (fx - i0 as f64).clamp(0.0, 1.0);
    let ty = (fy - j0 as f64).clamp(0.0, 1.0);
    let tz = (fz - k0 as f64).clamp(0.0, 1.0);
    let nearest = {
        let i = (((x - field.origin[0]) / field.dx).floor() as isize)
            .clamp(0, field.nx as isize - 1) as usize;
        let j = (((y - field.origin[1]) / field.dx).floor() as isize)
            .clamp(0, field.ny as isize - 1) as usize;
        let k = (((z - field.origin[2]) / field.dx).floor() as isize)
            .clamp(0, field.nz as isize - 1) as usize;
        field.idx(i, j, k)
    };
    let mut wsum = 0.0;
    let mut rho = 0.0;
    let mut u = 0.0;
    let mut v = 0.0;
    let mut wvel = 0.0;
    let mut p = 0.0;
    for dk in 0..2 {
        for dj in 0..2 {
            for di in 0..2 {
                let i = i0 + di;
                let j = j0 + dj;
                let k = k0 + dk;
                if i < 0
                    || j < 0
                    || k < 0
                    || i >= field.nx as isize
                    || j >= field.ny as isize
                    || k >= field.nz as isize
                {
                    continue;
                }
                let id = field.idx(i as usize, j as usize, k as usize);
                if field.solid[id] || !field.active.get(id).copied().unwrap_or(true) {
                    continue;
                }
                let wx = if di == 0 { 1.0 - tx } else { tx };
                let wy = if dj == 0 { 1.0 - ty } else { ty };
                let wz = if dk == 0 { 1.0 - tz } else { tz };
                let w = wx * wy * wz;
                if w <= 0.0 {
                    continue;
                }
                let prim = field.w[id];
                wsum += w;
                rho += prim.rho * w;
                u += prim.u * w;
                v += prim.v * w;
                wvel += prim.w * w;
                p += prim.p * w;
            }
        }
    }
    let solid = field.solid[nearest];
    if wsum > 1.0e-8 {
        let inv = 1.0 / wsum;
        (
            Prim {
                rho: rho * inv,
                u: u * inv,
                v: v * inv,
                w: wvel * inv,
                p: p * inv,
            },
            solid,
        )
    } else {
        (field.w[nearest], solid)
    }
}

pub struct Euler3D {
    pub field: Field3D,
    pub gamma: f64,
    pub drive: BlastDrive,
    pub t: f64,
    pub muzzle_z: f64,
    pub breech_z: f64,
    pub mic: [f64; 3],
    pub bullet: Option<BulletSpec>,
    pub bullet_nose_z: f64,
    pub t_uncork: f64,
}

impl Euler3D {
    pub fn new(
        grid: &Grid3,
        drive: BlastDrive,
        muzzle_z: f64,
        breech_z: f64,
        mic: [f64; 3],
    ) -> Self {
        Self {
            gamma: drive.gamma,
            field: Field3D::from_grid(grid),
            drive,
            t: 0.0,
            muzzle_z,
            breech_z,
            mic,
            bullet: None,
            bullet_nose_z: breech_z,
            t_uncork: 0.0,
        }
    }

    pub fn enable_bullet(&mut self, spec: BulletSpec) {
        self.bullet = Some(spec);
        self.bullet_nose_z = self.breech_z;
        self.t_uncork = spec.uncork_time();
        self.field.bullet_speed = spec.speed_mps;
        self.sync_bullet();
        self.prime_barrel();
    }

    pub fn bullet_pose(&self) -> Option<(f32, f32, f32)> {
        let spec = self.bullet?;
        Some((
            self.bullet_nose_z as f32,
            spec.length_m as f32,
            spec.radius_m() as f32,
        ))
    }

    /// Solver bullet span `[z_base, z_tip]`. `bullet_nose_z` is the tip.
    pub fn bullet_z_span(&self) -> Option<(f64, f64)> {
        let spec = self.bullet?;
        Some(spec.z_span(self.bullet_nose_z))
    }

    fn drive_time(&self) -> f64 {
        if self.bullet.is_some() {
            (self.t - self.t_uncork).max(0.0)
        } else {
            self.t
        }
    }

    fn prime_barrel(&mut self) {
        let Some(spec) = self.bullet else {
            return;
        };
        let bore = self.drive.bore_radius();
        let p = self.drive.pressure_at(0.0);
        let temp = self.drive.temperature_at(0.0);
        let rho = p / (crate::gas::R_AIR * temp);
        let base = self.bullet_nose_z - spec.length_m;
        let f = &mut self.field;
        for k in 0..f.nz {
            let z = f.origin[2] + (k as f64 + 0.5) * f.dx;
            if z > base || z > self.breech_z + 0.001 {
                continue;
            }
            for j in 0..f.ny {
                let y = f.origin[1] + (j as f64 + 0.5) * f.dx;
                for i in 0..f.nx {
                    let x = f.origin[0] + (i as f64 + 0.5) * f.dx;
                    let r = (x * x + y * y).sqrt();
                    let id = f.idx(i, j, k);
                    if !f.solid[id] && r <= bore + 0.75 * f.dx {
                        f.w[id] = Prim {
                            rho,
                            u: 0.0,
                            v: 0.0,
                            w: 0.0,
                            p,
                        };
                    }
                }
            }
        }
    }

    pub fn sync_bullet_public(&mut self) {
        self.sync_bullet();
    }

    fn sync_bullet(&mut self) {
        let Some(spec) = self.bullet else {
            return;
        };
        let f = &mut self.field;
        let n = f.nx * f.ny * f.nz;
        let mut next = vec![false; n];
        let z_hi = f.origin[2] + f.nz as f64 * f.dx;
        let active = self.bullet_nose_z >= f.origin[2] - spec.length_m
            && self.bullet_nose_z - spec.length_m <= z_hi;
        if active {
            for k in 0..f.nz {
                let z = f.origin[2] + (k as f64 + 0.5) * f.dx;
                for j in 0..f.ny {
                    let y = f.origin[1] + (j as f64 + 0.5) * f.dx;
                    for i in 0..f.nx {
                        let x = f.origin[0] + (i as f64 + 0.5) * f.dx;
                        let r = (x * x + y * y).sqrt();
                        let id = f.idx(i, j, k);
                        if !f.static_solid[id] && spec.contains(z, r, self.bullet_nose_z) {
                            next[id] = true;
                        }
                    }
                }
            }
        }
        for k in 0..f.nz {
            for j in 0..f.ny {
                for i in 0..f.nx {
                    let id = f.idx(i, j, k);
                    if !(f.bullet[id] && !next[id] && !f.static_solid[id]) {
                        continue;
                    }
                    let mut samples = Vec::new();
                    let neigh = [
                        (i as isize - 1, j as isize, k as isize),
                        (i as isize + 1, j as isize, k as isize),
                        (i as isize, j as isize - 1, k as isize),
                        (i as isize, j as isize + 1, k as isize),
                        (i as isize, j as isize, k as isize - 1),
                        (i as isize, j as isize, k as isize + 1),
                    ];
                    for (ii, jj, kk) in neigh {
                        if ii < 0
                            || jj < 0
                            || kk < 0
                            || ii >= f.nx as isize
                            || jj >= f.ny as isize
                            || kk >= f.nz as isize
                        {
                            continue;
                        }
                        let jd = f.idx(ii as usize, jj as usize, kk as usize);
                        if f.static_solid[jd] || next[jd] || f.bullet[jd] {
                            continue;
                        }
                        let w = f.w[jd];
                        samples.push((w.rho, w.p, w.w, w.u));
                    }
                    let (rho, p, wvel, uvel) = blend_fluid(&samples).unwrap_or((
                        RHO_AMB,
                        P_AMB,
                        spec.speed_mps * 0.15,
                        0.0,
                    ));
                    let (rho, p, wvel, uvel) = clamp_fluid(rho, p, wvel, uvel);
                    f.w[id] = Prim {
                        rho,
                        u: uvel,
                        v: 0.0,
                        w: wvel,
                        p,
                    };
                }
            }
        }
        for id in 0..n {
            f.bullet[id] = next[id];
            f.solid[id] = f.static_solid[id] || next[id];
            if next[id] {
                f.w[id] = Prim {
                    rho: RHO_AMB,
                    u: 0.0,
                    v: 0.0,
                    w: spec.speed_mps,
                    p: P_AMB,
                };
            }
        }
    }

    pub fn cfl_dt(&self) -> f64 {
        let f = &self.field;
        let dx = f.dx;
        let mut max_s: f64 = 1e-9;
        for ((w, solid), live) in f.w.iter().zip(f.solid.iter()).zip(f.active.iter()) {
            if *solid || !*live {
                continue;
            }
            let c = sound_speed(w.rho, w.p, self.gamma);
            max_s = max_s.max((w.u.abs() + c) / dx);
            max_s = max_s.max((w.v.abs() + c) / dx);
            max_s = max_s.max((w.w.abs() + c) / dx);
        }
        if f.bullet_speed > 0.0 {
            max_s = max_s.max(f.bullet_speed / dx);
        }
        CFL / max_s
    }

    pub fn step(&mut self, dt: f64) -> Result<(), String> {
        if let Some(spec) = self.bullet {
            self.bullet_nose_z = spec.nose_after(self.bullet_nose_z, dt);
            self.sync_bullet();
        }
        let t_drive = self.drive_time();
        let inlet_open = self.bullet.is_none() || self.t >= self.t_uncork;
        let u0: Vec<Cons> = self.field.w.iter().map(|p| p.to_cons(self.gamma)).collect();
        let l0 = residual3(&self.field, &self.drive, t_drive, inlet_open, self.gamma);
        let mut f1 = self.field.clone();
        apply3(&mut f1, &u0, &l0, dt, self.gamma);
        let t_drive1 = if self.bullet.is_some() {
            (self.t + dt - self.t_uncork).max(0.0)
        } else {
            self.t + dt
        };
        let inlet_open1 = self.bullet.is_none() || self.t + dt >= self.t_uncork;
        let l1 = residual3(&f1, &self.drive, t_drive1, inlet_open1, self.gamma);
        heun3(&mut self.field, &u0, &l0, &l1, dt, self.gamma);
        baffle_drag3(
            &mut self.field,
            self.breech_z,
            self.muzzle_z,
            self.gamma,
            dt,
        );
        damp_exterior3(&mut self.field, self.muzzle_z, self.gamma);
        apply_sponge3(&mut self.field, dt);
        self.sync_bullet();
        self.t += dt;
        if self.field.any_bad() {
            return Err("3D solver produced a non-physical state".into());
        }
        Ok(())
    }

    pub fn mic_pressure(&self) -> f64 {
        self.field.sample(self.mic[0], self.mic[1], self.mic[2]).p
    }

    pub fn breech_pressure(&self) -> f64 {
        self.field.sample(0.0, 0.0, self.breech_z + 0.002).p
    }

    pub fn muzzle_speed(&self) -> f64 {
        let mut m: f64 = 0.0;
        let r = 0.006;
        for a in 0..8 {
            let th = a as f64 * std::f64::consts::TAU / 8.0;
            let w = self.field.sample(r * th.cos(), r * th.sin(), self.muzzle_z);
            m = m.max(w.speed());
        }
        m.max(self.field.sample(0.0, 0.0, self.muzzle_z).speed())
    }

    /// Cutaway slice at y≈0, returning (nz, nx) pressure/etc via caller.
    pub fn slice_dims(&self) -> (usize, usize) {
        (self.field.nz, self.field.nx)
    }
}

fn apply3(field: &mut Field3D, u0: &[Cons], l: &[Cons], dt: f64, gamma: f64) {
    field.w.par_iter_mut().enumerate().for_each(|(i, w)| {
        if field.solid[i] || !field.active.get(i).copied().unwrap_or(true) {
            *w = Prim::ambient();
            return;
        }
        let u = Cons {
            rho: u0[i].rho + dt * l[i].rho,
            rhou: u0[i].rhou + dt * l[i].rhou,
            rhov: u0[i].rhov + dt * l[i].rhov,
            rhow: u0[i].rhow + dt * l[i].rhow,
            e: u0[i].e + dt * l[i].e,
        };
        *w = stabilize_si(u.to_prim(gamma), gamma);
    });
}

fn heun3(field: &mut Field3D, u0: &[Cons], l0: &[Cons], l1: &[Cons], dt: f64, gamma: f64) {
    field.w.par_iter_mut().enumerate().for_each(|(i, w)| {
        if field.solid[i] || !field.active.get(i).copied().unwrap_or(true) {
            *w = Prim::ambient();
            return;
        }
        let u = Cons {
            rho: 0.5 * (u0[i].rho + u0[i].rho + dt * l0[i].rho + dt * l1[i].rho),
            rhou: 0.5 * (u0[i].rhou + u0[i].rhou + dt * l0[i].rhou + dt * l1[i].rhou),
            rhov: 0.5 * (u0[i].rhov + u0[i].rhov + dt * l0[i].rhov + dt * l1[i].rhov),
            rhow: 0.5 * (u0[i].rhow + u0[i].rhow + dt * l0[i].rhow + dt * l1[i].rhow),
            e: 0.5 * (u0[i].e + u0[i].e + dt * l0[i].e + dt * l1[i].e),
        };
        *w = stabilize_si(u.to_prim(gamma), gamma);
    });
}

fn residual3(
    field: &Field3D,
    drive: &BlastDrive,
    t: f64,
    inlet_open: bool,
    gamma: f64,
) -> Vec<Cons> {
    let nx = field.nx;
    let ny = field.ny;
    let nz = field.nz;
    let dx = field.dx;
    let n = nx * ny * nz;
    let gx = nx + 4;
    let gy = ny + 4;
    let gz = nz + 4;
    let gidx = |i: usize, j: usize, k: usize| (k * gy + j) * gx + i;

    let mut g = vec![Prim::ambient(); gx * gy * gz];
    let mut gs = vec![false; gx * gy * gz];
    let mut gb = vec![false; gx * gy * gz];
    let mut ga = vec![true; gx * gy * gz];
    for k in 0..nz {
        for j in 0..ny {
            for i in 0..nx {
                let id = field.idx(i, j, k);
                g[gidx(i + 2, j + 2, k + 2)] = field.w[id];
                gs[gidx(i + 2, j + 2, k + 2)] = field.solid[id];
                gb[gidx(i + 2, j + 2, k + 2)] = field.bullet[id];
                ga[gidx(i + 2, j + 2, k + 2)] = field.active.get(id).copied().unwrap_or(true);
            }
        }
    }
    fill_ghosts3(
        &mut g,
        &gs,
        &gb,
        gx,
        gy,
        gz,
        drive,
        t,
        inlet_open,
        field.bullet_speed,
        dx,
        field.origin,
        gamma,
    );

    let mut sx = vec![Prim::default(); g.len()];
    let mut sy = vec![Prim::default(); g.len()];
    let mut sz = vec![Prim::default(); g.len()];
    // Slopes — serial is fine; residual fluxes dominate cost.
    for k in 1..gz - 1 {
        for j in 1..gy - 1 {
            for i in 1..gx - 1 {
                let c = g[gidx(i, j, k)];
                sx[gidx(i, j, k)] = slope(
                    g[gidx(i - 1, j, k)],
                    c,
                    g[gidx(i + 1, j, k)],
                    Limiter::VanLeer,
                );
                sy[gidx(i, j, k)] = slope(
                    g[gidx(i, j - 1, k)],
                    c,
                    g[gidx(i, j + 1, k)],
                    Limiter::VanLeer,
                );
                sz[gidx(i, j, k)] = slope(
                    g[gidx(i, j, k - 1)],
                    c,
                    g[gidx(i, j, k + 1)],
                    Limiter::VanLeer,
                );
            }
        }
    }

    let mut l = vec![Cons::default(); n];
    l.par_chunks_mut(nx).enumerate().for_each(|(jk, row)| {
        let j = jk % ny;
        let k = jk / ny;
        for i in 0..nx {
            let id = field.idx(i, j, k);
            if field.solid[id] || !field.active.get(id).copied().unwrap_or(true) {
                continue;
            }
            let ii = i + 2;
            let jj = j + 2;
            let kk = k + 2;
            let fx_l = face_flux(&g, &gs, &sx, gidx, ii, jj, kk, ii + 1, jj, kk, 0, gamma);
            let fx_r = face_flux(&g, &gs, &sx, gidx, ii + 1, jj, kk, ii, jj, kk, 0, gamma);
            // Wait, face flux helper below uses left/right cells directly.
            let _ = (fx_l, fx_r);
            let speed = field.bullet_speed;
            let fl = flux_between(
                &g,
                &gs,
                &gb,
                &ga,
                &sx,
                &sy,
                &sz,
                gidx,
                ii,
                jj,
                kk,
                ii - 1,
                jj,
                kk,
                0,
                speed,
                gamma,
            );
            let fr = flux_between(
                &g,
                &gs,
                &gb,
                &ga,
                &sx,
                &sy,
                &sz,
                gidx,
                ii,
                jj,
                kk,
                ii + 1,
                jj,
                kk,
                0,
                speed,
                gamma,
            );
            let fd = flux_between(
                &g,
                &gs,
                &gb,
                &ga,
                &sx,
                &sy,
                &sz,
                gidx,
                ii,
                jj,
                kk,
                ii,
                jj - 1,
                kk,
                1,
                speed,
                gamma,
            );
            let fu = flux_between(
                &g,
                &gs,
                &gb,
                &ga,
                &sx,
                &sy,
                &sz,
                gidx,
                ii,
                jj,
                kk,
                ii,
                jj + 1,
                kk,
                1,
                speed,
                gamma,
            );
            let fb = flux_between(
                &g,
                &gs,
                &gb,
                &ga,
                &sx,
                &sy,
                &sz,
                gidx,
                ii,
                jj,
                kk,
                ii,
                jj,
                kk - 1,
                2,
                speed,
                gamma,
            );
            let ft = flux_between(
                &g,
                &gs,
                &gb,
                &ga,
                &sx,
                &sy,
                &sz,
                gidx,
                ii,
                jj,
                kk,
                ii,
                jj,
                kk + 1,
                2,
                speed,
                gamma,
            );
            let inv = 1.0 / dx;
            row[i] = Cons {
                rho: -(fr.rho - fl.rho) * inv - (fu.rho - fd.rho) * inv - (ft.rho - fb.rho) * inv,
                rhou: -(fr.rhou - fl.rhou) * inv
                    - (fu.rhou - fd.rhou) * inv
                    - (ft.rhou - fb.rhou) * inv,
                rhov: -(fr.rhov - fl.rhov) * inv
                    - (fu.rhov - fd.rhov) * inv
                    - (ft.rhov - fb.rhov) * inv,
                rhow: -(fr.rhow - fl.rhow) * inv
                    - (fu.rhow - fd.rhow) * inv
                    - (ft.rhow - fb.rhow) * inv,
                e: -(fr.e - fl.e) * inv - (fu.e - fd.e) * inv - (ft.e - fb.e) * inv,
            };
        }
    });
    l
}

fn flux_between(
    g: &[Prim],
    gs: &[bool],
    gb: &[bool],
    ga: &[bool],
    sx: &[Prim],
    sy: &[Prim],
    sz: &[Prim],
    gidx: impl Fn(usize, usize, usize) -> usize,
    i: usize,
    j: usize,
    k: usize,
    ni: usize,
    nj: usize,
    nk: usize,
    dir: usize,
    bullet_speed: f64,
    gamma: f64,
) -> Cons {
    let id = gidx(i, j, k);
    let nd = gidx(ni, nj, nk);
    let slopes = match dir {
        0 => sx,
        1 => sy,
        _ => sz,
    };
    // Determine which cell is on the minus side of the face.
    let minus_is_self = match dir {
        0 => ni > i,
        1 => nj > j,
        _ => nk > k,
    };
    let (il, jl, kl, ir, jr, kr) = if minus_is_self {
        (i, j, k, ni, nj, nk)
    } else {
        (ni, nj, nk, i, j, k)
    };
    let idl = gidx(il, jl, kl);
    let idr = gidx(ir, jr, kr);
    let mut wl = add_half(g[idl], slopes[idl], 1.0);
    let mut wr = add_half(g[idr], slopes[idr], -1.0);
    let sl = gs[idl];
    let sr = gs[idr];
    let al = ga.get(idl).copied().unwrap_or(true);
    let ar = ga.get(idr).copied().unwrap_or(true);
    if sl && !sr {
        let vw = if dir == 2 && gb[idl] {
            bullet_speed
        } else {
            0.0
        };
        wl = reflect_moving_wall(wr, dir, vw);
    } else if sr && !sl {
        let vw = if dir == 2 && gb[idr] {
            bullet_speed
        } else {
            0.0
        };
        wr = reflect_moving_wall(wl, dir, vw);
    } else if sl && sr {
        return Cons::default();
    } else if !al && ar {
        // Inactive body exterior is a non-reflecting opening, not a wall.
        let un_out = match dir {
            0 => wr.u,
            1 => wr.v,
            _ => wr.w,
        };
        wl = farfield_ghost(wr, un_out, dir, gamma);
    } else if !ar && al {
        let un_out = match dir {
            0 => -wl.u,
            1 => -wl.v,
            _ => -wl.w,
        };
        wr = farfield_ghost(wl, un_out, dir, gamma);
    } else if !al && !ar {
        return Cons::default();
    }
    let _ = (id, nd);
    hllc_flux(wl, wr, gamma, dir)
}

fn face_flux(
    _g: &[Prim],
    _gs: &[bool],
    _s: &[Prim],
    _gidx: impl Fn(usize, usize, usize) -> usize,
    _a: usize,
    _b: usize,
    _c: usize,
    _d: usize,
    _e: usize,
    _f: usize,
    _dir: usize,
    _gamma: f64,
) -> Cons {
    Cons::default()
}

fn fill_ghosts3(
    g: &mut [Prim],
    gs: &[bool],
    gb: &[bool],
    gx: usize,
    gy: usize,
    gz: usize,
    drive: &BlastDrive,
    t: f64,
    inlet_open: bool,
    bullet_speed: f64,
    dx: f64,
    origin: [f64; 3],
    gamma: f64,
) {
    let gidx = |i: usize, j: usize, k: usize| (k * gy + j) * gx + i;
    let p_in = drive.pressure_at(t);
    let t_in = drive.temperature_at(t);
    let inlet = Prim {
        rho: p_in / (crate::gas::R_AIR * t_in),
        u: 0.0,
        v: 0.0,
        w: if inlet_open {
            drive.jet_speed_mps * (-t / drive.tau_s.max(1e-6)).exp()
        } else {
            0.0
        },
        p: p_in,
    };
    // Copy / reflect / outflow on all six sides, two layers.
    for layer in 0..2 {
        for k in 0..gz {
            for j in 0..gy {
                // X faces
                let inner_l = 2;
                let inner_r = gx - 3;
                let mut left = g[gidx(inner_l, j, k)];
                let mut right = g[gidx(inner_r, j, k)];
                if gs[gidx(inner_l, j, k)] {
                    left = reflect_wall(left, 0);
                } else {
                    left = farfield_ghost(left, -left.u, 0, gamma);
                }
                if gs[gidx(inner_r, j, k)] {
                    right = reflect_wall(right, 0);
                } else {
                    right = farfield_ghost(right, right.u, 0, gamma);
                }
                g[gidx(1 - layer.min(1), j, k)] = left;
                g[gidx(gx - 2 + layer.min(1), j, k)] = right;
            }
        }
        for k in 0..gz {
            for i in 0..gx {
                let inner_l = 2;
                let inner_r = gy - 3;
                let mut left = g[gidx(i, inner_l, k)];
                let mut right = g[gidx(i, inner_r, k)];
                if gs[gidx(i, inner_l, k)] {
                    left = reflect_wall(left, 1);
                } else {
                    left = farfield_ghost(left, -left.v, 1, gamma);
                }
                if gs[gidx(i, inner_r, k)] {
                    right = reflect_wall(right, 1);
                } else {
                    right = farfield_ghost(right, right.v, 1, gamma);
                }
                g[gidx(i, 1 - layer.min(1), k)] = left;
                g[gidx(i, gy - 2 + layer.min(1), k)] = right;
            }
        }
        for j in 0..gy {
            for i in 0..gx {
                // Z inlet / outlet. Blast pulse only inside the barrel bore.
                let ii = i as isize - 2;
                let jj = j as isize - 2;
                let x = origin[0] + (ii as f64 + 0.5) * dx;
                let y = origin[1] + (jj as f64 + 0.5) * dx;
                let r = (x * x + y * y).sqrt();
                let inlet_g = if gs[gidx(i, j, 2)] {
                    let vw = if gb[gidx(i, j, 2)] { bullet_speed } else { 0.0 };
                    reflect_moving_wall(g[gidx(i, j, 2)], 2, vw)
                } else if r <= drive.bore_radius() + 0.75 * dx {
                    inlet
                } else {
                    let inner = g[gidx(i, j, 2)];
                    farfield_ghost(inner, -inner.w, 2, gamma)
                };
                g[gidx(i, j, 1 - layer.min(1))] = inlet_g;
                let out = if gs[gidx(i, j, gz - 3)] {
                    let vw = if gb[gidx(i, j, gz - 3)] {
                        bullet_speed
                    } else {
                        0.0
                    };
                    reflect_moving_wall(g[gidx(i, j, gz - 3)], 2, vw)
                } else {
                    farfield_ghost(g[gidx(i, j, gz - 3)], g[gidx(i, j, gz - 3)].w, 2, gamma)
                };
                g[gidx(i, j, gz - 2 + layer.min(1))] = out;
            }
        }
    }
}

fn baffle_drag3(field: &mut Field3D, breech_z: f64, muzzle_z: f64, gamma: f64, dt: f64) {
    for k in 0..field.nz {
        let z = field.origin[2] + (k as f64 + 0.5) * field.dx;
        if z < breech_z - 0.001 || z > muzzle_z + 0.008 {
            continue;
        }
        for j in 0..field.ny {
            let y = field.origin[1] + (j as f64 + 0.5) * field.dx;
            for i in 0..field.nx {
                let id = field.idx(i, j, k);
                if field.solid[id]
                    || !field.active.get(id).copied().unwrap_or(true)
                    || field.w[id].p < 500.0
                {
                    continue;
                }
                let x = field.origin[0] + (i as f64 + 0.5) * field.dx;
                let r = (x * x + y * y).sqrt();
                if r > 0.0165 {
                    continue;
                }
                let exit_boost = if z > muzzle_z - 0.028 { 2.35 } else { 1.0 };
                let damp = (-exit_boost * 3200.0 * dt).exp();
                let w = &mut field.w[id];
                let ke0 = 0.5 * w.rho * (w.u * w.u + w.v * w.v + w.w * w.w);
                w.u *= damp;
                w.v *= damp;
                w.w *= damp;
                let ke1 = 0.5 * w.rho * (w.u * w.u + w.v * w.v + w.w * w.w);
                w.p += (gamma - 1.0) * (ke0 - ke1);
            }
        }
    }
}

fn damp_exterior3(field: &mut Field3D, muzzle_z: f64, gamma: f64) {
    let nx = field.nx;
    let ny = field.ny;
    let nz = field.nz;
    if nx < 3 || ny < 3 || nz < 3 {
        return;
    }
    let src = field.w.clone();
    for k in 1..nz - 1 {
        let z = field.origin[2] + (k as f64 + 0.5) * field.dx;
        for j in 1..ny - 1 {
            let y = field.origin[1] + (j as f64 + 0.5) * field.dx;
            for i in 1..nx - 1 {
                let id = field.idx(i, j, k);
                if field.solid[id] || !field.active.get(id).copied().unwrap_or(true) {
                    continue;
                }
                let x = field.origin[0] + (i as f64 + 0.5) * field.dx;
                let r = (x * x + y * y).sqrt();
                if !(z >= muzzle_z - 0.001 || r >= 0.0175) {
                    continue;
                }
                let w = src[id];
                if w.p < 500.0 || w.mach(gamma) > 0.50 {
                    continue;
                }
                let neigh = [
                    field.idx(i - 1, j, k),
                    field.idx(i + 1, j, k),
                    field.idx(i, j - 1, k),
                    field.idx(i, j + 1, k),
                    field.idx(i, j, k - 1),
                    field.idx(i, j, k + 1),
                ];
                let mut acc_p = 0.0;
                let mut acc_rho = 0.0;
                let mut n = 0.0;
                for jd in neigh {
                    if field.solid[jd] {
                        continue;
                    }
                    acc_p += src[jd].p;
                    acc_rho += src[jd].rho;
                    n += 1.0;
                }
                if n < 2.0 {
                    continue;
                }
                let a = 0.020;
                let mut out = w;
                out.p = w.p + a * (acc_p / n - w.p);
                out.rho = w.rho + a * (acc_rho / n - w.rho);
                field.w[id] = stabilize_si(out, gamma);
            }
        }
    }
}

fn apply_sponge3(field: &mut Field3D, dt: f64) {
    let x0 = field.origin[0];
    let y0 = field.origin[1];
    let z1 = field.origin[2] + field.nz as f64 * field.dx;
    let x1 = x0 + field.nx as f64 * field.dx;
    let y1 = y0 + field.ny as f64 * field.dx;
    let thick = 0.008;
    let tau = 2.0e-5;
    for k in 0..field.nz {
        let z = field.origin[2] + (k as f64 + 0.5) * field.dx;
        for j in 0..field.ny {
            let y = y0 + (j as f64 + 0.5) * field.dx;
            for i in 0..field.nx {
                let id = field.idx(i, j, k);
                if field.solid[id]
                    || !field.active.get(id).copied().unwrap_or(true)
                    || field.w[id].p < 500.0
                {
                    continue;
                }
                let x = x0 + (i as f64 + 0.5) * field.dx;
                let edge = (x - x0).min(x1 - x).min(y - y0).min(y1 - y).min(z1 - z);
                if edge >= thick {
                    continue;
                }
                let s = (1.0 - edge / thick).clamp(0.0, 1.0);
                let a = 1.0 - (-(s * s) * dt / tau).exp();
                let w = &mut field.w[id];
                w.rho += a * (RHO_AMB - w.rho);
                w.u *= 1.0 - a;
                w.v *= 1.0 - a;
                w.w *= 1.0 - a;
                w.p += a * (P_AMB - w.p);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::Grid3;

    #[test]
    fn sod_like_3d_channel_stays_physical() {
        let nx = 8;
        let ny = 8;
        let nz = 64;
        let n = nx * ny * nz;
        let mut solid = vec![false; n];
        // Wall the transverse boundaries.
        for k in 0..nz {
            for j in 0..ny {
                for i in 0..nx {
                    if i == 0 || j == 0 || i == nx - 1 || j == ny - 1 {
                        solid[(k * ny + j) * nx + i] = true;
                    }
                }
            }
        }
        let grid = Grid3 {
            nx,
            ny,
            nz,
            dx: 1.0 / nz as f32,
            origin: [-0.05, -0.05, 0.0],
            solid,
        };
        let mut drive = BlastDrive::from_preset(crate::ammo::AmmoPreset::Lr22Standard, 16.0);
        drive.gamma = 1.4;
        let mut solver = Euler3D::new(&grid, drive, 0.8, 0.0, [0.0, 0.0, 0.9]);
        // Initialise a Sod discontinuity along Z.
        for k in 0..nz {
            let left = k < nz / 2;
            for j in 1..ny - 1 {
                for i in 1..nx - 1 {
                    let id = solver.field.idx(i, j, k);
                    solver.field.w[id] = if left {
                        Prim {
                            rho: 1.0,
                            u: 0.0,
                            v: 0.0,
                            w: 0.0,
                            p: 1.0,
                        }
                    } else {
                        Prim {
                            rho: 0.125,
                            u: 0.0,
                            v: 0.0,
                            w: 0.0,
                            p: 0.1,
                        }
                    };
                }
            }
        }
        for _ in 0..25 {
            let dt = solver.cfl_dt();
            solver.step(dt).expect("3d sod");
        }
        assert!(!solver.field.any_bad());
        let mid_l = solver.field.w[solver.field.idx(4, 4, 8)].rho;
        let mid_r = solver.field.w[solver.field.idx(4, 4, 56)].rho;
        assert!(mid_l > mid_r, "left {mid_l} right {mid_r}");
    }
}
