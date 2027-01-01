//! 2D axisymmetric compressible Euler solver with cylindrical source terms.

use crate::ammo::BlastDrive;
use crate::bullet::{blend_fluid, clamp_fluid, BulletSpec};
use crate::gas::{sound_speed, stabilize_si, Cons, Prim, P_AMB, RHO_AMB};
use crate::mesh::Mask2D;
use crate::solver::{
    add_half, farfield_ghost, hllc_flux, reflect_moving_wall, reflect_wall, slope, Limiter, CFL,
};
use rayon::prelude::*;

#[derive(Clone, Debug)]
pub struct Field2D {
    pub nz: usize,
    pub nr: usize,
    pub dz: f64,
    pub dr: f64,
    pub z0: f64,
    pub solid: Vec<bool>,
    pub static_solid: Vec<bool>,
    pub bullet: Vec<bool>,
    pub bullet_speed: f64,
    pub w: Vec<Prim>,
}

impl Field2D {
    #[inline]
    pub fn idx(&self, iz: usize, ir: usize) -> usize {
        iz * self.nr + ir
    }

    pub fn from_mask(mask: &Mask2D) -> Self {
        let n = mask.nz * mask.nr;
        Self {
            nz: mask.nz,
            nr: mask.nr,
            dz: mask.dz as f64,
            dr: mask.dr as f64,
            z0: mask.z0 as f64,
            solid: mask.solid.clone(),
            static_solid: mask.solid.clone(),
            bullet: vec![false; n],
            bullet_speed: 0.0,
            w: vec![Prim::ambient(); n],
        }
    }

    pub fn sample(&self, z: f64, r: f64) -> Prim {
        let iz =
            (((z - self.z0) / self.dz).floor() as isize).clamp(0, self.nz as isize - 1) as usize;
        let ir = ((r / self.dr).floor() as isize).clamp(0, self.nr as isize - 1) as usize;
        self.w[self.idx(iz, ir)]
    }

    pub fn any_bad(&self) -> bool {
        self.w.iter().zip(self.solid.iter()).any(|(w, s)| {
            !*s && (!w.rho.is_finite() || !w.p.is_finite() || w.rho <= 0.0 || w.p <= 0.0)
        })
    }
}

pub struct AxiSolver {
    pub field: Field2D,
    pub gamma: f64,
    pub drive: BlastDrive,
    pub t: f64,
    pub muzzle_z: f64,
    pub breech_z: f64,
    pub mic_z: f64,
    pub mic_r: f64,
    pub bullet: Option<BulletSpec>,
    pub bullet_nose_z: f64,
    pub t_uncork: f64,
    /// Present only when afterburn is on. The hydro path is unchanged when this is empty.
    pub species: Option<crate::afterburn::SpeciesField>,
    /// Jet validation can turn the baffle momentum sink off. Production runs leave this on.
    pub baffle_drag_enabled: bool,
}

impl AxiSolver {
    pub fn new(
        mask: &Mask2D,
        drive: BlastDrive,
        muzzle_z: f64,
        breech_z: f64,
        mic_z: f64,
        mic_r: f64,
    ) -> Self {
        Self {
            gamma: drive.gamma,
            field: Field2D::from_mask(mask),
            drive,
            t: 0.0,
            muzzle_z,
            breech_z,
            mic_z,
            mic_r,
            bullet: None,
            bullet_nose_z: breech_z,
            t_uncork: 0.0,
            species: None,
            baffle_drag_enabled: true,
        }
    }

    /// Start passive-scalar transport and afterburn. Does nothing to the hydro state.
    pub fn enable_afterburn(
        &mut self,
        class: crate::afterburn::PropellantClass,
        follow_up: bool,
        can_z0: f64,
        can_z1: f64,
        can_r: f64,
        params: crate::afterburn::AfterburnParams,
    ) {
        let n = self.field.nz * self.field.nr;
        let mut species = crate::afterburn::SpeciesField::new(n, class, params);
        if follow_up {
            for iz in 0..self.field.nz {
                let z = self.field.z0 + (iz as f64 + 0.5) * self.field.dz;
                if z < can_z0 || z > can_z1 {
                    continue;
                }
                for ir in 0..self.field.nr {
                    let r = (ir as f64 + 0.5) * self.field.dr;
                    let id = self.field.idx(iz, ir);
                    if r <= can_r && !self.field.static_solid[id] {
                        species.y[id] = crate::afterburn::Species::depleted_air();
                        species.in_can[id] = true;
                    }
                }
            }
        }
        species.follow_up = follow_up;
        self.species = Some(species);
        self.prime_species_inlet();
    }

    fn prime_species_inlet(&mut self) {
        let Some(species) = self.species.as_mut() else {
            return;
        };
        let bore = self.drive.bore_radius();
        let inlet = species.inlet;
        let f = &self.field;
        for iz in 0..f.nz {
            let z = f.z0 + (iz as f64 + 0.5) * f.dz;
            if z > self.breech_z + 0.001 {
                continue;
            }
            for ir in 0..f.nr {
                let r = (ir as f64 + 0.5) * f.dr;
                let id = f.idx(iz, ir);
                if !f.solid[id] && r <= bore + 0.55 * f.dr {
                    species.y[id] = inlet;
                }
            }
        }
    }

    /// Place the bullet with its nose at the stub-barrel muzzle and mark its cells solid.
    pub fn enable_bullet(&mut self, spec: BulletSpec) {
        self.bullet = Some(spec);
        self.bullet_nose_z = self.breech_z;
        self.t_uncork = spec.uncork_time();
        self.field.bullet_speed = spec.speed_mps;
        self.sync_bullet();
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

    fn sync_bullet(&mut self) {
        let Some(spec) = self.bullet else {
            return;
        };
        let f = &mut self.field;
        let n = f.nz * f.nr;
        let mut next = vec![false; n];
        let z_hi = f.z0 + f.nz as f64 * f.dz;
        let active = self.bullet_nose_z >= f.z0 - spec.length_m
            && self.bullet_nose_z - spec.length_m <= z_hi;
        if active {
            for iz in 0..f.nz {
                let z = f.z0 + (iz as f64 + 0.5) * f.dz;
                for ir in 0..f.nr {
                    let r = (ir as f64 + 0.5) * f.dr;
                    let id = iz * f.nr + ir;
                    if !f.static_solid[id] && spec.contains(z, r, self.bullet_nose_z) {
                        next[id] = true;
                    }
                }
            }
        }
        // Newly uncovered tail cells take the neighbouring fluid state.
        for iz in 0..f.nz {
            for ir in 0..f.nr {
                let id = iz * f.nr + ir;
                if f.bullet[id] && !next[id] && !f.static_solid[id] {
                    let mut samples = Vec::new();
                    let neigh = [
                        (iz as isize - 1, ir as isize),
                        (iz as isize + 1, ir as isize),
                        (iz as isize, ir as isize - 1),
                        (iz as isize, ir as isize + 1),
                    ];
                    for (jz, jr) in neigh {
                        if jz < 0 || jr < 0 || jz >= f.nz as isize || jr >= f.nr as isize {
                            continue;
                        }
                        let jd = jz as usize * f.nr + jr as usize;
                        if f.static_solid[jd] || next[jd] || f.bullet[jd] {
                            continue;
                        }
                        let w = f.w[jd];
                        samples.push((w.rho, w.p, w.u, w.v));
                    }
                    let (rho, p, u, v) = blend_fluid(&samples).unwrap_or((
                        crate::gas::RHO_AMB,
                        P_AMB,
                        spec.speed_mps * 0.15,
                        0.0,
                    ));
                    let (rho, p, u, v) = clamp_fluid(rho, p, u, v);
                    f.w[id] = Prim {
                        rho,
                        u,
                        v,
                        w: 0.0,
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
                    rho: crate::gas::RHO_AMB,
                    u: spec.speed_mps,
                    v: 0.0,
                    w: 0.0,
                    p: P_AMB,
                };
            }
        }
    }

    pub fn cfl_dt(&self) -> f64 {
        let f = &self.field;
        let gamma = self.gamma;
        let max_s =
            f.w.par_iter()
                .zip(f.solid.par_iter())
                .map(|(w, solid)| {
                    if *solid {
                        1e-9
                    } else {
                        let c = sound_speed(w.rho, w.p, gamma);
                        ((w.u.abs() + c) / f.dz)
                            .max((w.v.abs() + c) / f.dr)
                            .max(f.bullet_speed / f.dz)
                    }
                })
                .reduce(|| 1e-9, f64::max);
        CFL / max_s
    }

    /// Fill the stub-barrel bore with the uncorking jet so the first frames
    /// already contain a pressurized slug rather than ambient air.
    pub fn prime_inlet(&mut self) {
        let bore = self.drive.bore_radius();
        let p = self.drive.pressure_at(0.0);
        let t = self.drive.temperature_at(0.0);
        let rho = p / (crate::gas::R_AIR * t);
        let bullet_on = self.bullet.is_some();
        let base = self
            .bullet
            .map(|b| self.bullet_nose_z - b.length_m)
            .unwrap_or(self.breech_z);
        let u = if bullet_on {
            0.0
        } else {
            self.drive.jet_speed_mps
        };
        let f = &mut self.field;
        for iz in 0..f.nz {
            let z = f.z0 + (iz as f64 + 0.5) * f.dz;
            if z > self.breech_z + 0.001 {
                continue;
            }
            // With a bullet in the barrel, only the gas behind the base is pressurized.
            if bullet_on && z > base {
                continue;
            }
            for ir in 0..f.nr {
                let r = (ir as f64 + 0.5) * f.dr;
                let id = f.idx(iz, ir);
                if !f.solid[id] && r <= bore + 0.55 * f.dr {
                    f.w[id] = Prim {
                        rho,
                        u,
                        v: 0.0,
                        w: 0.0,
                        p,
                    };
                }
            }
        }
    }

    pub fn step(&mut self, dt: f64) -> Result<(), String> {
        if let Some(spec) = self.bullet {
            self.bullet_nose_z = spec.nose_after(self.bullet_nose_z, dt);
            self.sync_bullet();
        }
        let t_drive = self.drive_time();
        let inlet_open = self.bullet.is_none() || self.t >= self.t_uncork;
        let rho_before: Option<Vec<f64>> = self.species.as_ref().map(|_| {
            self.field.w.iter().map(|w| w.rho).collect()
        });
        let flux_field = self.species.as_ref().map(|_| self.field.clone());
        let u0 = prim_to_cons(&self.field.w, self.gamma);
        let l0 = residual(&self.field, &self.drive, t_drive, inlet_open, self.gamma);
        let mut f1 = self.field.clone();
        apply_update(&mut f1, &u0, &l0, dt, self.gamma);
        let t_drive1 = if self.bullet.is_some() {
            (self.t + dt - self.t_uncork).max(0.0)
        } else {
            self.t + dt
        };
        let inlet_open1 = self.bullet.is_none() || self.t + dt >= self.t_uncork;
        let l1 = residual(&f1, &self.drive, t_drive1, inlet_open1, self.gamma);
        heun_update(&mut self.field, &u0, &l0, &l1, dt, self.gamma);
        regularize_axis(&mut self.field);
        if let (Some(rho0), Some(flux_field)) = (rho_before, flux_field) {
            self.transport_species(dt, &flux_field, &rho0, t_drive, inlet_open);
            if let Some(species) = self.species.as_mut() {
                crate::afterburn::apply_heat(&mut self.field, species, dt, self.gamma);
            }
        }
        if self.baffle_drag_enabled {
            baffle_drag(
                &mut self.field,
                self.breech_z,
                self.muzzle_z,
                self.gamma,
                dt,
            );
        }
        damp_exterior_noise(&mut self.field, self.muzzle_z, self.gamma);
        apply_sponge(&mut self.field, dt);
        self.sync_bullet();
        self.t += dt;
        if self.field.any_bad() {
            return Err("axisymmetric solver produced a non-physical state".into());
        }
        Ok(())
    }

    fn transport_species(
        &mut self,
        dt: f64,
        flux_field: &Field2D,
        rho0: &[f64],
        t_drive: f64,
        inlet_open: bool,
    ) {
        let Some(species) = self.species.as_ref() else {
            return;
        };
        let (fz, fr) = mass_fluxes(flux_field, &self.drive, t_drive, inlet_open, self.gamma);
        let rho1: Vec<f64> = self.field.w.iter().map(|w| w.rho).collect();
        let inlet = species.inlet;
        let air = crate::afterburn::Species::air();
        let mut next = species.clone();
        let nz = self.field.nz;
        let nr = self.field.nr;
        let dz = self.field.dz;
        let dr = self.field.dr;
        let solid = self.field.solid.clone();
        let channels_in = [inlet.prop, inlet.co, inlet.h2, inlet.o2];
        let channels_air = [air.prop, air.co, air.h2, air.o2];
        let current = [
            species.y.iter().map(|s| s.prop).collect::<Vec<_>>(),
            species.y.iter().map(|s| s.co).collect::<Vec<_>>(),
            species.y.iter().map(|s| s.h2).collect::<Vec<_>>(),
            species.y.iter().map(|s| s.o2).collect::<Vec<_>>(),
        ];
        let mut updated = current.clone();
        for k in 0..4 {
            updated[k] = crate::afterburn::advect_mass_fraction(
                &rho0,
                &current[k],
                &rho1,
                &solid,
                nz,
                nr,
                dz,
                dr,
                &fz,
                &fr,
                dt,
                channels_in[k],
                channels_air[k],
            );
        }
        for id in 0..next.y.len() {
            next.y[id] = crate::afterburn::Species {
                prop: updated[0][id],
                co: updated[1][id],
                h2: updated[2][id],
                o2: if next.follow_up && next.in_can[id] {
                    0.0
                } else {
                    updated[3][id]
                },
            };
        }
        self.species = Some(next);
    }

    pub fn mic_pressure(&self) -> f64 {
        self.field.sample(self.mic_z, self.mic_r).p
    }

    pub fn breech_pressure(&self) -> f64 {
        self.field.sample(self.breech_z + 0.002, 0.0).p
    }

    pub fn muzzle_speed(&self) -> f64 {
        let mut m: f64 = 0.0;
        let f = &self.field;
        let iz =
            (((self.muzzle_z - f.z0) / f.dz).round() as isize).clamp(0, f.nz as isize - 1) as usize;
        for ir in 0..f.nr.min(8) {
            let id = f.idx(iz, ir);
            if !f.solid[id] {
                m = m.max(f.w[id].speed());
            }
        }
        m
    }
}

fn prim_to_cons(w: &[Prim], gamma: f64) -> Vec<Cons> {
    w.iter().map(|p| p.to_cons(gamma)).collect()
}

fn apply_update(field: &mut Field2D, u0: &[Cons], l: &[Cons], dt: f64, gamma: f64) {
    field.w.par_iter_mut().enumerate().for_each(|(i, w)| {
        if field.solid[i] {
            *w = Prim::ambient();
            return;
        }
        let u = Cons {
            rho: u0[i].rho + dt * l[i].rho,
            rhou: u0[i].rhou + dt * l[i].rhou,
            rhov: u0[i].rhov + dt * l[i].rhov,
            rhow: 0.0,
            e: u0[i].e + dt * l[i].e,
        };
        *w = stabilize_si(u.to_prim(gamma), gamma);
        w.w = 0.0;
    });
}

fn heun_update(field: &mut Field2D, u0: &[Cons], l0: &[Cons], l1: &[Cons], dt: f64, gamma: f64) {
    field.w.par_iter_mut().enumerate().for_each(|(i, w)| {
        if field.solid[i] {
            *w = Prim::ambient();
            return;
        }
        let u = Cons {
            rho: 0.5 * (u0[i].rho + (u0[i].rho + dt * l0[i].rho) + dt * l1[i].rho),
            rhou: 0.5 * (u0[i].rhou + (u0[i].rhou + dt * l0[i].rhou) + dt * l1[i].rhou),
            rhov: 0.5 * (u0[i].rhov + (u0[i].rhov + dt * l0[i].rhov) + dt * l1[i].rhov),
            rhow: 0.0,
            e: 0.5 * (u0[i].e + (u0[i].e + dt * l0[i].e) + dt * l1[i].e),
        };
        *w = stabilize_si(u.to_prim(gamma), gamma);
        w.w = 0.0;
    });
}

fn residual(
    field: &Field2D,
    drive: &BlastDrive,
    t: f64,
    inlet_open: bool,
    gamma: f64,
) -> Vec<Cons> {
    let nz = field.nz;
    let nr = field.nr;
    let dz = field.dz;
    let dr = field.dr;
    let n = nz * nr;

    // Ghosted primitive field: 2 layers.
    let gz = nz + 4;
    let gr = nr + 4;
    let mut g = vec![Prim::ambient(); gz * gr];
    let mut gs = vec![false; gz * gr];
    let mut gb = vec![false; gz * gr];
    let gidx = |iz: usize, ir: usize| iz * gr + ir;

    for iz in 0..nz {
        for ir in 0..nr {
            let id = field.idx(iz, ir);
            g[gidx(iz + 2, ir + 2)] = field.w[id];
            gs[gidx(iz + 2, ir + 2)] = field.solid[id];
            gb[gidx(iz + 2, ir + 2)] = field.bullet[id];
        }
    }

    fill_ghosts(
        &mut g,
        &gs,
        &gb,
        gz,
        gr,
        dr,
        drive,
        t,
        inlet_open,
        field.bullet_speed,
        gamma,
    );

    // MUSCL slopes on interior+ghost. Van Leer keeps shocks sharp without
    // the odd-even / checkerboard growth that a compressive limiter can
    // feed in low-Mach exterior air.
    let mut sz = vec![Prim::default(); gz * gr];
    let mut sr = vec![Prim::default(); gz * gr];
    sz.par_chunks_mut(gr)
        .zip(sr.par_chunks_mut(gr))
        .enumerate()
        .for_each(|(iz, (sz_row, sr_row))| {
            if iz == 0 || iz + 1 >= gz {
                return;
            }
            for ir in 1..gr - 1 {
                let c = g[gidx(iz, ir)];
                if gs[gidx(iz, ir)] {
                    continue;
                }
                let speed = field.bullet_speed;
                let wm_z = wall_sample(&g, &gs, &gb, gidx, iz - 1, ir, c, 0, speed);
                let wp_z = wall_sample(&g, &gs, &gb, gidx, iz + 1, ir, c, 0, speed);
                let wm_r = wall_sample(&g, &gs, &gb, gidx, iz, ir - 1, c, 1, 0.0);
                let wp_r = wall_sample(&g, &gs, &gb, gidx, iz, ir + 1, c, 1, 0.0);
                sz_row[ir] = slope(wm_z, c, wp_z, Limiter::VanLeer);
                sr_row[ir] = slope(wm_r, c, wp_r, Limiter::VanLeer);
            }
        });

    // Z-fluxes at faces iz+1/2, for ir interior.
    let mut fz = vec![Cons::default(); (nz + 1) * nr];
    fz.par_chunks_mut(nr).enumerate().for_each(|(iface, row)| {
        let iz_l = iface + 1; // ghosted left cell
        let iz_r = iface + 2;
        for ir in 0..nr {
            let jr = ir + 2;
            let solid_l = gs[gidx(iz_l, jr)];
            let solid_r = gs[gidx(iz_r, jr)];
            let mut wl = add_half(g[gidx(iz_l, jr)], sz[gidx(iz_l, jr)], 1.0);
            let mut wr = add_half(g[gidx(iz_r, jr)], sz[gidx(iz_r, jr)], -1.0);
            if solid_l && !solid_r {
                let vw = if gb[gidx(iz_l, jr)] {
                    field.bullet_speed
                } else {
                    0.0
                };
                wl = reflect_moving_wall(wr, 0, vw);
            } else if solid_r && !solid_l {
                let vw = if gb[gidx(iz_r, jr)] {
                    field.bullet_speed
                } else {
                    0.0
                };
                wr = reflect_moving_wall(wl, 0, vw);
            } else if solid_l && solid_r {
                row[ir] = Cons::default();
                continue;
            }
            row[ir] = hllc_flux(wl, wr, gamma, 0);
        }
    });

    // R-fluxes at faces ir+1/2.
    let mut fr = vec![Cons::default(); nz * (nr + 1)];
    fr.par_chunks_mut(nr + 1).enumerate().for_each(|(iz, row)| {
        let jz = iz + 2;
        for iface in 0..=nr {
            let ir_l = iface + 1;
            let ir_r = iface + 2;
            if iface == 0 {
                // Axis: ur = 0, no mass flux through r=0.
                row[iface] = Cons::default();
                continue;
            }
            let solid_l = if iface == nr {
                false
            } else {
                gs[gidx(jz, ir_l)]
            };
            let solid_r = if iface == nr {
                false
            } else {
                gs[gidx(jz, ir_r.min(gr - 1))]
            };
            let mut wl = if iface == nr {
                g[gidx(jz, nr + 1)]
            } else {
                add_half(g[gidx(jz, ir_l)], sr[gidx(jz, ir_l)], 1.0)
            };
            let mut wr = if iface == nr {
                g[gidx(jz, nr + 2)]
            } else {
                add_half(g[gidx(jz, ir_r)], sr[gidx(jz, ir_r)], -1.0)
            };
            if iface < nr {
                if solid_l && !solid_r {
                    wl = reflect_wall(wr, 1);
                } else if solid_r && !solid_l {
                    wr = reflect_wall(wl, 1);
                } else if solid_l && solid_r {
                    row[iface] = Cons::default();
                    continue;
                }
            }
            row[iface] = hllc_flux(wl, wr, gamma, 1);
        }
    });

    let mut l = vec![Cons::default(); n];
    l.par_chunks_mut(nr).enumerate().for_each(|(iz, row)| {
        for ir in 0..nr {
            let id = iz * nr + ir;
            if field.solid[id] {
                continue;
            }
            let r_c = (ir as f64 + 0.5) * dr;
            let r_l = ir as f64 * dr;
            let r_r = (ir as f64 + 1.0) * dr;
            let fzl = fz[iz * nr + ir];
            let fzr = fz[(iz + 1) * nr + ir];
            let frl = fr[iz * (nr + 1) + ir];
            let frr = fr[iz * (nr + 1) + ir + 1];
            let inv_z = 1.0 / dz;
            let inv_rvol = 1.0 / (r_c * dr);
            let w = field.w[id];
            // Radial HLLC flux already carries +p, so the cylindrical
            // divergence contributes an extra -p/r. Axisymmetric Euler
            // wants -dp/dr only, therefore add the hoop pressure back.
            let hoop = w.p / r_c.max(0.25 * dr);
            row[ir] = Cons {
                rho: -(fzr.rho - fzl.rho) * inv_z - (r_r * frr.rho - r_l * frl.rho) * inv_rvol,
                rhou: -(fzr.rhou - fzl.rhou) * inv_z - (r_r * frr.rhou - r_l * frl.rhou) * inv_rvol,
                rhov: -(fzr.rhov - fzl.rhov) * inv_z - (r_r * frr.rhov - r_l * frl.rhov) * inv_rvol
                    + hoop,
                rhow: 0.0,
                e: -(fzr.e - fzl.e) * inv_z - (r_r * frr.e - r_l * frl.e) * inv_rvol,
            };
        }
    });
    l
}

/// Face mass fluxes from the same HLLC states as [`residual`].
fn mass_fluxes(
    field: &Field2D,
    drive: &BlastDrive,
    t: f64,
    inlet_open: bool,
    gamma: f64,
) -> (Vec<f64>, Vec<f64>) {
    let nz = field.nz;
    let nr = field.nr;
    let dr = field.dr;
    let gz = nz + 4;
    let gr = nr + 4;
    let mut g = vec![Prim::ambient(); gz * gr];
    let mut gs = vec![false; gz * gr];
    let mut gb = vec![false; gz * gr];
    let gidx = |iz: usize, ir: usize| iz * gr + ir;
    for iz in 0..nz {
        for ir in 0..nr {
            let id = field.idx(iz, ir);
            g[gidx(iz + 2, ir + 2)] = field.w[id];
            gs[gidx(iz + 2, ir + 2)] = field.solid[id];
            gb[gidx(iz + 2, ir + 2)] = field.bullet[id];
        }
    }
    fill_ghosts(
        &mut g,
        &gs,
        &gb,
        gz,
        gr,
        dr,
        drive,
        t,
        inlet_open,
        field.bullet_speed,
        gamma,
    );
    let mut sz = vec![Prim::default(); gz * gr];
    let mut sr = vec![Prim::default(); gz * gr];
    for iz in 1..gz - 1 {
        for ir in 1..gr - 1 {
            let c = g[gidx(iz, ir)];
            if gs[gidx(iz, ir)] {
                continue;
            }
            let speed = field.bullet_speed;
            let wm_z = wall_sample(&g, &gs, &gb, gidx, iz - 1, ir, c, 0, speed);
            let wp_z = wall_sample(&g, &gs, &gb, gidx, iz + 1, ir, c, 0, speed);
            let wm_r = wall_sample(&g, &gs, &gb, gidx, iz, ir - 1, c, 1, 0.0);
            let wp_r = wall_sample(&g, &gs, &gb, gidx, iz, ir + 1, c, 1, 0.0);
            sz[gidx(iz, ir)] = slope(wm_z, c, wp_z, Limiter::VanLeer);
            sr[gidx(iz, ir)] = slope(wm_r, c, wp_r, Limiter::VanLeer);
        }
    }
    let mut fz = vec![0.0; (nz + 1) * nr];
    for iface in 0..=nz {
        let iz_l = iface + 1;
        let iz_r = iface + 2;
        for ir in 0..nr {
            let jr = ir + 2;
            let solid_l = gs[gidx(iz_l, jr)];
            let solid_r = gs[gidx(iz_r, jr)];
            let mut wl = add_half(g[gidx(iz_l, jr)], sz[gidx(iz_l, jr)], 1.0);
            let mut wr = add_half(g[gidx(iz_r, jr)], sz[gidx(iz_r, jr)], -1.0);
            if solid_l && !solid_r {
                let vw = if gb[gidx(iz_l, jr)] {
                    field.bullet_speed
                } else {
                    0.0
                };
                wl = reflect_moving_wall(wr, 0, vw);
            } else if solid_r && !solid_l {
                let vw = if gb[gidx(iz_r, jr)] {
                    field.bullet_speed
                } else {
                    0.0
                };
                wr = reflect_moving_wall(wl, 0, vw);
            } else if solid_l && solid_r {
                continue;
            }
            fz[iface * nr + ir] = hllc_flux(wl, wr, gamma, 0).rho;
        }
    }
    let mut fr = vec![0.0; nz * (nr + 1)];
    for iz in 0..nz {
        let jz = iz + 2;
        for iface in 0..=nr {
            if iface == 0 {
                continue;
            }
            let ir_l = iface + 1;
            let ir_r = iface + 2;
            let solid_l = if iface == nr {
                false
            } else {
                gs[gidx(jz, ir_l)]
            };
            let solid_r = if iface == nr {
                false
            } else {
                gs[gidx(jz, ir_r.min(gr - 1))]
            };
            let mut wl = if iface == nr {
                g[gidx(jz, nr + 1)]
            } else {
                add_half(g[gidx(jz, ir_l)], sr[gidx(jz, ir_l)], 1.0)
            };
            let mut wr = if iface == nr {
                g[gidx(jz, nr + 2)]
            } else {
                add_half(g[gidx(jz, ir_r)], sr[gidx(jz, ir_r)], -1.0)
            };
            if iface < nr {
                if solid_l && !solid_r {
                    wl = reflect_wall(wr, 1);
                } else if solid_r && !solid_l {
                    wr = reflect_wall(wl, 1);
                } else if solid_l && solid_r {
                    continue;
                }
            }
            fr[iz * (nr + 1) + iface] = hllc_flux(wl, wr, gamma, 1).rho;
        }
    }
    (fz, fr)
}

fn wall_sample(
    g: &[Prim],
    gs: &[bool],
    gb: &[bool],
    gidx: impl Fn(usize, usize) -> usize,
    iz: usize,
    ir: usize,
    fluid: Prim,
    dir: usize,
    bullet_speed: f64,
) -> Prim {
    if gs[gidx(iz, ir)] {
        let vw = if gb[gidx(iz, ir)] { bullet_speed } else { 0.0 };
        reflect_moving_wall(fluid, dir, vw)
    } else {
        g[gidx(iz, ir)]
    }
}

fn fill_ghosts(
    g: &mut [Prim],
    gs: &[bool],
    gb: &[bool],
    gz: usize,
    gr: usize,
    dr: f64,
    drive: &BlastDrive,
    t: f64,
    inlet_open: bool,
    bullet_speed: f64,
    gamma: f64,
) {
    let gidx = |iz: usize, ir: usize| iz * gr + ir;
    let p_in = drive.pressure_at(t);
    let t_in = drive.temperature_at(t);
    let rho_in = p_in / (crate::gas::R_AIR * t_in);
    let decay = if t < 0.0 {
        0.0
    } else {
        (-t / drive.tau_s.max(1e-6)).exp()
    };
    let inlet = Prim {
        rho: rho_in,
        u: if inlet_open {
            drive.jet_speed_mps * decay
        } else {
            0.0
        },
        v: 0.0,
        w: 0.0,
        p: p_in,
    };
    // Axis ghosts: mirror r, ur -> -ur. Second ghost continues the even/odd pattern
    // so the axis slope sees a smooth centreline rather than a hard copy.
    for iz in 0..gz {
        let mut a = g[gidx(iz, 2)];
        a.v = -a.v;
        g[gidx(iz, 1)] = a;
        let mut b = g[gidx(iz, 3)];
        b.v = -b.v;
        g[gidx(iz, 0)] = b;
    }
    // Outer radial: characteristic non-reflecting far field.
    for iz in 0..gz {
        let inner = g[gidx(iz, gr - 3)];
        let ghost = if gs[gidx(iz, gr - 3)] {
            reflect_wall(inner, 1)
        } else {
            farfield_ghost(inner, inner.v, 1, gamma)
        };
        g[gidx(iz, gr - 2)] = ghost;
        g[gidx(iz, gr - 1)] = ghost;
    }
    // Inlet (breech) ghosts: blast pulse only inside the barrel bore.
    let bore = drive.bore_radius();
    for ir in 0..gr {
        if gs[gidx(2, ir)] {
            let vw = if gb[gidx(2, ir)] { bullet_speed } else { 0.0 };
            g[gidx(1, ir)] = reflect_moving_wall(g[gidx(2, ir)], 0, vw);
            g[gidx(0, ir)] = g[gidx(1, ir)];
            continue;
        }
        let interior_ir = ir as isize - 2;
        let r = if interior_ir >= 0 {
            (interior_ir as f64 + 0.5) * dr
        } else {
            0.0
        };
        let ghost = if r <= bore + 0.55 * dr {
            inlet
        } else {
            // Outward normal is -z, so outward velocity is -u.
            let inner = g[gidx(2, ir)];
            farfield_ghost(inner, -inner.u, 0, gamma)
        };
        g[gidx(1, ir)] = ghost;
        g[gidx(0, ir)] = ghost;
    }
    // Outlet ghosts: characteristic outflow, not a hard ambient jump.
    for ir in 0..gr {
        let inner = g[gidx(gz - 3, ir)];
        let ghost = if gs[gidx(gz - 3, ir)] {
            let vw = if gb[gidx(gz - 3, ir)] {
                bullet_speed
            } else {
                0.0
            };
            reflect_moving_wall(inner, 0, vw)
        } else {
            farfield_ghost(inner, inner.u, 0, gamma)
        };
        g[gidx(gz - 2, ir)] = ghost;
        g[gidx(gz - 1, ir)] = ghost;
    }
}

fn baffle_drag(field: &mut Field2D, breech_z: f64, muzzle_z: f64, gamma: f64, dt: f64) {
    // Axisymmetric Euler has no turbulent baffle losses, so the bore core
    // otherwise accelerates well past a real suppressed muzzle jet.
    // A short-time momentum sink inside the can stands in for those losses.
    // A free jet with no solid walls is not a baffled can, so the sink stays off.
    if !field.static_solid.iter().any(|s| *s) {
        return;
    }
    let nz = field.nz;
    let nr = field.nr;
    for iz in 0..nz {
        let z = field.z0 + (iz as f64 + 0.5) * field.dz;
        if z < breech_z - 0.001 || z > muzzle_z + 0.008 {
            continue;
        }
        for ir in 0..nr {
            let id = field.idx(iz, ir);
            if field.solid[id] || field.w[id].p < 500.0 {
                continue;
            }
            let r = (ir as f64 + 0.5) * field.dr;
            if r > 0.0165 {
                continue;
            }
            let mut near_wall = false;
            for dir in 0..4 {
                let (jz, jr) = match dir {
                    0 => (iz.saturating_sub(1), ir),
                    1 => ((iz + 1).min(nz - 1), ir),
                    2 => (iz, ir.saturating_sub(1)),
                    _ => (iz, (ir + 1).min(nr - 1)),
                };
                if field.solid[field.idx(jz, jr)] {
                    near_wall = true;
                    break;
                }
            }
            // Core still sees chamber recirculation losses, just weaker than the wall shear.
            // Last stretch and the muzzle exit see the strongest unresolved losses.
            let exit_boost = if z > muzzle_z - 0.028 { 2.35 } else { 1.0 };
            let rate = exit_boost * if near_wall { 4550.0 } else { 3200.0 };
            let damp = (-rate * dt).exp();
            let w = &mut field.w[id];
            let ke0 = 0.5 * w.rho * (w.u * w.u + w.v * w.v);
            w.u *= damp;
            w.v *= damp;
            let ke1 = 0.5 * w.rho * (w.u * w.u + w.v * w.v);
            // Put the dissipated kinetic energy back into internal energy.
            w.p += (gamma - 1.0) * (ke0 - ke1);
        }
    }
}

fn regularize_axis(field: &mut Field2D) {
    if field.nr < 2 {
        return;
    }
    for iz in 0..field.nz {
        let id0 = field.idx(iz, 0);
        let id1 = field.idx(iz, 1);
        if field.solid[id0] || field.solid[id1] {
            continue;
        }
        // Cell centres sit at 0.5 dr and 1.5 dr. Radial velocity must vanish at r = 0.
        field.w[id0].v = field.w[id1].v * (0.5 / 1.5);
    }
}

fn damp_exterior_noise(field: &mut Field2D, muzzle_z: f64, gamma: f64) {
    let nz = field.nz;
    let nr = field.nr;
    if nz < 3 || nr < 3 {
        return;
    }
    let src = field.w.clone();
    let can_r = 0.0175;
    for iz in 1..nz - 1 {
        let z = field.z0 + (iz as f64 + 0.5) * field.dz;
        for ir in 1..nr - 1 {
            let id = field.idx(iz, ir);
            if field.solid[id] {
                continue;
            }
            let r = (ir as f64 + 0.5) * field.dr;
            let exterior = z >= muzzle_z - 0.001 || r >= can_r;
            if !exterior {
                continue;
            }
            let w = src[id];
            if w.p < 500.0 || w.mach(gamma) > 0.50 {
                continue;
            }
            let mut acc_p = 0.0;
            let mut acc_rho = 0.0;
            let mut acc_u = 0.0;
            let mut acc_v = 0.0;
            let mut n = 0.0;
            for (jz, jr) in [(iz - 1, ir), (iz + 1, ir), (iz, ir - 1), (iz, ir + 1)] {
                let jd = field.idx(jz, jr);
                if field.solid[jd] {
                    continue;
                }
                acc_p += src[jd].p;
                acc_rho += src[jd].rho;
                acc_u += src[jd].u;
                acc_v += src[jd].v;
                n += 1.0;
            }
            if n < 2.0 {
                continue;
            }
            // Mild Laplacian viscosity, only in low-Mach exterior air, so the
            // blast front stays sharp while checkerboard noise dies out.
            let a = 0.020;
            let mut out = w;
            out.p = w.p + a * (acc_p / n - w.p);
            out.rho = w.rho + a * (acc_rho / n - w.rho);
            out.u = w.u + a * (acc_u / n - w.u);
            out.v = w.v + a * (acc_v / n - w.v);
            field.w[id] = crate::gas::stabilize_si(out, gamma);
        }
    }
}

fn apply_sponge(field: &mut Field2D, dt: f64) {
    let r_max = field.nr as f64 * field.dr;
    let z_max = field.z0 + field.nz as f64 * field.dz;
    let thick_r = 0.010;
    let thick_z = 0.014;
    let tau = 2.0e-5;
    for iz in 0..field.nz {
        let z = field.z0 + (iz as f64 + 0.5) * field.dz;
        for ir in 0..field.nr {
            let id = field.idx(iz, ir);
            if field.solid[id] || field.w[id].p < 500.0 {
                continue;
            }
            let r = (ir as f64 + 0.5) * field.dr;
            let mut sigma: f64 = 0.0;
            let dr_edge = r_max - r;
            if dr_edge < thick_r {
                let s = (1.0 - dr_edge / thick_r).clamp(0.0, 1.0);
                sigma = sigma.max(s * s);
            }
            let dz_edge = z_max - z;
            if dz_edge < thick_z {
                let s = (1.0 - dz_edge / thick_z).clamp(0.0, 1.0);
                sigma = sigma.max(s * s);
            }
            if sigma <= 0.0 {
                continue;
            }
            let a = 1.0 - (-sigma * dt / tau).exp();
            let w = &mut field.w[id];
            w.rho += a * (RHO_AMB - w.rho);
            w.u += a * (0.0 - w.u);
            w.v += a * (0.0 - w.v);
            w.p += a * (P_AMB - w.p);
        }
    }
}

/// Closed-box axisymmetric blast used by the conservation unit test.
pub fn axi_blast_conservation() -> Result<(f64, f64), String> {
    let nz = 48;
    let nr = 24;
    let dz = 0.002;
    let dr = 0.002;
    let mut mask = Mask2D {
        nz,
        nr,
        dz: dz as f32,
        dr: dr as f32,
        z0: 0.0,
        solid: vec![false; nz * nr],
    };
    // Solid outer wall and end caps, open? closed reflecting box.
    for iz in 0..nz {
        mask.solid[iz * nr + (nr - 1)] = true;
    }
    for ir in 0..nr {
        mask.solid[ir] = true;
        mask.solid[(nz - 1) * nr + ir] = true;
    }
    let drive = BlastDrive::from_preset(crate::ammo::AmmoPreset::Lr22Standard, 16.0);
    let mut solver = AxiSolver::new(&mask, drive, 0.05, 0.0, 0.04, 0.01);
    // High-pressure kernel on axis.
    for iz in 0..nz {
        for ir in 0..nr {
            let z = (iz as f64 + 0.5) * dz;
            let r = (ir as f64 + 0.5) * dr;
            if (z - 0.048).hypot(r) < 0.008 {
                let id = solver.field.idx(iz, ir);
                solver.field.w[id].p = 8.0 * P_AMB;
                solver.field.w[id].rho = 8.0 * RHO_AMB;
            }
        }
    }
    let mass0 = axi_mass(&solver.field);
    for _ in 0..80 {
        let dt = solver.cfl_dt();
        solver.step(dt)?;
    }
    let mass1 = axi_mass(&solver.field);
    Ok((mass0, mass1))
}

fn axi_mass(field: &Field2D) -> f64 {
    let mut m = 0.0;
    for iz in 0..field.nz {
        for ir in 0..field.nr {
            let id = field.idx(iz, ir);
            if field.solid[id] {
                continue;
            }
            let r = (ir as f64 + 0.5) * field.dr;
            m += field.w[id].rho * r * field.dr * field.dz;
        }
    }
    m
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn axisymmetric_blast_conserves_mass_and_stays_physical() {
        let (m0, m1) = axi_blast_conservation().expect("solver");
        let rel = ((m1 - m0) / m0).abs();
        assert!(rel < 0.04, "mass drift {rel} (m0={m0}, m1={m1})");
    }

    fn tube_baffle_mask() -> Mask2D {
        let nz = 36;
        let nr = 10;
        let mut solid = vec![false; nz * nr];
        for iz in 0..nz {
            solid[iz * nr + (nr - 1)] = true;
        }
        // Baffle leaves only the bore open.
        for ir in 4..nr {
            solid[16 * nr + ir] = true;
        }
        Mask2D {
            nz,
            nr,
            dz: 0.0005,
            dr: 0.0005,
            z0: 0.0,
            solid,
        }
    }

    fn bore_speed(field: &Field2D, iz: usize) -> f64 {
        let mut s: f64 = 0.0;
        let mut n = 0.0;
        for ir in 0..4 {
            let id = field.idx(iz, ir);
            if !field.solid[id] {
                s += field.w[id].u.abs();
                n += 1.0;
            }
        }
        if n > 0.0 {
            s / n
        } else {
            0.0
        }
    }

    fn chamber_radial(field: &Field2D, iz: usize) -> f64 {
        let mut s: f64 = 0.0;
        for ir in 4..8 {
            let id = field.idx(iz, ir);
            if !field.solid[id] {
                s = s.max(field.w[id].v.abs());
            }
        }
        s
    }

    #[test]
    fn bullet_plugs_the_bore_and_turns_flow_sideways() {
        let mask = tube_baffle_mask();
        let drive = BlastDrive::from_preset(crate::ammo::AmmoPreset::Lr22Standard, 16.0);
        let spec = crate::bullet::BulletSpec {
            diameter_m: 0.0036,
            length_m: 0.006,
            speed_mps: 0.0,
        };

        let mut open = AxiSolver::new(&mask, drive.clone(), 0.016, 0.002, 0.014, 0.003);
        let mut plugged = AxiSolver::new(&mask, drive, 0.016, 0.002, 0.014, 0.003);
        for solver in [&mut open, &mut plugged] {
            for w in &mut solver.field.w {
                w.u = 90.0;
            }
        }
        plugged.enable_bullet(spec);
        // Hold the bullet in the baffle bore.
        plugged.bullet_nose_z = 0.0105;
        plugged.sync_bullet();

        for _ in 0..18 {
            let dt = open.cfl_dt().min(plugged.cfl_dt());
            open.step(dt).expect("open tube");
            plugged.step(dt).expect("plugged tube");
            // Keep the test bullet parked in the bore.
            plugged.bullet_nose_z = 0.0105;
            plugged.sync_bullet();
        }

        let open_u = bore_speed(&open.field, 20);
        let plug_u = bore_speed(&plugged.field, 20);
        let plug_v = chamber_radial(&plugged.field, 18);
        assert!(
            plug_u < open_u * 0.72,
            "bullet should cut axial bore flow, open {open_u:.2} plugged {plug_u:.2}"
        );
        assert!(
            plug_v > 1.0,
            "blocked bore should push gas sideways into the chamber, radial {plug_v:.2}"
        );
        assert!(!plugged.field.any_bad());
    }

    #[test]
    fn uncovered_tail_cells_stay_finite() {
        let mask = tube_baffle_mask();
        let drive = BlastDrive::from_preset(crate::ammo::AmmoPreset::Lr22Standard, 16.0);
        let mut solver = AxiSolver::new(&mask, drive, 0.016, 0.004, 0.014, 0.003);
        solver.enable_bullet(crate::bullet::BulletSpec {
            diameter_m: 0.0036,
            length_m: 0.005,
            speed_mps: 280.0,
        });
        solver.prime_inlet();
        for _ in 0..24 {
            let dt = solver.cfl_dt().min(2.0e-7);
            solver.step(dt).expect("bullet step");
        }
        for (w, solid) in solver.field.w.iter().zip(solver.field.solid.iter()) {
            if *solid {
                continue;
            }
            assert!(w.rho.is_finite() && w.p.is_finite() && w.u.is_finite() && w.v.is_finite());
            assert!(w.rho > 0.0 && w.p > 0.0);
        }
        let nose0 = 0.004;
        let advanced = solver.bullet_nose_z;
        assert!(
            advanced > nose0 + 0.0004,
            "bullet should have moved, nose {advanced}"
        );
    }
}
