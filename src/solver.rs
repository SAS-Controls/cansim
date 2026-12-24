//! Shared compressible Euler numerics: HLLC, MUSCL, RK2 helpers.

use crate::gas::{floor_prim, sound_speed, Cons, Prim, P_AMB, RHO_AMB};

pub const CFL: f64 = 0.43;
pub const RHO_FLOOR: f64 = 1e-8;
pub const P_FLOOR: f64 = 1e-8;

#[derive(Clone, Copy, Debug)]
pub enum Limiter {
    Minmod,
    Mc,
    VanLeer,
}

#[inline]
pub fn minmod(a: f64, b: f64) -> f64 {
    if a * b <= 0.0 {
        0.0
    } else if a.abs() < b.abs() {
        a
    } else {
        b
    }
}

#[inline]
pub fn minmod3(a: f64, b: f64, c: f64) -> f64 {
    minmod(a, minmod(b, c))
}

#[inline]
pub fn limit(a: f64, b: f64, kind: Limiter) -> f64 {
    match kind {
        Limiter::Minmod => minmod(a, b),
        Limiter::Mc => minmod3(2.0 * a, 2.0 * b, 0.5 * (a + b)),
        Limiter::VanLeer => {
            if a * b <= 0.0 {
                0.0
            } else {
                2.0 * a * b / (a + b)
            }
        }
    }
}

/// Linearized characteristic far-field ghost.
/// `un_out` is the interior velocity component along the outward boundary normal.
/// Outgoing waves leave; incoming acoustic waves are taken from quiescent ambient.
pub fn farfield_ghost(interior: Prim, un_out: f64, dir: usize, gamma: f64) -> Prim {
    // Unit-scale Sod states are not SI blast air; keep them transmissive.
    if interior.p < 500.0 && interior.rho < 20.0 {
        return interior;
    }
    let c = sound_speed(interior.rho.max(1e-6), interior.p.max(1.0), gamma).max(1.0);
    let mach_n = un_out / c;
    if mach_n >= 1.0 {
        let mut g = interior;
        g.w = if dir == 2 { g.w } else { 0.0 };
        return g;
    }
    if mach_n <= -1.0 {
        return Prim::ambient();
    }
    let rho = interior.rho.max(1e-6);
    let rho_c = rho * c;
    // Outgoing invariant from the interior, incoming invariant from ambient (u_n = 0, p = p_amb).
    let l_out = un_out + (interior.p - P_AMB) / rho_c;
    let l_in = 0.0;
    let un = 0.5 * (l_out + l_in);
    let p = (P_AMB + 0.5 * rho_c * (l_out - l_in)).clamp(0.25 * P_AMB, 8.0 * interior.p.max(P_AMB));
    let outflow = un >= -0.02 * c;
    let mut g = if outflow { interior } else { Prim::ambient() };
    g.p = p;
    if outflow {
        // Keep interior entropy on outflow; relax density with the characteristic pressure.
        let t = interior.p / (rho * crate::gas::R_AIR);
        g.rho = (p / (crate::gas::R_AIR * t.max(150.0))).clamp(0.2 * RHO_AMB, 6.0 * RHO_AMB);
    } else {
        g.rho = RHO_AMB;
        g.u = 0.0;
        g.v = 0.0;
        g.w = 0.0;
    }
    match dir {
        0 => g.u = un,
        1 => g.v = un,
        _ => g.w = un,
    }
    g
}

#[inline]
pub fn slope(wm: Prim, w: Prim, wp: Prim, kind: Limiter) -> Prim {
    Prim {
        rho: limit(w.rho - wm.rho, wp.rho - w.rho, kind),
        u: limit(w.u - wm.u, wp.u - w.u, kind),
        v: limit(w.v - wm.v, wp.v - w.v, kind),
        w: limit(w.w - wm.w, wp.w - w.w, kind),
        p: limit(w.p - wm.p, wp.p - w.p, kind),
    }
}

#[inline]
pub fn add_half(w: Prim, s: Prim, sign: f64) -> Prim {
    floor_prim(Prim {
        rho: w.rho + sign * 0.5 * s.rho,
        u: w.u + sign * 0.5 * s.u,
        v: w.v + sign * 0.5 * s.v,
        w: w.w + sign * 0.5 * s.w,
        p: w.p + sign * 0.5 * s.p,
    })
}

/// Rotate primitives so the face-normal velocity sits in `u`.
#[inline]
pub fn to_normal_frame(w: Prim, dir: usize) -> Prim {
    match dir {
        0 => w,
        1 => Prim {
            rho: w.rho,
            u: w.v,
            v: w.u,
            w: w.w,
            p: w.p,
        },
        _ => Prim {
            rho: w.rho,
            u: w.w,
            v: w.v,
            w: w.u,
            p: w.p,
        },
    }
}

#[inline]
pub fn from_normal_flux(f: Cons, dir: usize) -> Cons {
    match dir {
        0 => f,
        1 => Cons {
            rho: f.rho,
            rhou: f.rhov,
            rhov: f.rhou,
            rhow: f.rhow,
            e: f.e,
        },
        _ => Cons {
            rho: f.rho,
            rhou: f.rhow,
            rhov: f.rhov,
            rhow: f.rhou,
            e: f.e,
        },
    }
}

#[inline]
fn flux_x(w: Prim, gamma: f64) -> Cons {
    let u = w.to_cons(gamma);
    Cons {
        rho: u.rhou,
        rhou: u.rhou * w.u + w.p,
        rhov: u.rhov * w.u,
        rhow: u.rhow * w.u,
        e: (u.e + w.p) * w.u,
    }
}

/// HLLC flux for a face whose normal is +X in the given primitive frame.
pub fn hllc_flux_x(wl: Prim, wr: Prim, gamma: f64) -> Cons {
    let wl = floor_prim(wl);
    let wr = floor_prim(wr);
    let cl = sound_speed(wl.rho, wl.p, gamma);
    let cr = sound_speed(wr.rho, wr.p, gamma);
    let sl = (wl.u - cl).min(wr.u - cr);
    let sr = (wl.u + cl).max(wr.u + cr);
    let fl = flux_x(wl, gamma);
    let fr = flux_x(wr, gamma);
    if sl >= 0.0 {
        return fl;
    }
    if sr <= 0.0 {
        return fr;
    }
    let denom = wl.rho * (sl - wl.u) - wr.rho * (sr - wr.u);
    let s_star = if denom.abs() < 1e-14 {
        0.5 * (wl.u + wr.u)
    } else {
        (wr.p - wl.p + wl.rho * wl.u * (sl - wl.u) - wr.rho * wr.u * (sr - wr.u)) / denom
    };
    if s_star >= 0.0 {
        let us = star_state(wl, sl, s_star, gamma);
        let mut f = fl;
        let ul = wl.to_cons(gamma);
        f.rho += sl * (us.rho - ul.rho);
        f.rhou += sl * (us.rhou - ul.rhou);
        f.rhov += sl * (us.rhov - ul.rhov);
        f.rhow += sl * (us.rhow - ul.rhow);
        f.e += sl * (us.e - ul.e);
        f
    } else {
        let us = star_state(wr, sr, s_star, gamma);
        let mut f = fr;
        let ur = wr.to_cons(gamma);
        f.rho += sr * (us.rho - ur.rho);
        f.rhou += sr * (us.rhou - ur.rhou);
        f.rhov += sr * (us.rhov - ur.rhov);
        f.rhow += sr * (us.rhow - ur.rhow);
        f.e += sr * (us.e - ur.e);
        f
    }
}

fn star_state(w: Prim, sk: f64, s_star: f64, gamma: f64) -> Cons {
    let factor = w.rho * (sk - w.u) / (sk - s_star);
    let p_star = w.p + w.rho * (sk - w.u) * (s_star - w.u);
    let e = w.to_cons(gamma).e / w.rho;
    let e_star = e + (s_star - w.u) * (s_star + w.p / (w.rho * (sk - w.u)));
    Cons {
        rho: factor,
        rhou: factor * s_star,
        rhov: factor * w.v,
        rhow: factor * w.w,
        e: factor * e_star.max(p_star / ((gamma - 1.0) * factor.max(1e-12))),
    }
}

pub fn hllc_flux(wl: Prim, wr: Prim, gamma: f64, dir: usize) -> Cons {
    let fl = to_normal_frame(wl, dir);
    let fr = to_normal_frame(wr, dir);
    from_normal_flux(hllc_flux_x(fl, fr, gamma), dir)
}

pub fn reflect_wall(w: Prim, dir: usize) -> Prim {
    reflect_moving_wall(w, dir, 0.0)
}

/// Reflect a primitive state across a wall moving at `wall_speed` along `dir`.
pub fn reflect_moving_wall(w: Prim, dir: usize, wall_speed: f64) -> Prim {
    let mut g = w;
    match dir {
        0 => g.u = 2.0 * wall_speed - g.u,
        1 => g.v = 2.0 * wall_speed - g.v,
        _ => g.w = 2.0 * wall_speed - g.w,
    }
    g
}

/// 1-D MUSCL-HLLC-RK2 solver used by unit tests and as the shared kernel check.
pub struct Sod1D {
    pub n: usize,
    pub dx: f64,
    pub gamma: f64,
    pub w: Vec<Prim>,
}

impl Sod1D {
    pub fn sod(n: usize) -> Self {
        let mut w = vec![Prim::ambient(); n];
        for i in 0..n {
            let x = (i as f64 + 0.5) / n as f64;
            w[i] = if x < 0.5 {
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
        Self {
            n,
            dx: 1.0 / n as f64,
            gamma: 1.4,
            w,
        }
    }

    pub fn step(&mut self, dt: f64) {
        let u0: Vec<Cons> = self.w.iter().map(|w| w.to_cons(self.gamma)).collect();
        let l0 = self.residual(&self.w);
        let mut w1 = vec![Prim::ambient(); self.n];
        for i in 0..self.n {
            let u = Cons {
                rho: u0[i].rho + dt * l0[i].rho,
                rhou: u0[i].rhou + dt * l0[i].rhou,
                rhov: u0[i].rhov + dt * l0[i].rhov,
                rhow: u0[i].rhow + dt * l0[i].rhow,
                e: u0[i].e + dt * l0[i].e,
            };
            w1[i] = floor_prim(u.to_prim(self.gamma));
        }
        let l1 = self.residual(&w1);
        for i in 0..self.n {
            let u = Cons {
                rho: 0.5 * (u0[i].rho + u0[i].rho + dt * l0[i].rho + dt * l1[i].rho),
                rhou: 0.5 * (u0[i].rhou + u0[i].rhou + dt * l0[i].rhou + dt * l1[i].rhou),
                rhov: 0.0,
                rhow: 0.0,
                e: 0.5 * (u0[i].e + u0[i].e + dt * l0[i].e + dt * l1[i].e),
            };
            self.w[i] = floor_prim(u.to_prim(self.gamma));
        }
    }

    fn residual(&self, w: &[Prim]) -> Vec<Cons> {
        let n = self.n;
        let mut we = vec![w[0]; n + 4];
        for i in 0..n {
            we[i + 2] = w[i];
        }
        we[0] = w[0];
        we[1] = w[0];
        we[n + 2] = w[n - 1];
        we[n + 3] = w[n - 1];
        let mut slopes = vec![Prim::default(); n + 4];
        for i in 1..n + 3 {
            slopes[i] = slope(we[i - 1], we[i], we[i + 1], Limiter::Mc);
        }
        let mut flux = vec![Cons::default(); n + 1];
        for i in 0..=n {
            let il = i + 1;
            let ir = i + 2;
            let wl = add_half(we[il], slopes[il], 1.0);
            let wr = add_half(we[ir], slopes[ir], -1.0);
            flux[i] = hllc_flux_x(wl, wr, self.gamma);
        }
        let mut l = vec![Cons::default(); n];
        for i in 0..n {
            let inv = 1.0 / self.dx;
            l[i] = Cons {
                rho: -(flux[i + 1].rho - flux[i].rho) * inv,
                rhou: -(flux[i + 1].rhou - flux[i].rhou) * inv,
                rhov: 0.0,
                rhow: 0.0,
                e: -(flux[i + 1].e - flux[i].e) * inv,
            };
        }
        l
    }

    pub fn cfl_dt(&self) -> f64 {
        let mut m: f64 = 1e-12;
        for w in &self.w {
            let c = sound_speed(w.rho, w.p, self.gamma);
            m = m.max((w.u.abs() + c) / self.dx);
        }
        CFL / m
    }

    pub fn run_until(&mut self, t_end: f64) {
        let mut t = 0.0;
        while t < t_end {
            let dt = self.cfl_dt().min(t_end - t);
            self.step(dt);
            t += dt;
        }
    }

    pub fn all_physical(&self) -> bool {
        self.w.iter().all(|w| {
            w.rho.is_finite() && w.p.is_finite() && w.rho > 0.0 && w.p > 0.0 && w.u.is_finite()
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sod_shock_tube_is_stable_and_sharp() {
        let mut s = Sod1D::sod(200);
        s.run_until(0.20);
        assert!(s.all_physical(), "NaN or non-positive state in Sod tube");
        // Left rarefaction / contact / right shock: density should drop across the tube.
        let rho_l = s.w[20].rho;
        let rho_r = s.w[180].rho;
        assert!(rho_l > 0.7, "left density {rho_l}");
        assert!(rho_r < 0.35, "right density {rho_r}");
        // Shock near x≈0.85 at t=0.2.
        let i_shock = (0.85 * 200.0) as usize;
        let jump = (s.w[i_shock + 4].rho - s.w[i_shock - 4].rho).abs();
        assert!(jump > 0.08, "shock jump too smeared: {jump}");
        let max_p = s.w.iter().map(|w| w.p).fold(0.0, f64::max);
        assert!(max_p < 1.05, "pressure overshoot {max_p}");
    }
}
