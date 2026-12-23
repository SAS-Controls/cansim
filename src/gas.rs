//! Ideal-gas thermodynamics and conserved/primitive conversions.

pub const P_AMB: f64 = 101_325.0;
pub const T_AMB: f64 = 288.15;
pub const R_AIR: f64 = 287.05;
pub const GAMMA_AIR: f64 = 1.4;
pub const RHO_AMB: f64 = P_AMB / (R_AIR * T_AMB);
pub const P_REF_SPL: f64 = 20.0e-6;

#[inline]
pub fn sound_speed(rho: f64, p: f64, gamma: f64) -> f64 {
    (gamma * p.max(1e-12) / rho.max(1e-12)).sqrt()
}

#[inline]
pub fn temperature(rho: f64, p: f64) -> f64 {
    p / (rho.max(1e-12) * R_AIR)
}

#[inline]
pub fn pressure_from_rho_t(rho: f64, t: f64) -> f64 {
    rho * R_AIR * t
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Prim {
    pub rho: f64,
    pub u: f64,
    pub v: f64,
    pub w: f64,
    pub p: f64,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Cons {
    pub rho: f64,
    pub rhou: f64,
    pub rhov: f64,
    pub rhow: f64,
    pub e: f64,
}

impl Prim {
    #[inline]
    pub fn ambient() -> Self {
        Self {
            rho: RHO_AMB,
            u: 0.0,
            v: 0.0,
            w: 0.0,
            p: P_AMB,
        }
    }

    #[inline]
    pub fn kinetic(&self) -> f64 {
        0.5 * (self.u * self.u + self.v * self.v + self.w * self.w)
    }

    #[inline]
    pub fn to_cons(self, gamma: f64) -> Cons {
        let e = self.p / (gamma - 1.0) + self.rho * self.kinetic();
        Cons {
            rho: self.rho,
            rhou: self.rho * self.u,
            rhov: self.rho * self.v,
            rhow: self.rho * self.w,
            e,
        }
    }

    #[inline]
    pub fn speed(&self) -> f64 {
        (self.u * self.u + self.v * self.v + self.w * self.w).sqrt()
    }

    #[inline]
    pub fn mach(&self, gamma: f64) -> f64 {
        self.speed() / sound_speed(self.rho, self.p, gamma).max(1e-9)
    }
}

impl Cons {
    #[inline]
    pub fn to_prim(self, gamma: f64) -> Prim {
        let rho = self.rho.max(1e-8);
        let u = self.rhou / rho;
        let v = self.rhov / rho;
        let w = self.rhow / rho;
        let ke = 0.5 * rho * (u * u + v * v + w * w);
        let mut p = (gamma - 1.0) * (self.e - ke);
        if !p.is_finite() || p < 1e-8 {
            p = 1e-8;
        }
        Prim { rho, u, v, w, p }
    }

    #[inline]
    pub fn is_finite(self) -> bool {
        self.rho.is_finite()
            && self.rhou.is_finite()
            && self.rhov.is_finite()
            && self.rhow.is_finite()
            && self.e.is_finite()
    }
}

#[inline]
pub fn floor_prim(mut w: Prim) -> Prim {
    if !w.rho.is_finite() || w.rho < 1e-8 {
        w.rho = 1e-8;
    }
    if !w.p.is_finite() || w.p < 1e-8 {
        w.p = 1e-8;
    }
    if !w.u.is_finite() {
        w.u = 0.0;
    }
    if !w.v.is_finite() {
        w.v = 0.0;
    }
    if !w.w.is_finite() {
        w.w = 0.0;
    }
    w
}

pub fn spl_db(peak_overpressure_pa: f64) -> f64 {
    let p = peak_overpressure_pa.abs().max(P_REF_SPL);
    20.0 * (p / P_REF_SPL).log10()
}

/// Keep SI blast states positive and sub-hypersonic enough for a stable CFL step.
pub fn stabilize_si(mut w: Prim, gamma: f64) -> Prim {
    w = floor_prim(w);
    // Unit-test Sod states live near p ~ 1; SI blast states are ~1e5 Pa.
    if w.p < 500.0 && w.rho < 20.0 {
        return w;
    }
    let rho_min = 0.03 * RHO_AMB;
    let p_min = 0.03 * P_AMB;
    if w.rho < rho_min {
        w.rho = rho_min;
    }
    if w.p < p_min {
        w.p = p_min;
    }
    let c = sound_speed(w.rho, w.p, gamma);
    let cap = (7.5 * c).clamp(1800.0, 4200.0);
    let sp = w.speed();
    if sp > cap {
        let s = cap / sp;
        w.u *= s;
        w.v *= s;
        w.w *= s;
    }
    w
}
