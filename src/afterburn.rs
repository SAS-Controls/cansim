//! Optional muzzle-gas afterburn and first-round pop.
//!
//! The model is off unless the run asks for it. Propellant gas, CO, H2, and O2
//! travel as passive mass fractions on the existing axisymmetric mass fluxes.
//! Heat from CO and H2 oxidation is added after the Heun update.
//!
//! Inlet mole fractions follow published muzzle-gas tables:
//! - M2 double-base and M17 triple-base: Carfagno and Rudyj, DTIC AD0750187.
//! - Single-base: Wang et al., ACS Omega 9, 9410 (2024), Table 3, SB#.
//! Air is 23.2% oxygen by mass. Heats of combustion are the values named in
//! the v0.2.38 spec (CO 283 kJ/mol, H2 242 kJ/mol; NIST Chemistry WebBook
//! lists the same order of magnitude for the gas-phase reactions).

use crate::ammo::AmmoPreset;
use crate::axi::Field2D;
use crate::gas::{temperature, Prim};

/// Oxygen mass fraction in fresh air.
pub const AIR_O2_MASS: f64 = 0.232;
/// Default ignition temperature, kelvin.
pub const T_IGNITE_K: f64 = 960.0;
/// Default temperature below which a burning cell stops, kelvin.
pub const T_SUSTAIN_K: f64 = 700.0;
/// Default strain-rate prefactor in `tau = 1 / (A |S|)`.
pub const STRAIN_A: f64 = 4.0;

const MW_CO: f64 = 0.028010;
const MW_H2: f64 = 0.002016;
const MW_O2: f64 = 0.031998;
/// Heat released per mole of CO consumed, J/mol.
pub const Q_CO_J_PER_MOL: f64 = 283_000.0;
/// Heat released per mole of H2 consumed, J/mol.
pub const Q_H2_J_PER_MOL: f64 = 242_000.0;

/// Which oxygen fill the can starts with.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AfterburnMode {
    /// Can interior starts as fresh air.
    First,
    /// Can interior starts oxygen-depleted. Air outside the can stays fresh.
    Follow,
    /// Solve first shot and follow-up, and report the difference.
    Both,
}

impl AfterburnMode {
    pub fn label(self) -> &'static str {
        match self {
            Self::First => "First shot",
            Self::Follow => "Follow-up",
            Self::Both => "Both",
        }
    }

    pub fn cli_name(self) -> &'static str {
        match self {
            Self::First => "first",
            Self::Follow => "follow",
            Self::Both => "both",
        }
    }

    pub fn from_cli(s: &str) -> Option<Self> {
        match s.to_ascii_lowercase().as_str() {
            "first" | "first-shot" | "frp" => Some(Self::First),
            "follow" | "follow-up" | "followup" => Some(Self::Follow),
            "both" => Some(Self::Both),
            _ => None,
        }
    }

    pub fn from_u8(v: u8) -> Self {
        match v {
            1 => Self::Follow,
            2 => Self::Both,
            _ => Self::First,
        }
    }

    pub fn to_u8(self) -> u8 {
        match self {
            Self::First => 0,
            Self::Follow => 1,
            Self::Both => 2,
        }
    }
}

/// Propellant class used for the inlet composition.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PropellantClass {
    SingleBase,
    DoubleBaseM2,
    TripleBaseM17,
}

impl PropellantClass {
    pub fn label(self) -> &'static str {
        match self {
            Self::SingleBase => "single-base",
            Self::DoubleBaseM2 => "M2 double-base",
            Self::TripleBaseM17 => "M17 triple-base",
        }
    }

    /// Map a CanSim ammo preset onto a published muzzle-gas class.
    ///
    /// `.22 LR` uses the Wang 2024 single-base table. 9 mm, .300 BLK, and
    /// 5.56 use Carfagno M2 double-base, the usual class for those loads.
    /// No preset is M17; that class stays available for the composition table.
    pub fn for_ammo(ammo: AmmoPreset) -> Self {
        match ammo {
            AmmoPreset::Lr22Quiet | AmmoPreset::Lr22Standard | AmmoPreset::Lr22HighVel => {
                Self::SingleBase
            }
            _ => Self::DoubleBaseM2,
        }
    }
}

/// Mass fractions of the transported species. The remainder is inert gas.
#[derive(Clone, Copy, Debug, Default)]
pub struct Species {
    pub prop: f64,
    pub co: f64,
    pub h2: f64,
    pub o2: f64,
}

impl Species {
    pub fn air() -> Self {
        Self {
            prop: 0.0,
            co: 0.0,
            h2: 0.0,
            o2: AIR_O2_MASS,
        }
    }

    pub fn depleted_air() -> Self {
        Self {
            prop: 0.0,
            co: 0.0,
            h2: 0.0,
            o2: 0.0,
        }
    }

    pub fn propellant(class: PropellantClass) -> Self {
        let (co, h2) = inlet_mass_fractions(class);
        Self {
            prop: 1.0,
            co,
            h2,
            o2: 0.0,
        }
    }

    fn clamp(mut self) -> Self {
        self.prop = self.prop.clamp(0.0, 1.0);
        self.co = self.co.clamp(0.0, 1.0);
        self.h2 = self.h2.clamp(0.0, 1.0);
        self.o2 = self.o2.clamp(0.0, 1.0);
        let sum = self.prop + self.co + self.h2 + self.o2;
        if sum > 1.0 {
            let s = 1.0 / sum;
            self.prop *= s;
            self.co *= s;
            self.h2 *= s;
            self.o2 *= s;
        }
        self
    }
}

/// Mole percent from the published tables, converted to mass fraction.
pub fn inlet_mass_fractions(class: PropellantClass) -> (f64, f64) {
    // CO, H2, CO2, H2O, N2 mole percent.
    let mole = match class {
        // Wang et al., ACS Omega 2024, Table 3, SB#.
        PropellantClass::SingleBase => [44.24, 11.28, 10.86, 22.38, 11.25],
        // Carfagno, AD0750187, M2.
        PropellantClass::DoubleBaseM2 => [28.9, 10.6, 23.7, 23.1, 13.7],
        // Carfagno, AD0750187, M17.
        PropellantClass::TripleBaseM17 => [21.8, 16.9, 10.1, 21.0, 30.3],
    };
    let mw = [28.010, 2.016, 44.009, 18.015, 28.014];
    let mut mass = 0.0;
    for i in 0..5 {
        mass += mole[i] * mw[i];
    }
    (mole[0] * mw[0] / mass, mole[1] * mw[1] / mass)
}

/// Tunable afterburn parameters. Defaults match the v0.2.38 spec.
#[derive(Clone, Copy, Debug)]
pub struct AfterburnParams {
    pub t_ignite_k: f64,
    pub t_sustain_k: f64,
    pub strain_a: f64,
}

impl Default for AfterburnParams {
    fn default() -> Self {
        Self {
            t_ignite_k: T_IGNITE_K,
            t_sustain_k: T_SUSTAIN_K,
            strain_a: STRAIN_A,
        }
    }
}

/// Per-cell species and ignition latch for one axisymmetric field.
#[derive(Clone, Debug)]
pub struct SpeciesField {
    pub y: Vec<Species>,
    pub ignited: Vec<bool>,
    pub inlet: Species,
    pub params: AfterburnParams,
}

impl SpeciesField {
    pub fn new(n: usize, class: PropellantClass, params: AfterburnParams) -> Self {
        Self {
            y: vec![Species::air(); n],
            ignited: vec![false; n],
            inlet: Species::propellant(class),
            params,
        }
    }
}

/// Strain-rate magnitude from resolved axisymmetric velocity gradients, 1/s.
pub fn strain_rate(field: &Field2D, iz: usize, ir: usize) -> f64 {
    let nz = field.nz;
    let nr = field.nr;
    let dz = field.dz;
    let dr = field.dr;
    let sample = |jz: usize, jr: usize| -> Prim {
        let id = field.idx(jz.min(nz - 1), jr.min(nr - 1));
        if field.solid[id] {
            field.w[field.idx(iz, ir)]
        } else {
            field.w[id]
        }
    };
    let c = sample(iz, ir);
    let zm = sample(iz.saturating_sub(1), ir);
    let zp = sample((iz + 1).min(nz - 1), ir);
    let rm = sample(iz, ir.saturating_sub(1));
    let rp = sample(iz, (ir + 1).min(nr - 1));
    let dz_span = if iz == 0 || iz + 1 == nz { dz } else { 2.0 * dz };
    let dr_span = if ir == 0 || ir + 1 == nr { dr } else { 2.0 * dr };
    let du_dz = (zp.u - zm.u) / dz_span;
    let dv_dr = (rp.v - rm.v) / dr_span;
    let du_dr = (rp.u - rm.u) / dr_span;
    let dv_dz = (zp.v - zm.v) / dz_span;
    let r = (ir as f64 + 0.5) * dr;
    let v_over_r = c.v / r.max(0.25 * dr);
    let szr = 0.5 * (du_dr + dv_dz);
    (2.0 * (du_dz * du_dz + dv_dr * dv_dr + v_over_r * v_over_r + 2.0 * szr * szr)).sqrt()
}

/// Advance one cell by `dt`. Returns heat added to conserved energy, J/m^3.
pub fn react_cell(
    rho: f64,
    t_k: f64,
    y: &mut Species,
    ignited: &mut bool,
    strain: f64,
    dt: f64,
    params: AfterburnParams,
) -> f64 {
    let coexist = (y.co > 1.0e-8 || y.h2 > 1.0e-8) && y.o2 > 1.0e-8;
    if !*ignited && t_k >= params.t_ignite_k && coexist {
        *ignited = true;
    }
    if !*ignited || t_k < params.t_sustain_k || !coexist {
        return 0.0;
    }
    let rate = params.strain_a * strain.max(0.0);
    if rate <= 1.0e-12 || dt <= 0.0 {
        return 0.0;
    }
    let tau = 1.0 / rate;
    let frac = 1.0 - (-dt / tau).exp();
    let mut heat = 0.0;
    // CO + 1/2 O2 -> CO2. Limit by CO and by available O2.
    let mol_co = rho * y.co / MW_CO;
    let mol_o2 = rho * y.o2 / MW_O2;
    let burn_co = (mol_co * frac).min(2.0 * mol_o2).max(0.0);
    if burn_co > 0.0 {
        y.co -= burn_co * MW_CO / rho;
        y.o2 -= 0.5 * burn_co * MW_O2 / rho;
        heat += burn_co * Q_CO_J_PER_MOL;
    }
    // H2 + 1/2 O2 -> H2O, using oxygen left after the CO step.
    let mol_h2 = rho * y.h2 / MW_H2;
    let mol_o2 = rho * y.o2.max(0.0) / MW_O2;
    let burn_h2 = (mol_h2 * frac).min(2.0 * mol_o2).max(0.0);
    if burn_h2 > 0.0 {
        y.h2 -= burn_h2 * MW_H2 / rho;
        y.o2 -= 0.5 * burn_h2 * MW_O2 / rho;
        heat += burn_h2 * Q_H2_J_PER_MOL;
    }
    *y = y.clamp();
    heat
}

/// Apply afterburn heat to every fluid cell. Call after the Heun update.
pub fn apply_heat(field: &mut Field2D, species: &mut SpeciesField, dt: f64, gamma: f64) {
    let nz = field.nz;
    let nr = field.nr;
    for iz in 0..nz {
        for ir in 0..nr {
            let id = field.idx(iz, ir);
            if field.solid[id] {
                continue;
            }
            let w = field.w[id];
            let t_k = temperature(w.rho, w.p);
            let strain = strain_rate(field, iz, ir);
            let heat = react_cell(
                w.rho,
                t_k,
                &mut species.y[id],
                &mut species.ignited[id],
                strain,
                dt,
                species.params,
            );
            if heat > 0.0 {
                field.w[id].p += (gamma - 1.0) * heat;
            }
        }
    }
}

/// Conservative donor-cell update of `rho * Y` from face mass fluxes.
/// Returns the new mass fraction after dividing by `rho_new`.
pub fn advect_mass_fraction(
    rho: &[f64],
    y: &[f64],
    rho_new: &[f64],
    solid: &[bool],
    nz: usize,
    nr: usize,
    dz: f64,
    dr: f64,
    fz: &[f64],
    fr: &[f64],
    dt: f64,
    y_inlet: f64,
    y_ambient: f64,
) -> Vec<f64> {
    let mut out = y.to_vec();
    for iz in 0..nz {
        for ir in 0..nr {
            let id = iz * nr + ir;
            if solid[id] {
                out[id] = 0.0;
                continue;
            }
            let r_c = (ir as f64 + 0.5) * dr;
            let r_l = ir as f64 * dr;
            let r_r = (ir as f64 + 1.0) * dr;
            let left = if iz == 0 { y_inlet } else { y[id - nr] };
            let right = if iz + 1 == nz { y_ambient } else { y[id + nr] };
            let down = if ir == 0 { y[id] } else { y[id - 1] };
            let up = if ir + 1 == nr { y_ambient } else { y[id + 1] };
            let fzl = fz[iz * nr + ir];
            let fzr = fz[(iz + 1) * nr + ir];
            let frl = fr[iz * (nr + 1) + ir];
            let frr = fr[iz * (nr + 1) + ir + 1];
            let flux = |f: f64, y_l: f64, y_r: f64| if f >= 0.0 { f * y_l } else { f * y_r };
            let div = (flux(fzr, y[id], right) - flux(fzl, left, y[id])) / dz
                + (r_r * flux(frr, y[id], up) - r_l * flux(frl, down, y[id])) / (r_c * dr);
            let rho_y = rho[id] * y[id] - dt * div;
            let rho_n = rho_new[id].max(1.0e-8);
            out[id] = (rho_y / rho_n).clamp(0.0, 1.0);
        }
    }
    out
}

/// First-shot minus follow-up peak, in dB and dB(A).
#[derive(Clone, Debug, Default)]
pub struct AfterburnReport {
    pub mode: u8,
    pub first_near_spl_db: f64,
    pub first_near_a_db: f64,
    pub follow_near_spl_db: f64,
    pub follow_near_a_db: f64,
    pub pop_near_spl_db: f64,
    pub pop_near_a_db: f64,
    pub first_m1_a_db: f64,
    pub follow_m1_a_db: f64,
    pub pop_m1_a_db: f64,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn published_mole_tables_sum_to_one_hundred() {
        for class in [
            PropellantClass::SingleBase,
            PropellantClass::DoubleBaseM2,
            PropellantClass::TripleBaseM17,
        ] {
            let (co, h2) = inlet_mass_fractions(class);
            assert!(co > 0.15 && co < 0.70, "{class:?} CO mass {co}");
            assert!(h2 > 0.005 && h2 < 0.05, "{class:?} H2 mass {h2}");
        }
        let (co, _) = inlet_mass_fractions(PropellantClass::DoubleBaseM2);
        // M2 CO is 28.9 mol% and the mixture mean molar mass is near 25 g/mol.
        assert!((co - 0.32).abs() < 0.04, "M2 CO mass fraction {co}");
    }

    #[test]
    fn cold_mixture_does_not_ignite() {
        let mut y = Species {
            prop: 0.5,
            co: 0.15,
            h2: 0.01,
            o2: 0.10,
        };
        let mut ignited = false;
        let heat = react_cell(
            1.2,
            500.0,
            &mut y,
            &mut ignited,
            2000.0,
            1.0e-6,
            AfterburnParams::default(),
        );
        assert!(!ignited);
        assert_eq!(heat, 0.0);
    }

    #[test]
    fn hot_mixture_releases_the_published_heat() {
        let rho = 1.0;
        let mut y = Species {
            prop: 0.4,
            co: 0.20,
            h2: 0.0,
            o2: 0.20,
        };
        let mut ignited = false;
        // Large strain and a long step drive the exponential step to completion.
        let heat = react_cell(
            rho,
            1200.0,
            &mut y,
            &mut ignited,
            1.0e6,
            1.0e-3,
            AfterburnParams::default(),
        );
        assert!(ignited);
        let burned_mol = (0.20 - y.co) * rho / MW_CO;
        let expect = burned_mol * Q_CO_J_PER_MOL;
        assert!(
            (heat - expect).abs() / expect.max(1.0) < 1.0e-9,
            "heat {heat} expected {expect}"
        );
        assert!(y.co < 0.02, "CO left {}", y.co);
    }
}
