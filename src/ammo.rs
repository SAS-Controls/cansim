//! Ammunition / caliber presets and barrel-length blowdown scaling.
//!
//! Peak pressures are muzzle / uncorking gas states from interior ballistics,
//! not chamber pressures.

use crate::gas::{P_AMB, T_AMB};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AmmoPreset {
    Lr22Quiet,
    Lr22Standard,
    Lr22HighVel,
    Mm9Sub147,
    Mm9Super115,
    Blk300Sub,
    Nato556,
    Custom,
}

impl AmmoPreset {
    pub const ALL: [AmmoPreset; 8] = [
        AmmoPreset::Lr22Quiet,
        AmmoPreset::Lr22Standard,
        AmmoPreset::Lr22HighVel,
        AmmoPreset::Mm9Sub147,
        AmmoPreset::Mm9Super115,
        AmmoPreset::Blk300Sub,
        AmmoPreset::Nato556,
        AmmoPreset::Custom,
    ];

    pub fn label(self) -> &'static str {
        match self {
            AmmoPreset::Lr22Quiet => ".22 LR Quiet (710 fps)",
            AmmoPreset::Lr22Standard => ".22 LR Standard Velocity (1070 fps)",
            AmmoPreset::Lr22HighVel => ".22 LR High Velocity (1250 fps)",
            AmmoPreset::Mm9Sub147 => "9mm 147gr Subsonic",
            AmmoPreset::Mm9Super115 => "9mm 115gr Supersonic",
            AmmoPreset::Blk300Sub => ".300 BLK Subsonic",
            AmmoPreset::Nato556 => "5.56 NATO",
            AmmoPreset::Custom => "Custom",
        }
    }

    pub fn from_cli(s: &str) -> Option<Self> {
        match s.to_ascii_lowercase().as_str() {
            "22lr-quiet" | "22lrq" => Some(Self::Lr22Quiet),
            "22lr-sv" | "22lr" | "22lr-standard" => Some(Self::Lr22Standard),
            "22lr-hv" => Some(Self::Lr22HighVel),
            "9mm-sub" | "9mm147" => Some(Self::Mm9Sub147),
            "9mm-super" | "9mm115" | "9mm" => Some(Self::Mm9Super115),
            "300blk" | "300blk-sub" => Some(Self::Blk300Sub),
            "556" | "556nato" => Some(Self::Nato556),
            "custom" => Some(Self::Custom),
            _ => None,
        }
    }
}

#[derive(Clone, Debug)]
pub struct BlastDrive {
    pub preset: AmmoPreset,
    pub peak_pressure_pa: f64,
    pub gas_temp_k: f64,
    pub tau_s: f64,
    pub bore_diameter_m: f64,
    pub gamma: f64,
    pub barrel_in: f64,
    pub jet_speed_mps: f64,
}

impl BlastDrive {
    pub fn from_preset(preset: AmmoPreset, barrel_in: f64) -> Self {
        let barrel_in = barrel_in.clamp(3.0, 20.0);
        // p_mpa, T_K, tau_ms, bore_mm, l_ref_in, gamma, jet_mps, length_exp
        let (p_mpa, t, tau_ms, bore_mm, l_ref, gamma, jet, length_exp) = match preset {
            // Quiet: ~5.6 MPa at 4", ~1.1 MPa at 16".
            AmmoPreset::Lr22Quiet => (5.60, 950.0, 1.55, 5.60, 4.0, 1.28, 330.0, 1.175),
            // SV: ~1.63 MPa at 16", ~5.2 MPa at 4".
            AmmoPreset::Lr22Standard => (1.63, 960.0, 1.25, 5.60, 16.0, 1.27, 340.0, 0.837),
            AmmoPreset::Lr22HighVel => (2.05, 1100.0, 1.10, 5.60, 16.0, 1.26, 400.0, 0.837),
            AmmoPreset::Mm9Sub147 => (20.0, 1250.0, 1.20, 9.00, 4.5, 1.26, 320.0, 0.55),
            AmmoPreset::Mm9Super115 => (23.0, 1350.0, 1.00, 9.00, 4.5, 1.25, 380.0, 0.55),
            AmmoPreset::Blk300Sub => (17.5, 1300.0, 1.35, 7.82, 8.0, 1.26, 310.0, 0.60),
            AmmoPreset::Nato556 => (52.0, 1450.0, 0.85, 5.70, 16.0, 1.25, 450.0, 0.50),
            AmmoPreset::Custom => (1.63, 1000.0, 1.25, 5.60, 16.0, 1.27, 360.0, 0.837),
        };
        // Shorter barrel: higher uncorking pressure, shorter/steeper blowdown.
        let scale_p = (l_ref / barrel_in).powf(length_exp);
        let scale_tau = (barrel_in / l_ref).powf(0.40);
        let p_ref = p_mpa * 1.0e6;
        Self {
            preset,
            peak_pressure_pa: P_AMB + (p_ref - P_AMB).max(0.0) * scale_p,
            gas_temp_k: T_AMB + (t - T_AMB) * scale_p.sqrt().clamp(0.85, 1.20),
            tau_s: (tau_ms * 1.0e-3) * scale_tau,
            bore_diameter_m: bore_mm * 1.0e-3,
            gamma,
            barrel_in,
            jet_speed_mps: jet * (l_ref / barrel_in).powf(0.18),
        }
    }

    pub fn bore_radius(&self) -> f64 {
        0.5 * self.bore_diameter_m
    }

    /// Stagnation pressure at the breech face, exponential / Friedlander-like decay.
    pub fn pressure_at(&self, t: f64) -> f64 {
        if t < 0.0 {
            return P_AMB;
        }
        let dp = (self.peak_pressure_pa - P_AMB).max(0.0);
        P_AMB + dp * (-t / self.tau_s.max(1e-6)).exp()
    }

    pub fn temperature_at(&self, t: f64) -> f64 {
        if t < 0.0 {
            return T_AMB;
        }
        let dt = (self.gas_temp_k - T_AMB).max(0.0);
        T_AMB + dt * (-t / (1.15 * self.tau_s.max(1e-6))).exp()
    }

    pub fn t_end(&self, path_m: f64) -> f64 {
        let travel = path_m / 450.0;
        (2.15 * self.tau_s + travel).clamp(0.0025, 0.0035)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn muzzle_states_match_interior_ballistics_targets() {
        let sv16 = BlastDrive::from_preset(AmmoPreset::Lr22Standard, 16.0);
        assert!((sv16.peak_pressure_pa - 1.63e6).abs() < 2.0e4);
        assert!(sv16.gas_temp_k > 900.0 && sv16.gas_temp_k < 1100.0);
        assert!(sv16.jet_speed_mps >= 330.0 && sv16.jet_speed_mps <= 400.0);

        let sv4 = BlastDrive::from_preset(AmmoPreset::Lr22Standard, 4.0);
        assert!(sv4.peak_pressure_pa > 4.5e6 && sv4.peak_pressure_pa < 6.0e6);

        let q4 = BlastDrive::from_preset(AmmoPreset::Lr22Quiet, 4.0);
        assert!((q4.peak_pressure_pa - 5.6e6).abs() < 5.0e4);
        let q16 = BlastDrive::from_preset(AmmoPreset::Lr22Quiet, 16.0);
        assert!(q16.peak_pressure_pa > 1.0e6 && q16.peak_pressure_pa < 1.25e6);

        let p9 = BlastDrive::from_preset(AmmoPreset::Mm9Super115, 4.5);
        assert!(p9.peak_pressure_pa > 18.0e6 && p9.peak_pressure_pa < 25.0e6);
        let blk = BlastDrive::from_preset(AmmoPreset::Blk300Sub, 8.0);
        assert!(blk.peak_pressure_pa > 15.0e6 && blk.peak_pressure_pa < 20.0e6);
        let nato = BlastDrive::from_preset(AmmoPreset::Nato556, 16.0);
        assert!(nato.peak_pressure_pa > 45.0e6 && nato.peak_pressure_pa < 60.0e6);
    }
}
