//! Ammunition / caliber presets and barrel-length blowdown scaling.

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
}

impl BlastDrive {
    pub fn from_preset(preset: AmmoPreset, barrel_in: f64) -> Self {
        let barrel_in = barrel_in.clamp(3.0, 20.0);
        let (p_bar, t, tau_ms, bore_mm, l_ref, gamma) = match preset {
            AmmoPreset::Lr22Quiet => (28.0, 1450.0, 0.38, 5.70, 16.0, 1.28),
            AmmoPreset::Lr22Standard => (48.0, 1850.0, 0.30, 5.70, 16.0, 1.27),
            AmmoPreset::Lr22HighVel => (58.0, 2050.0, 0.26, 5.70, 16.0, 1.26),
            AmmoPreset::Mm9Sub147 => (95.0, 2200.0, 0.42, 9.02, 4.5, 1.26),
            AmmoPreset::Mm9Super115 => (145.0, 2550.0, 0.34, 9.02, 4.5, 1.25),
            AmmoPreset::Blk300Sub => (85.0, 2150.0, 0.48, 7.82, 9.0, 1.26),
            AmmoPreset::Nato556 => (360.0, 2850.0, 0.22, 5.70, 16.0, 1.25),
            AmmoPreset::Custom => (48.0, 1850.0, 0.30, 5.70, 16.0, 1.27),
        };
        // Shorter barrel: higher uncorking pressure, shorter/steeper blowdown.
        let scale_p = (l_ref / barrel_in).powf(0.72);
        let scale_tau = (barrel_in / l_ref).powf(0.45);
        Self {
            preset,
            peak_pressure_pa: P_AMB + (p_bar * 1.0e5 - P_AMB) * scale_p,
            gas_temp_k: T_AMB + (t - T_AMB) * scale_p.sqrt().min(1.25),
            tau_s: (tau_ms * 1.0e-3) * scale_tau,
            bore_diameter_m: bore_mm * 1.0e-3,
            gamma,
            barrel_in,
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
        let travel = path_m / 380.0;
        (6.5 * self.tau_s + travel).clamp(0.0012, 0.006)
    }
}
