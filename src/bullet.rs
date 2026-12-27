//! Rigid bullet silhouette and kinematics for the immersed moving boundary.

use crate::ammo::{AmmoPreset, BlastDrive};

/// Bullet size and muzzle speed for one ballistics preset.
#[derive(Clone, Copy, Debug)]
pub struct BulletSpec {
    pub diameter_m: f64,
    pub length_m: f64,
    pub speed_mps: f64,
}

impl BulletSpec {
    pub fn radius_m(self) -> f64 {
        0.5 * self.diameter_m
    }

    pub fn nose_length_m(self) -> f64 {
        (1.55 * self.diameter_m).min(0.45 * self.length_m)
    }

    /// Local radius of the ogive nose and cylindrical body.
    /// `s` is distance aft of the nose tip, in metres.
    pub fn radius_at(self, s: f64) -> f64 {
        if s < 0.0 || s > self.length_m {
            return 0.0;
        }
        let nose = self.nose_length_m().max(1e-6);
        let radius = self.radius_m();
        if s >= nose {
            return radius;
        }
        let x = ((nose - s) / nose).clamp(0.0, 1.0);
        radius * (1.0 - x * x).sqrt()
    }

    pub fn contains(self, z: f64, r: f64, nose_z: f64) -> bool {
        let base = nose_z - self.length_m;
        if z < base || z > nose_z {
            return false;
        }
        r.abs() <= self.radius_at(nose_z - z) + 1e-9
    }

    pub fn nose_after(self, nose0: f64, t: f64) -> f64 {
        nose0 + self.speed_mps * t.max(0.0)
    }

    /// Axial span of the rigid bullet. `nose_z` is the tip; the base sits one
    /// length aft. Solvers, the GPU shader, recorded frames, and the copper
    /// overlay all use this same `[z_base, z_tip]` convention.
    pub fn z_span(self, nose_z: f64) -> (f64, f64) {
        (nose_z - self.length_m, nose_z)
    }

    /// Time for the bullet base to clear the barrel muzzle.
    pub fn uncork_time(self) -> f64 {
        self.length_m / self.speed_mps.max(1.0)
    }
}

pub fn spec_for(drive: &BlastDrive) -> BulletSpec {
    let (length_mm, v_fps, l_ref) = match drive.preset {
        AmmoPreset::Lr22Quiet => (12.0, 710.0, 4.0),
        AmmoPreset::Lr22Standard => (12.0, 1070.0, 16.0),
        AmmoPreset::Lr22HighVel => (12.0, 1250.0, 16.0),
        AmmoPreset::Mm9Sub147 => (15.0, 990.0, 4.5),
        AmmoPreset::Mm9Super115 => (15.0, 1180.0, 4.5),
        AmmoPreset::Blk300Sub => (28.0, 1010.0, 8.0),
        AmmoPreset::Nato556 => (20.0, 2900.0, 16.0),
        AmmoPreset::Custom => {
            let dia_mm = drive.bore_diameter_m * 1000.0;
            ((2.2 * dia_mm).max(12.0), 1100.0, 16.0)
        }
    };
    // Keep the bullet inside the bore so it plugs the baffle holes.
    let diameter_m = drive.bore_diameter_m * 0.98;
    let barrel = drive.barrel_in.clamp(3.0, 20.0);
    let speed = v_fps * 0.3048 * (barrel / l_ref).powf(0.12);
    BulletSpec {
        diameter_m,
        length_m: length_mm * 1.0e-3,
        speed_mps: speed.clamp(120.0, 1100.0),
    }
}

/// Fill a newly uncovered tail cell from neighbouring fluid.
pub fn blend_fluid(samples: &[(f64, f64, f64, f64)]) -> Option<(f64, f64, f64, f64)> {
    if samples.is_empty() {
        return None;
    }
    let n = samples.len() as f64;
    let mut rho = 0.0;
    let mut p = 0.0;
    let mut u = 0.0;
    let mut v = 0.0;
    for s in samples {
        rho += s.0;
        p += s.1;
        u += s.2;
        v += s.3;
    }
    Some((rho / n, p / n, u / n, v / n))
}

pub fn clamp_fluid(rho: f64, p: f64, u: f64, v: f64) -> (f64, f64, f64, f64) {
    let rho = if rho.is_finite() {
        rho.max(0.05)
    } else {
        1.225
    };
    let p = if p.is_finite() {
        p.max(1_000.0)
    } else {
        101_325.0
    };
    let u = if u.is_finite() {
        u.clamp(-900.0, 900.0)
    } else {
        0.0
    };
    let v = if v.is_finite() {
        v.clamp(-900.0, 900.0)
    } else {
        0.0
    };
    (rho, p, u, v)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ammo::BlastDrive;

    #[test]
    fn bullet_position_advances_at_muzzle_velocity() {
        let drive = BlastDrive::from_preset(AmmoPreset::Lr22Standard, 16.0);
        let spec = spec_for(&drive);
        let nose0 = 0.010;
        let t = 0.00040;
        let nose = spec.nose_after(nose0, t);
        let expected = nose0 + spec.speed_mps * t;
        assert!((nose - expected).abs() < 1e-12);
        assert!(spec.speed_mps > 300.0 && spec.speed_mps < 360.0);
        assert!((spec.length_m - 0.012).abs() < 1e-9);
        assert!(spec.contains(nose - 0.002, 0.0, nose));
        assert!(!spec.contains(nose + 0.001, 0.0, nose));
        assert!(!spec.contains(nose - 0.002, spec.radius_m() + 0.001, nose));
    }

    #[test]
    fn caliber_lengths_follow_the_presets() {
        let nine = spec_for(&BlastDrive::from_preset(AmmoPreset::Mm9Super115, 4.5));
        let blk = spec_for(&BlastDrive::from_preset(AmmoPreset::Blk300Sub, 8.0));
        let nato = spec_for(&BlastDrive::from_preset(AmmoPreset::Nato556, 16.0));
        assert!((nine.length_m - 0.015).abs() < 1e-9);
        assert!((blk.length_m - 0.028).abs() < 1e-9);
        assert!((nato.length_m - 0.020).abs() < 1e-9);
        assert!(nine.diameter_m < 0.0091 && nine.diameter_m > 0.0085);
        assert!(nato.speed_mps > 800.0);
    }
}
