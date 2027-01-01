//! Afterburn off must reproduce the v0.2.37 axisymmetric fingerprint.

use cansim::ammo::{AmmoPreset, BlastDrive};
use cansim::axi::AxiSolver;
use cansim::mesh::Mask2D;

fn mask() -> Mask2D {
    let nz = 48;
    let nr = 12;
    let mut solid = vec![false; nz * nr];
    for iz in 0..nz {
        solid[iz * nr + (nr - 1)] = true;
    }
    for ir in 5..nr {
        solid[20 * nr + ir] = true;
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

#[test]
fn afterburn_off_matches_v0237_fingerprint() {
    let drive = BlastDrive::from_preset(AmmoPreset::Lr22Standard, 16.0);
    let mut solver = AxiSolver::new(&mask(), drive, 0.020, 0.002, 0.018, 0.004);
    solver.prime_inlet();
    for _ in 0..80 {
        let dt = solver.cfl_dt().min(2.0e-6);
        solver.step(dt).unwrap();
    }
    let mut hash = 1469598103934665603u64;
    for w in &solver.field.w {
        for v in [w.rho, w.u, w.v, w.p] {
            for b in v.to_bits().to_le_bytes() {
                hash ^= b as u64;
                hash = hash.wrapping_mul(1099511628211);
            }
        }
    }
    assert_eq!(solver.field.w.len(), 576);
    assert_eq!(solver.mic_pressure().to_bits(), 1.0132500000000000e5f64.to_bits());
    assert_eq!(solver.breech_pressure().to_bits(), 2.5924788793002180e5f64.to_bits());
    assert_eq!(hash, 0xa01bb67f31203663);
    assert!(solver.species.is_none());
}
