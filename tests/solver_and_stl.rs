use cansim::axi::axi_blast_conservation;
use cansim::mesh::{LoadedCan, OrientOptions};
use cansim::solver::Sod1D;
use cansim::stl::load_stl;
use std::path::Path;

#[test]
fn sod_shock_tube() {
    let mut s = Sod1D::sod(200);
    s.run_until(0.20);
    assert!(s.all_physical());
    assert!(s.w[20].rho > 0.7);
    assert!(s.w[180].rho < 0.35);
}

#[test]
fn axisymmetric_conservation() {
    let (m0, m1) = axi_blast_conservation().unwrap();
    assert!(((m1 - m0) / m0).abs() < 0.05);
}

#[test]
fn real_cans_orient() {
    for name in [
        "testdata/V21_Slim_CF_30mm_180mm_9baffle_PRINT_threads_up.stl",
        "testdata/V22_Scorpius_CF_30mm_180mm_PRINT_threads_up.stl",
    ] {
        let mesh = load_stl(Path::new(name)).unwrap();
        let can = LoadedCan::from_mesh(mesh, &OrientOptions::default());
        assert!(can.length > 0.17 && can.length < 0.19);
        assert!(can.od > 0.028 && can.od < 0.033);
    }
}
