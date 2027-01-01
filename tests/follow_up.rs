//! Follow-up keeps the can interior from burning, so it stays close to afterburn off.

use cansim::afterburn::{react_cell, AfterburnParams, Species};

#[test]
fn depleted_can_cell_releases_no_heat() {
    let mut y = Species::depleted_air();
    y.prop = 0.5;
    y.co = 0.15;
    y.h2 = 0.01;
    let mut ignited = false;
    let heat = react_cell(
        1.2,
        1400.0,
        &mut y,
        &mut ignited,
        4000.0,
        1.0e-5,
        AfterburnParams::default(),
    );
    assert_eq!(heat, 0.0);
    assert!(!ignited);
}
