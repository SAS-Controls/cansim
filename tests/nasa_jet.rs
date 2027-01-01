//! NASA TMR free-jet report. Ignored by default because the coarse grid still
//! needs thousands of steps. Run with `cargo test --release --test nasa_jet -- --ignored --nocapture`.

use cansim::jet::{centerline_error, run_jet, COLD, HOT, NEAR_SONIC};

#[test]
#[ignore]
fn nasa_tmr_axisymmetric_jets_report_centerline_error() {
    for case in [&COLD, &HOT, &NEAR_SONIC] {
        for dx in [0.0020, 0.0012, 0.0008] {
            for drag in [false, true] {
                let computed = run_jet(case, dx, drag, 2500);
                let err = centerline_error(case, &computed);
                println!(
                    "{} dx={:.4} baffle_drag={} centerline |du/Uj| mean {:.4} samples {:?}",
                    case.name, dx, drag, err, computed
                );
                assert!(err.is_finite());
            }
        }
    }
}
