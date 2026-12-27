use cansim::mesh::{detect_barrel_insert_m, LoadedCan, OrientOptions, SliceMode};
use cansim::sim::{preview_can, SimConfig, SimMode};
use cansim::stl::load_stl;
use cansim::walls::{build_wall_cutaway, preview_cutaway_mask, seat_wall_overlay};
use std::path::Path;
use std::time::Instant;

fn load_v21() -> LoadedCan {
    let path = Path::new("testdata/V21_Slim_CF_30mm_180mm_9baffle_PRINT_threads_up.stl");
    let mesh = load_stl(path).expect("V21 STL");
    LoadedCan::from_mesh(mesh, &OrientOptions::default())
}

#[test]
fn preview_slice_and_thread_reseat_stay_interactive() {
    let can = load_v21();
    let bore = 0.0028f32;
    let insert = detect_barrel_insert_m(&can);
    assert!(
        insert > 0.010,
        "V21 auto thread depth should be well above flush, got {:.2} mm",
        insert * 1000.0
    );

    let t0 = Instant::now();
    let cut0 = build_wall_cutaway(&can, SliceMode::Angle0, bore, 0.0);
    let slice_ms = t0.elapsed().as_secs_f64() * 1000.0;

    let t1 = Instant::now();
    let mut seated = cut0.clone();
    seat_wall_overlay(&mut seated, &can, bore, insert);
    let reseat_ms = t1.elapsed().as_secs_f64() * 1000.0;

    let t2 = Instant::now();
    let cut30 = build_wall_cutaway(&can, SliceMode::Angle0, bore, 30.0);
    let reslice_ms = t2.elapsed().as_secs_f64() * 1000.0;

    let mut flush = cut0.clone();
    seat_wall_overlay(&mut flush, &can, bore, 0.0);
    assert!(
        (seated.muzzle_z - flush.muzzle_z).abs() > 0.008,
        "reseating the barrel must move the muzzle face"
    );
    let z_mid = can.bbox.min[2] + insert * 0.5;
    assert!(
        seated.sample_barrel(z_mid, bore + 0.0006),
        "seated barrel wall missing at the auto depth"
    );
    assert!(
        !flush.sample_barrel(z_mid, bore + 0.0006),
        "flush barrel should not extend into the thread socket"
    );

    let z = can.bbox.min[2] + can.length * 0.45;
    let r = can.od * 0.28;
    let mut differed = false;
    for ir in 0..cut0.nr {
        let rr = (ir as f32 + 0.5) * cut0.dr;
        if cut0.sample(z, rr) != cut30.sample(z, rr) {
            differed = true;
            break;
        }
    }
    let _ = r;
    assert!(differed, "30° cutaway must differ from the 0° cutaway");

    let mut cfg = SimConfig::default();
    cfg.mode = SimMode::Full3D;
    cfg.slice = SliceMode::OpenClip;
    cfg.slice_angle_deg = 0.0;
    cfg.barrel_insert_m = -1.0;
    let t3 = Instant::now();
    let mask = preview_can(&can, &cfg);
    let preview_ms = t3.elapsed().as_secs_f64() * 1000.0;
    assert!(mask.nz > 8 && mask.nr > 8);

    let mask_flush = preview_cutaway_mask(&can, bore, SliceMode::Angle0, 0.0, 0.0);
    let mask_deep = preview_cutaway_mask(&can, bore, SliceMode::Angle0, insert, 0.0);
    assert_ne!(
        mask_flush.solid, mask_deep.solid,
        "preview mask must change when barrel insertion changes"
    );

    eprintln!(
        "preview timing  slice {slice_ms:.1} ms  reseat {reseat_ms:.1} ms  reslice {reslice_ms:.1} ms  preview_can {preview_ms:.1} ms"
    );
    assert!(
        slice_ms < 250.0,
        "direct cutaway slice took {slice_ms:.1} ms"
    );
    assert!(
        reseat_ms < 20.0,
        "thread reseat took {reseat_ms:.1} ms"
    );
    assert!(
        reslice_ms < 250.0,
        "slice-angle rebuild took {reslice_ms:.1} ms"
    );
    assert!(
        preview_ms < 250.0,
        "preview_can took {preview_ms:.1} ms; it must not voxelize the 3D grid"
    );
}
