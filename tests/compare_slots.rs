use cansim::mesh::{LoadedCan, OrientOptions, SliceMode};
use cansim::sim::{wall_slice_for, SimMode};
use cansim::stl::load_stl;
use cansim::viz::{frame_from_wall, frame_from_wall_like, render_scene, ColorMap, SceneOverlay};
use cansim::walls::build_wall_overlay;
use std::path::Path;

fn load_can(path: &str) -> LoadedCan {
    let mesh = load_stl(Path::new(path)).expect("testdata STL");
    LoadedCan::from_mesh(mesh, &OrientOptions::default())
}

fn mask_delta(a: &[bool], b: &[bool]) -> usize {
    a.iter().zip(b.iter()).filter(|(x, y)| x != y).count()
}

fn image_delta(a: &image::RgbImage, b: &image::RgbImage) -> usize {
    let w = a.width().min(b.width());
    let h = a.height().min(b.height());
    let mut n = 0usize;
    for y in 0..h {
        for x in 0..w {
            if a.get_pixel(x, y) != b.get_pixel(x, y) {
                n += 1;
            }
        }
    }
    n + (a.width().abs_diff(b.width()) + a.height().abs_diff(b.height())) as usize
}

fn render_slot(can_wall: &cansim::walls::WallOverlay, title: &str) -> image::RgbImage {
    let frame = frame_from_wall(can_wall);
    let mut overlay = SceneOverlay::default();
    overlay.title = title.into();
    overlay.wall = Some(std::sync::Arc::new(can_wall.clone()));
    overlay.min_width = 720;
    render_scene(&frame, ColorMap::OpenFoamPro, true, &overlay)
}

#[test]
fn compare_slots_keep_distinct_walls_in_2d_and_3d() {
    let v21 = Path::new("testdata/V21_Slim_CF_30mm_180mm_9baffle_PRINT_threads_up.stl");
    let v22 = Path::new("testdata/V22_Scorpius_CF_30mm_180mm_PRINT_threads_up.stl");
    if !v21.exists() || !v22.exists() {
        return;
    }
    let can_a = load_can(v21.to_str().unwrap());
    let can_b = load_can(v22.to_str().unwrap());
    let bore = 0.0028;

    for slice in [SliceMode::OpenClip, SliceMode::Angle0, SliceMode::Angle90] {
        let wall_a = build_wall_overlay(&can_a, slice, bore);
        let wall_b = build_wall_overlay(&can_b, slice, bore);
        assert_ne!(
            wall_a.solid, wall_b.solid,
            "2D Compare slot A and slot B must keep distinct STL wall masks for {}",
            slice.label()
        );
        assert!(
            mask_delta(&wall_a.solid, &wall_b.solid) > 32,
            "2D wall masks for V21 and V22 should differ in more than a few cells"
        );
        let frame_a = frame_from_wall(&wall_a);
        let frame_b = frame_from_wall(&wall_b);
        assert_ne!(
            frame_a.solid, frame_b.solid,
            "2D Compare frames must stay tied to each slot's own STL"
        );
        let queued_b = frame_from_wall_like(&wall_b, &frame_a);
        assert_eq!(queued_b.nz, frame_a.nz);
        assert_eq!(queued_b.nr, frame_a.nr);
        assert_ne!(
            queued_b.solid, frame_a.solid,
            "a queued Compare slot must keep its own STL walls on the shared display grid"
        );
    }

    for slice in [SliceMode::OpenClip, SliceMode::Angle0, SliceMode::Angle90] {
        let wall_slice = wall_slice_for(SimMode::Full3D, slice);
        let wall_a = build_wall_overlay(&can_a, wall_slice, bore);
        let wall_b = build_wall_overlay(&can_b, wall_slice, bore);
        assert_ne!(
            wall_a.solid, wall_b.solid,
            "3D Compare slot A and slot B must keep distinct STL wall masks for {}",
            slice.label()
        );
        let img_a = render_slot(&wall_a, "CAN A   RUNNING");
        let img_b = render_slot(&wall_b, "CAN B   QUEUED");
        assert!(
            image_delta(&img_a, &img_b) > 200,
            "3D Compare panels must not draw the same STL into both slots"
        );

        let frame = frame_from_wall(&wall_a);
        let mut coarse = SceneOverlay::default();
        coarse.title = "coarse".into();
        coarse.min_width = 720;
        let mut crisp = coarse.clone();
        crisp.title = "crisp".into();
        crisp.wall = Some(std::sync::Arc::new(wall_a.clone()));
        let coarse_img = render_scene(&frame, ColorMap::OpenFoamPro, true, &coarse);
        let crisp_img = render_scene(&frame, ColorMap::OpenFoamPro, true, &crisp);
        assert!(
            crisp_img.width() > coarse_img.width(),
            "3D frame rendering must use the high-resolution CAD wall overlay"
        );
        assert!(
            image_delta(&coarse_img, &crisp_img) > 200,
            "crisp 3D CAD overlay must not match the coarse voxel wall render"
        );
    }
}

#[test]
fn three_d_wall_slice_matches_the_midplane_cut() {
    assert_eq!(
        wall_slice_for(SimMode::Full3D, SliceMode::OpenClip),
        SliceMode::Angle0
    );
    assert_eq!(
        wall_slice_for(SimMode::Full3D, SliceMode::Angle90),
        SliceMode::Angle90
    );
    assert_eq!(
        wall_slice_for(SimMode::Axisymmetric, SliceMode::OpenClip),
        SliceMode::OpenClip
    );
}
