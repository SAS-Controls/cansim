//! Headless CLI for tests, artifact generation, and batch runs.

use crate::ammo::AmmoPreset;
use crate::axi::axi_blast_conservation;
use crate::export::{save_csv_with_farfield, save_mp4_with_trace, save_png, save_png_sequence};
use crate::mesh::{LoadedCan, SliceMode};
use crate::mp4::self_test_mp4;
use crate::sim::{
    default_testdata, load_can, preview_can, run_compare, run_simulation, Quality, SimConfig,
    SimMode,
};
use crate::solver::Sod1D;
use crate::viz::{draw_text, render_scene, ColorMap, SceneOverlay, ThreePanelModes};
use image::{Rgb, RgbImage};
use std::path::{Path, PathBuf};
use std::sync::atomic::AtomicBool;
use std::sync::Arc;

pub fn run_cli(args: &[String]) -> i32 {
    match args.get(1).map(|s| s.as_str()) {
        Some("--help") | Some("-h") => {
            print_help();
            0
        }
        Some("--self-test") => match self_test() {
            Ok(()) => {
                println!("self-test ok");
                0
            }
            Err(e) => {
                eprintln!("self-test failed: {e}");
                1
            }
        },
        Some("--e2e") => {
            let out = args
                .iter()
                .position(|a| a == "--out")
                .and_then(|i| args.get(i + 1))
                .map(PathBuf::from)
                .unwrap_or_else(|| PathBuf::from("/opt/cursor/artifacts"));
            match e2e(&out) {
                Ok(()) => 0,
                Err(e) => {
                    eprintln!("e2e failed: {e}");
                    1
                }
            }
        }
        Some("--crisp-preview") => {
            let out = args
                .iter()
                .position(|a| a == "--out")
                .and_then(|i| args.get(i + 1))
                .map(PathBuf::from)
                .unwrap_or_else(|| PathBuf::from("/opt/cursor/artifacts/crisp_walls_preview.png"));
            match crisp_preview(&out) {
                Ok(()) => 0,
                Err(e) => {
                    eprintln!("{e}");
                    1
                }
            }
        }
        Some("--threepanel-preview") => {
            let out = args
                .iter()
                .position(|a| a == "--out")
                .and_then(|i| args.get(i + 1))
                .map(PathBuf::from)
                .unwrap_or_else(|| PathBuf::from("/opt/cursor/artifacts/threepanel_preview.png"));
            match threepanel_preview(&out) {
                Ok(()) => 0,
                Err(e) => {
                    eprintln!("{e}");
                    1
                }
            }
        }
        Some("--v027-preview") => {
            let out = args
                .iter()
                .position(|a| a == "--out")
                .and_then(|i| args.get(i + 1))
                .map(PathBuf::from)
                .unwrap_or_else(|| {
                    PathBuf::from("/opt/cursor/artifacts/v027_compare_smooth_preview.png")
                });
            match v027_preview(&out) {
                Ok(()) => 0,
                Err(e) => {
                    eprintln!("{e}");
                    1
                }
            }
        }
        Some("--compare-3d-preview") => {
            let out = args
                .iter()
                .position(|a| a == "--out")
                .and_then(|i| args.get(i + 1))
                .map(PathBuf::from)
                .unwrap_or_else(|| {
                    PathBuf::from("/opt/cursor/artifacts/compare_3d_fix_preview.png")
                });
            match compare_3d_preview(&out) {
                Ok(()) => 0,
                Err(e) => {
                    eprintln!("{e}");
                    1
                }
            }
        }
        Some("--headless") => match headless(args) {
            Ok(()) => 0,
            Err(e) => {
                eprintln!("{e}");
                1
            }
        },
        _ => {
            eprintln!("unknown CLI arguments; try --help");
            2
        }
    }
}

fn print_help() {
    println!(
        "CanSim — portable suppressor muzzle-blast CFD\n\
         \n\
         GUI:  CanSim\n\
         CLI:  CanSim --headless --stl can.stl [--mode 2d|3d] [--quality fast|standard|high|ultra|max]\n\
                      [--ammo 22lr-sv] [--barrel 16] [--mic-dist 35] [--mic-angle 90] [--receiver 1.83@0] [--recording-mic] [--no-bullet] [--bare|--no-bare] [--afterburn first|follow|both] [--t-end 3.2] [--out outdir]\n\
               CanSim --e2e --out /opt/cursor/artifacts\n\
               CanSim --self-test\n\
               CanSim --compare-3d-preview --out /opt/cursor/artifacts/compare_3d_fix_preview.png\n\
               CanSim --v027-preview --out /opt/cursor/artifacts/v027_compare_smooth_preview.png"
    );
}

fn self_test() -> Result<(), String> {
    let mut sod = Sod1D::sod(200);
    sod.run_until(0.20);
    if !sod.all_physical() {
        return Err("Sod produced non-physical state".into());
    }
    let (m0, m1) = axi_blast_conservation()?;
    let rel = ((m1 - m0) / m0).abs();
    if rel > 0.05 {
        return Err(format!("axisymmetric mass drift {rel}"));
    }
    let (v21, v22) = default_testdata();
    if v21.exists() {
        let can = load_can(&v21, &Default::default())?;
        if can.length < 0.17 {
            return Err("V21 length".into());
        }
    }
    if v22.exists() {
        let _ = load_can(&v22, &Default::default())?;
    }
    self_test_mp4()?;
    crate::playback::self_test_playback()?;
    crate::walls::self_test_cutaway_polarity()?;
    crate::walls::self_test_six_hole_slice()?;
    crate::walls::self_test_open_seam_slice()?;
    crate::session::self_test_session()?;
    crate::compare::self_test_compare()?;
    crate::viz::self_test_three_panel()?;
    Ok(())
}

fn parse_mode(s: &str) -> SimMode {
    if s.starts_with('3') {
        SimMode::Full3D
    } else {
        SimMode::Axisymmetric
    }
}

fn parse_quality(s: &str) -> Quality {
    match s {
        "standard" => Quality::Standard,
        "high" | "fine" => Quality::High,
        "ultra" => Quality::Ultra,
        "max" => Quality::Max,
        _ => Quality::Fast,
    }
}

fn parse_receiver(spec: &str) -> Result<crate::farfield::ReceiverSpec, String> {
    let (dist, rest) = spec
        .split_once('@')
        .ok_or("--receiver must look like 1.83@0 or 1.83@0+0.1")?;
    let distance_m: f64 = dist.parse().map_err(|_| "bad receiver distance")?;
    let (angle, height) = if let Some((a, h)) = rest.split_once('+') {
        (
            a.parse::<f64>().map_err(|_| "bad receiver angle")?,
            h.parse::<f64>().map_err(|_| "bad receiver height")?,
        )
    } else {
        (rest.parse::<f64>().map_err(|_| "bad receiver angle")?, 0.0)
    };
    if !(0.2..=20.0).contains(&distance_m) || !(-20.0..=180.0).contains(&angle) {
        return Err("receiver distance must be 0.2–20 m and angle −20–180°".into());
    }
    Ok(crate::farfield::ReceiverSpec {
        name: format!("{distance_m:.2} m @ {angle:.0}°"),
        distance_m,
        angle_deg: angle,
        height_m: height,
    })
}

fn arg_val<'a>(args: &'a [String], key: &str) -> Option<&'a str> {
    args.iter()
        .position(|a| a == key)
        .and_then(|i| args.get(i + 1))
        .map(|s| s.as_str())
}

fn headless(args: &[String]) -> Result<(), String> {
    let stl = arg_val(args, "--stl").ok_or("--stl required")?;
    let mut cfg = SimConfig::default();
    if let Some(m) = arg_val(args, "--mode") {
        cfg.mode = parse_mode(m);
    }
    if let Some(q) = arg_val(args, "--quality") {
        cfg.quality = parse_quality(q);
    }
    if let Some(a) = arg_val(args, "--ammo") {
        cfg.ammo = AmmoPreset::from_cli(a).ok_or("unknown ammo")?;
    }
    if let Some(b) = arg_val(args, "--barrel") {
        cfg.barrel_in = b.parse().map_err(|_| "bad barrel")?;
    }
    if let Some(d) = arg_val(args, "--mic-dist") {
        let mm: f64 = d.parse().map_err(|_| "bad --mic-dist")?;
        if !(10.0..=400.0).contains(&mm) {
            return Err("--mic-dist must be between 10 and 400 mm".into());
        }
        cfg.mic_distance_m = mm / 1000.0;
    }
    let mut i = 0;
    while i < args.len() {
        if args[i] == "--receiver" {
            let spec = args.get(i + 1).ok_or("--receiver needs distance@angle")?;
            cfg.receivers.push(parse_receiver(spec)?);
            i += 2;
        } else {
            i += 1;
        }
    }
    if args.iter().any(|a| a == "--recording-mic") {
        cfg.receivers.push(crate::farfield::ReceiverSpec::recording_mic());
    }
    if let Some(a) = arg_val(args, "--mic-angle") {
        let deg: f64 = a.parse().map_err(|_| "bad --mic-angle")?;
        cfg.mic_angle_deg = deg.clamp(0.0, 90.0);
    }
    if let Some(te) = arg_val(args, "--t-end") {
        let ms: f64 = te.parse().map_err(|_| "bad --t-end")?;
        cfg.t_end_override = Some((ms / 1000.0).clamp(0.0002, 0.012));
    }
    if args.iter().any(|a| a == "--no-bullet") {
        cfg.simulate_bullet = false;
    }
    if args.iter().any(|a| a == "--no-bare") {
        cfg.include_bare_baseline = false;
    }
    if args.iter().any(|a| a == "--bare") {
        cfg.include_bare_baseline = true;
    }
    if let Some(mode) = arg_val(args, "--bore-axis") {
        cfg.orient.bore_axis = match mode {
            "auto" => crate::mesh::BoreAxisMode::Auto,
            "outer" | "outer-center" => crate::mesh::BoreAxisMode::OuterCenter,
            "manual" => crate::mesh::BoreAxisMode::Manual {
                x_m: arg_val(args, "--bore-x")
                    .and_then(|s| s.parse::<f32>().ok())
                    .unwrap_or(0.0)
                    / 1000.0,
                y_m: arg_val(args, "--bore-y")
                    .and_then(|s| s.parse::<f32>().ok())
                    .unwrap_or(0.0)
                    / 1000.0,
            },
            _ => return Err("bad --bore-axis".into()),
        };
    }
    if let Some(i) = args.iter().position(|a| a == "--afterburn") {
        cfg.afterburn = true;
        if let Some(mode) = args.get(i + 1).and_then(|s| crate::afterburn::AfterburnMode::from_cli(s)) {
            cfg.afterburn_mode = mode;
        }
    }
    if let Some(s) = arg_val(args, "--slice") {
        cfg.slice = match s {
            "0" => SliceMode::Angle0,
            "90" => SliceMode::Angle90,
            "avg" | "average" => SliceMode::AzimuthalAverage,
            _ => SliceMode::OpenClip,
        };
        if cfg.slice == SliceMode::Angle90 {
            cfg.slice_angle_deg = 90.0;
        } else if cfg.slice == SliceMode::Angle0 {
            cfg.slice_angle_deg = 0.0;
        }
    }
    if let Some(a) = arg_val(args, "--slice-angle") {
        let deg: f32 = a.parse().map_err(|_| "bad --slice-angle")?;
        cfg.slice_angle_deg = crate::mesh::clamp_slice_angle_deg(deg) as f64;
        if cfg.slice != SliceMode::AzimuthalAverage && cfg.slice != SliceMode::OpenClip {
            cfg.slice = if (cfg.slice_angle_deg - 90.0).abs() < 0.5 {
                SliceMode::Angle90
            } else {
                SliceMode::Angle0
            };
        } else if cfg.slice == SliceMode::OpenClip {
            cfg.slice = SliceMode::Angle0;
        }
    }
    let out = PathBuf::from(arg_val(args, "--out").unwrap_or("out"));
    std::fs::create_dir_all(&out).map_err(|e| e.to_string())?;
    let stop = Arc::new(AtomicBool::new(false));
    let result = run_simulation(Path::new(stl), &cfg, stop, |p| {
        if p.step % 50 == 0 {
            eprintln!(
                "t={:.3} ms  step={}  mic={:.0} Pa",
                p.t * 1e3,
                p.step,
                p.mic_p
            );
        }
    })?;
    dump_result(&result, &out)?;
    print_metrics(&result);
    Ok(())
}

fn dump_result(result: &crate::sim::SimResult, out: &Path) -> Result<(), String> {
    save_csv_with_farfield(&result.trace, Some(result), &out.join("waveform.csv"))
        .map_err(|e| e.to_string())?;
    crate::export::save_receiver_csvs(result, out).map_err(|e| e.to_string())?;
    if let Some(last) = result.frames.last() {
        let overlay = scene_overlay(result, &result.name);
        let img = render_scene(last, ColorMap::OpenFoamPro, true, &overlay);
        save_png(&img, &out.join("cutaway.png")).map_err(|e| e.to_string())?;
    }
    save_png_sequence(
        &result.frames,
        ColorMap::OpenFoamPro,
        &out.join("frames"),
        result.wall.clone(),
    )
    .map_err(|e| e.to_string())?;
    save_mp4_with_trace(
        &result.frames,
        ColorMap::OpenFoamPro,
        &out.join("blast.mp4"),
        Some(&result.trace),
        result.mic_z as f32,
        result.mic_r as f32,
        &result.name,
        result.wall.clone(),
        1.0,
        ThreePanelModes::default(),
        |_, _| {},
    )
    .map_err(|e| e.to_string())?;
    Ok(())
}

fn scene_overlay(result: &crate::sim::SimResult, title: &str) -> SceneOverlay {
    SceneOverlay {
        title: title.to_string(),
        mic_z: result.mic_z as f32,
        mic_r: result.mic_r as f32,
        wave_t: result.trace.t.clone(),
        wave_p: result.trace.p_mic.clone(),
        min_width: 1400,
        wall: result.wall.clone(),
        blast_z0: result.blast_z0,
        body_shell_r: result.body_shell_r,
        ..SceneOverlay::default()
    }
}

fn print_metrics(result: &crate::sim::SimResult) {
    let m = &result.metrics;
    println!("=== {} ===", result.name);
    println!("{}", result.notes);
    println!("wall {:.2} s   steps {}", result.wall_s, result.steps);
    println!(
        "peak +overpressure {:.1} Pa   {:.1} dB SPL",
        m.peak_overpressure_pa, m.peak_spl_db
    );
    println!(
        "max swing |dp|     {:.1} Pa   {:.1} dB",
        m.peak_swing_pa, m.peak_swing_db
    );
    println!("A-weighted SEL     {:.1} dB", m.a_sel_db);
    println!("A-weighted peak    {:.1} dB(A)", m.peak_a_db);
    println!("exit jet peak      {:.1} m/s", m.exit_jet_peak_mps);
    println!(
        "breech impulse     {:.3} Pa·s   peak {:.0} Pa",
        m.breech_impulse_pa_s, m.peak_breech_pa
    );
    let f = &result.farfield;
    println!(
        "1 m  90°           {:.1} dB SPL   {:.1} dB(A) peak   SEL {:.1} dB",
        f.mic_1m.peak_spl_db, f.mic_1m.peak_a_db, f.mic_1m.a_sel_db
    );
    println!(
        "shooter's ear      {:.1} dB SPL   {:.1} dB(A) peak   SEL {:.1} dB",
        f.mic_ear.peak_spl_db, f.mic_ear.peak_a_db, f.mic_ear.a_sel_db
    );
    println!(
        "ear station        {:.0} mm behind exit, {:.0} mm off bore",
        f.ear_behind_exit_m * 1000.0,
        f.ear_lateral_m * 1000.0
    );
    if f.too_short {
        println!("WARNING: {}", f.warning);
    }
    for (i, rx) in f.receivers.iter().enumerate() {
        println!(
            "{}  {:.2} m @ {:.0}°   {:.1} dB SPL   {:.1} dB(A) peak   SEL {:.1} dB",
            rx.spec.name,
            rx.spec.distance_m,
            rx.spec.angle_deg,
            rx.mic.peak_spl_db,
            rx.mic.peak_a_db,
            rx.mic.a_sel_db
        );
        if let Some(db) = rx.bullet_peak_db {
            println!("  bullet passage (reported separately)  {db:.1} dB");
        }
        if rx.passage_overlaps_blast {
            println!("  bullet passage overlaps the blast peak; the receiver level keeps both");
        }
        if let Some(d) = &result.bare_delta {
            if let Some((_, quieter)) = d.receivers_a_db.get(i) {
                println!("  quieter than bare  {quieter:+.1} dB(A)");
            }
        }
    }
    if let (Some(bare), Some(d)) = (&result.bare, &result.bare_delta) {
        println!(
            "bare 1 m           {:.1} dB SPL   {:.1} dB(A){}",
            bare.farfield.mic_1m.peak_spl_db,
            bare.farfield.mic_1m.peak_a_db,
            if bare.from_cache { "   (cached)" } else { "" }
        );
        println!(
            "bare ear           {:.1} dB SPL   {:.1} dB(A)",
            bare.farfield.mic_ear.peak_spl_db, bare.farfield.mic_ear.peak_a_db
        );
        println!(
            "quieter than bare  1 m {:+.1} dB / {:+.1} dB(A)    ear {:+.1} dB / {:+.1} dB(A)",
            d.m1_spl_db, d.m1_a_db, d.ear_spl_db, d.ear_a_db
        );
    }
}

pub fn e2e(out: &Path) -> Result<(), String> {
    std::fs::create_dir_all(out).map_err(|e| e.to_string())?;
    let (v21, v22) = default_testdata();
    if !v21.exists() || !v22.exists() {
        return Err("testdata STLs missing".into());
    }

    // Orientation checks.
    for p in [&v21, &v22] {
        let can = load_can(p, &Default::default())?;
        println!(
            "oriented {}  L={:.1} mm  OD={:.1} mm  breech_z={:.3}  muzzle_z={:.3}",
            can.name,
            can.length * 1000.0,
            can.od * 1000.0,
            can.bbox.min[2],
            can.bbox.max[2]
        );
        let cfg = SimConfig::default();
        let preview = preview_can(&can, &cfg);
        let insert = crate::mesh::resolve_barrel_insert_m(&can, cfg.barrel_insert_m);
        let wall = std::sync::Arc::new(crate::walls::build_wall_overlay_angled(
            &can,
            cfg.slice,
            cfg.drive().bore_radius() as f32,
            insert,
            cfg.slice_angle(),
        ));
        let frame = crate::viz::frame_from_mask(&preview);
        let mut overlay = SceneOverlay::default();
        overlay.title = format!("{}  cutaway", can.name);
        overlay.wall = Some(wall);
        let img = render_scene(&frame, ColorMap::OpenFoamPro, true, &overlay);
        let tag = if can.name.contains("V21") {
            "v21"
        } else {
            "v22"
        };
        save_png(&img, &out.join(format!("{tag}_preview.png"))).map_err(|e| e.to_string())?;
    }

    let mut cfg = SimConfig::default();
    cfg.mode = SimMode::Axisymmetric;
    cfg.quality = Quality::Standard;
    cfg.ammo = AmmoPreset::Lr22Standard;
    cfg.barrel_in = 16.0;
    cfg.slice = SliceMode::OpenClip;

    let stop = Arc::new(AtomicBool::new(false));
    println!("running 2D V21 vs V22 ...");
    let cmp = run_compare(&v21, &v22, &cfg, stop.clone(), |slot, p| {
        if p.step % 80 == 0 {
            eprintln!(
                "[{slot}] t={:.3} ms step={} mic={:.0}",
                p.t * 1e3,
                p.step,
                p.mic_p
            );
        }
    })?;
    print_metrics(&cmp.a);
    print_metrics(&cmp.b);
    println!(
        "delta B-A  peak SPL {:+.2} dB   SEL {:+.2} dB   impulse {:+.3} Pa·s",
        cmp.delta.peak_spl_db, cmp.delta.a_sel_db, cmp.delta.breech_impulse_pa_s
    );

    let preview = compose_compare_preview(&cmp.a, &cmp.b);
    save_png(&preview, &out.join("v21_vs_v22_sim_preview.png")).map_err(|e| e.to_string())?;
    save_mp4_with_trace(
        &cmp.b.frames,
        ColorMap::OpenFoamPro,
        &out.join("v22_blast_animation.mp4"),
        Some(&cmp.b.trace),
        cmp.b.mic_z as f32,
        cmp.b.mic_r as f32,
        "V22 Scorpius  OpenFOAM Pro",
        cmp.b.wall.clone(),
        1.0,
        ThreePanelModes::default(),
        |_, _| {},
    )
    .map_err(|e| e.to_string())?;
    save_csv_with_farfield(&cmp.a.trace, Some(&cmp.a), &out.join("v21_waveform.csv"))
        .map_err(|e| e.to_string())?;
    save_csv_with_farfield(&cmp.b.trace, Some(&cmp.b), &out.join("v22_waveform.csv"))
        .map_err(|e| e.to_string())?;

    // 3D draft on both cans, shorter window, just to prove the 3D path.
    cfg.mode = SimMode::Full3D;
    cfg.quality = Quality::Fast;
    cfg.t_end_override = Some(0.00055);
    cfg.max_steps = Some(900);
    println!("running 3D draft V21 ...");
    let r21 = run_simulation(&v21, &cfg, stop.clone(), |_| {})?;
    println!("running 3D draft V22 ...");
    let r22 = run_simulation(&v22, &cfg, stop, |_| {})?;
    print_metrics(&r21);
    print_metrics(&r22);
    if r21.metrics.peak_overpressure_pa.is_nan() || r22.metrics.peak_overpressure_pa.is_nan() {
        return Err("NaN metrics in 3D".into());
    }
    if cmp.a.metrics.peak_overpressure_pa <= 0.0 || cmp.b.metrics.peak_overpressure_pa <= 0.0 {
        return Err("2D mic never saw a blast".into());
    }
    println!("e2e ok");
    Ok(())
}

fn pick_frame(result: &crate::sim::SimResult) -> crate::viz::CutawayFrame {
    if result.frames.is_empty() {
        return dummy_frame(&result.preview);
    }
    // Prefer a mid-blowdown frame where baffle vortices and the muzzle plume coexist.
    let target = 0.00085;
    result
        .frames
        .iter()
        .min_by(|a, b| {
            (a.t - target)
                .abs()
                .partial_cmp(&(b.t - target).abs())
                .unwrap_or(std::cmp::Ordering::Equal)
        })
        .cloned()
        .unwrap()
}

fn compose_compare_preview(a: &crate::sim::SimResult, b: &crate::sim::SimResult) -> RgbImage {
    let fa = pick_frame(a);
    let fb = pick_frame(b);
    let mut oa = scene_overlay(a, "V21 Slim  OpenFOAM Pro");
    let mut ob = scene_overlay(b, "V22 Scorpius  OpenFOAM Pro");
    oa.min_width = 1400;
    ob.min_width = 1400;
    let ia = render_scene(&fa, ColorMap::OpenFoamPro, true, &oa);
    let ib = render_scene(&fb, ColorMap::OpenFoamPro, true, &ob);
    let sa = render_scene(&fa, ColorMap::Schlieren, true, &{
        let mut o = oa.clone();
        o.title = "V21  Numerical Schlieren".into();
        o
    });
    let sb = render_scene(&fb, ColorMap::Schlieren, true, &{
        let mut o = ob.clone();
        o.title = "V22  Numerical Schlieren".into();
        o
    });
    let w = ia.width().max(ib.width()).max(sa.width()).max(sb.width()) + 16;
    let h = ia.height() + sa.height() + ib.height() + sb.height() + 48;
    let mut img = RgbImage::from_pixel(w.max(1400), h.max(720), Rgb([0x1E, 0x1E, 0x1E]));
    draw_text(
        &mut img,
        16,
        10,
        "CanSim  V21 vs V22   2D axisymmetric Standard",
        Rgb([0xEA, 0xEA, 0xEA]),
        2,
    );
    let mut y = 32;
    blit(&mut img, &ia, 8, y);
    y += ia.height() + 4;
    blit(&mut img, &sa, 8, y);
    y += sa.height() + 4;
    blit(&mut img, &ib, 8, y);
    y += ib.height() + 4;
    blit(&mut img, &sb, 8, y);
    img
}

fn threepanel_preview(out: &Path) -> Result<(), String> {
    let (_, v22) = default_testdata();
    if !v22.exists() {
        return Err("testdata STLs missing".into());
    }
    let mut cfg = SimConfig::default();
    cfg.mode = SimMode::Axisymmetric;
    cfg.quality = Quality::Fast;
    cfg.ammo = AmmoPreset::Lr22Standard;
    cfg.slice = SliceMode::OpenClip;
    cfg.t_end_override = Some(0.00120);
    let stop = Arc::new(AtomicBool::new(false));
    let result = run_simulation(&v22, &cfg, stop, |_| {})?;
    let frame = result
        .frames
        .iter()
        .min_by(|a, b| {
            (a.t - 0.00085)
                .abs()
                .partial_cmp(&(b.t - 0.00085).abs())
                .unwrap_or(std::cmp::Ordering::Equal)
        })
        .cloned()
        .ok_or("no frames")?;
    let mut overlay = scene_overlay(&result, "V22");
    overlay.min_width = 1400;
    let img = render_scene(&frame, ColorMap::ThreePanel, true, &overlay);
    if let Some(dir) = out.parent() {
        std::fs::create_dir_all(dir).map_err(|e| e.to_string())?;
    }
    save_png(&img, out).map_err(|e| e.to_string())?;
    println!("wrote {}  t={:.2} ms", out.display(), frame.t * 1e3);
    Ok(())
}

fn v027_preview(out: &Path) -> Result<(), String> {
    let (v21, v22) = default_testdata();
    if !v21.exists() || !v22.exists() {
        return Err("testdata STLs missing".into());
    }
    let mut cfg = SimConfig::default();
    cfg.mode = SimMode::Full3D;
    cfg.quality = Quality::Standard;
    cfg.ammo = AmmoPreset::Lr22Standard;
    cfg.slice = SliceMode::OpenClip;
    // Standard 3D cells, short enough window that the muzzle plume is visible.
    cfg.t_end_override = Some(0.00042);
    let stop = Arc::new(AtomicBool::new(false));
    println!("running 3D Standard V21 ...");
    let a = run_simulation(&v21, &cfg, stop.clone(), |_| {})?;
    println!("running 3D Standard V22 ...");
    let b = run_simulation(&v22, &cfg, stop, |_| {})?;
    if a.wall.is_none() || b.wall.is_none() {
        return Err("3D compare preview is missing a CAD wall overlay".into());
    }
    let fa = pick_frame(&a);
    let fb = pick_frame(&b);
    let canvas = crate::viz::SharedCanvas::for_frames(&fa, &fb, 0.00010);
    let mut oa = scene_overlay(&a, "CAN A   V21 Slim");
    let mut ob = scene_overlay(&b, "CAN B   V22 Scorpius");
    oa.canvas = Some(canvas);
    ob.canvas = Some(canvas);
    oa.min_width = 1400;
    ob.min_width = 1400;
    let ia = render_scene(&fa, ColorMap::OpenFoamPro, true, &oa);
    let ib = render_scene(&fb, ColorMap::OpenFoamPro, true, &ob);
    if ia.width() != ib.width() || ia.height() != ib.height() {
        return Err("compare panels are not aligned to one canvas".into());
    }
    let header_h = 36u32;
    let w = ia.width() + 24;
    let h = header_h + ia.height() + ib.height() + 20;
    let mut img = RgbImage::from_pixel(w, h, Rgb([0x1E, 0x1E, 0x1E]));
    draw_text(
        &mut img,
        16,
        12,
        "CanSim  3D Standard  Open clips   V21 vs V22",
        Rgb([0xEA, 0xEA, 0xEA]),
        2,
    );
    blit(&mut img, &ia, 12, header_h);
    blit(&mut img, &ib, 12, header_h + ia.height() + 8);
    if let Some(dir) = out.parent() {
        std::fs::create_dir_all(dir).map_err(|e| e.to_string())?;
    }
    save_png(&img, out).map_err(|e| e.to_string())?;
    println!(
        "wrote {}  A t={:.2} ms  B t={:.2} ms  {}x{}",
        out.display(),
        fa.t * 1e3,
        fb.t * 1e3,
        ia.width(),
        ia.height()
    );
    Ok(())
}

fn compare_3d_preview(out: &Path) -> Result<(), String> {
    let (v21, v22) = default_testdata();
    if !v21.exists() || !v22.exists() {
        return Err("testdata STLs missing".into());
    }
    let mut cfg = SimConfig::default();
    cfg.mode = SimMode::Full3D;
    cfg.quality = Quality::Fast;
    cfg.ammo = AmmoPreset::Lr22Standard;
    cfg.slice = SliceMode::OpenClip;
    cfg.t_end_override = Some(0.00018);
    let stop = Arc::new(AtomicBool::new(false));
    let a = run_simulation(&v21, &cfg, stop.clone(), |_| {})?;
    let b = run_simulation(&v22, &cfg, stop, |_| {})?;
    if a.wall.is_none() || b.wall.is_none() {
        return Err("3D compare preview is missing a CAD wall overlay".into());
    }
    if a.frames.last().map(|f| f.nr) == b.frames.last().map(|f| f.nr)
        && a.wall.as_ref().map(|w| &w.solid) == b.wall.as_ref().map(|w| &w.solid)
    {
        return Err("3D compare preview drew the same wall mask into both slots".into());
    }
    let fa = a.frames.last().ok_or("V21 produced no 3D frames")?;
    let fb = b.frames.last().ok_or("V22 produced no 3D frames")?;
    let radial_span = fa.nr as f32 * fa.dr;
    if radial_span > 0.070 {
        return Err(format!(
            "3D frame still spans a full diameter ({:.1} mm); mirroring would duplicate the can",
            radial_span * 1000.0
        ));
    }
    let mut oa = scene_overlay(&a, "CAN A   V21 Slim");
    let mut ob = scene_overlay(&b, "CAN B   V22 Scorpius");
    oa.min_width = 1200;
    ob.min_width = 1200;
    let ia = render_scene(fa, ColorMap::OpenFoamPro, true, &oa);
    let ib = render_scene(fb, ColorMap::OpenFoamPro, true, &ob);
    let w = ia.width().max(ib.width()) + 24;
    let h = ia.height() + ib.height() + 52;
    let mut img = RgbImage::from_pixel(w, h, Rgb([0x1E, 0x1E, 0x1E]));
    draw_text(
        &mut img,
        16,
        10,
        "CanSim  3D Compare   V21 vs V22   crisp CAD walls",
        Rgb([0xEA, 0xEA, 0xEA]),
        2,
    );
    blit(&mut img, &ia, 12, 36);
    blit(&mut img, &ib, 12, 36 + ia.height() + 8);
    if let Some(dir) = out.parent() {
        std::fs::create_dir_all(dir).map_err(|e| e.to_string())?;
    }
    save_png(&img, out).map_err(|e| e.to_string())?;
    println!(
        "wrote {}  A t={:.2} ms nr={}  B t={:.2} ms nr={}",
        out.display(),
        fa.t * 1e3,
        fa.nr,
        fb.t * 1e3,
        fb.nr
    );
    Ok(())
}

fn crisp_preview(out: &Path) -> Result<(), String> {
    let (v21, _) = default_testdata();
    if !v21.exists() {
        return Err("testdata STLs missing".into());
    }
    let mut cfg = SimConfig::default();
    cfg.mode = SimMode::Axisymmetric;
    cfg.quality = Quality::Fast;
    cfg.ammo = AmmoPreset::Lr22Standard;
    cfg.slice = SliceMode::OpenClip;
    cfg.t_end_override = Some(0.00020);
    let stop = Arc::new(AtomicBool::new(false));
    let result = run_simulation(&v21, &cfg, stop, |_| {})?;
    let frame = result
        .frames
        .iter()
        .min_by(|a, b| {
            (a.t - 0.00013)
                .abs()
                .partial_cmp(&(b.t - 0.00013).abs())
                .unwrap_or(std::cmp::Ordering::Equal)
        })
        .cloned()
        .ok_or("no frames")?;
    let mut coarse = scene_overlay(&result, "CAN A   Fast 0.50 mm grid");
    coarse.wall = None;
    coarse.min_width = 1100;
    let mut crisp = scene_overlay(&result, "CAN A   CAD wall overlay");
    crisp.min_width = 1100;
    let before_raw = render_scene(&frame, ColorMap::OpenFoamPro, true, &coarse);
    let after = render_scene(&frame, ColorMap::OpenFoamPro, true, &crisp);
    let before = scale_nearest(&before_raw, after.width());
    let can = load_can(&v21, &cfg.orient)?;
    let preview_mask = preview_can(&can, &cfg);
    let preview_frame = crate::viz::frame_from_mask(&preview_mask);
    let mut preview_ov = SceneOverlay::default();
    preview_ov.title = "Cutaway preview   CAD walls".into();
    preview_ov.wall = result.wall.clone();
    let preview = render_scene(&preview_frame, ColorMap::OpenFoamPro, true, &preview_ov);

    let w = before.width().max(after.width()).max(preview.width()) + 24;
    let h = before.height() + after.height() + preview.height() + 56;
    let mut img = RgbImage::from_pixel(w, h, Rgb([0x1E, 0x1E, 0x1E]));
    draw_text(
        &mut img,
        16,
        10,
        "CanSim  coarse Fast walls vs crisp STL overlay",
        Rgb([0xEA, 0xEA, 0xEA]),
        2,
    );
    let mut y = 36;
    blit(&mut img, &before, 12, y);
    y += before.height() + 8;
    blit(&mut img, &after, 12, y);
    y += after.height() + 8;
    blit(&mut img, &preview, 12, y);
    if let Some(dir) = out.parent() {
        std::fs::create_dir_all(dir).map_err(|e| e.to_string())?;
    }
    save_png(&img, out).map_err(|e| e.to_string())?;
    println!("wrote {}", out.display());
    Ok(())
}

fn dummy_frame(mask: &crate::mesh::Mask2D) -> crate::viz::CutawayFrame {
    let n = mask.nz * mask.nr;
    crate::viz::CutawayFrame {
        nz: mask.nz,
        nr: mask.nr,
        z0: mask.z0,
        dz: mask.dz,
        dr: mask.dr,
        solid: mask.solid.clone(),
        rho: vec![1.225; n],
        p: vec![101325.0; n],
        u: vec![0.0; n],
        v: vec![0.0; n],
        speed: vec![0.0; n],
        mach: vec![0.0; n],
        temp: vec![288.0; n],
        t: 0.0,
        bullet_nose_m: None,
        bullet_len_m: 0.0,
        bullet_radius_m: 0.0,
    }
}

fn scale_nearest(src: &RgbImage, width: u32) -> RgbImage {
    let width = width.max(1);
    let height =
        ((src.height() as f32) * (width as f32) / (src.width().max(1) as f32)).round() as u32;
    let mut out = RgbImage::new(width, height.max(1));
    for y in 0..out.height() {
        let sy = (y as u64 * src.height() as u64 / out.height() as u64) as u32;
        for x in 0..out.width() {
            let sx = (x as u64 * src.width() as u64 / out.width() as u64) as u32;
            out.put_pixel(
                x,
                y,
                *src.get_pixel(sx.min(src.width() - 1), sy.min(src.height() - 1)),
            );
        }
    }
    out
}

fn blit(dst: &mut RgbImage, src: &RgbImage, x0: u32, y0: u32) {
    for y in 0..src.height() {
        for x in 0..src.width() {
            let xd = x0 + x;
            let yd = y0 + y;
            if xd < dst.width() && yd < dst.height() {
                dst.put_pixel(xd, yd, *src.get_pixel(x, y));
            }
        }
    }
}

#[allow(dead_code)]
fn _use_loaded(_: &LoadedCan) {}
