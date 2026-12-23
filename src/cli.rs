//! Headless CLI for tests, artifact generation, and batch runs.

use crate::ammo::AmmoPreset;
use crate::export::{save_csv, save_gif, save_png, save_png_sequence};
use crate::mesh::{LoadedCan, SliceMode};
use crate::sim::{
    default_testdata, load_can, preview_can, run_compare, run_simulation, Quality, SimConfig,
    SimMode,
};
use crate::solver::Sod1D;
use crate::axi::axi_blast_conservation;
use crate::viz::{draw_waveform, render_cutaway, render_mask_preview, ColorMap};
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
         CLI:  CanSim --headless --stl can.stl [--mode 2d|3d] [--quality fast|standard|high]\n\
                      [--ammo 22lr-sv] [--barrel 16] [--out outdir]\n\
               CanSim --e2e --out /opt/cursor/artifacts\n\
               CanSim --self-test"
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
        _ => Quality::Fast,
    }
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
    if let Some(s) = arg_val(args, "--slice") {
        cfg.slice = match s {
            "0" => SliceMode::Angle0,
            "90" => SliceMode::Angle90,
            _ => SliceMode::AzimuthalAverage,
        };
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
    save_csv(&result.trace, &out.join("waveform.csv")).map_err(|e| e.to_string())?;
    if let Some(last) = result.frames.last() {
        let img = render_cutaway(last, ColorMap::LogPressure, 2, true);
        save_png(&img, &out.join("cutaway.png")).map_err(|e| e.to_string())?;
    }
    save_png_sequence(&result.frames, ColorMap::Pressure, &out.join("frames"))
        .map_err(|e| e.to_string())?;
    save_gif(
        &result.frames,
        ColorMap::LogPressure,
        &out.join("blast.gif"),
    )
    .map_err(|e| e.to_string())?;
    Ok(())
}

fn print_metrics(result: &crate::sim::SimResult) {
    let m = &result.metrics;
    println!("=== {} ===", result.name);
    println!("{}", result.notes);
    println!("wall {:.2} s   steps {}", result.wall_s, result.steps);
    println!(
        "peak overpressure  {:.1} Pa   {:.1} dB SPL",
        m.peak_overpressure_pa, m.peak_spl_db
    );
    println!("A-weighted SEL     {:.1} dB", m.a_sel_db);
    println!("exit jet peak      {:.1} m/s", m.exit_jet_peak_mps);
    println!(
        "breech impulse     {:.3} Pa·s   peak {:.0} Pa",
        m.breech_impulse_pa_s, m.peak_breech_pa
    );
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
        let preview = preview_can(&can, &SimConfig::default());
        let img = render_mask_preview(&preview, 2);
        let tag = if can.name.contains("V21") { "v21" } else { "v22" };
        save_png(&img, &out.join(format!("{tag}_preview.png"))).map_err(|e| e.to_string())?;
    }

    let mut cfg = SimConfig::default();
    cfg.mode = SimMode::Axisymmetric;
    cfg.quality = Quality::Fast;
    cfg.ammo = AmmoPreset::Lr22Standard;
    cfg.barrel_in = 16.0;
    cfg.slice = SliceMode::AzimuthalAverage;
    // Keep e2e bounded but long enough for a muzzle blast to reach the mic.
    cfg.t_end_override = Some(0.0016);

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
    save_gif(
        &cmp.b.frames,
        ColorMap::LogPressure,
        &out.join("v22_blast_animation.gif"),
    )
    .map_err(|e| e.to_string())?;
    save_csv(&cmp.a.trace, &out.join("v21_waveform.csv")).map_err(|e| e.to_string())?;
    save_csv(&cmp.b.trace, &out.join("v22_waveform.csv")).map_err(|e| e.to_string())?;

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

fn compose_compare_preview(a: &crate::sim::SimResult, b: &crate::sim::SimResult) -> RgbImage {
    let fa = a.frames.last().cloned().unwrap_or_else(|| dummy_frame(&a.preview));
    let fb = b.frames.last().cloned().unwrap_or_else(|| dummy_frame(&b.preview));
    let ia = render_cutaway(&fa, ColorMap::LogPressure, 2, true);
    let ib = render_cutaway(&fb, ColorMap::LogPressure, 2, true);
    let ma = render_cutaway(&fa, ColorMap::Mach, 2, true);
    let mb = render_cutaway(&fb, ColorMap::Mach, 2, true);
    let w = ia.width().max(ib.width()) + ma.width().max(mb.width()) + 24;
    let h_img = ia.height().max(ib.height());
    let wave_h = 140;
    let h = h_img * 2 + wave_h + 36;
    let mut img = RgbImage::from_pixel(w.max(640), h.max(360), Rgb([10, 12, 16]));
    blit(&mut img, &ia, 8, 8);
    blit(&mut img, &ma, ia.width() + 16, 8);
    blit(&mut img, &ib, 8, h_img + 16);
    blit(&mut img, &mb, ib.width() + 16, h_img + 16);
    let y_wave = h_img * 2 + 24;
    let half = img.width() / 2;
    draw_waveform(
        &mut img,
        &a.trace.t,
        &a.trace.p_mic,
        8,
        y_wave,
        half - 16,
        wave_h - 8,
        Rgb([80, 200, 255]),
    );
    draw_waveform(
        &mut img,
        &b.trace.t,
        &b.trace.p_mic,
        half + 8,
        y_wave,
        half - 16,
        wave_h - 8,
        Rgb([255, 170, 70]),
    );
    img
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
        p: vec![101325.0; n],
        speed: vec![0.0; n],
        mach: vec![0.0; n],
        temp: vec![288.0; n],
        t: 0.0,
    }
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
