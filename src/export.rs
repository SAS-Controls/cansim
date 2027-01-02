//! PNG, MP4, and CSV export helpers.

use crate::metrics::Trace;
use crate::mp4::{write_mp4, write_mp4_timed};
use crate::playback::{expand_mp4_holds, mp4_timing};
use crate::viz::{render_scene, ColorMap, CutawayFrame, SceneOverlay, ThreePanelModes};
use crate::walls::WallOverlay;
use image::{Rgb, RgbImage};
use std::fs::{self, File};
use std::io::{self, Write};
use std::path::Path;
use std::sync::Arc;

pub fn save_png(img: &RgbImage, path: &Path) -> io::Result<()> {
    if let Some(dir) = path.parent() {
        if !dir.as_os_str().is_empty() {
            fs::create_dir_all(dir)?;
        }
    }
    img.save(path)
        .map_err(|e| io::Error::new(io::ErrorKind::Other, e))
}

fn overlay_for(
    frame: &CutawayFrame,
    title: &str,
    min_width: u32,
    wall: Option<Arc<WallOverlay>>,
    three_panel: ThreePanelModes,
) -> SceneOverlay {
    let _ = frame;
    SceneOverlay {
        title: title.to_string(),
        min_width,
        wall,
        three_panel: three_panel.sanitize(),
        ..SceneOverlay::default()
    }
}

pub fn save_png_sequence(
    frames: &[CutawayFrame],
    cmap: ColorMap,
    dir: &Path,
    wall: Option<Arc<WallOverlay>>,
) -> io::Result<()> {
    save_png_sequence_with_modes(frames, cmap, dir, wall, ThreePanelModes::default())
}

pub fn save_png_sequence_with_modes(
    frames: &[CutawayFrame],
    cmap: ColorMap,
    dir: &Path,
    wall: Option<Arc<WallOverlay>>,
    three_panel: ThreePanelModes,
) -> io::Result<()> {
    fs::create_dir_all(dir)?;
    for (i, f) in frames.iter().enumerate() {
        let img = render_scene(
            f,
            cmap,
            true,
            &overlay_for(f, cmap.label(), 960, wall.clone(), three_panel),
        );
        save_png(&img, &dir.join(format!("frame_{i:04}.png")))?;
    }
    Ok(())
}

pub fn save_mp4(frames: &[CutawayFrame], cmap: ColorMap, path: &Path) -> io::Result<()> {
    save_mp4_with_trace(
        frames,
        cmap,
        path,
        None,
        f32::NAN,
        f32::NAN,
        "CanSim",
        None,
        1.0,
        ThreePanelModes::default(),
        |_, _| {},
    )
}

pub fn save_mp4_with_trace(
    frames: &[CutawayFrame],
    cmap: ColorMap,
    path: &Path,
    trace: Option<&Trace>,
    mic_z: f32,
    mic_r: f32,
    title: &str,
    wall: Option<Arc<WallOverlay>>,
    speed: f32,
    three_panel: ThreePanelModes,
    mut progress: impl FnMut(usize, usize),
) -> io::Result<()> {
    if frames.is_empty() {
        return Err(io::Error::new(io::ErrorKind::InvalidInput, "no frames"));
    }
    // Target ~28 FPS playback of the recorded transient.
    let target = 96usize;
    let step = (frames.len() / target).max(1);
    let picked: Vec<&CutawayFrame> = frames.iter().step_by(step).collect();
    let total = picked.len().max(1);
    let mut images = Vec::with_capacity(picked.len());
    for (i, f) in picked.iter().enumerate() {
        let overlay = SceneOverlay {
            title: title.to_string(),
            mic_z,
            mic_r,
            wave_t: trace.map(|t| t.t.clone()).unwrap_or_default(),
            wave_p: trace.map(|t| t.p_mic.clone()).unwrap_or_default(),
            min_width: 960,
            wall: wall.clone(),
            three_panel: three_panel.sanitize(),
            ..SceneOverlay::default()
        };
        images.push(render_scene(f, cmap, true, &overlay));
        progress(i + 1, total.saturating_mul(2));
    }
    write_speed_mp4(path, &images, speed, |done, _| {
        progress(total + done, total.saturating_mul(2));
    })
}

/// Stack Can A over Can B for a compare-mode animation.
pub fn save_compare_mp4(
    frames_a: &[CutawayFrame],
    frames_b: &[CutawayFrame],
    cmap: ColorMap,
    path: &Path,
    trace_a: &Trace,
    trace_b: &Trace,
    mic_a: (f32, f32),
    mic_b: (f32, f32),
    wall_a: Option<Arc<WallOverlay>>,
    wall_b: Option<Arc<WallOverlay>>,
    speed: f32,
    three_panel: ThreePanelModes,
    mut progress: impl FnMut(usize, usize),
) -> io::Result<()> {
    if frames_a.is_empty() || frames_b.is_empty() {
        return Err(io::Error::new(io::ErrorKind::InvalidInput, "no frames"));
    }
    let times_a: Vec<f64> = frames_a.iter().map(|f| f.t).collect();
    let times_b: Vec<f64> = frames_b.iter().map(|f| f.t).collect();
    let timeline = crate::compare::merged_timeline(&times_a, &times_b);
    let n = timeline.len().max(1);
    let target = 96usize;
    let step = (n / target).max(1);
    let indices: Vec<usize> = (0..n).step_by(step).collect();
    let total = indices.len().max(1);
    let mut images = Vec::with_capacity(indices.len());
    for (k, &i) in indices.iter().enumerate() {
        let t = timeline.get(i).copied().unwrap_or(0.0);
        let ia_idx = crate::compare::frame_index_at_time(&times_a, t);
        let ib_idx = crate::compare::frame_index_at_time(&times_b, t);
        let fa = &frames_a[ia_idx.min(frames_a.len() - 1)];
        let fb = &frames_b[ib_idx.min(frames_b.len() - 1)];
        let canvas = crate::viz::SharedCanvas::for_frames(fa, fb, 0.00010);
        let ia = render_scene(
            fa,
            cmap,
            true,
            &SceneOverlay {
                title: "Can A".into(),
                mic_z: mic_a.0,
                mic_r: mic_a.1,
                wave_t: trace_a.t.clone(),
                wave_p: trace_a.p_mic.clone(),
                min_width: 960,
                wall: wall_a.clone(),
                canvas: Some(canvas),
                three_panel: three_panel.sanitize(),
                ..SceneOverlay::default()
            },
        );
        let ib = render_scene(
            fb,
            cmap,
            true,
            &SceneOverlay {
                title: "Can B".into(),
                mic_z: mic_b.0,
                mic_r: mic_b.1,
                wave_t: trace_b.t.clone(),
                wave_p: trace_b.p_mic.clone(),
                min_width: 960,
                wall: wall_b.clone(),
                canvas: Some(canvas),
                three_panel: three_panel.sanitize(),
                ..SceneOverlay::default()
            },
        );
        let rgb = if cmap == ColorMap::ThreePanel {
            crate::viz::stack_horizontal(&ia, &ib)
        } else {
            stack_vertical(&ia, &ib)
        };
        images.push(rgb);
        progress(k + 1, total.saturating_mul(2));
    }
    write_speed_mp4(path, &images, speed, |done, _| {
        progress(total + done, total.saturating_mul(2));
    })
}

fn write_speed_mp4(
    path: &Path,
    images: &[RgbImage],
    speed: f32,
    progress: impl FnMut(usize, usize),
) -> io::Result<()> {
    let held = expand_mp4_holds(images, speed);
    let (_hold, duration_ms) = mp4_timing(speed);
    let mut progress = progress;
    if duration_ms == crate::mp4::FRAME_DURATION_MS && held.len() == images.len() {
        write_mp4(path, &held, &mut progress)
    } else {
        write_mp4_timed(path, &held, duration_ms, &mut progress)
    }
}

fn stack_vertical(a: &RgbImage, b: &RgbImage) -> RgbImage {
    let w = a.width().max(b.width());
    let h = a.height() + b.height() + 8;
    let mut img = RgbImage::from_pixel(w, h, Rgb([0x14, 0x14, 0x14]));
    blit(&mut img, a, 0, 0);
    blit(&mut img, b, 0, a.height() + 8);
    img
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

pub fn save_csv(trace: &Trace, path: &Path) -> io::Result<()> {
    save_csv_with_farfield(trace, None, path)
}

/// Write `receivers.csv` and one waveform CSV per extra receiver.
pub fn save_receiver_csvs(
    result: &crate::sim::SimResult,
    dir: &Path,
) -> io::Result<()> {
    if result.farfield.receivers.is_empty() {
        return Ok(());
    }
    fs::create_dir_all(dir)?;
    let mut summary = File::create(dir.join("receivers.csv"))?;
    writeln!(
        summary,
        "name,distance_m,angle_deg,height_m,peak_spl_db,peak_a_db,a_sel_db,bullet_peak_db,quieter_than_bare_a_db"
    )?;
    for (i, rx) in result.farfield.receivers.iter().enumerate() {
        let quieter = result
            .bare_delta
            .as_ref()
            .and_then(|d| d.receivers_a_db.get(i))
            .map(|(_, db)| format!("{db:.3}"))
            .unwrap_or_default();
        let bullet = rx
            .bullet_peak_db
            .map(|db| format!("{db:.3}"))
            .unwrap_or_default();
        writeln!(
            summary,
            "{},{:.4},{:.2},{:.4},{:.3},{:.3},{:.3},{},{}",
            rx.spec.name.replace(',', " "),
            rx.spec.distance_m,
            rx.spec.angle_deg,
            rx.spec.height_m,
            rx.mic.peak_spl_db,
            rx.mic.peak_a_db,
            rx.mic.a_sel_db,
            bullet,
            quieter
        )?;
        let stem = format!("receiver_{i}_{}", rx.spec.name.replace(' ', "_"));
        let mut wave = File::create(dir.join(format!("{stem}.csv")))?;
        writeln!(wave, "t_s,p_Pa,dp_Pa")?;
        for (t, p) in rx.mic.t.iter().zip(rx.mic.p.iter()) {
            writeln!(wave, "{t:.8e},{p:.6},{:.6}", p - crate::gas::P_AMB)?;
        }
    }
    Ok(())
}

pub fn save_csv_with_farfield(
    trace: &Trace,
    result: Option<&crate::sim::SimResult>,
    path: &Path,
) -> io::Result<()> {
    if let Some(dir) = path.parent() {
        if !dir.as_os_str().is_empty() {
            fs::create_dir_all(dir)?;
        }
    }
    let mut f = File::create(path)?;
    writeln!(
        f,
        "t_s,p_mic_Pa,dp_mic_Pa,p_breech_Pa,v_exit_m_s,p_1m_Pa,p_ear_Pa"
    )?;
    let far = result.map(|r| &r.farfield);
    for i in 0..trace.t.len() {
        let t = trace.t[i];
        let p1 = far
            .map(|ff| interp_far(&ff.mic_1m.t, &ff.mic_1m.p, t))
            .unwrap_or(crate::gas::P_AMB);
        let pe = far
            .map(|ff| interp_far(&ff.mic_ear.t, &ff.mic_ear.p, t))
            .unwrap_or(crate::gas::P_AMB);
        writeln!(
            f,
            "{:.8e},{:.6},{:.6},{:.6},{:.4},{:.6},{:.6}",
            t,
            trace.p_mic[i],
            trace.p_mic[i] - crate::gas::P_AMB,
            trace.p_breech[i],
            trace.v_exit[i],
            p1,
            pe
        )?;
    }
    if let Some(result) = result {
        writeln!(f)?;
        writeln!(f, "metric,near,far_1m,shooter_ear")?;
        writeln!(
            f,
            "peak_spl_db,{:.3},{:.3},{:.3}",
            result.metrics.peak_spl_db,
            result.farfield.mic_1m.peak_spl_db,
            result.farfield.mic_ear.peak_spl_db
        )?;
        writeln!(
            f,
            "peak_a_db,{:.3},{:.3},{:.3}",
            result.metrics.peak_a_db,
            result.farfield.mic_1m.peak_a_db,
            result.farfield.mic_ear.peak_a_db
        )?;
        writeln!(
            f,
            "a_sel_db,{:.3},{:.3},{:.3}",
            result.metrics.a_sel_db,
            result.farfield.mic_1m.a_sel_db,
            result.farfield.mic_ear.a_sel_db
        )?;
        if let (Some(bare), Some(d)) = (&result.bare, &result.bare_delta) {
            writeln!(f)?;
            writeln!(f, "bare_baseline,near,far_1m,shooter_ear")?;
            writeln!(
                f,
                "bare_peak_spl_db,{:.3},{:.3},{:.3}",
                bare.metrics.peak_spl_db,
                bare.farfield.mic_1m.peak_spl_db,
                bare.farfield.mic_ear.peak_spl_db
            )?;
            writeln!(
                f,
                "bare_peak_a_db,{:.3},{:.3},{:.3}",
                bare.metrics.peak_a_db,
                bare.farfield.mic_1m.peak_a_db,
                bare.farfield.mic_ear.peak_a_db
            )?;
            writeln!(
                f,
                "quieter_than_bare_spl_db,{:.3},{:.3},{:.3}",
                d.near_spl_db, d.m1_spl_db, d.ear_spl_db
            )?;
            writeln!(
                f,
                "quieter_than_bare_a_db,{:.3},{:.3},{:.3}",
                d.near_a_db, d.m1_a_db, d.ear_a_db
            )?;
        }
        if result.farfield.too_short {
            writeln!(f, "warning,{}", result.farfield.warning.replace(',', ";"))?;
        }
    }
    Ok(())
}

fn interp_far(t: &[f64], p: &[f64], ti: f64) -> f64 {
    if t.is_empty() || p.is_empty() {
        return crate::gas::P_AMB;
    }
    if ti <= t[0] {
        return p[0];
    }
    if ti >= *t.last().unwrap() {
        return *p.last().unwrap();
    }
    let mut j = 0usize;
    while j + 1 < t.len() && t[j + 1] < ti {
        j += 1;
    }
    let u = ((ti - t[j]) / (t[j + 1] - t[j]).max(1e-12)).clamp(0.0, 1.0);
    p[j] * (1.0 - u) + p[j + 1] * u
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mp4::{self, validate_mp4_bytes};
    use std::time::{SystemTime, UNIX_EPOCH};

    #[test]
    fn mp4_export_roundtrip_from_synthetic_rgb() {
        let frames: Vec<RgbImage> = (0..4)
            .map(|i| RgbImage::from_pixel(80, 46, Rgb([30, 40 + i * 20, 90])))
            .collect();
        let stamp = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let path = std::env::temp_dir().join(format!("cansim_mp4_test_{stamp}.mp4"));
        mp4::write_mp4(&path, &frames, |_, _| {}).expect("write mp4");
        let data = fs::read(&path).expect("read mp4");
        let _ = fs::remove_file(&path);
        assert!(data.len() > 0);
        validate_mp4_bytes(&data).expect("valid mp4");
    }

    fn tiny_frame() -> CutawayFrame {
        let n = 10 * 5;
        CutawayFrame {
            nz: 10,
            nr: 5,
            z0: 0.0,
            dz: 0.001,
            dr: 0.001,
            solid: vec![false; n],
            rho: vec![1.2; n],
            p: vec![125_000.0; n],
            u: vec![45.0; n],
            v: vec![0.0; n],
            speed: vec![45.0; n],
            mach: vec![0.13; n],
            temp: vec![305.0; n],
            t: 0.0002,
            bullet_nose_m: None,
            bullet_len_m: 0.0,
            bullet_radius_m: 0.0,
        }
    }

    #[test]
    fn three_panel_png_export_uses_the_chosen_slot_modes() {
        let frames = vec![tiny_frame()];
        let stamp = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let default_dir = std::env::temp_dir().join(format!("cansim_3p_default_{stamp}"));
        let custom_dir = std::env::temp_dir().join(format!("cansim_3p_custom_{stamp}"));
        save_png_sequence_with_modes(
            &frames,
            ColorMap::ThreePanel,
            &default_dir,
            None,
            ThreePanelModes::default(),
        )
        .expect("default 3-panel png");
        save_png_sequence_with_modes(
            &frames,
            ColorMap::ThreePanel,
            &custom_dir,
            None,
            ThreePanelModes {
                panels: [
                    ColorMap::Temperature,
                    ColorMap::Mach,
                    ColorMap::Overpressure,
                ],
            },
        )
        .expect("custom 3-panel png");
        let default_png = fs::read(default_dir.join("frame_0000.png")).expect("default png");
        let custom_png = fs::read(custom_dir.join("frame_0000.png")).expect("custom png");
        let _ = fs::remove_dir_all(&default_dir);
        let _ = fs::remove_dir_all(&custom_dir);
        assert_ne!(
            default_png, custom_png,
            "custom 3-Panel PNG export must follow the chosen slot modes"
        );
    }

    #[test]
    fn slow_motion_mp4_keeps_a_positive_frame_rate() {
        let frames: Vec<RgbImage> = (0..3)
            .map(|i| RgbImage::from_pixel(64, 48, Rgb([40, 50 + i * 20, 80])))
            .collect();
        for speed in [0.02f32, 0.05] {
            let held = crate::playback::expand_mp4_holds(&frames, speed);
            let (_hold, duration_ms) = crate::playback::mp4_timing(speed);
            assert!(duration_ms >= 1, "{speed}× MP4 duration must stay positive");
            assert!(held.len() >= frames.len());
            let stamp = SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .unwrap()
                .as_nanos();
            let path = std::env::temp_dir().join(format!("cansim_mp4_slow_{speed}_{stamp}.mp4"));
            mp4::write_mp4_timed(&path, &held, duration_ms, &mut |_, _| {})
                .expect("write slow mp4");
            let data = fs::read(&path).expect("read slow mp4");
            let _ = fs::remove_file(&path);
            validate_mp4_bytes(&data).expect("valid slow-motion mp4");
        }
    }
}
