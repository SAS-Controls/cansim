//! PNG, GIF, and CSV export helpers.

use crate::metrics::Trace;
use crate::viz::{render_scene, ColorMap, CutawayFrame, SceneOverlay};
use image::codecs::gif::{GifEncoder, Repeat};
use image::{Delay, Frame, RgbImage};
use std::fs::{self, File};
use std::io::{self, Write};
use std::path::Path;

pub fn save_png(img: &RgbImage, path: &Path) -> io::Result<()> {
    if let Some(dir) = path.parent() {
        fs::create_dir_all(dir)?;
    }
    img.save(path)
        .map_err(|e| io::Error::new(io::ErrorKind::Other, e))
}

fn overlay_for(frame: &CutawayFrame, title: &str, min_width: u32) -> SceneOverlay {
    SceneOverlay {
        title: title.to_string(),
        mic_z: f32::NAN,
        mic_r: f32::NAN,
        wave_t: Vec::new(),
        wave_p: Vec::new(),
        min_width,
    }
    .with_time(frame)
}

impl SceneOverlay {
    fn with_time(self, _frame: &CutawayFrame) -> Self {
        self
    }
}

pub fn save_png_sequence(frames: &[CutawayFrame], cmap: ColorMap, dir: &Path) -> io::Result<()> {
    fs::create_dir_all(dir)?;
    for (i, f) in frames.iter().enumerate() {
        let img = render_scene(f, cmap, true, &overlay_for(f, cmap.label(), 960));
        save_png(&img, &dir.join(format!("frame_{i:04}.png")))?;
    }
    Ok(())
}

pub fn save_gif(frames: &[CutawayFrame], cmap: ColorMap, path: &Path) -> io::Result<()> {
    save_gif_with_trace(frames, cmap, path, None, f32::NAN, f32::NAN, "CanSim")
}

pub fn save_gif_with_trace(
    frames: &[CutawayFrame],
    cmap: ColorMap,
    path: &Path,
    trace: Option<&Trace>,
    mic_z: f32,
    mic_r: f32,
    title: &str,
) -> io::Result<()> {
    if frames.is_empty() {
        return Err(io::Error::new(io::ErrorKind::InvalidInput, "no frames"));
    }
    if let Some(dir) = path.parent() {
        fs::create_dir_all(dir)?;
    }
    let file = File::create(path)?;
    let mut enc = GifEncoder::new(file);
    enc.set_repeat(Repeat::Infinite)
        .map_err(|e| io::Error::new(io::ErrorKind::Other, e))?;
    // Target ~28 FPS playback of the recorded transient.
    let target = 96usize;
    let step = (frames.len() / target).max(1);
    for f in frames.iter().step_by(step) {
        let overlay = SceneOverlay {
            title: title.to_string(),
            mic_z,
            mic_r,
            wave_t: trace.map(|t| t.t.clone()).unwrap_or_default(),
            wave_p: trace.map(|t| t.p_mic.clone()).unwrap_or_default(),
            min_width: 960,
        };
        let rgb = render_scene(f, cmap, true, &overlay);
        let rgba = image::DynamicImage::ImageRgb8(rgb).into_rgba8();
        let frame = Frame::from_parts(rgba, 0, 0, Delay::from_numer_denom_ms(36, 1));
        enc.encode_frame(frame)
            .map_err(|e| io::Error::new(io::ErrorKind::Other, e))?;
    }
    Ok(())
}

pub fn save_csv(trace: &Trace, path: &Path) -> io::Result<()> {
    if let Some(dir) = path.parent() {
        fs::create_dir_all(dir)?;
    }
    let mut f = File::create(path)?;
    writeln!(f, "t_s,p_mic_Pa,dp_mic_Pa,p_breech_Pa,v_exit_m_s")?;
    for i in 0..trace.t.len() {
        writeln!(
            f,
            "{:.8e},{:.6},{:.6},{:.6},{:.4}",
            trace.t[i],
            trace.p_mic[i],
            trace.p_mic[i] - crate::gas::P_AMB,
            trace.p_breech[i],
            trace.v_exit[i]
        )?;
    }
    Ok(())
}
