//! PNG, GIF, and CSV export helpers.

use crate::metrics::Trace;
use crate::viz::{render_cutaway, ColorMap, CutawayFrame};
use image::codecs::gif::{GifEncoder, Repeat};
use image::{Delay, Frame, RgbImage};
use std::fs::{self, File};
use std::io::{self, Write};
use std::path::Path;

pub fn save_png(img: &RgbImage, path: &Path) -> io::Result<()> {
    if let Some(dir) = path.parent() {
        fs::create_dir_all(dir)?;
    }
    img.save(path).map_err(|e| io::Error::new(io::ErrorKind::Other, e))
}

pub fn save_png_sequence(frames: &[CutawayFrame], cmap: ColorMap, dir: &Path) -> io::Result<()> {
    fs::create_dir_all(dir)?;
    for (i, f) in frames.iter().enumerate() {
        let img = render_cutaway(f, cmap, 2, true);
        save_png(&img, &dir.join(format!("frame_{i:04}.png")))?;
    }
    Ok(())
}

pub fn save_gif(frames: &[CutawayFrame], cmap: ColorMap, path: &Path) -> io::Result<()> {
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
    let step = (frames.len() / 48).max(1);
    for f in frames.iter().step_by(step) {
        let rgb = render_cutaway(f, cmap, 2, true);
        let rgba = image::DynamicImage::ImageRgb8(rgb).into_rgba8();
        let frame = Frame::from_parts(rgba, 0, 0, Delay::from_numer_denom_ms(60, 1));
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
    writeln!(f, "t_s,p_mic_Pa,p_breech_Pa,v_exit_m_s")?;
    for i in 0..trace.t.len() {
        writeln!(
            f,
            "{:.8e},{:.6},{:.6},{:.4}",
            trace.t[i], trace.p_mic[i], trace.p_breech[i], trace.v_exit[i]
        )?;
    }
    Ok(())
}
