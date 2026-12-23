//! Colormaps and cutaway rasterization for live view, PNG, and GIF export.

use crate::gas::{sound_speed, Prim, GAMMA_AIR, P_AMB};
use image::{Rgb, RgbImage};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ColorMap {
    Pressure,
    LogPressure,
    Velocity,
    Mach,
    Temperature,
}

impl ColorMap {
    pub const ALL: [ColorMap; 5] = [
        ColorMap::Pressure,
        ColorMap::LogPressure,
        ColorMap::Velocity,
        ColorMap::Mach,
        ColorMap::Temperature,
    ];

    pub fn label(self) -> &'static str {
        match self {
            ColorMap::Pressure => "Pressure (bar)",
            ColorMap::LogPressure => "Log pressure / Schlieren",
            ColorMap::Velocity => "Velocity (m/s)",
            ColorMap::Mach => "Mach number",
            ColorMap::Temperature => "Temperature (K)",
        }
    }
}

#[derive(Clone, Debug)]
pub struct CutawayFrame {
    pub nz: usize,
    pub nr: usize,
    pub z0: f32,
    pub dz: f32,
    pub dr: f32,
    pub solid: Vec<bool>,
    pub p: Vec<f32>,
    pub speed: Vec<f32>,
    pub mach: Vec<f32>,
    pub temp: Vec<f32>,
    pub t: f64,
}

impl CutawayFrame {
    pub fn from_axi(
        field: &crate::axi::Field2D,
        gamma: f64,
        t: f64,
    ) -> Self {
        let n = field.nz * field.nr;
        let mut p = vec![0.0f32; n];
        let mut speed = vec![0.0f32; n];
        let mut mach = vec![0.0f32; n];
        let mut temp = vec![0.0f32; n];
        for i in 0..n {
            let w = field.w[i];
            p[i] = w.p as f32;
            speed[i] = w.speed() as f32;
            mach[i] = w.mach(gamma) as f32;
            temp[i] = crate::gas::temperature(w.rho, w.p) as f32;
        }
        Self {
            nz: field.nz,
            nr: field.nr,
            z0: field.z0 as f32,
            dz: field.dz as f32,
            dr: field.dr as f32,
            solid: field.solid.clone(),
            p,
            speed,
            mach,
            temp,
            t,
        }
    }

    pub fn from_3d_slice(field: &crate::euler3d::Field3D, gamma: f64, t: f64) -> Self {
        // y ≈ 0 plane, x from 0..nx mapped as signed radius display: full diameter.
        let nx = field.nx;
        let nz = field.nz;
        let j = field.ny / 2;
        let n = nz * nx;
        let mut solid = vec![false; n];
        let mut p = vec![0.0f32; n];
        let mut speed = vec![0.0f32; n];
        let mut mach = vec![0.0f32; n];
        let mut temp = vec![0.0f32; n];
        for k in 0..nz {
            for i in 0..nx {
                let id3 = field.idx(i, j, k);
                let id = k * nx + i;
                solid[id] = field.solid[id3];
                let w = field.w[id3];
                p[id] = w.p as f32;
                speed[id] = w.speed() as f32;
                mach[id] = w.mach(gamma) as f32;
                temp[id] = crate::gas::temperature(w.rho, w.p) as f32;
            }
        }
        Self {
            nz,
            nr: nx,
            z0: field.origin[2] as f32,
            dz: field.dx as f32,
            dr: field.dx as f32,
            solid,
            p,
            speed,
            mach,
            temp,
            t,
        }
    }

    fn scalar(&self, i: usize, cmap: ColorMap) -> f32 {
        match cmap {
            ColorMap::Pressure => self.p[i] / 1.0e5,
            ColorMap::LogPressure => {
                let dp = (self.p[i] as f64 - P_AMB).abs().max(1.0);
                (dp.log10()) as f32
            }
            ColorMap::Velocity => self.speed[i],
            ColorMap::Mach => self.mach[i],
            ColorMap::Temperature => self.temp[i],
        }
    }

    fn range(&self, cmap: ColorMap) -> (f32, f32) {
        match cmap {
            ColorMap::Pressure => (0.8, 8.0),
            ColorMap::LogPressure => (1.5, 5.5),
            ColorMap::Velocity => (0.0, 700.0),
            ColorMap::Mach => (0.0, 2.0),
            ColorMap::Temperature => (280.0, 1800.0),
        }
    }
}

pub fn render_cutaway(frame: &CutawayFrame, cmap: ColorMap, scale: u32, mirror: bool) -> RgbImage {
    let rows = if mirror { frame.nr * 2 } else { frame.nr };
    let w = frame.nz as u32 * scale;
    let h = rows as u32 * scale;
    let mut img = RgbImage::from_pixel(w.max(1), h.max(1), Rgb([12, 14, 18]));
    let (lo, hi) = frame.range(cmap);
    for iz in 0..frame.nz {
        for ir in 0..frame.nr {
            let id = iz * frame.nr + ir;
            let color = if frame.solid[id] {
                Rgb([46, 50, 58])
            } else {
                let v = ((frame.scalar(id, cmap) - lo) / (hi - lo).max(1e-6)).clamp(0.0, 1.0);
                turbo(v)
            };
            let paint = |img: &mut RgbImage, x0: u32, y0: u32| {
                for dy in 0..scale {
                    for dx in 0..scale {
                        let x = x0 + dx;
                        let y = y0 + dy;
                        if x < img.width() && y < img.height() {
                            img.put_pixel(x, y, color);
                        }
                    }
                }
            };
            if mirror {
                // +r upward from centre, -r downward. Image y grows downward.
                let y_up = (frame.nr - 1 - ir) as u32 * scale;
                let y_dn = (frame.nr + ir) as u32 * scale;
                paint(&mut img, iz as u32 * scale, y_up);
                paint(&mut img, iz as u32 * scale, y_dn);
            } else {
                let y = (frame.nr - 1 - ir) as u32 * scale;
                paint(&mut img, iz as u32 * scale, y);
            }
        }
    }
    img
}

pub fn render_mask_preview(mask: &crate::mesh::Mask2D, scale: u32) -> RgbImage {
    let w = mask.nz as u32 * scale;
    let h = mask.nr as u32 * 2 * scale;
    let mut img = RgbImage::from_pixel(w.max(1), h.max(1), Rgb([18, 22, 28]));
    for iz in 0..mask.nz {
        for ir in 0..mask.nr {
            let solid = mask.is_solid(iz, ir);
            let color = if solid {
                Rgb([70, 76, 88])
            } else {
                Rgb([28, 92, 120])
            };
            let y_up = (mask.nr - 1 - ir) as u32 * scale;
            let y_dn = (mask.nr + ir) as u32 * scale;
            for dy in 0..scale {
                for dx in 0..scale {
                    img.put_pixel(iz as u32 * scale + dx, y_up + dy, color);
                    img.put_pixel(iz as u32 * scale + dx, y_dn + dy, color);
                }
            }
        }
    }
    img
}

fn turbo(t: f32) -> Rgb<u8> {
    // Compact turbo-like polynomial.
    let t = t.clamp(0.0, 1.0);
    let r = (34.0 + t * (900.0 * t * (1.4 - t) + 80.0)).clamp(0.0, 255.0);
    let g = (12.0 + 280.0 * t * (1.0 - 0.35 * t)).clamp(0.0, 255.0);
    let b = (80.0 + 200.0 * (1.0 - t) * (0.4 + t)).clamp(0.0, 255.0);
    Rgb([r as u8, g as u8, b as u8])
}

pub fn draw_waveform(
    img: &mut RgbImage,
    t: &[f64],
    p: &[f64],
    x0: u32,
    y0: u32,
    w: u32,
    h: u32,
    color: Rgb<u8>,
) {
    if t.len() < 2 || w < 2 || h < 2 {
        return;
    }
    let t0 = t[0];
    let t1 = *t.last().unwrap();
    let mut pmin = f64::INFINITY;
    let mut pmax = f64::NEG_INFINITY;
    for &v in p {
        pmin = pmin.min(v);
        pmax = pmax.max(v);
    }
    if (pmax - pmin).abs() < 1.0 {
        pmax = pmin + 1.0;
    }
    let mut prev: Option<(u32, u32)> = None;
    for i in 0..t.len() {
        let x = x0 + (((t[i] - t0) / (t1 - t0).max(1e-12)) * (w - 1) as f64) as u32;
        let yn = ((p[i] - pmin) / (pmax - pmin)).clamp(0.0, 1.0);
        let y = y0 + h - 1 - (yn * (h - 1) as f64) as u32;
        if let Some((px, py)) = prev {
            line(img, px, py, x, y, color);
        }
        prev = Some((x, y));
    }
}

fn line(img: &mut RgbImage, x0: u32, y0: u32, x1: u32, y1: u32, color: Rgb<u8>) {
    let mut x0 = x0 as i32;
    let mut y0 = y0 as i32;
    let x1 = x1 as i32;
    let y1 = y1 as i32;
    let dx = (x1 - x0).abs();
    let sx = if x0 < x1 { 1 } else { -1 };
    let dy = -(y1 - y0).abs();
    let sy = if y0 < y1 { 1 } else { -1 };
    let mut err = dx + dy;
    loop {
        if x0 >= 0 && y0 >= 0 && (x0 as u32) < img.width() && (y0 as u32) < img.height() {
            img.put_pixel(x0 as u32, y0 as u32, color);
        }
        if x0 == x1 && y0 == y1 {
            break;
        }
        let e2 = 2 * err;
        if e2 >= dy {
            err += dy;
            x0 += sx;
        }
        if e2 <= dx {
            err += dx;
            y0 += sy;
        }
    }
}

#[allow(dead_code)]
fn _keep_imports() {
    let _ = sound_speed(1.0, 1.0, GAMMA_AIR);
    let _ = Prim::ambient();
}
