//! ParaView-style colormaps, numerical Schlieren, and engineering overlays.

use crate::gas::{sound_speed, Prim, GAMMA_AIR, P_AMB};
use image::{Rgb, RgbImage};
use rayon::prelude::*;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ColorMap {
    OpenFoamPro,
    Velocity,
    Mach,
    LogOverpressure,
    Pressure,
    Temperature,
    Schlieren,
    Overpressure,
    ThreePanel,
}

impl ColorMap {
    pub const ALL: [ColorMap; 9] = [
        ColorMap::OpenFoamPro,
        ColorMap::Velocity,
        ColorMap::Mach,
        ColorMap::LogOverpressure,
        ColorMap::Pressure,
        ColorMap::Temperature,
        ColorMap::Schlieren,
        ColorMap::Overpressure,
        ColorMap::ThreePanel,
    ];

    pub fn label(self) -> &'static str {
        match self {
            ColorMap::OpenFoamPro => "OpenFOAM Pro",
            ColorMap::Velocity => "Velocity (m/s)",
            ColorMap::Mach => "Mach number",
            ColorMap::LogOverpressure => "Log overpressure",
            ColorMap::Pressure => "Pressure (bar)",
            ColorMap::Temperature => "Temperature (K)",
            ColorMap::Schlieren => "Numerical Schlieren",
            ColorMap::Overpressure => "Overpressure Δp",
            ColorMap::ThreePanel => "3-Panel (Press / Vel / Schlieren)",
        }
    }

    pub fn unit(self) -> &'static str {
        match self {
            ColorMap::OpenFoamPro | ColorMap::Velocity => "m/s",
            ColorMap::Mach => "Mach",
            ColorMap::LogOverpressure => "log10(dp Pa)",
            ColorMap::Pressure => "log10(dp Pa)",
            ColorMap::Temperature => "K",
            ColorMap::Schlieren => "grad rho",
            ColorMap::Overpressure => "bar",
            ColorMap::ThreePanel => "3-panel",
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
    pub rho: Vec<f32>,
    pub p: Vec<f32>,
    pub u: Vec<f32>,
    pub v: Vec<f32>,
    pub speed: Vec<f32>,
    pub mach: Vec<f32>,
    pub temp: Vec<f32>,
    pub t: f64,
}

#[derive(Clone, Debug)]
pub struct SceneOverlay {
    pub title: String,
    pub mic_z: f32,
    pub mic_r: f32,
    pub wave_t: Vec<f64>,
    pub wave_p: Vec<f64>,
    pub min_width: u32,
    pub wall: Option<std::sync::Arc<crate::walls::WallOverlay>>,
    /// Overrides the colorbar caption when non-empty.
    pub colorbar_caption: String,
    /// Tighter footer for stacked multi-panel views.
    pub compact: bool,
}

impl Default for SceneOverlay {
    fn default() -> Self {
        Self {
            title: String::new(),
            mic_z: f32::NAN,
            mic_r: f32::NAN,
            wave_t: Vec::new(),
            wave_p: Vec::new(),
            min_width: 960,
            wall: None,
            colorbar_caption: String::new(),
            compact: false,
        }
    }
}

impl CutawayFrame {
    pub fn from_axi(field: &crate::axi::Field2D, gamma: f64, t: f64) -> Self {
        let n = field.nz * field.nr;
        let mut rho = vec![0.0f32; n];
        let mut p = vec![0.0f32; n];
        let mut u = vec![0.0f32; n];
        let mut v = vec![0.0f32; n];
        let mut speed = vec![0.0f32; n];
        let mut mach = vec![0.0f32; n];
        let mut temp = vec![0.0f32; n];
        for i in 0..n {
            let w = field.w[i];
            rho[i] = w.rho as f32;
            p[i] = w.p as f32;
            u[i] = w.u as f32;
            v[i] = w.v as f32;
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
            rho,
            p,
            u,
            v,
            speed,
            mach,
            temp,
            t,
        }
    }

    pub fn from_3d_slice(field: &crate::euler3d::Field3D, gamma: f64, t: f64) -> Self {
        Self::from_3d_cut(field, gamma, t, false)
    }

    /// Radial half of a 3D midplane cut.
    ///
    /// The solver slice already spans both sides of the bore. The viewport
    /// mirrors a radial frame, so this keeps only the axis-to-wall half.
    /// `yz_plane` cuts the X midplane and walks radius along Y; otherwise the
    /// cut is the Y midplane and radius walks along X.
    pub fn from_3d_cut(
        field: &crate::euler3d::Field3D,
        gamma: f64,
        t: f64,
        yz_plane: bool,
    ) -> Self {
        let dx = field.dx;
        let (n_across, origin_across) = if yz_plane {
            (field.ny, field.origin[1])
        } else {
            (field.nx, field.origin[0])
        };
        // Floor matches the solver cell that contains the bore axis.
        let center = (((0.0 - origin_across) / dx).floor() as isize)
            .clamp(0, n_across as isize - 1) as usize;
        let plane = if yz_plane {
            (((0.0 - field.origin[0]) / dx).floor() as isize).clamp(0, field.nx as isize - 1) as usize
        } else {
            (((0.0 - field.origin[1]) / dx).floor() as isize).clamp(0, field.ny as isize - 1) as usize
        };
        let nr = (n_across - center).max(1);
        let nz = field.nz;
        let n = nz * nr;
        let mut solid = vec![false; n];
        let mut rho = vec![0.0f32; n];
        let mut p = vec![0.0f32; n];
        let mut u = vec![0.0f32; n];
        let mut v = vec![0.0f32; n];
        let mut speed = vec![0.0f32; n];
        let mut mach = vec![0.0f32; n];
        let mut temp = vec![0.0f32; n];
        for k in 0..nz {
            for ir in 0..nr {
                let across = (center + ir).min(n_across - 1);
                let id3 = if yz_plane {
                    field.idx(plane, across, k)
                } else {
                    field.idx(across, plane, k)
                };
                let id = k * nr + ir;
                solid[id] = field.solid[id3];
                let w = field.w[id3];
                rho[id] = w.rho as f32;
                p[id] = w.p as f32;
                u[id] = w.w as f32;
                v[id] = if yz_plane { w.v as f32 } else { w.u as f32 };
                speed[id] = w.speed() as f32;
                mach[id] = w.mach(gamma) as f32;
                temp[id] = crate::gas::temperature(w.rho, w.p) as f32;
            }
        }
        Self {
            nz,
            nr,
            z0: field.origin[2] as f32,
            dz: dx as f32,
            dr: dx as f32,
            solid,
            rho,
            p,
            u,
            v,
            speed,
            mach,
            temp,
            t,
        }
    }

    fn idx(&self, iz: usize, ir: usize) -> usize {
        iz * self.nr + ir
    }

    fn percentile_speed(&self, q: f32) -> f32 {
        let mut vals: Vec<f32> = self
            .speed
            .iter()
            .zip(self.solid.iter())
            .filter_map(|(s, solid)| if *solid { None } else { Some(*s) })
            .collect();
        if vals.is_empty() {
            return 1.0;
        }
        vals.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        let i = ((vals.len() as f32 - 1.0) * q).round() as usize;
        vals[i.min(vals.len() - 1)].max(40.0)
    }

    fn max_grad_rho(&self) -> f32 {
        let mut m: f32 = 1e-6;
        for iz in 1..self.nz.saturating_sub(1) {
            for ir in 1..self.nr.saturating_sub(1) {
                let id = self.idx(iz, ir);
                if self.solid[id] {
                    continue;
                }
                m = m.max(self.grad_rho(iz, ir));
            }
        }
        m
    }

    fn grad_rho(&self, iz: usize, ir: usize) -> f32 {
        let rho = |z: usize, r: usize| -> f32 {
            let id = self.idx(z.min(self.nz - 1), r.min(self.nr - 1));
            if self.solid[id] {
                self.rho[self.idx(iz, ir)]
            } else {
                self.rho[id]
            }
        };
        let dz = (rho(iz + 1, ir) - rho(iz.saturating_sub(1), ir)) / (2.0 * self.dz.max(1e-6));
        let dr = (rho(iz, (ir + 1).min(self.nr - 1)) - rho(iz, ir.saturating_sub(1)))
            / (2.0 * self.dr.max(1e-6));
        (dz * dz + dr * dr).sqrt()
    }

    fn view_nr(&self) -> usize {
        // Crop unused far-field so the can fills the frame even if the mic
        // sits farther out. Keep enough exterior for the muzzle plume.
        let r_keep = 0.078f32;
        let nr = ((r_keep / self.dr.max(1e-6)).ceil() as usize).clamp(8, self.nr);
        nr
    }
}

pub fn render_cutaway(frame: &CutawayFrame, cmap: ColorMap, scale: u32, mirror: bool) -> RgbImage {
    let mut overlay = SceneOverlay::default();
    overlay.min_width = (frame.nz as u32 * scale.max(1)).max(320);
    render_scene(frame, cmap, mirror, &overlay)
}

pub fn render_scene(
    frame: &CutawayFrame,
    cmap: ColorMap,
    mirror: bool,
    overlay: &SceneOverlay,
) -> RgbImage {
    if cmap == ColorMap::ThreePanel {
        return render_three_panel(frame, mirror, overlay);
    }
    let nr = frame.view_nr();
    let rows = if mirror { nr * 2 } else { nr };
    let pad_l = 18u32;
    let cbar_w = 210u32;
    let wave_h = if overlay.wave_t.len() > 1 {
        92u32
    } else if overlay.compact {
        8u32
    } else {
        18u32
    };
    let crisp = overlay.wall.is_some();
    let (field_w, field_h, scale, pitch) = if crisp {
        let z_span = frame.nz as f32 * frame.dz;
        let r_span = nr as f32 * frame.dr;
        // Match the STL wall mask so a 1 px edge is not skipped by a coarser display pitch.
        let pitch = overlay
            .wall
            .as_ref()
            .map(|w| w.dz)
            .unwrap_or(0.00008)
            .max(1e-6);
        let field_w = ((z_span / pitch).round() as u32).clamp(480, 4800);
        let pitch = z_span / field_w as f32;
        let rows_f = if mirror { 2.0 } else { 1.0 };
        let field_h = ((rows_f * r_span / pitch).round() as u32).max(8);
        (field_w, field_h, 1u32, pitch)
    } else {
        let inner_w = frame.nz as u32;
        let inner_h = rows as u32;
        let mut scale = 1u32;
        while pad_l + inner_w * scale + cbar_w + 16 < overlay.min_width.max(640) && scale < 6 {
            scale += 1;
        }
        (inner_w * scale, inner_h * scale, scale, frame.dz / scale.max(1) as f32)
    };
    let w = pad_l + field_w + cbar_w + 18;
    // Scale overlay text with the canvas so titles stay readable after the
    // viewport fits a large high-resolution frame into the window.
    let text_scale = overlay_text_scale(w);
    let pad_t = 12 + 9 * text_scale;
    let pad_b = 16 + 8 * text_scale + wave_h;
    let h = pad_t + field_h + pad_b;
    let mut img = RgbImage::from_pixel(w.max(1), h.max(1), Rgb([0x14, 0x14, 0x14]));

    let v_ref = frame.percentile_speed(0.992);
    let gmax = frame.max_grad_rho();
    let (lo, hi) = legend_range(frame, cmap, v_ref);

    if let Some(wall) = overlay.wall.as_ref() {
        paint_crisp_field(
            &mut img, frame, wall, cmap, mirror, nr, pad_l, pad_t, field_w, field_h, pitch, v_ref,
            gmax, lo, hi,
        );
    } else {
        for iz in 0..frame.nz {
            for ir in 0..nr {
                let id = frame.idx(iz, ir);
                let color = if frame.solid[id] {
                    solid_color(frame, iz, ir, nr)
                } else {
                    cell_color(frame, iz, ir, cmap, v_ref, gmax, lo, hi)
                };
                paint_cell(&mut img, pad_l, pad_t, iz, ir, nr, scale, mirror, color);
            }
        }
    }

    // Mic crosshair if it falls inside the cropped view.
    if overlay.mic_z.is_finite() && overlay.mic_r.is_finite() {
        let iz = ((overlay.mic_z - frame.z0) / frame.dz).round() as i32;
        let ir = (overlay.mic_r / frame.dr).round() as i32;
        if iz >= 0 && (iz as usize) < frame.nz && ir >= 0 && (ir as usize) < nr {
            let x = if crisp {
                pad_l + (((overlay.mic_z - frame.z0) / pitch).round() as i32).max(0) as u32
            } else {
                pad_l + iz as u32 * scale + scale / 2
            };
            let y_up = if crisp {
                let r_span = nr as f32 * frame.dr;
                pad_t + (((r_span - overlay.mic_r) / pitch).round() as i32).max(0) as u32
            } else {
                pad_t + (nr as u32 - 1 - ir as u32) * scale + scale / 2
            };
            crosshair(&mut img, x, y_up, Rgb([0xE8, 0x72, 0x2A]));
            if mirror {
                let y_dn = if crisp {
                    let r_span = nr as f32 * frame.dr;
                    pad_t + (((r_span + overlay.mic_r) / pitch).round() as i32).max(0) as u32
                } else {
                    pad_t + (nr as u32 + ir as u32) * scale + scale / 2
                };
                crosshair(&mut img, x, y_dn, Rgb([0xE8, 0x72, 0x2A]));
            }
        }
    }

    let title = if overlay.title.is_empty() {
        format!("{}   t = {:.2} ms", cmap.label(), frame.t * 1e3)
    } else {
        format!("{}   t = {:.2} ms", overlay.title, frame.t * 1e3)
    };
    draw_text(
        &mut img,
        12,
        8,
        &title,
        Rgb([0xEA, 0xEA, 0xEA]),
        text_scale,
    );
    if !overlay.compact {
        draw_text(
            &mut img,
            12,
            pad_t + field_h + 4,
            &format!("z  {:.0} mm", frame.nz as f32 * frame.dz * 1000.0),
            Rgb([0x99, 0x99, 0x99]),
            text_scale.saturating_sub(1).max(2),
        );
    }

    // Scale bar: 20 mm.
    let bar_mm = 20.0f32;
    let bar_px = if crisp {
        ((bar_mm / 1000.0) / pitch).round() as u32
    } else {
        ((bar_mm / 1000.0) / frame.dz * scale as f32).round() as u32
    };
    let label_scale = text_scale.saturating_sub(1).max(2);
    let bx = pad_l + 8;
    let by = pad_t + field_h - (10 + 8 * label_scale);
    fill_rect(
        &mut img,
        bx,
        by,
        bar_px.max(8),
        (2 * label_scale).max(3),
        Rgb([0xEA, 0xEA, 0xEA]),
    );
    draw_text(
        &mut img,
        bx,
        by.saturating_sub(4 + 7 * label_scale),
        "20 mm",
        Rgb([0xEA, 0xEA, 0xEA]),
        label_scale,
    );

    let caption = if overlay.colorbar_caption.is_empty() {
        cmap.unit()
    } else {
        overlay.colorbar_caption.as_str()
    };
    draw_colorbar(
        &mut img,
        pad_l + field_w + 10,
        pad_t,
        16,
        field_h,
        cmap,
        lo,
        hi,
        caption,
        2,
    );

    if overlay.wave_t.len() > 1 {
        let y0 = pad_t + field_h + 10 + 8 * text_scale;
        fill_rect(
            &mut img,
            pad_l,
            y0,
            field_w,
            wave_h - 8,
            Rgb([0x14, 0x14, 0x14]),
        );
        stroke_rect(
            &mut img,
            pad_l,
            y0,
            field_w,
            wave_h - 8,
            Rgb([0x44, 0x44, 0x44]),
        );
        let wave_op: Vec<f64> = overlay.wave_p.iter().map(|p| *p - P_AMB).collect();
        draw_waveform(
            &mut img,
            &overlay.wave_t,
            &wave_op,
            pad_l + 2,
            y0 + 2,
            field_w.saturating_sub(4),
            wave_h.saturating_sub(12),
            Rgb([0x3B, 0x82, 0xF6]),
        );
        draw_waveform(
            &mut img,
            &overlay.wave_t,
            &wave_op,
            pad_l + 2,
            y0 + 3,
            field_w.saturating_sub(4),
            wave_h.saturating_sub(12),
            Rgb([0x3B, 0x82, 0xF6]),
        );
        // Playhead at current frame time.
        let t0 = overlay.wave_t[0];
        let t1 = *overlay.wave_t.last().unwrap();
        let xn = ((frame.t - t0) / (t1 - t0).max(1e-12)).clamp(0.0, 1.0);
        let x = pad_l + 2 + (xn * (field_w.saturating_sub(5)) as f64) as u32;
        vline(&mut img, x, y0 + 1, y0 + wave_h - 10, Rgb([0xE8, 0x72, 0x2A]));
        draw_text(
            &mut img,
            pad_l + 6,
            y0 + 4,
            "mic overpressure",
            Rgb([0x99, 0x99, 0x99]),
            text_scale.saturating_sub(1).max(2),
        );
    }
    img
}

fn legend_range(frame: &CutawayFrame, cmap: ColorMap, v_ref: f32) -> (f32, f32) {
    match cmap {
        ColorMap::OpenFoamPro | ColorMap::Velocity => (0.0, v_ref),
        ColorMap::Mach => (0.0, 2.4),
        ColorMap::LogOverpressure => (0.0, 6.8),
        ColorMap::Pressure => (0.0, 6.8),
        ColorMap::Temperature => (288.0, 1800.0),
        ColorMap::Schlieren => (0.0, 1.0),
        ColorMap::Overpressure => (-0.4, 1.2),
        ColorMap::ThreePanel => (0.0, 1.0),
    }
    .pipe_adjust(frame, cmap)
}

trait PipeAdjust {
    fn pipe_adjust(self, frame: &CutawayFrame, cmap: ColorMap) -> (f32, f32);
}
impl PipeAdjust for (f32, f32) {
    fn pipe_adjust(self, frame: &CutawayFrame, cmap: ColorMap) -> (f32, f32) {
        if cmap == ColorMap::Pressure || cmap == ColorMap::LogOverpressure {
            let mut pmax = P_AMB as f32;
            for (p, s) in frame.p.iter().zip(frame.solid.iter()) {
                if !*s {
                    pmax = pmax.max(*p);
                }
            }
            let hi = ((pmax - P_AMB as f32).max(1.0)).log10().clamp(4.5, 7.2);
            (0.0, hi)
        } else {
            self
        }
    }
}

fn cell_color(
    frame: &CutawayFrame,
    iz: usize,
    ir: usize,
    cmap: ColorMap,
    v_ref: f32,
    gmax: f32,
    lo: f32,
    hi: f32,
) -> Rgb<u8> {
    let id = frame.idx(iz, ir);
    let sch = schlieren(frame.grad_rho(iz, ir), gmax);
    match cmap {
        ColorMap::Schlieren => schlieren_rgb(sch),
        ColorMap::OpenFoamPro => {
            let t = (frame.speed[id] / v_ref.max(1.0)).clamp(0.0, 1.0).sqrt();
            let base = turbo(t);
            modulate_schlieren(base, sch)
        }
        ColorMap::Velocity => {
            let t = (frame.speed[id] / v_ref.max(1.0)).clamp(0.0, 1.0).sqrt();
            turbo(t)
        }
        ColorMap::Mach => turbo((frame.mach[id] / 2.4).clamp(0.0, 1.0)),
        ColorMap::LogOverpressure | ColorMap::Pressure => {
            let dp = (frame.p[id] - P_AMB as f32).abs().max(1.0);
            let t = ((dp.log10() - lo) / (hi - lo).max(1e-3)).clamp(0.0, 1.0);
            inferno(t)
        }
        ColorMap::Temperature => {
            let t = ((frame.temp[id] - lo) / (hi - lo).max(1e-3)).clamp(0.0, 1.0);
            magma(t)
        }
        ColorMap::Overpressure => {
            let dp_bar = (frame.p[id] - P_AMB as f32) / 1.0e5;
            // Signed log so chamber blast and exterior acoustics both read.
            let s = dp_bar.signum() * (1.0 + dp_bar.abs()).log10();
            let t = ((s - (-0.3)) / 1.6).clamp(0.0, 1.0);
            coolwarm(t)
        }
        ColorMap::ThreePanel => cell_color(
            frame,
            iz,
            ir,
            ColorMap::OpenFoamPro,
            v_ref,
            gmax,
            lo,
            hi,
        ),
    }
}

fn schlieren(grad: f32, gmax: f32) -> f32 {
    let k = 28.0;
    (-k * (grad / gmax.max(1e-6))).exp()
}

fn schlieren_rgb(s: f32) -> Rgb<u8> {
    // Crisp blue-steel numerical Schlieren: shocks go dark, quiet air stays light.
    let v = (18.0 + 220.0 * s).clamp(0.0, 255.0) as u8;
    let b = (40.0 + 200.0 * s).clamp(0.0, 255.0) as u8;
    Rgb([v.saturating_sub(8), v, b])
}

fn modulate_schlieren(base: Rgb<u8>, sch: f32) -> Rgb<u8> {
    let edge = (1.0 - sch).clamp(0.0, 1.0);
    let shade = 0.42 + 0.58 * sch;
    let dark = 18.0 + 30.0 * sch;
    Rgb([
        mix(base[0] as f32 * shade, dark, edge * 0.72) as u8,
        mix(base[1] as f32 * shade, dark + 6.0, edge * 0.72) as u8,
        mix(base[2] as f32 * shade, dark + 18.0, edge * 0.72) as u8,
    ])
}

fn mix(a: f32, b: f32, t: f32) -> f32 {
    (a * (1.0 - t) + b * t).clamp(0.0, 255.0)
}

fn paint_crisp_field(
    img: &mut RgbImage,
    frame: &CutawayFrame,
    wall: &crate::walls::WallOverlay,
    cmap: ColorMap,
    mirror: bool,
    nr: usize,
    pad_l: u32,
    pad_t: u32,
    field_w: u32,
    field_h: u32,
    pitch: f32,
    v_ref: f32,
    gmax: f32,
    lo: f32,
    hi: f32,
) {
    let r_span = nr as f32 * frame.dr;
    let rows = if mirror { 2.0 * r_span } else { r_span };
    let mut field = vec![Rgb([0x14, 0x14, 0x14]); (field_w * field_h) as usize];
    field
        .par_chunks_mut(field_w as usize)
        .enumerate()
        .for_each(|(py, row)| {
            let y_m = (py as f32 + 0.5) * pitch;
            if y_m > rows {
                return;
            }
            let r = if mirror {
                if y_m <= r_span {
                    r_span - y_m
                } else {
                    y_m - r_span
                }
            } else {
                r_span - y_m
            };
            for (px, slot) in row.iter_mut().enumerate() {
                let z = frame.z0 + (px as f32 + 0.5) * pitch;
                *slot = wall_pixel(wall, frame, z, r, pitch, nr, cmap, v_ref, gmax, lo, hi);
            }
        });
    for py in 0..field_h {
        for px in 0..field_w {
            let x = pad_l + px;
            let y = pad_t + py;
            if x < img.width() && y < img.height() {
                img.put_pixel(x, y, field[(py * field_w + px) as usize]);
            }
        }
    }
}

fn wall_pixel(
    wall: &crate::walls::WallOverlay,
    frame: &CutawayFrame,
    z: f32,
    r: f32,
    pitch: f32,
    nr: usize,
    cmap: ColorMap,
    v_ref: f32,
    gmax: f32,
    lo: f32,
    hi: f32,
) -> Rgb<u8> {
    // 2x2 coverage so baffle cones stay smooth when the mask and the pixel grid differ.
    let mut solid_n = 0u32;
    let mut edge_n = 0u32;
    let step = pitch * 0.25;
    for oy in [-step, step] {
        for ox in [-step, step] {
            let zz = z + ox;
            let rr = (r + oy).abs();
            if wall.sample(zz, rr) {
                solid_n += 1;
                if wall_edge_at(wall, zz, rr, pitch) {
                    edge_n += 1;
                }
            }
        }
    }
    let fluid = if let Some((iz, ir)) = fluid_sample(frame, z, r, nr) {
        cell_color(frame, iz, ir, cmap, v_ref, gmax, lo, hi)
    } else {
        Rgb([0x14, 0x14, 0x14])
    };
    if solid_n == 0 {
        return fluid;
    }
    let metal = if edge_n > 0 {
        Rgb([0xD5, 0xDE, 0xE6])
    } else {
        Rgb([0x3A, 0x40, 0x48])
    };
    if solid_n == 4 {
        metal
    } else {
        let t = solid_n as f32 / 4.0;
        Rgb([
            mix(fluid[0] as f32, metal[0] as f32, t) as u8,
            mix(fluid[1] as f32, metal[1] as f32, t) as u8,
            mix(fluid[2] as f32, metal[2] as f32, t) as u8,
        ])
    }
}

fn wall_edge_at(wall: &crate::walls::WallOverlay, z: f32, r: f32, pitch: f32) -> bool {
    if !wall.sample(z, r) {
        return false;
    }
    let d = pitch.max(wall.dz);
    !wall.sample(z - d, r)
        || !wall.sample(z + d, r)
        || !wall.sample(z, (r - d).max(0.0))
        || !wall.sample(z, r + d)
}

fn fluid_sample(frame: &CutawayFrame, z: f32, r: f32, nr: usize) -> Option<(usize, usize)> {
    let iz = (((z - frame.z0) / frame.dz).floor() as isize).clamp(0, frame.nz as isize - 1) as usize;
    let ir = ((r / frame.dr).floor() as isize).clamp(0, nr as isize - 1) as usize;
    if !frame.solid[frame.idx(iz, ir)] {
        return Some((iz, ir));
    }
    // Coarse solid cells can cover fluid that the STL mask opens. Borrow the
    // nearest fluid sample so the crisp wall is not sitting on a stair-step.
    for rad in 1..=3isize {
        for dz in -rad..=rad {
            for dr in -rad..=rad {
                let jz = iz as isize + dz;
                let jr = ir as isize + dr;
                if jz < 0 || jr < 0 || jz >= frame.nz as isize || jr >= nr as isize {
                    continue;
                }
                let (jz, jr) = (jz as usize, jr as usize);
                if !frame.solid[frame.idx(jz, jr)] {
                    return Some((jz, jr));
                }
            }
        }
    }
    None
}

/// Coarse fluid frame sampled from the CAD wall mask.
///
/// Idle cutaway previews use this instead of re-voxelizing the STL. The crisp
/// wall overlay still draws the true suppressor edges.
pub fn frame_from_wall(wall: &crate::walls::WallOverlay) -> CutawayFrame {
    let step = 4usize;
    let nz = wall.nz.div_ceil(step).max(8);
    let nr = wall.nr.div_ceil(step).max(8);
    let dz = wall.dz * step as f32;
    let dr = wall.dr * step as f32;
    let n = nz * nr;
    let mut solid = vec![false; n];
    for iz in 0..nz {
        for ir in 0..nr {
            let z = wall.z0 + (iz as f32 + 0.5) * dz;
            let r = (ir as f32 + 0.5) * dr;
            solid[iz * nr + ir] = wall.sample(z, r);
        }
    }
    CutawayFrame {
        nz,
        nr,
        z0: wall.z0,
        dz,
        dr,
        solid,
        rho: vec![1.225; n],
        p: vec![101_325.0; n],
        u: vec![0.0; n],
        v: vec![0.0; n],
        speed: vec![0.0; n],
        mach: vec![0.0; n],
        temp: vec![288.0; n],
        t: 0.0,
    }
}

/// Sample a CAD wall mask onto another frame's display grid.
///
/// Compare uses this for a queued slot so its cutaway has the same axial and
/// radial extent as the slot that is already running.
pub fn frame_from_wall_like(
    wall: &crate::walls::WallOverlay,
    like: &CutawayFrame,
) -> CutawayFrame {
    let n = like.nz * like.nr;
    let mut solid = vec![false; n];
    for iz in 0..like.nz {
        for ir in 0..like.nr {
            let z = like.z0 + (iz as f32 + 0.5) * like.dz;
            let r = (ir as f32 + 0.5) * like.dr;
            solid[iz * like.nr + ir] = wall.sample(z, r);
        }
    }
    CutawayFrame {
        nz: like.nz,
        nr: like.nr,
        z0: like.z0,
        dz: like.dz,
        dr: like.dr,
        solid,
        rho: vec![1.225; n],
        p: vec![101_325.0; n],
        u: vec![0.0; n],
        v: vec![0.0; n],
        speed: vec![0.0; n],
        mach: vec![0.0; n],
        temp: vec![288.0; n],
        t: 0.0,
    }
}

pub fn frame_from_mask(mask: &crate::mesh::Mask2D) -> CutawayFrame {
    let n = mask.nz * mask.nr;
    CutawayFrame {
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
    }
}

pub fn render_wall_preview(wall: &crate::walls::WallOverlay) -> RgbImage {
    let pitch = wall.dz;
    let w = ((wall.nz as f32) ).ceil() as u32;
    let h = (wall.nr as u32) * 2;
    let mut img = RgbImage::from_pixel(w.max(1), h.max(1), Rgb([0x14, 0x14, 0x14]));
    let r_span = wall.nr as f32 * wall.dr;
    for py in 0..h {
        let y_m = (py as f32 + 0.5) * pitch;
        let r = if y_m <= r_span { r_span - y_m } else { y_m - r_span };
        for px in 0..w {
            let z = wall.z0 + (px as f32 + 0.5) * wall.dz;
            let color = if wall.sample(z, r) {
                if wall.edge(z, r) {
                    Rgb([0xD5, 0xDE, 0xE6])
                } else {
                    Rgb([0x3A, 0x40, 0x48])
                }
            } else {
                Rgb([0x14, 0x2A, 0x3C])
            };
            img.put_pixel(px, py, color);
        }
    }
    img
}

fn solid_color(frame: &CutawayFrame, iz: usize, ir: usize, nr: usize) -> Rgb<u8> {
    let fluid_near = |z: isize, r: isize| -> bool {
        if z < 0 || r < 0 {
            return false;
        }
        let z = z as usize;
        let r = r as usize;
        if z >= frame.nz || r >= frame.nr || r >= nr {
            return false;
        }
        !frame.solid[frame.idx(z, r)]
    };
    let edge = fluid_near(iz as isize - 1, ir as isize)
        || fluid_near(iz as isize + 1, ir as isize)
        || fluid_near(iz as isize, ir as isize - 1)
        || fluid_near(iz as isize, ir as isize + 1);
    if edge {
        Rgb([0xC5, 0xCD, 0xD6])
    } else {
        Rgb([0x3A, 0x40, 0x48])
    }
}

fn paint_cell(
    img: &mut RgbImage,
    pad_l: u32,
    pad_t: u32,
    iz: usize,
    ir: usize,
    nr: usize,
    scale: u32,
    mirror: bool,
    color: Rgb<u8>,
) {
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
    let x0 = pad_l + iz as u32 * scale;
    if mirror {
        let y_up = pad_t + (nr - 1 - ir) as u32 * scale;
        let y_dn = pad_t + (nr + ir) as u32 * scale;
        paint(img, x0, y_up);
        paint(img, x0, y_dn);
    } else {
        let y = pad_t + (nr - 1 - ir) as u32 * scale;
        paint(img, x0, y);
    }
}

pub fn render_mask_preview(mask: &crate::mesh::Mask2D, scale: u32) -> RgbImage {
    let w = mask.nz as u32 * scale;
    let h = mask.nr as u32 * 2 * scale;
    let mut img = RgbImage::from_pixel(w.max(1), h.max(1), Rgb([0x14, 0x14, 0x14]));
    for iz in 0..mask.nz {
        for ir in 0..mask.nr {
            let solid = mask.is_solid(iz, ir);
            let color = if solid {
                Rgb([0xC5, 0xCD, 0xD6])
            } else {
                Rgb([0x14, 0x2A, 0x3C])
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

fn overlay_text_scale(img_w: u32) -> u32 {
    (img_w / 700).clamp(2, 5)
}

fn render_three_panel(frame: &CutawayFrame, mirror: bool, overlay: &SceneOverlay) -> RgbImage {
    let panels = [
        (
            ColorMap::LogOverpressure,
            "PRESSURE (kPa)",
            "PRESSURE (kPa)",
        ),
        (ColorMap::OpenFoamPro, "VELOCITY (m/s)", "VELOCITY (m/s)"),
        (
            ColorMap::Schlieren,
            "SCHLIEREN |grad rho|",
            "SCHLIEREN |grad rho|",
        ),
    ];
    let mut images = Vec::with_capacity(3);
    for (cmap, title, caption) in panels {
        let mut ov = overlay.clone();
        ov.title = if overlay.title.is_empty() {
            title.to_string()
        } else {
            format!("{}   {}", overlay.title, title)
        };
        ov.wave_t.clear();
        ov.wave_p.clear();
        ov.colorbar_caption = caption.to_string();
        ov.compact = true;
        images.push(render_scene(frame, cmap, mirror, &ov));
    }
    let gap = 8u32;
    let width = images.iter().map(|im| im.width()).max().unwrap_or(1);
    let mut height: u32 = images.iter().map(|im| im.height()).sum::<u32>() + gap * 2;
    let wave = overlay.wave_t.len() > 1;
    let wave_h = if wave { 110u32 } else { 0 };
    height += wave_h;
    let mut img = RgbImage::from_pixel(width, height.max(1), Rgb([0x14, 0x14, 0x14]));
    let mut y = 0u32;
    for panel in &images {
        blit_rgb(&mut img, panel, 0, y);
        y += panel.height() + gap;
    }
    if wave {
        let text_scale = overlay_text_scale(width);
        let y0 = y;
        let field_w = width.saturating_sub(36);
        fill_rect(&mut img, 18, y0, field_w, wave_h - 12, Rgb([0x14, 0x14, 0x14]));
        stroke_rect(&mut img, 18, y0, field_w, wave_h - 12, Rgb([0x44, 0x44, 0x44]));
        let wave_op: Vec<f64> = overlay.wave_p.iter().map(|p| *p - P_AMB).collect();
        draw_waveform(
            &mut img,
            &overlay.wave_t,
            &wave_op,
            20,
            y0 + 2,
            field_w.saturating_sub(4),
            wave_h.saturating_sub(16),
            Rgb([0x3B, 0x82, 0xF6]),
        );
        let t0 = overlay.wave_t[0];
        let t1 = *overlay.wave_t.last().unwrap();
        let xn = ((frame.t - t0) / (t1 - t0).max(1e-12)).clamp(0.0, 1.0);
        let x = 20 + (xn * (field_w.saturating_sub(5)) as f64) as u32;
        vline(&mut img, x, y0 + 1, y0 + wave_h - 14, Rgb([0xE8, 0x72, 0x2A]));
        draw_text(
            &mut img,
            24,
            y0 + 4,
            "mic overpressure",
            Rgb([0x99, 0x99, 0x99]),
            text_scale.saturating_sub(1).max(2),
        );
    }
    img
}

pub fn stack_horizontal(a: &RgbImage, b: &RgbImage) -> RgbImage {
    let w = a.width() + b.width() + 8;
    let h = a.height().max(b.height());
    let mut img = RgbImage::from_pixel(w.max(1), h.max(1), Rgb([0x14, 0x14, 0x14]));
    blit_rgb(&mut img, a, 0, 0);
    blit_rgb(&mut img, b, a.width() + 8, 0);
    img
}

fn blit_rgb(dst: &mut RgbImage, src: &RgbImage, x0: u32, y0: u32) {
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

fn draw_colorbar(
    img: &mut RgbImage,
    x: u32,
    y: u32,
    w: u32,
    h: u32,
    cmap: ColorMap,
    lo: f32,
    hi: f32,
    caption: &str,
    text_scale: u32,
) {
    for j in 0..h {
        let t = 1.0 - j as f32 / (h.max(2) - 1) as f32;
        let c = match cmap {
            ColorMap::Schlieren => schlieren_rgb(t),
            ColorMap::LogOverpressure | ColorMap::Pressure => inferno(t),
            ColorMap::Temperature => magma(t),
            ColorMap::Overpressure => coolwarm(t),
            ColorMap::ThreePanel | ColorMap::OpenFoamPro | ColorMap::Velocity | ColorMap::Mach => {
                turbo(t)
            }
        };
        for i in 0..w {
            if x + i < img.width() && y + j < img.height() {
                img.put_pixel(x + i, y + j, c);
            }
        }
    }
    stroke_rect(img, x, y, w, h, Rgb([0x44, 0x44, 0x44]));
    let hi_s = format_tick(hi, cmap, caption);
    let lo_s = format_tick(lo, cmap, caption);
    draw_text(img, x + w + 4, y, &hi_s, Rgb([0xEA, 0xEA, 0xEA]), text_scale);
    draw_text(
        img,
        x + w + 4,
        y + h.saturating_sub(8 * text_scale),
        &lo_s,
        Rgb([0xEA, 0xEA, 0xEA]),
        text_scale,
    );
    draw_text(
        img,
        x,
        y + h + 4,
        caption,
        Rgb([0x99, 0x99, 0x99]),
        text_scale,
    );
}

fn format_tick(v: f32, cmap: ColorMap, caption: &str) -> String {
    if caption.starts_with("PRESSURE") || caption == "kPa" {
        // Log-pressure ticks shown as overpressure in kPa.
        let kpa = 10f32.powf(v) / 1000.0;
        return if kpa >= 10.0 {
            format!("{kpa:.0}")
        } else {
            format!("{kpa:.2}")
        };
    }
    match cmap {
        ColorMap::LogOverpressure | ColorMap::Pressure => format!("{v:.1}"),
        ColorMap::Mach => format!("{v:.1}"),
        ColorMap::Temperature => format!("{v:.0}"),
        ColorMap::Overpressure => format!("{v:.1}"),
        ColorMap::Schlieren => format!("{v:.1}"),
        _ => format!("{v:.0}"),
    }
}

/// Google Turbo colormap.
pub fn turbo(t: f32) -> Rgb<u8> {
    let x = t.clamp(0.0, 1.0);
    let r = 0.13572138
        + x * (4.61539260
            + x * (-42.66032258 + x * (132.13108234 + x * (-152.94239396 + x * 59.28637943))));
    let g = 0.09140261
        + x * (2.19418839
            + x * (4.84296658 + x * (-14.18503333 + x * (4.27729857 + x * 2.82956604))));
    let b = 0.10667330
        + x * (12.64194608
            + x * (-60.58204836 + x * (110.36276771 + x * (-89.90310912 + x * 27.34824973))));
    Rgb([
        (r.clamp(0.0, 1.0) * 255.0) as u8,
        (g.clamp(0.0, 1.0) * 255.0) as u8,
        (b.clamp(0.0, 1.0) * 255.0) as u8,
    ])
}

fn inferno(t: f32) -> Rgb<u8> {
    lerp_table(t, &INFERNO)
}
fn magma(t: f32) -> Rgb<u8> {
    lerp_table(t, &MAGMA)
}
fn coolwarm(t: f32) -> Rgb<u8> {
    lerp_table(t, &COOLWARM)
}

fn lerp_table(t: f32, table: &[[u8; 3]]) -> Rgb<u8> {
    let t = t.clamp(0.0, 1.0) * (table.len() - 1) as f32;
    let i = t.floor() as usize;
    let f = t - i as f32;
    let a = table[i];
    let b = table[(i + 1).min(table.len() - 1)];
    Rgb([
        (a[0] as f32 + (b[0] as f32 - a[0] as f32) * f) as u8,
        (a[1] as f32 + (b[1] as f32 - a[1] as f32) * f) as u8,
        (a[2] as f32 + (b[2] as f32 - a[2] as f32) * f) as u8,
    ])
}

const INFERNO: [[u8; 3]; 9] = [
    [0, 0, 4],
    [31, 12, 72],
    [85, 15, 109],
    [136, 34, 106],
    [186, 54, 85],
    [227, 89, 51],
    [249, 140, 10],
    [249, 201, 50],
    [252, 255, 164],
];
const MAGMA: [[u8; 3]; 9] = [
    [0, 0, 4],
    [28, 16, 68],
    [79, 18, 123],
    [129, 37, 129],
    [181, 54, 122],
    [229, 80, 100],
    [251, 135, 97],
    [254, 194, 135],
    [252, 253, 191],
];
const COOLWARM: [[u8; 3]; 9] = [
    [59, 76, 192],
    [98, 130, 234],
    [141, 176, 254],
    [184, 208, 249],
    [221, 221, 221],
    [245, 196, 173],
    [244, 154, 123],
    [222, 96, 77],
    [180, 4, 38],
];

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

fn fill_rect(img: &mut RgbImage, x: u32, y: u32, w: u32, h: u32, c: Rgb<u8>) {
    for yy in y..y.saturating_add(h).min(img.height()) {
        for xx in x..x.saturating_add(w).min(img.width()) {
            img.put_pixel(xx, yy, c);
        }
    }
}

fn stroke_rect(img: &mut RgbImage, x: u32, y: u32, w: u32, h: u32, c: Rgb<u8>) {
    if w == 0 || h == 0 {
        return;
    }
    for xx in x..x.saturating_add(w).min(img.width()) {
        if y < img.height() {
            img.put_pixel(xx, y, c);
        }
        let yb = y + h - 1;
        if yb < img.height() {
            img.put_pixel(xx, yb, c);
        }
    }
    for yy in y..y.saturating_add(h).min(img.height()) {
        if x < img.width() {
            img.put_pixel(x, yy, c);
        }
        let xr = x + w - 1;
        if xr < img.width() {
            img.put_pixel(xr, yy, c);
        }
    }
}

fn vline(img: &mut RgbImage, x: u32, y0: u32, y1: u32, c: Rgb<u8>) {
    if x >= img.width() {
        return;
    }
    for y in y0.min(y1)..=y0.max(y1).min(img.height().saturating_sub(1)) {
        img.put_pixel(x, y, c);
    }
}

fn crosshair(img: &mut RgbImage, x: u32, y: u32, c: Rgb<u8>) {
    for d in 0..7 {
        let dx = d as i32 - 3;
        put(img, x as i32 + dx, y as i32, c);
        put(img, x as i32, y as i32 + dx, c);
    }
}

fn put(img: &mut RgbImage, x: i32, y: i32, c: Rgb<u8>) {
    if x >= 0 && y >= 0 && (x as u32) < img.width() && (y as u32) < img.height() {
        img.put_pixel(x as u32, y as u32, c);
    }
}

pub fn draw_text(img: &mut RgbImage, x: u32, y: u32, text: &str, color: Rgb<u8>, scale: u32) {
    let scale = scale.max(1);
    let mut cx = x;
    for ch in text.chars() {
        blit_glyph(img, cx, y, ch, color, scale);
        cx += 6 * scale;
    }
}

fn blit_glyph(img: &mut RgbImage, x: u32, y: u32, ch: char, color: Rgb<u8>, scale: u32) {
    let glyph = glyph5x7(ch);
    for col in 0..5 {
        let bits = glyph[col];
        for row in 0..7 {
            if bits & (1 << row) != 0 {
                for dy in 0..scale {
                    for dx in 0..scale {
                        put(
                            img,
                            (x + col as u32 * scale + dx) as i32,
                            (y + row as u32 * scale + dy) as i32,
                            color,
                        );
                    }
                }
            }
        }
    }
}

fn glyph5x7(ch: char) -> [u8; 5] {
    match ch {
        ' ' => [0x00, 0x00, 0x00, 0x00, 0x00],
        '0' => [0x3E, 0x51, 0x49, 0x45, 0x3E],
        '1' => [0x00, 0x42, 0x7F, 0x40, 0x00],
        '2' => [0x42, 0x61, 0x51, 0x49, 0x46],
        '3' => [0x21, 0x41, 0x45, 0x4B, 0x31],
        '4' => [0x18, 0x14, 0x12, 0x7F, 0x10],
        '5' => [0x27, 0x45, 0x45, 0x45, 0x39],
        '6' => [0x3C, 0x4A, 0x49, 0x49, 0x30],
        '7' => [0x01, 0x71, 0x09, 0x05, 0x03],
        '8' => [0x36, 0x49, 0x49, 0x49, 0x36],
        '9' => [0x06, 0x49, 0x49, 0x29, 0x1E],
        'A' | 'a' => [0x7E, 0x11, 0x11, 0x11, 0x7E],
        'B' | 'b' => [0x7F, 0x49, 0x49, 0x49, 0x36],
        'C' | 'c' => [0x3E, 0x41, 0x41, 0x41, 0x22],
        'D' | 'd' => [0x7F, 0x41, 0x41, 0x22, 0x1C],
        'E' | 'e' => [0x7F, 0x49, 0x49, 0x49, 0x41],
        'F' | 'f' => [0x7F, 0x09, 0x09, 0x09, 0x01],
        'G' | 'g' => [0x3E, 0x41, 0x49, 0x49, 0x7A],
        'H' | 'h' => [0x7F, 0x08, 0x08, 0x08, 0x7F],
        'I' | 'i' => [0x00, 0x41, 0x7F, 0x41, 0x00],
        'J' | 'j' => [0x20, 0x40, 0x41, 0x3F, 0x01],
        'K' | 'k' => [0x7F, 0x08, 0x14, 0x22, 0x41],
        'L' | 'l' => [0x7F, 0x40, 0x40, 0x40, 0x40],
        'M' | 'm' => [0x7F, 0x02, 0x0C, 0x02, 0x7F],
        'N' | 'n' => [0x7F, 0x04, 0x08, 0x10, 0x7F],
        'O' | 'o' => [0x3E, 0x41, 0x41, 0x41, 0x3E],
        'P' | 'p' => [0x7F, 0x09, 0x09, 0x09, 0x06],
        'Q' | 'q' => [0x3E, 0x41, 0x51, 0x21, 0x5E],
        'R' | 'r' => [0x7F, 0x09, 0x19, 0x29, 0x46],
        'S' | 's' => [0x46, 0x49, 0x49, 0x49, 0x31],
        'T' | 't' => [0x01, 0x01, 0x7F, 0x01, 0x01],
        'U' | 'u' => [0x3F, 0x40, 0x40, 0x40, 0x3F],
        'V' | 'v' => [0x1F, 0x20, 0x40, 0x20, 0x1F],
        'W' | 'w' => [0x3F, 0x40, 0x38, 0x40, 0x3F],
        'X' | 'x' => [0x63, 0x14, 0x08, 0x14, 0x63],
        'Y' | 'y' => [0x07, 0x08, 0x70, 0x08, 0x07],
        'Z' | 'z' => [0x61, 0x51, 0x49, 0x45, 0x43],
        '.' => [0x00, 0x60, 0x60, 0x00, 0x00],
        ',' => [0x00, 0x50, 0x30, 0x00, 0x00],
        ':' => [0x00, 0x36, 0x36, 0x00, 0x00],
        '-' => [0x08, 0x08, 0x08, 0x08, 0x08],
        '+' => [0x08, 0x08, 0x3E, 0x08, 0x08],
        '/' => [0x20, 0x10, 0x08, 0x04, 0x02],
        '=' => [0x14, 0x14, 0x14, 0x14, 0x14],
        '(' => [0x00, 0x1C, 0x22, 0x41, 0x00],
        ')' => [0x00, 0x41, 0x22, 0x1C, 0x00],
        '%' => [0x23, 0x13, 0x08, 0x64, 0x62],
        '|' => [0x00, 0x00, 0x7F, 0x00, 0x00],
        _ => [0x00, 0x00, 0x00, 0x00, 0x00],
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn three_panel_stacks_pressure_velocity_and_schlieren() {
        let nz = 24;
        let nr = 8;
        let n = nz * nr;
        let frame = CutawayFrame {
            nz,
            nr,
            z0: 0.0,
            dz: 0.001,
            dr: 0.001,
            solid: vec![false; n],
            rho: vec![1.2; n],
            p: vec![120_000.0; n],
            u: vec![40.0; n],
            v: vec![0.0; n],
            speed: vec![40.0; n],
            mach: vec![0.1; n],
            temp: vec![300.0; n],
            t: 0.00042,
        };
        let mut overlay = SceneOverlay::default();
        overlay.title = "V22".into();
        overlay.wave_t = vec![0.0, 0.00042, 0.0008];
        overlay.wave_p = vec![101_325.0, 140_000.0, 110_000.0];
        let single = render_scene(&frame, ColorMap::OpenFoamPro, true, &overlay);
        let triple = render_scene(&frame, ColorMap::ThreePanel, true, &overlay);
        assert!(triple.height() > single.height() * 2);
        assert_eq!(ColorMap::ThreePanel.label(), "3-Panel (Press / Vel / Schlieren)");
    }

    #[test]
    fn wall_preview_frame_keeps_bore_open() {
        let wall = crate::walls::WallOverlay {
            z0: 0.0,
            dz: 0.00008,
            dr: 0.00008,
            nz: 32,
            nr: 16,
            solid: {
                let mut solid = vec![false; 32 * 16];
                for iz in 0..32 {
                    solid[iz * 16 + 12] = true;
                }
                solid
            },
        };
        let frame = frame_from_wall(&wall);
        assert!(frame.nz >= 8 && frame.nr >= 8);
        assert!(!frame.solid[frame.idx(0, 0)], "bore stays open in the preview frame");
    }

    #[test]
    fn three_d_slice_keeps_a_radial_half() {
        let nx = 11;
        let ny = 11;
        let nz = 6;
        let dx = 0.002;
        let n = nx * ny * nz;
        let mut solid = vec![false; n];
        let field = crate::euler3d::Field3D {
            nx,
            ny,
            nz,
            dx,
            origin: [-0.011, -0.011, 0.0],
            solid: {
                for k in 0..nz {
                    for j in 0..ny {
                        for i in 0..nx {
                            let id = (k * ny + j) * nx + i;
                            solid[id] = i == 0 || i == nx - 1;
                        }
                    }
                }
                solid
            },
            w: vec![crate::gas::Prim::ambient(); n],
        };
        let frame = CutawayFrame::from_3d_slice(&field, 1.4, 0.0);
        let center = ((0.0 - field.origin[0]) / dx).floor() as usize;
        assert_eq!(frame.nr, nx - center, "3D display frame must be the axis-to-wall half");
        assert!(frame.nr < nx, "full-diameter 3D slice would mirror into a second can");
        assert!(frame.solid[frame.idx(0, frame.nr - 1)], "outer +X wall stays in the radial half");
        assert!(!frame.solid[frame.idx(0, 0)], "bore axis stays open");
    }
}

#[allow(dead_code)]
fn _keep_imports() {
    let _ = sound_speed(1.0, 1.0, GAMMA_AIR);
    let _ = Prim::ambient();
}
