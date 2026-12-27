//! ParaView-style colormaps, numerical Schlieren, and engineering overlays.

use crate::gas::{sound_speed, Prim, GAMMA_AIR, P_AMB};

/// Compact 3D snapshot used to re-slice a finished 3D run without solving again.
#[derive(Clone, Debug)]
pub struct VolumeSnap {
    pub nx: usize,
    pub ny: usize,
    pub nz: usize,
    pub dx: f32,
    pub origin: [f32; 3],
    pub t: f64,
    pub gamma: f64,
    pub solid: Vec<bool>,
    pub active: Vec<bool>,
    pub rho: Vec<f32>,
    pub p: Vec<f32>,
    pub u: Vec<f32>,
    pub v: Vec<f32>,
    pub w: Vec<f32>,
    pub blast_z0: f32,
    pub body_shell_r: f32,
    /// Nose position in metres at this snapshot's time. `None` means no bullet.
    pub bullet_nose_m: Option<f32>,
    pub bullet_len_m: f32,
    pub bullet_radius_m: f32,
}

impl VolumeSnap {
    pub fn from_field(field: &crate::euler3d::Field3D, gamma: f64, t: f64) -> Self {
        let n = field.w.len();
        let mut rho = vec![0.0f32; n];
        let mut p = vec![0.0f32; n];
        let mut u = vec![0.0f32; n];
        let mut v = vec![0.0f32; n];
        let mut wvel = vec![0.0f32; n];
        for (i, prim) in field.w.iter().enumerate() {
            rho[i] = prim.rho as f32;
            p[i] = prim.p as f32;
            u[i] = prim.u as f32;
            v[i] = prim.v as f32;
            wvel[i] = prim.w as f32;
        }
        Self {
            nx: field.nx,
            ny: field.ny,
            nz: field.nz,
            dx: field.dx as f32,
            origin: [
                field.origin[0] as f32,
                field.origin[1] as f32,
                field.origin[2] as f32,
            ],
            t,
            gamma,
            solid: field.solid.clone(),
            active: if field.active.len() == n {
                field.active.clone()
            } else {
                vec![true; n]
            },
            rho,
            p,
            u,
            v,
            w: wvel,
            blast_z0: f32::NAN,
            body_shell_r: 0.0,
            bullet_nose_m: None,
            bullet_len_m: 0.0,
            bullet_radius_m: 0.0,
        }
    }

    pub fn with_blast_mask(mut self, blast_z0: f32, body_shell_r: f32) -> Self {
        self.blast_z0 = blast_z0;
        self.body_shell_r = body_shell_r;
        self
    }

    /// Keep the copper overlay on the same instant as this volume's solid bullet.
    pub fn with_bullet(mut self, pose: Option<(f32, f32, f32)>) -> Self {
        if let Some((nose, len, radius)) = pose {
            self.bullet_nose_m = Some(nose);
            self.bullet_len_m = len;
            self.bullet_radius_m = radius;
        } else {
            self.bullet_nose_m = None;
            self.bullet_len_m = 0.0;
            self.bullet_radius_m = 0.0;
        }
        self
    }

    pub fn bytes(&self) -> usize {
        self.solid.len()
            + (self.rho.len() + self.p.len() + self.u.len() + self.v.len() + self.w.len()) * 4
    }

    fn idx(&self, i: usize, j: usize, k: usize) -> usize {
        (k * self.ny + j) * self.nx + i
    }

    fn sample(&self, x: f32, y: f32, z: f32) -> (Prim, bool) {
        sample_volume_trilinear(self, x, y, z)
    }

    /// Re-cut this snapshot onto the display plane at `angle_deg`.
    pub fn cut(&self, angle_deg: f32) -> CutawayFrame {
        let angle = crate::mesh::clamp_slice_angle_deg(angle_deg);
        let center_x = (((0.0 - self.origin[0]) / self.dx).floor() as isize)
            .clamp(0, self.nx as isize - 1) as usize;
        let nr = (self.nx - center_x).max(1);
        let nz = self.nz;
        let n = nz * nr;
        let mut solid = vec![false; n];
        let mut rho = vec![0.0f32; n];
        let mut p = vec![0.0f32; n];
        let mut u = vec![0.0f32; n];
        let mut v = vec![0.0f32; n];
        let mut speed = vec![0.0f32; n];
        let mut mach = vec![0.0f32; n];
        let mut temp = vec![0.0f32; n];
        let th = angle.to_radians();
        let (ct, st) = (th.cos(), th.sin());
        let axis_aligned_0 = angle < 0.5;
        let axis_aligned_90 = (angle - 90.0).abs() < 0.5;
        let center_y = (((0.0 - self.origin[1]) / self.dx).floor() as isize)
            .clamp(0, self.ny as isize - 1) as usize;
        for k in 0..nz {
            for ir in 0..nr {
                let id = k * nr + ir;
                let (prim, is_solid, radial) = if axis_aligned_0 {
                    let i = (center_x + ir).min(self.nx - 1);
                    let sid = self.idx(i, center_y, k);
                    (
                        Prim {
                            rho: self.rho[sid] as f64,
                            u: self.u[sid] as f64,
                            v: self.v[sid] as f64,
                            w: self.w[sid] as f64,
                            p: self.p[sid] as f64,
                        },
                        self.solid[sid],
                        self.u[sid],
                    )
                } else if axis_aligned_90 {
                    let j = (center_y + ir).min(self.ny - 1);
                    let sid = self.idx(center_x, j, k);
                    (
                        Prim {
                            rho: self.rho[sid] as f64,
                            u: self.u[sid] as f64,
                            v: self.v[sid] as f64,
                            w: self.w[sid] as f64,
                            p: self.p[sid] as f64,
                        },
                        self.solid[sid],
                        self.v[sid],
                    )
                } else {
                    let r = (ir as f32 + 0.5) * self.dx;
                    let z = self.origin[2] + (k as f32 + 0.5) * self.dx;
                    let (prim, is_solid) = self.sample(r * ct, r * st, z);
                    let radial = prim.u as f32 * ct + prim.v as f32 * st;
                    (prim, is_solid, radial)
                };
                solid[id] = is_solid;
                rho[id] = prim.rho as f32;
                p[id] = prim.p as f32;
                u[id] = prim.w as f32;
                v[id] = radial;
                speed[id] = prim.speed() as f32;
                mach[id] = prim.mach(self.gamma) as f32;
                temp[id] = crate::gas::temperature(prim.rho, prim.p) as f32;
            }
        }
        CutawayFrame {
            nz,
            nr,
            z0: self.origin[2],
            dz: self.dx,
            dr: self.dx,
            solid,
            rho,
            p,
            u,
            v,
            speed,
            mach,
            temp,
            t: self.t,
            bullet_nose_m: self.bullet_nose_m,
            bullet_len_m: self.bullet_len_m,
            bullet_radius_m: self.bullet_radius_m,
        }
    }
}

fn sample_field3(field: &crate::euler3d::Field3D, x: f64, y: f64, z: f64) -> (Prim, bool) {
    crate::euler3d::sample_field_trilinear(field, x, y, z)
}

fn sample_volume_trilinear(snap: &VolumeSnap, x: f32, y: f32, z: f32) -> (Prim, bool) {
    let fx = (x - snap.origin[0]) / snap.dx.max(1e-8) - 0.5;
    let fy = (y - snap.origin[1]) / snap.dx.max(1e-8) - 0.5;
    let fz = (z - snap.origin[2]) / snap.dx.max(1e-8) - 0.5;
    let i0 = fx.floor() as isize;
    let j0 = fy.floor() as isize;
    let k0 = fz.floor() as isize;
    let tx = (fx - i0 as f32).clamp(0.0, 1.0);
    let ty = (fy - j0 as f32).clamp(0.0, 1.0);
    let tz = (fz - k0 as f32).clamp(0.0, 1.0);
    let nearest = {
        let i = (((x - snap.origin[0]) / snap.dx).floor() as isize).clamp(0, snap.nx as isize - 1)
            as usize;
        let j = (((y - snap.origin[1]) / snap.dx).floor() as isize).clamp(0, snap.ny as isize - 1)
            as usize;
        let k = (((z - snap.origin[2]) / snap.dx).floor() as isize).clamp(0, snap.nz as isize - 1)
            as usize;
        snap.idx(i, j, k)
    };
    let mut wsum = 0.0f32;
    let mut rho = 0.0f32;
    let mut p = 0.0f32;
    let mut u = 0.0f32;
    let mut v = 0.0f32;
    let mut wvel = 0.0f32;
    for dk in 0..2 {
        for dj in 0..2 {
            for di in 0..2 {
                let i = i0 + di;
                let j = j0 + dj;
                let k = k0 + dk;
                if i < 0
                    || j < 0
                    || k < 0
                    || i >= snap.nx as isize
                    || j >= snap.ny as isize
                    || k >= snap.nz as isize
                {
                    continue;
                }
                let id = snap.idx(i as usize, j as usize, k as usize);
                let live = snap.active.get(id).copied().unwrap_or(true);
                if snap.solid[id] || !live {
                    continue;
                }
                let wx = if di == 0 { 1.0 - tx } else { tx };
                let wy = if dj == 0 { 1.0 - ty } else { ty };
                let wz = if dk == 0 { 1.0 - tz } else { tz };
                let w = wx * wy * wz;
                if w <= 0.0 {
                    continue;
                }
                wsum += w;
                rho += snap.rho[id] * w;
                p += snap.p[id] * w;
                u += snap.u[id] * w;
                v += snap.v[id] * w;
                wvel += snap.w[id] * w;
            }
        }
    }
    let solid = snap.solid[nearest];
    if wsum > 1.0e-6 {
        let inv = 1.0 / wsum;
        (
            Prim {
                rho: (rho * inv) as f64,
                u: (u * inv) as f64,
                v: (v * inv) as f64,
                w: (wvel * inv) as f64,
                p: (p * inv) as f64,
            },
            solid,
        )
    } else {
        (
            Prim {
                rho: snap.rho[nearest] as f64,
                u: snap.u[nearest] as f64,
                v: snap.v[nearest] as f64,
                w: snap.w[nearest] as f64,
                p: snap.p[nearest] as f64,
            },
            solid,
        )
    }
}

/// Brightness of a 3D cutaway sample. Interior, CAD walls, and the muzzle jet
/// stay at 1. Unused body exterior is 0. The blast-zone rim fades over ~10 mm.
pub fn blast_cutaway_alpha(z: f32, r: f32, r_edge: f32, blast_z0: f32, body_shell_r: f32) -> f32 {
    if !blast_z0.is_finite() || body_shell_r <= 0.0 {
        return 1.0;
    }
    let rr = r.abs();
    if rr <= body_shell_r {
        return 1.0;
    }
    let fade = crate::mesh::BLAST_FADE_M;
    let mut alpha = 1.0f32;
    if z < blast_z0 {
        alpha = 0.0;
    } else if z < blast_z0 + fade {
        alpha *= smoothstep01((z - blast_z0) / fade);
    }
    if r_edge > fade && rr > r_edge - fade {
        alpha *= 1.0 - smoothstep01((rr - (r_edge - fade)) / fade);
    }
    alpha.clamp(0.0, 1.0)
}

fn smoothstep01(t: f32) -> f32 {
    let t = t.clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Keep 3D re-slice snapshots inside this memory budget.
pub const VOLUME_SNAP_BUDGET: usize = 160 * 1024 * 1024;

/// Pick a snapshot stride so about `frames` cuts fit in the budget.
pub fn volume_snap_stride(cells: usize, frames: usize) -> usize {
    let per = cells.saturating_mul(21).max(1);
    let fit = (VOLUME_SNAP_BUDGET / per).max(1);
    let frames = frames.max(1);
    frames.div_ceil(fit).max(1)
}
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

    /// Field modes that can fill one 3-Panel slot. 3-Panel itself is a layout,
    /// not a field, so it is omitted here.
    pub const FIELD: [ColorMap; 8] = [
        ColorMap::OpenFoamPro,
        ColorMap::Velocity,
        ColorMap::Mach,
        ColorMap::LogOverpressure,
        ColorMap::Pressure,
        ColorMap::Temperature,
        ColorMap::Schlieren,
        ColorMap::Overpressure,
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

    /// True for a single-field view that can occupy one 3-Panel slot.
    pub fn is_field_mode(self) -> bool {
        self != ColorMap::ThreePanel
    }

    /// Bitmap title drawn on a 3-Panel slot. The three default slots keep the
    /// original Pressure / Velocity / Schlieren captions.
    pub fn three_panel_title(self) -> &'static str {
        match self {
            ColorMap::LogOverpressure => "PRESSURE (kPa)",
            ColorMap::OpenFoamPro | ColorMap::Velocity => "VELOCITY (m/s)",
            ColorMap::Schlieren => "SCHLIEREN |grad rho|",
            ColorMap::Mach => "MACH NUMBER",
            ColorMap::Pressure => "PRESSURE (bar)",
            ColorMap::Temperature => "TEMPERATURE (K)",
            ColorMap::Overpressure => "OVERPRESSURE (bar)",
            ColorMap::ThreePanel => "3-PANEL",
        }
    }

    /// Colorbar caption for a 3-Panel slot. Log-pressure slots keep kPa ticks.
    pub fn three_panel_caption(self) -> &'static str {
        match self {
            ColorMap::LogOverpressure | ColorMap::Pressure => "PRESSURE (kPa)",
            other => other.three_panel_title(),
        }
    }
}

/// Modes shown in the three stacked 3-Panel slots.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ThreePanelModes {
    pub panels: [ColorMap; 3],
}

impl Default for ThreePanelModes {
    fn default() -> Self {
        Self {
            panels: [
                ColorMap::LogOverpressure,
                ColorMap::OpenFoamPro,
                ColorMap::Schlieren,
            ],
        }
    }
}

impl ThreePanelModes {
    /// Replace a nested 3-Panel choice with that slot's default field mode.
    pub fn sanitize(self) -> Self {
        let fallback = Self::default();
        let mut panels = self.panels;
        for (slot, cmap) in panels.iter_mut().enumerate() {
            if !cmap.is_field_mode() {
                *cmap = fallback.panels[slot];
            }
        }
        Self { panels }
    }

    /// Compact stamp so the viewport cache rebuilds when a slot changes.
    pub fn cache_key(self) -> String {
        let modes = self.sanitize();
        format!(
            "{}|{}|{}",
            modes.panels[0].label(),
            modes.panels[1].label(),
            modes.panels[2].label()
        )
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
    /// Nose position in metres. `None` means this frame has no bullet.
    pub bullet_nose_m: Option<f32>,
    pub bullet_len_m: f32,
    pub bullet_radius_m: f32,
}

impl CutawayFrame {
    pub fn set_bullet(&mut self, pose: Option<(f32, f32, f32)>) {
        if let Some((nose, len, radius)) = pose {
            self.bullet_nose_m = Some(nose);
            self.bullet_len_m = len;
            self.bullet_radius_m = radius;
        } else {
            self.bullet_nose_m = None;
            self.bullet_len_m = 0.0;
            self.bullet_radius_m = 0.0;
        }
    }

    /// Nose position in millimetres, for saved sessions.
    pub fn bullet_x_mm(&self) -> Option<f32> {
        self.bullet_nose_m.map(|z| z * 1000.0)
    }

    /// Drawn copper-bullet span `[z_base, z_tip]` in metres.
    /// `bullet_nose_m` is the tip, matching the solver convention.
    pub fn drawn_bullet_z_span(&self) -> Option<(f32, f32)> {
        let nose = self.bullet_nose_m?;
        if self.bullet_len_m <= 0.0 || self.bullet_radius_m <= 0.0 {
            return None;
        }
        Some((nose - self.bullet_len_m, nose))
    }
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
    /// When false, the bitmap title, scale bar, and waveform are omitted so the
    /// desktop UI can draw those labels with crisp fonts.
    pub hud: bool,
    /// Optional shared canvas so Compare panels use one width and one mm/pixel.
    pub canvas: Option<SharedCanvas>,
    /// Upper bound on the display field width. GUI playback uses a canvas-sized
    /// cap so smooth interpolation stays a few milliseconds per frame. Export
    /// leaves this at 0 and keeps the fine default.
    pub max_field_w: u32,
    /// Field mode for each 3-Panel slot. Defaults to Pressure, Velocity, and
    /// Schlieren so existing 3-Panel renders stay unchanged.
    pub three_panel: ThreePanelModes,
    /// Axial start of the 3D muzzle blast zone. `NAN` disables the exterior fade.
    pub blast_z0: f32,
    /// Live shell radius around the tube behind `blast_z0`.
    pub body_shell_r: f32,
}

/// Shared physical window for a pair of Compare panels.
#[derive(Clone, Copy, Debug)]
pub struct SharedCanvas {
    pub z0: f32,
    pub z_span: f32,
    pub r_span: f32,
    pub pitch: f32,
    pub field_w: u32,
    pub field_h: u32,
}

impl SharedCanvas {
    pub fn for_frames(a: &CutawayFrame, b: &CutawayFrame, pitch: f32) -> Self {
        Self::for_frames_capped(a, b, pitch, 2400)
    }

    pub fn for_frames_capped(a: &CutawayFrame, b: &CutawayFrame, pitch: f32, max_w: u32) -> Self {
        let pitch = pitch.max(1e-6);
        let z0 = a.z0.min(b.z0);
        let z1 = (a.z0 + a.nz as f32 * a.dz).max(b.z0 + b.nz as f32 * b.dz);
        let z_span = (z1 - z0).max(pitch);
        let r_span = (a.view_nr() as f32 * a.dr)
            .max(b.view_nr() as f32 * b.dr)
            .max(pitch);
        let field_w = ((z_span / pitch).round() as u32).clamp(480, max_w.clamp(480, 2400));
        let pitch = z_span / field_w as f32;
        let field_h = ((2.0 * r_span / pitch).round() as u32).max(8);
        Self {
            z0,
            z_span,
            r_span,
            pitch,
            field_w,
            field_h,
        }
    }

    /// Keep the shared width, but crop the radial window so a stacked Compare
    /// panel can stay as wide as the idle cutaway preview.
    pub fn with_radial_span(mut self, r_span: f32) -> Self {
        self.r_span = r_span.max(self.pitch);
        self.field_h = ((2.0 * self.r_span / self.pitch).round() as u32).max(8);
        self
    }

    /// One-can display window. `r_span` is a radial crop of the solver frame.
    pub fn for_frame(frame: &CutawayFrame, pitch: f32, max_w: u32, r_span: f32) -> Self {
        let pitch = pitch.max(1e-6);
        let z_span = (frame.nz as f32 * frame.dz).max(pitch);
        let field_w = ((z_span / pitch).round() as u32).clamp(480, max_w.clamp(480, 2400));
        let pitch = z_span / field_w as f32;
        let frame_r = frame.nr as f32 * frame.dr;
        let r_span = r_span.max(pitch).min(frame_r.max(pitch));
        let field_h = ((2.0 * r_span / pitch).round() as u32).max(8);
        Self {
            z0: frame.z0,
            z_span,
            r_span,
            pitch,
            field_w,
            field_h,
        }
    }
}

/// Radial half-window for the single-can desktop view.
///
/// The solver frame keeps a tall far-field. Fitting that tall bitmap to the
/// pane height leaves the cutaway on the left of a widescreen window. Crop
/// unused sky, but keep the tube, the mic marker, and a plume margin. The
/// crop never stretches millimetres: z and r still share one pitch.
pub fn single_can_view_radius(
    frame: &CutawayFrame,
    wall_r: f32,
    mic_r: f32,
    pane_w: f32,
    pane_h: f32,
) -> f32 {
    let frame_r = (frame.view_nr() as f32 * frame.dr).max(frame.dr);
    let geom = wall_r.max(0.012) + 0.008;
    let mic = if mic_r.is_finite() && mic_r > 0.0 {
        mic_r + 0.010
    } else {
        0.0
    };
    let min_keep = geom.max(mic).max(0.028).min(frame_r);
    let z_span = (frame.nz as f32 * frame.dz).max(1e-4);
    let aspect = (pane_w / pane_h.max(1.0)).max(0.4);
    // Title, scale bar, and footer make the bitmap taller than the field.
    // A slightly tighter radius lets the fitted image reach the pane width.
    let r_fill = z_span / (2.0 * aspect * 1.22);
    r_fill.max(min_keep).min(frame_r)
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
            hud: true,
            canvas: None,
            max_field_w: 0,
            three_panel: ThreePanelModes::default(),
            blast_z0: f32::NAN,
            body_shell_r: 0.0,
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
            bullet_nose_m: None,
            bullet_len_m: 0.0,
            bullet_radius_m: 0.0,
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
        let center = (((0.0 - origin_across) / dx).floor() as isize).clamp(0, n_across as isize - 1)
            as usize;
        let plane = if yz_plane {
            (((0.0 - field.origin[0]) / dx).floor() as isize).clamp(0, field.nx as isize - 1)
                as usize
        } else {
            (((0.0 - field.origin[1]) / dx).floor() as isize).clamp(0, field.ny as isize - 1)
                as usize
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
            bullet_nose_m: None,
            bullet_len_m: 0.0,
            bullet_radius_m: 0.0,
        }
    }

    /// Radial half of a 3D cut at `angle_deg` around the bore.
    /// 0° and 90° keep the original axis-aligned midplane walk.
    pub fn from_3d_cut_angle(
        field: &crate::euler3d::Field3D,
        gamma: f64,
        t: f64,
        angle_deg: f32,
    ) -> Self {
        let angle = crate::mesh::clamp_slice_angle_deg(angle_deg);
        if angle < 0.5 {
            return Self::from_3d_cut(field, gamma, t, false);
        }
        if (angle - 90.0).abs() < 0.5 {
            return Self::from_3d_cut(field, gamma, t, true);
        }
        let axis = Self::from_3d_cut(field, gamma, t, false);
        let nr = axis.nr;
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
        let th = (angle as f64).to_radians();
        let (ct, st) = (th.cos(), th.sin());
        for k in 0..nz {
            let z = field.origin[2] + (k as f64 + 0.5) * field.dx;
            for ir in 0..nr {
                let r = (ir as f64 + 0.5) * field.dx;
                let x = r * ct;
                let y = r * st;
                let id = k * nr + ir;
                let (w, is_solid) = sample_field3(field, x, y, z);
                solid[id] = is_solid;
                rho[id] = w.rho as f32;
                p[id] = w.p as f32;
                u[id] = w.w as f32;
                v[id] = (w.u * ct + w.v * st) as f32;
                speed[id] = w.speed() as f32;
                mach[id] = w.mach(gamma) as f32;
                temp[id] = crate::gas::temperature(w.rho, w.p) as f32;
            }
        }
        Self {
            nz,
            nr,
            z0: field.origin[2] as f32,
            dz: field.dx as f32,
            dr: field.dx as f32,
            solid,
            rho,
            p,
            u,
            v,
            speed,
            mach,
            temp,
            t,
            bullet_nose_m: None,
            bullet_len_m: 0.0,
            bullet_radius_m: 0.0,
        }
    }

    fn idx(&self, iz: usize, ir: usize) -> usize {
        iz * self.nr + ir
    }

    pub fn percentile_speed(&self, q: f32) -> f32 {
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
        let hi = self.nr.max(1);
        let want = ((r_keep / self.dr.max(1e-6)).ceil() as usize).max(1);
        want.clamp(8.min(hi), hi)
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
    let pad_l = 22u32;
    // GUI Compare draws its own labels under the panel, so the bitmap only
    // needs room for the colorbar itself. Export keeps the labeled gutter.
    let cbar_w = if overlay.hud { 236u32 } else { 44u32 };
    let wave_h = if !overlay.hud {
        10u32
    } else if overlay.wave_t.len() > 1 {
        108u32
    } else if overlay.compact {
        16u32
    } else {
        28u32
    };
    let crisp = overlay.wall.is_some();
    let (field_w, field_h, scale, pitch, z_origin) = if let Some(canvas) = overlay.canvas {
        (
            canvas.field_w,
            canvas.field_h,
            1u32,
            canvas.pitch,
            canvas.z0,
        )
    } else {
        let z_span = frame.nz as f32 * frame.dz;
        let r_span = nr as f32 * frame.dr;
        // Display pitch is finer than the solver cell so bilinear contours stay
        // smooth. Match the STL mask when one is present so a 1 px edge is kept.
        let pitch = overlay
            .wall
            .as_ref()
            .map(|w| w.dz)
            .unwrap_or(0.00010)
            .max(1e-6);
        let cap = if overlay.max_field_w == 0 {
            2400
        } else {
            overlay.max_field_w.clamp(480, 2400)
        };
        let gutter = if overlay.hud { 36 } else { 12 };
        let field_w = ((z_span / pitch).round() as u32)
            .max(overlay.min_width.saturating_sub(pad_l + cbar_w + gutter))
            .clamp(480, cap);
        let pitch = z_span / field_w as f32;
        let rows_f = if mirror { 2.0 } else { 1.0 };
        let field_h = ((rows_f * r_span / pitch).round() as u32).max(8);
        (field_w, field_h, 1u32, pitch, frame.z0)
    };
    let _ = (crisp, rows, scale);
    let gutter = if overlay.hud { 36u32 } else { 12u32 };
    let w = pad_l + field_w + cbar_w + gutter;
    // Scale overlay text with the canvas so titles stay readable after the
    // viewport fits a large high-resolution frame into the window.
    let text_scale = overlay_text_scale(w);
    let pad_t = if overlay.hud {
        22 + 12 * text_scale
    } else {
        12
    };
    let pad_b = if overlay.hud {
        48 + 16 * text_scale + wave_h
    } else {
        28
    };
    let h = pad_t + field_h + pad_b;
    let mut img = RgbImage::from_pixel(w.max(1), h.max(1), Rgb([0x14, 0x14, 0x14]));

    let v_ref = frame.percentile_speed(0.992);
    let gmax = frame.max_grad_rho();
    let (lo, hi) = legend_range(frame, cmap, v_ref);

    if overlay.wall.is_some() || overlay.canvas.is_some() || crisp {
        paint_smooth_field(
            &mut img,
            frame,
            overlay.wall.as_deref(),
            cmap,
            mirror,
            nr,
            pad_l,
            pad_t,
            field_w,
            field_h,
            pitch,
            z_origin,
            overlay.canvas.map(|c| c.r_span),
            v_ref,
            gmax,
            lo,
            hi,
            overlay,
        );
    } else {
        paint_smooth_field(
            &mut img, frame, None, cmap, mirror, nr, pad_l, pad_t, field_w, field_h, pitch,
            z_origin, None, v_ref, gmax, lo, hi, overlay,
        );
        let _ = scale;
    }

    paint_bullet(
        &mut img,
        frame,
        mirror,
        pad_l,
        pad_t,
        field_w,
        field_h,
        pitch,
        z_origin,
        overlay.canvas.map(|c| c.r_span),
        nr,
    );

    // Mic crosshair if it falls inside the cropped view.
    if overlay.mic_z.is_finite() && overlay.mic_r.is_finite() {
        let iz = ((overlay.mic_z - frame.z0) / frame.dz).round() as i32;
        let ir = (overlay.mic_r / frame.dr).round() as i32;
        let r_span = overlay
            .canvas
            .map(|c| c.r_span)
            .unwrap_or(nr as f32 * frame.dr);
        if iz >= 0
            && (iz as usize) < frame.nz
            && ir >= 0
            && (ir as usize) < nr
            && overlay.mic_r <= r_span + 0.5 * pitch
        {
            let x = pad_l + (((overlay.mic_z - z_origin) / pitch).round() as i32).max(0) as u32;
            let y_up = pad_t + (((r_span - overlay.mic_r) / pitch).round() as i32).max(0) as u32;
            crosshair(&mut img, x, y_up, Rgb([0xE8, 0x72, 0x2A]));
            if mirror {
                let y_dn =
                    pad_t + (((r_span + overlay.mic_r) / pitch).round() as i32).max(0) as u32;
                crosshair(&mut img, x, y_dn, Rgb([0xE8, 0x72, 0x2A]));
            }
        }
    }

    if overlay.hud {
        let title = if overlay.title.is_empty() {
            format!("{}   t = {:.2} ms", cmap.label(), frame.t * 1e3)
        } else {
            format!("{}   t = {:.2} ms", overlay.title, frame.t * 1e3)
        };
        draw_text(
            &mut img,
            18,
            12,
            &title,
            Rgb([0xEA, 0xEA, 0xEA]),
            text_scale,
        );

        // Scale bar and domain length sit in the reserved footer, never on the field edge.
        let bar_mm = 20.0f32;
        let bar_px = ((bar_mm / 1000.0) / pitch).round() as u32;
        let label_scale = text_scale.saturating_sub(1).max(2);
        let bx = pad_l + 4;
        let by = pad_t + field_h + 10 + 8 * label_scale;
        draw_text(
            &mut img,
            bx,
            pad_t + field_h + 8,
            "20 mm",
            Rgb([0xEA, 0xEA, 0xEA]),
            label_scale,
        );
        fill_rect(
            &mut img,
            bx,
            by,
            bar_px.max(8),
            (2 * label_scale).max(3),
            Rgb([0xEA, 0xEA, 0xEA]),
        );
        if !overlay.compact {
            draw_text(
                &mut img,
                bx + bar_px.max(8) + 12,
                pad_t + field_h + 8,
                &format!("z  {:.0} mm", frame.nz as f32 * frame.dz * 1000.0),
                Rgb([0x99, 0x99, 0x99]),
                label_scale,
            );
        }
    }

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
        if overlay.hud { 2 } else { 0 },
    );

    if overlay.hud && overlay.wave_t.len() > 1 {
        let y0 = pad_t + field_h + 30 + 16 * text_scale;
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
        vline(
            &mut img,
            x,
            y0 + 1,
            y0 + wave_h - 10,
            Rgb([0xE8, 0x72, 0x2A]),
        );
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

pub fn colorbar_range(frame: &CutawayFrame, cmap: ColorMap) -> (f32, f32) {
    legend_range(frame, cmap, frame.percentile_speed(0.992))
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

fn fade_rgb(src: Rgb<u8>, bg: Rgb<u8>, alpha: f32) -> Rgb<u8> {
    if alpha >= 0.999 {
        return src;
    }
    if alpha <= 0.001 {
        return bg;
    }
    Rgb([
        mix(bg[0] as f32, src[0] as f32, alpha) as u8,
        mix(bg[1] as f32, src[1] as f32, alpha) as u8,
        mix(bg[2] as f32, src[2] as f32, alpha) as u8,
    ])
}

fn paint_bullet(
    img: &mut RgbImage,
    frame: &CutawayFrame,
    mirror: bool,
    pad_l: u32,
    pad_t: u32,
    field_w: u32,
    field_h: u32,
    pitch: f32,
    z_origin: f32,
    r_span_override: Option<f32>,
    nr: usize,
) {
    let Some(nose) = frame.bullet_nose_m else {
        return;
    };
    if frame.bullet_len_m <= 0.0 || frame.bullet_radius_m <= 0.0 {
        return;
    }
    let spec = crate::bullet::BulletSpec {
        diameter_m: (frame.bullet_radius_m * 2.0) as f64,
        length_m: frame.bullet_len_m as f64,
        speed_mps: 0.0,
    };
    let r_span = r_span_override.unwrap_or(nr as f32 * frame.dr);
    let rows = if mirror { 2.0 * r_span } else { r_span };
    for py in 0..field_h {
        let y_m = (py as f32 + 0.5) * pitch;
        if y_m > rows {
            continue;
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
        for px in 0..field_w {
            let z = z_origin + (px as f32 + 0.5) * pitch;
            if !spec.contains(z as f64, r as f64, nose as f64) {
                continue;
            }
            let x = pad_l + px;
            let y = pad_t + py;
            if x >= img.width() || y >= img.height() {
                continue;
            }
            // Copper body with a lighter highlight along the upper shoulder.
            let highlight = (r / frame.bullet_radius_m.max(1e-6)).clamp(0.0, 1.0);
            let shade = 0.72 + 0.28 * (1.0 - highlight);
            let edge = if spec.radius_at((nose - z) as f64) - (r as f64) < pitch as f64 * 1.2 {
                0.78
            } else {
                1.0
            };
            img.put_pixel(
                x,
                y,
                Rgb([
                    (214.0 * shade * edge) as u8,
                    (132.0 * shade * edge) as u8,
                    (62.0 * shade * edge) as u8,
                ]),
            );
        }
    }
}

fn paint_smooth_field(
    img: &mut RgbImage,
    frame: &CutawayFrame,
    wall: Option<&crate::walls::WallOverlay>,
    cmap: ColorMap,
    mirror: bool,
    nr: usize,
    pad_l: u32,
    pad_t: u32,
    field_w: u32,
    field_h: u32,
    pitch: f32,
    z_origin: f32,
    r_span_override: Option<f32>,
    v_ref: f32,
    gmax: f32,
    lo: f32,
    hi: f32,
    overlay: &SceneOverlay,
) {
    let r_span = r_span_override.unwrap_or(nr as f32 * frame.dr);
    let rows = if mirror { 2.0 * r_span } else { r_span };
    let sch = schlieren_grid(frame, gmax);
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
                let z = z_origin + (px as f32 + 0.5) * pitch;
                *slot = display_pixel(
                    wall, frame, &sch, z, r, pitch, nr, cmap, v_ref, lo, hi, overlay,
                );
            }
        });
    let img_w = img.width() as usize;
    let img_h = img.height() as usize;
    let buf: &mut [u8] = img;
    for py in 0..field_h as usize {
        let y = pad_t as usize + py;
        if y >= img_h {
            break;
        }
        for px in 0..field_w as usize {
            let x = pad_l as usize + px;
            if x >= img_w {
                break;
            }
            let c = field[py * field_w as usize + px];
            let i = (y * img_w + x) * 3;
            buf[i] = c[0];
            buf[i + 1] = c[1];
            buf[i + 2] = c[2];
        }
    }
}

fn schlieren_grid(frame: &CutawayFrame, gmax: f32) -> Vec<f32> {
    let mut sch = vec![1.0f32; frame.nz * frame.nr];
    for iz in 0..frame.nz {
        for ir in 0..frame.nr {
            let id = frame.idx(iz, ir);
            if !frame.solid[id] {
                sch[id] = schlieren(frame.grad_rho(iz, ir), gmax);
            }
        }
    }
    sch
}

fn display_pixel(
    wall: Option<&crate::walls::WallOverlay>,
    frame: &CutawayFrame,
    sch: &[f32],
    z: f32,
    r: f32,
    pitch: f32,
    nr: usize,
    cmap: ColorMap,
    v_ref: f32,
    lo: f32,
    hi: f32,
    overlay: &SceneOverlay,
) -> Rgb<u8> {
    let bg = Rgb([0x14, 0x14, 0x14]);
    let r_edge = nr as f32 * frame.dr;
    let alpha = blast_cutaway_alpha(z, r, r_edge, overlay.blast_z0, overlay.body_shell_r);
    let fluid_raw = fluid_color_at(frame, sch, z, r, nr, cmap, v_ref, lo, hi).unwrap_or(bg);
    let fluid = fade_rgb(fluid_raw, bg, alpha);
    let Some(wall) = wall else {
        if coarse_solid_at(frame, z, r, nr) {
            return Rgb([0x3A, 0x40, 0x48]);
        }
        return fluid;
    };
    // Most pixels sit in open fluid. Only spend the 2x2 wall coverage near metal.
    let rr = r.abs();
    if wall.muzzle_face_hit(z, rr) {
        return Rgb([0xE8, 0xC8, 0x72]);
    }
    if wall.outline_hit(z, rr) {
        return Rgb([0xD5, 0xDE, 0xE6]);
    }
    if !wall.sample(z, rr)
        && !wall.sample(z - pitch, rr)
        && !wall.sample(z + pitch, rr)
        && !wall.sample(z, (rr - pitch).max(0.0))
        && !wall.sample(z, rr + pitch)
        && !wall.outline_hit(z - pitch, rr)
        && !wall.outline_hit(z + pitch, rr)
        && !wall.outline_hit(z, (rr - pitch).max(0.0))
        && !wall.outline_hit(z, rr + pitch)
    {
        return fluid;
    }
    // 2x2 coverage so baffle cones stay smooth when the mask and the pixel grid differ.
    let mut solid_n = 0u32;
    let mut edge_n = 0u32;
    let step = pitch * 0.25;
    for oy in [-step, step] {
        for ox in [-step, step] {
            let zz = z + ox;
            let rrw = (r + oy).abs();
            if wall.sample(zz, rrw) {
                solid_n += 1;
                if wall_edge_at(wall, zz, rrw, pitch) {
                    edge_n += 1;
                }
            }
        }
    }
    if solid_n == 0 {
        return fluid;
    }
    let barrel = wall.sample_barrel(z, rr);
    let metal = if edge_n > 0 {
        Rgb([0xD5, 0xDE, 0xE6])
    } else if barrel {
        Rgb([0x6E, 0x5A, 0x46])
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

fn coarse_solid_at(frame: &CutawayFrame, z: f32, r: f32, nr: usize) -> bool {
    let iz =
        (((z - frame.z0) / frame.dz).floor() as isize).clamp(0, frame.nz as isize - 1) as usize;
    let ir = ((r / frame.dr).floor() as isize).clamp(0, nr as isize - 1) as usize;
    if z < frame.z0 || z > frame.z0 + frame.nz as f32 * frame.dz {
        return false;
    }
    frame.solid[frame.idx(iz, ir.min(frame.nr - 1))]
}

#[derive(Clone, Copy)]
struct FluidSample {
    rho: f32,
    p: f32,
    speed: f32,
    mach: f32,
    temp: f32,
    sch: f32,
}

fn fluid_color_at(
    frame: &CutawayFrame,
    sch_grid: &[f32],
    z: f32,
    r: f32,
    nr: usize,
    cmap: ColorMap,
    v_ref: f32,
    lo: f32,
    hi: f32,
) -> Option<Rgb<u8>> {
    let sample = sample_fluid_display(frame, sch_grid, z, r, nr)?;
    Some(color_from_sample(sample, sample.sch, cmap, v_ref, lo, hi))
}

fn color_from_sample(
    sample: FluidSample,
    sch: f32,
    cmap: ColorMap,
    v_ref: f32,
    lo: f32,
    hi: f32,
) -> Rgb<u8> {
    match cmap {
        ColorMap::Schlieren => schlieren_rgb(sch),
        ColorMap::OpenFoamPro => {
            let t = (sample.speed / v_ref.max(1.0)).clamp(0.0, 1.0).sqrt();
            modulate_schlieren(turbo(t), sch)
        }
        ColorMap::Velocity => {
            let t = (sample.speed / v_ref.max(1.0)).clamp(0.0, 1.0).sqrt();
            turbo(t)
        }
        ColorMap::Mach => turbo((sample.mach / 2.4).clamp(0.0, 1.0)),
        ColorMap::LogOverpressure | ColorMap::Pressure => {
            let dp = (sample.p - P_AMB as f32).abs().max(1.0);
            let t = ((dp.log10() - lo) / (hi - lo).max(1e-3)).clamp(0.0, 1.0);
            inferno(t)
        }
        ColorMap::Temperature => {
            let t = ((sample.temp - lo) / (hi - lo).max(1e-3)).clamp(0.0, 1.0);
            magma(t)
        }
        ColorMap::Overpressure => {
            let dp_bar = (sample.p - P_AMB as f32) / 1.0e5;
            let s = dp_bar.signum() * (1.0 + dp_bar.abs()).log10();
            let t = ((s - (-0.3)) / 1.6).clamp(0.0, 1.0);
            coolwarm(t)
        }
        ColorMap::ThreePanel => {
            color_from_sample(sample, sch, ColorMap::OpenFoamPro, v_ref, lo, hi)
        }
    }
}

/// Display sample of the fluid slice. Bicubic when the 4×4 neighborhood is
/// open fluid, otherwise the masked bilinear fallback.
fn sample_fluid_display(
    frame: &CutawayFrame,
    sch_grid: &[f32],
    z: f32,
    r: f32,
    nr: usize,
) -> Option<FluidSample> {
    sample_fluid_bicubic(frame, sch_grid, z, r, nr)
        .or_else(|| sample_fluid_masked(frame, sch_grid, z, r, nr))
}

fn cubic_hermite(p0: f32, p1: f32, p2: f32, p3: f32, t: f32) -> f32 {
    let a = -0.5 * p0 + 1.5 * p1 - 1.5 * p2 + 0.5 * p3;
    let b = p0 - 2.5 * p1 + 2.0 * p2 - 0.5 * p3;
    let c = -0.5 * p0 + 0.5 * p2;
    ((a * t + b) * t + c) * t + p1
}

fn sample_fluid_bicubic(
    frame: &CutawayFrame,
    sch_grid: &[f32],
    z: f32,
    r: f32,
    nr: usize,
) -> Option<FluidSample> {
    let r = r.abs();
    let z1 = frame.z0 + frame.nz as f32 * frame.dz;
    if z < frame.z0 - frame.dz || z > z1 + frame.dz {
        return None;
    }
    let fz = (z - frame.z0) / frame.dz.max(1e-8) - 0.5;
    let fr = r / frame.dr.max(1e-8) - 0.5;
    let iz1 = fz.floor() as isize;
    let ir1 = fr.floor() as isize;
    let tz = (fz - iz1 as f32).clamp(0.0, 1.0);
    let tr = (fr - ir1 as f32).clamp(0.0, 1.0);
    let mut rows = [FluidSample {
        rho: 0.0,
        p: 0.0,
        speed: 0.0,
        mach: 0.0,
        temp: 0.0,
        sch: 0.0,
    }; 4];
    for (row, dz) in rows.iter_mut().zip([-1isize, 0, 1, 2]) {
        let mut cols = [FluidSample {
            rho: 0.0,
            p: 0.0,
            speed: 0.0,
            mach: 0.0,
            temp: 0.0,
            sch: 0.0,
        }; 4];
        for (col, dr) in cols.iter_mut().zip([-1isize, 0, 1, 2]) {
            *col = fluid_cell(frame, sch_grid, iz1 + dz, ir1 + dr, nr)?;
        }
        *row = FluidSample {
            rho: cubic_hermite(cols[0].rho, cols[1].rho, cols[2].rho, cols[3].rho, tr),
            p: cubic_hermite(cols[0].p, cols[1].p, cols[2].p, cols[3].p, tr),
            speed: cubic_hermite(cols[0].speed, cols[1].speed, cols[2].speed, cols[3].speed, tr),
            mach: cubic_hermite(cols[0].mach, cols[1].mach, cols[2].mach, cols[3].mach, tr),
            temp: cubic_hermite(cols[0].temp, cols[1].temp, cols[2].temp, cols[3].temp, tr),
            sch: cubic_hermite(cols[0].sch, cols[1].sch, cols[2].sch, cols[3].sch, tr),
        };
    }
    Some(FluidSample {
        rho: cubic_hermite(rows[0].rho, rows[1].rho, rows[2].rho, rows[3].rho, tz),
        p: cubic_hermite(rows[0].p, rows[1].p, rows[2].p, rows[3].p, tz),
        speed: cubic_hermite(rows[0].speed, rows[1].speed, rows[2].speed, rows[3].speed, tz),
        mach: cubic_hermite(rows[0].mach, rows[1].mach, rows[2].mach, rows[3].mach, tz),
        temp: cubic_hermite(rows[0].temp, rows[1].temp, rows[2].temp, rows[3].temp, tz),
        sch: cubic_hermite(rows[0].sch, rows[1].sch, rows[2].sch, rows[3].sch, tz),
    })
}

/// Bilinear sample of fluid cells only. Solid neighbors are dropped so the
/// contour never bleeds pressure or velocity into the wall.
fn sample_fluid_masked(
    frame: &CutawayFrame,
    sch_grid: &[f32],
    z: f32,
    r: f32,
    nr: usize,
) -> Option<FluidSample> {
    let r = r.abs();
    let z1 = frame.z0 + frame.nz as f32 * frame.dz;
    if z < frame.z0 - frame.dz || z > z1 + frame.dz {
        return None;
    }
    let fz = (z - frame.z0) / frame.dz.max(1e-8) - 0.5;
    let fr = r / frame.dr.max(1e-8) - 0.5;
    let iz0 = fz.floor() as isize;
    let ir0 = fr.floor() as isize;
    let tz = (fz - iz0 as f32).clamp(0.0, 1.0);
    let tr = (fr - ir0 as f32).clamp(0.0, 1.0);
    let corners = [
        (iz0, ir0, (1.0 - tz) * (1.0 - tr)),
        (iz0 + 1, ir0, tz * (1.0 - tr)),
        (iz0, ir0 + 1, (1.0 - tz) * tr),
        (iz0 + 1, ir0 + 1, tz * tr),
    ];
    let mut wsum = 0.0f32;
    let mut rho = 0.0f32;
    let mut p = 0.0f32;
    let mut speed = 0.0f32;
    let mut mach = 0.0f32;
    let mut temp = 0.0f32;
    let mut sch = 0.0f32;
    for (iz, ir, w) in corners {
        if w <= 0.0 {
            continue;
        }
        let Some(sample) = fluid_cell(frame, sch_grid, iz, ir, nr) else {
            continue;
        };
        wsum += w;
        rho += sample.rho * w;
        p += sample.p * w;
        speed += sample.speed * w;
        mach += sample.mach * w;
        temp += sample.temp * w;
        sch += sample.sch * w;
    }
    if wsum > 1e-4 {
        let inv = 1.0 / wsum;
        return Some(FluidSample {
            rho: rho * inv,
            p: p * inv,
            speed: speed * inv,
            mach: mach * inv,
            temp: temp * inv,
            sch: sch * inv,
        });
    }
    // The display point sits on a coarse solid cell that the STL wall opens.
    // Borrow the nearest fluid cell instead of painting a hole.
    fluid_sample(frame, z, r, nr).map(|(iz, ir)| {
        let id = frame.idx(iz, ir.min(frame.nr - 1));
        FluidSample {
            rho: frame.rho[id],
            p: frame.p[id],
            speed: frame.speed[id],
            mach: frame.mach[id],
            temp: frame.temp[id],
            sch: sch_grid.get(id).copied().unwrap_or(1.0),
        }
    })
}

fn fluid_cell(
    frame: &CutawayFrame,
    sch_grid: &[f32],
    iz: isize,
    ir: isize,
    nr: usize,
) -> Option<FluidSample> {
    let ir = if ir < 0 { 0 } else { ir };
    if iz < 0 || iz >= frame.nz as isize || ir >= nr as isize || ir >= frame.nr as isize {
        return None;
    }
    let id = frame.idx(iz as usize, ir as usize);
    if frame.solid[id] {
        return None;
    }
    Some(FluidSample {
        rho: frame.rho[id],
        p: frame.p[id],
        speed: frame.speed[id],
        mach: frame.mach[id],
        temp: frame.temp[id],
        sch: sch_grid.get(id).copied().unwrap_or(1.0),
    })
}

fn wall_edge_at(wall: &crate::walls::WallOverlay, z: f32, r: f32, pitch: f32) -> bool {
    if wall.outline_hit(z, r) {
        return true;
    }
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
    let iz =
        (((z - frame.z0) / frame.dz).floor() as isize).clamp(0, frame.nz as isize - 1) as usize;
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

/// Axial station under a preview-image click, in metres.
///
/// Idle cutaway previews use the same layout as `render_scene` with the default
/// HUD overlay, so a click on the breech half of the can maps to insertion depth.
pub fn preview_click_z(
    img_w: u32,
    img_h: u32,
    wall: &crate::walls::WallOverlay,
    px: f32,
    py: f32,
) -> Option<f32> {
    let frame = frame_from_wall(wall);
    let pad_l = 22u32;
    let cbar_w = 236u32;
    let gutter = 36u32;
    let field_w = img_w.saturating_sub(pad_l + cbar_w + gutter).max(1);
    let text_scale = (img_w / 700).clamp(2, 5);
    let pad_t = 22 + 12 * text_scale;
    let wave_h = 28u32;
    let pad_b = 48 + 16 * text_scale + wave_h;
    let field_h = img_h.saturating_sub(pad_t + pad_b).max(1);
    let x = px - pad_l as f32;
    if x < 0.0 || x > field_w as f32 {
        return None;
    }
    let y = py - pad_t as f32;
    if y < 0.0 || y > field_h as f32 {
        return None;
    }
    let z_span = frame.nz as f32 * frame.dz;
    Some(frame.z0 + (x / field_w as f32) * z_span)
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
        bullet_nose_m: None,
        bullet_len_m: 0.0,
        bullet_radius_m: 0.0,
    }
}

/// Sample a CAD wall mask onto another frame's display grid.
///
/// Compare uses this for a queued slot so its cutaway has the same axial and
/// radial extent as the slot that is already running.
pub fn frame_from_wall_like(wall: &crate::walls::WallOverlay, like: &CutawayFrame) -> CutawayFrame {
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
        bullet_nose_m: None,
        bullet_len_m: 0.0,
        bullet_radius_m: 0.0,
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
        bullet_nose_m: None,
        bullet_len_m: 0.0,
        bullet_radius_m: 0.0,
    }
}

pub fn render_wall_preview(wall: &crate::walls::WallOverlay) -> RgbImage {
    let pitch = wall.dz;
    let w = (wall.nz as f32).ceil() as u32;
    let h = (wall.nr as u32) * 2;
    let mut img = RgbImage::from_pixel(w.max(1), h.max(1), Rgb([0x14, 0x14, 0x14]));
    let r_span = wall.nr as f32 * wall.dr;
    for py in 0..h {
        let y_m = (py as f32 + 0.5) * pitch;
        let r = if y_m <= r_span {
            r_span - y_m
        } else {
            y_m - r_span
        };
        for px in 0..w {
            let z = wall.z0 + (px as f32 + 0.5) * wall.dz;
            let color = if wall.outline_hit(z, r) || wall.edge(z, r) {
                Rgb([0xD5, 0xDE, 0xE6])
            } else if wall.sample(z, r) {
                Rgb([0x3A, 0x40, 0x48])
            } else {
                Rgb([0x14, 0x2A, 0x3C])
            };
            img.put_pixel(px, py, color);
        }
    }
    img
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
    let modes = overlay.three_panel.sanitize();
    let mut images = Vec::with_capacity(3);
    for cmap in modes.panels {
        let title = cmap.three_panel_title();
        let caption = cmap.three_panel_caption();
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
        fill_rect(
            &mut img,
            18,
            y0,
            field_w,
            wave_h - 12,
            Rgb([0x14, 0x14, 0x14]),
        );
        stroke_rect(
            &mut img,
            18,
            y0,
            field_w,
            wave_h - 12,
            Rgb([0x44, 0x44, 0x44]),
        );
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
        vline(
            &mut img,
            x,
            y0 + 1,
            y0 + wave_h - 14,
            Rgb([0xE8, 0x72, 0x2A]),
        );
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
    if text_scale == 0 {
        return;
    }
    let hi_s = format_tick(hi, cmap, caption);
    let lo_s = format_tick(lo, cmap, caption);
    draw_text(
        img,
        x + w + 4,
        y,
        &hi_s,
        Rgb([0xEA, 0xEA, 0xEA]),
        text_scale,
    );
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
        '°' => [0x00, 0x06, 0x09, 0x09, 0x06],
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
            bullet_nose_m: None,
            bullet_len_m: 0.0,
            bullet_radius_m: 0.0,
        };
        let mut overlay = SceneOverlay::default();
        overlay.title = "V22".into();
        overlay.wave_t = vec![0.0, 0.00042, 0.0008];
        overlay.wave_p = vec![101_325.0, 140_000.0, 110_000.0];
        let single = render_scene(&frame, ColorMap::OpenFoamPro, true, &overlay);
        let triple = render_scene(&frame, ColorMap::ThreePanel, true, &overlay);
        assert!(triple.height() > single.height() * 2);
        assert_eq!(
            ColorMap::ThreePanel.label(),
            "3-Panel (Press / Vel / Schlieren)"
        );
        let defaults = ThreePanelModes::default();
        assert_eq!(
            defaults.panels,
            [
                ColorMap::LogOverpressure,
                ColorMap::OpenFoamPro,
                ColorMap::Schlieren
            ]
        );
        overlay.three_panel = defaults;
        let explicit = render_scene(&frame, ColorMap::ThreePanel, true, &overlay);
        assert_eq!(triple.as_raw(), explicit.as_raw());
    }

    #[test]
    fn three_panel_slots_follow_the_chosen_field_modes() {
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
            bullet_nose_m: None,
            bullet_len_m: 0.0,
            bullet_radius_m: 0.0,
        };
        let overlay = SceneOverlay::default();
        let default_img = render_scene(&frame, ColorMap::ThreePanel, true, &overlay);
        let mut custom = overlay.clone();
        custom.three_panel = ThreePanelModes {
            panels: [
                ColorMap::Temperature,
                ColorMap::Mach,
                ColorMap::Overpressure,
            ],
        };
        let custom_img = render_scene(&frame, ColorMap::ThreePanel, true, &custom);
        assert_eq!(default_img.width(), custom_img.width());
        assert_eq!(default_img.height(), custom_img.height());
        assert_ne!(
            default_img.as_raw(),
            custom_img.as_raw(),
            "custom 3-Panel slots must change the stacked render"
        );
        assert_eq!(ColorMap::Temperature.three_panel_title(), "TEMPERATURE (K)");
        assert_eq!(ColorMap::Mach.three_panel_caption(), "MACH NUMBER");
        assert_eq!(
            ColorMap::Overpressure.three_panel_title(),
            "OVERPRESSURE (bar)"
        );
        let nested = ThreePanelModes {
            panels: [ColorMap::ThreePanel, ColorMap::Mach, ColorMap::ThreePanel],
        }
        .sanitize();
        assert_eq!(nested.panels[0], ColorMap::LogOverpressure);
        assert_eq!(nested.panels[1], ColorMap::Mach);
        assert_eq!(nested.panels[2], ColorMap::Schlieren);
        assert!(!ColorMap::FIELD.contains(&ColorMap::ThreePanel));
        assert_eq!(ColorMap::FIELD.len(), 8);
    }

    #[test]
    fn bullet_silhouette_paints_copper_on_the_cutaway() {
        let nz = 40;
        let nr = 10;
        let n = nz * nr;
        let mut frame = CutawayFrame {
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
            t: 0.0002,
            bullet_nose_m: None,
            bullet_len_m: 0.0,
            bullet_radius_m: 0.0,
        };
        frame.set_bullet(Some((0.028, 0.012, 0.0028)));
        let overlay = SceneOverlay::default();
        let img = render_scene(&frame, ColorMap::Velocity, true, &overlay);
        let copper = img
            .pixels()
            .filter(|p| {
                p[0] > 140 && p[1] > 70 && p[1] < 170 && p[2] < 110 && p[0] > p[1] && p[1] > p[2]
            })
            .count();
        assert!(
            copper > 40,
            "expected a copper bullet silhouette, found {copper} pixels"
        );
        let mut plain = frame.clone();
        plain.set_bullet(None);
        let bare = render_scene(&plain, ColorMap::Velocity, true, &overlay);
        let bare_copper = bare
            .pixels()
            .filter(|p| {
                p[0] > 140 && p[1] > 70 && p[1] < 170 && p[2] < 110 && p[0] > p[1] && p[1] > p[2]
            })
            .count();
        assert!(
            copper > bare_copper + 40,
            "bullet paint should add copper pixels"
        );
    }

    fn ramp_frame() -> CutawayFrame {
        let nz = 8;
        let nr = 4;
        let n = nz * nr;
        let mut speed = vec![0.0f32; n];
        let mut solid = vec![false; n];
        for iz in 0..nz {
            for ir in 0..nr {
                speed[iz * nr + ir] = iz as f32 * 40.0;
            }
        }
        // A solid wall cell must not pull the neighboring fluid sample toward zero.
        solid[3 * nr + 2] = true;
        speed[3 * nr + 2] = 0.0;
        CutawayFrame {
            nz,
            nr,
            z0: 0.0,
            dz: 0.001,
            dr: 0.001,
            solid,
            rho: vec![1.2; n],
            p: vec![120_000.0; n],
            u: vec![40.0; n],
            v: vec![0.0; n],
            speed,
            mach: vec![0.1; n],
            temp: vec![300.0; n],
            t: 0.0,
            bullet_nose_m: None,
            bullet_len_m: 0.0,
            bullet_radius_m: 0.0,
        }
    }

    #[test]
    fn masked_bilinear_smooths_fluid_and_ignores_solid_cells() {
        let frame = ramp_frame();
        // Midway between cell centers iz=1 (40) and iz=2 (80).
        let z = frame.z0 + 2.0 * frame.dz;
        let r = 0.5 * frame.dr;
        let sch = schlieren_grid(&frame, frame.max_grad_rho());
        let sample = sample_fluid_masked(&frame, &sch, z, r, frame.nr).expect("fluid sample");
        assert!(
            (sample.speed - 60.0).abs() < 1.0,
            "bilinear speed should land between the two fluid cells, got {}",
            sample.speed
        );
        // Next to the solid cell at iz=3, ir=2, the fluid sample must stay on fluid values.
        let near_wall = sample_fluid_masked(
            &frame,
            &sch,
            frame.z0 + 3.5 * frame.dz,
            2.5 * frame.dr,
            frame.nr,
        )
        .expect("fluid beside wall");
        assert!(
            near_wall.speed > 40.0,
            "solid cell must not drag the fluid sample to the wall value, got {}",
            near_wall.speed
        );
    }

    #[test]
    fn bicubic_display_sample_smooths_an_open_fluid_ramp() {
        let frame = ramp_frame();
        // Midway between iz=5 (200) and iz=6 (240), away from the solid cell.
        let z = frame.z0 + 6.0 * frame.dz;
        let r = 1.5 * frame.dr;
        let sch = schlieren_grid(&frame, frame.max_grad_rho());
        let sample = sample_fluid_bicubic(&frame, &sch, z, r, frame.nr).expect("bicubic fluid");
        assert!(
            (sample.speed - 220.0).abs() < 4.0,
            "bicubic speed should stay near the ramp midpoint, got {}",
            sample.speed
        );
        let bilinear = sample_fluid_masked(&frame, &sch, z, r, frame.nr).expect("bilinear");
        assert!((sample.speed - bilinear.speed).abs() < 8.0);
    }

    fn tall_frame(nz: usize, nr: usize) -> CutawayFrame {
        let n = nz * nr;
        CutawayFrame {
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
            t: 0.0,
            bullet_nose_m: None,
            bullet_len_m: 0.0,
            bullet_radius_m: 0.0,
        }
    }

    #[test]
    fn compare_canvas_lock_gives_both_panels_the_same_width() {
        let mut a = tall_frame(180, 90);
        let b = tall_frame(150, 90);
        a.z0 = 0.0;
        let canvas = SharedCanvas::for_frames(&a, &b, 0.0002);
        let mut oa = SceneOverlay::default();
        let mut ob = SceneOverlay::default();
        oa.canvas = Some(canvas);
        ob.canvas = Some(canvas);
        let ia = render_scene(&a, ColorMap::Velocity, true, &oa);
        let ib = render_scene(&b, ColorMap::Velocity, true, &ob);
        assert_eq!(ia.width(), ib.width());
        assert_eq!(ia.height(), ib.height());
        let tight = canvas.with_radial_span(0.022);
        let mut oa = SceneOverlay::default();
        let mut ob = SceneOverlay::default();
        oa.canvas = Some(tight);
        ob.canvas = Some(tight);
        let ta = render_scene(&a, ColorMap::Velocity, true, &oa);
        let tb = render_scene(&b, ColorMap::Velocity, true, &ob);
        assert_eq!(ta.width(), tb.width());
        assert!(
            ta.height() < ia.height(),
            "compare crop should shorten the stacked panel"
        );
        assert!(
            ta.width() as f32 / ta.height().max(1) as f32 > 2.4,
            "cropped compare panel should stay wide, got {}x{}",
            ta.width(),
            ta.height()
        );
    }

    #[test]
    fn single_can_widescreen_crop_keeps_mic_and_fills_width() {
        let mut frame = tall_frame(220, 80);
        frame.dz = 0.001;
        frame.dr = 0.001;
        frame.z0 = -0.020;
        let wall_r = 0.016;
        let mic_r = 0.035;
        let full = render_scene(&frame, ColorMap::Schlieren, true, &SceneOverlay::default());
        let r = single_can_view_radius(&frame, wall_r, mic_r, 1500.0, 680.0);
        assert!(r + 1e-4 >= mic_r, "crop must keep the mic marker, r={r}");
        assert!(r + 1e-4 >= wall_r, "crop must keep the outer tube, r={r}");
        assert!(
            r < frame.view_nr() as f32 * frame.dr,
            "crop should drop unused sky"
        );
        let canvas = SharedCanvas::for_frame(&frame, 0.00010, 1600, r);
        let mut overlay = SceneOverlay::default();
        overlay.canvas = Some(canvas);
        overlay.hud = true;
        let cropped = render_scene(&frame, ColorMap::Schlieren, true, &overlay);
        let full_aspect = full.width() as f32 / full.height().max(1) as f32;
        let crop_aspect = cropped.width() as f32 / cropped.height().max(1) as f32;
        assert!(
            crop_aspect > full_aspect * 1.25,
            "widescreen crop should widen the bitmap, full {full_aspect:.2} cropped {crop_aspect:.2}"
        );
        assert!(
            crop_aspect > 1.8,
            "cropped single-can view should be wide enough for a 16:9 pane, got {crop_aspect:.2}"
        );
    }

    #[test]
    fn smooth_render_has_gradient_pixels_and_unclipped_hud() {
        let frame = ramp_frame();
        let mut overlay = SceneOverlay::default();
        overlay.title = "CAN A".into();
        overlay.wave_t = vec![0.0, 0.001, 0.002];
        overlay.wave_p = vec![101_325.0, 140_000.0, 110_000.0];
        overlay.min_width = 960;
        let img = render_scene(&frame, ColorMap::Velocity, true, &overlay);
        let mut colors = std::collections::HashSet::new();
        for p in img.pixels() {
            colors.insert([p[0], p[1], p[2]]);
        }
        assert!(
            colors.len() > 24,
            "bilinear display sampling should produce a gradient, got {} colors",
            colors.len()
        );
        // Title ink lives below the top edge, and the footer is not the last row.
        let mut title_ink = false;
        for y in 8..28 {
            for x in 16..180 {
                let p = img.get_pixel(x, y);
                if p[0] > 180 && p[1] > 180 && p[2] > 180 {
                    title_ink = true;
                }
            }
        }
        assert!(title_ink, "title must sit inside the top margin");
        let bottom = img.height() - 1;
        let mut footer_ink = false;
        for y in img.height().saturating_sub(36)..bottom {
            for x in 20..220 {
                let p = img.get_pixel(x, y);
                if p[0] > 40 || p[2] > 40 {
                    footer_ink = true;
                }
            }
        }
        assert!(
            footer_ink,
            "scale bar or waveform must remain above the bottom edge"
        );
        let mut big = frame.clone();
        big.nz = 160;
        big.nr = 48;
        let n = big.nz * big.nr;
        big.solid = vec![false; n];
        big.rho = vec![1.2; n];
        big.p = vec![120_000.0; n];
        big.u = vec![80.0; n];
        big.v = vec![0.0; n];
        big.speed = (0..n).map(|i| 40.0 + (i % big.nz) as f32).collect();
        big.mach = vec![0.2; n];
        big.temp = vec![320.0; n];
        big.dz = 0.002;
        big.dr = 0.002;
        let mut big_ov = overlay.clone();
        big_ov.min_width = 1400;
        let mut rendered = render_scene(&big, ColorMap::OpenFoamPro, true, &big_ov);
        let mut ms = f64::MAX;
        // A loaded CI box can stretch one sample. A real display regression
        // stays slow on the retries.
        for _ in 0..4 {
            let t0 = std::time::Instant::now();
            rendered = render_scene(&big, ColorMap::OpenFoamPro, true, &big_ov);
            ms = t0.elapsed().as_secs_f64() * 1e3;
            if ms < 1200.0 {
                break;
            }
        }
        eprintln!(
            "smooth display pass {ms:.1} ms for {}x{}",
            rendered.width(),
            rendered.height()
        );
        assert!(rendered.width() >= 960);
        // Export-resolution frames may take longer than a live GUI frame.
        // The ceiling leaves room for a loaded CI box; a real regression is slower.
        assert!(ms < 1200.0, "export display interpolation took {ms:.1} ms");
        big_ov.max_field_w = 1280;
        let mut live_ms = f64::MAX;
        let mut live_w = 0;
        let mut live_h = 0;
        // One slow sample on a loaded CI box is not a display regression.
        // A return to the old multi-sample path stays slow on the retry.
        for _ in 0..4 {
            let t1 = std::time::Instant::now();
            let live = render_scene(&big, ColorMap::OpenFoamPro, true, &big_ov);
            live_ms = t1.elapsed().as_secs_f64() * 1e3;
            live_w = live.width();
            live_h = live.height();
            if live_ms < 500.0 {
                break;
            }
        }
        eprintln!("gui display pass {live_ms:.1} ms for {live_w}x{live_h}");
        assert!(
            live_ms < 500.0,
            "GUI display interpolation took {live_ms:.1} ms"
        );
        let right = img.get_pixel(img.width() - 1, img.height() / 2);
        assert_eq!(
            [right[0], right[1], right[2]],
            [0x14, 0x14, 0x14],
            "colorbar labels must not run into the right edge"
        );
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
            outline: Vec::new(),
            barrel: Vec::new(),
            breech_z: 0.0,
            muzzle_z: 0.0,
            barrel_od: 0.0,
        };
        let frame = frame_from_wall(&wall);
        assert!(frame.nz >= 8 && frame.nr >= 8);
        assert!(
            !frame.solid[frame.idx(0, 0)],
            "bore stays open in the preview frame"
        );
    }

    #[test]
    fn blast_fade_keeps_interior_sharp_and_clears_body_exterior() {
        let blast_z0 = 0.160;
        let shell = 0.022;
        assert!((blast_cutaway_alpha(0.080, 0.010, 0.050, blast_z0, shell) - 1.0).abs() < 1e-5);
        assert!(blast_cutaway_alpha(0.080, 0.040, 0.050, blast_z0, shell) < 0.02);
        let mid = blast_cutaway_alpha(0.165, 0.040, 0.050, blast_z0, shell);
        assert!(mid > 0.2 && mid < 0.8, "fade band should be partial, got {mid}");
        assert!((blast_cutaway_alpha(0.180, 0.020, 0.050, blast_z0, shell) - 1.0).abs() < 1e-5);
        assert!(blast_cutaway_alpha(0.180, 0.049, 0.050, blast_z0, shell) < 0.35);
    }

    #[test]
    fn volume_trilinear_ignores_solid_and_inactive_cells() {
        let nx = 4;
        let ny = 4;
        let nz = 4;
        let n = nx * ny * nz;
        let mut p = vec![1.0e5f32; n];
        let mut solid = vec![false; n];
        let mut active = vec![true; n];
        // A solid wall and an inactive exterior cell must not pull the sample.
        solid[(1 * ny + 1) * nx + 1] = true;
        p[(1 * ny + 1) * nx + 1] = 9.0e5;
        active[(1 * ny + 1) * nx + 2] = false;
        p[(1 * ny + 1) * nx + 2] = 8.0e5;
        p[(1 * ny + 2) * nx + 1] = 2.0e5;
        let snap = VolumeSnap {
            nx,
            ny,
            nz,
            dx: 0.002,
            origin: [0.0, 0.0, 0.0],
            t: 0.0,
            gamma: 1.4,
            solid,
            active,
            rho: vec![1.2; n],
            p,
            u: vec![0.0; n],
            v: vec![0.0; n],
            w: vec![0.0; n],
            blast_z0: f32::NAN,
            body_shell_r: 0.0,
            bullet_nose_m: None,
            bullet_len_m: 0.0,
            bullet_radius_m: 0.0,
        };
        // Fluid cell beside the solid wall and inactive exterior.
        let (prim, solid_hit) = snap.sample(0.003, 0.005, 0.003);
        assert!(!solid_hit);
        assert!(
            (prim.p - 2.0e5).abs() < 2.0e4,
            "solid/inactive neighbours must not dominate the fluid sample, p={}",
            prim.p
        );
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
                solid.clone()
            },
            static_solid: solid,
            bullet: vec![false; n],
            active: vec![true; n],
            bullet_speed: 0.0,
            w: vec![crate::gas::Prim::ambient(); n],
        };
        let frame = CutawayFrame::from_3d_slice(&field, 1.4, 0.0);
        let center = ((0.0 - field.origin[0]) / dx).floor() as usize;
        assert_eq!(
            frame.nr,
            nx - center,
            "3D display frame must be the axis-to-wall half"
        );
        assert!(
            frame.nr < nx,
            "full-diameter 3D slice would mirror into a second can"
        );
        assert!(
            frame.solid[frame.idx(0, frame.nr - 1)],
            "outer +X wall stays in the radial half"
        );
        assert!(!frame.solid[frame.idx(0, 0)], "bore axis stays open");
    }
}

/// Fast check used by `--self-test`.
pub fn self_test_three_panel() -> Result<(), String> {
    let defaults = ThreePanelModes::default();
    if defaults.panels
        != [
            ColorMap::LogOverpressure,
            ColorMap::OpenFoamPro,
            ColorMap::Schlieren,
        ]
    {
        return Err("3-Panel defaults drifted from Pressure / Velocity / Schlieren".into());
    }
    if ColorMap::FIELD.contains(&ColorMap::ThreePanel) {
        return Err("3-Panel layout leaked into the field-mode list".into());
    }
    let nested = ThreePanelModes {
        panels: [ColorMap::ThreePanel, ColorMap::Mach, ColorMap::ThreePanel],
    }
    .sanitize();
    if nested.panels
        != [
            ColorMap::LogOverpressure,
            ColorMap::Mach,
            ColorMap::Schlieren,
        ]
    {
        return Err("nested 3-Panel slots were not sanitized".into());
    }
    let n = 12 * 6;
    let frame = CutawayFrame {
        nz: 12,
        nr: 6,
        z0: 0.0,
        dz: 0.001,
        dr: 0.001,
        solid: vec![false; n],
        rho: vec![1.2; n],
        p: vec![130_000.0; n],
        u: vec![55.0; n],
        v: vec![0.0; n],
        speed: vec![55.0; n],
        mach: vec![0.16; n],
        temp: vec![310.0; n],
        t: 0.0003,
        bullet_nose_m: None,
        bullet_len_m: 0.0,
        bullet_radius_m: 0.0,
    };
    let overlay = SceneOverlay::default();
    let default_img = render_scene(&frame, ColorMap::ThreePanel, true, &overlay);
    let mut custom = overlay.clone();
    custom.three_panel = ThreePanelModes {
        panels: [
            ColorMap::Temperature,
            ColorMap::Mach,
            ColorMap::Overpressure,
        ],
    };
    let custom_img = render_scene(&frame, ColorMap::ThreePanel, true, &custom);
    if default_img.as_raw() == custom_img.as_raw() {
        return Err("custom 3-Panel modes rendered the default stack".into());
    }
    if ColorMap::Temperature.three_panel_title() != "TEMPERATURE (K)" {
        return Err("Temperature slot title was wrong".into());
    }
    Ok(())
}

#[allow(dead_code)]
fn _keep_imports() {
    let _ = sound_speed(1.0, 1.0, GAMMA_AIR);
    let _ = Prim::ambient();
}
