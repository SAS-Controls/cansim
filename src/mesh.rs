//! STL orientation, immersed-boundary voxelization, and 2D cutaway extraction.

use crate::stl::{BBox, StlMesh, Tri};
use rayon::prelude::*;
use std::collections::VecDeque;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SliceMode {
    Angle0,
    Angle90,
    AzimuthalAverage,
    OpenClip,
}

impl SliceMode {
    pub fn label(self) -> &'static str {
        match self {
            SliceMode::Angle0 => "Slice 0°",
            SliceMode::Angle90 => "Slice 90°",
            SliceMode::AzimuthalAverage => "Azimuthal average",
            SliceMode::OpenClip => "Open clips",
        }
    }

    /// Plane cuts, including the Open clips wall, follow `slice_angle_deg`.
    pub fn uses_plane_angle(self) -> bool {
        !matches!(self, SliceMode::AzimuthalAverage)
    }
}

/// Keep a slice angle inside the 0°–359° control range.
pub fn clamp_slice_angle_deg(deg: f32) -> f32 {
    if !deg.is_finite() {
        return 0.0;
    }
    let mut wrapped = deg % 360.0;
    if wrapped < 0.0 {
        wrapped += 360.0;
    }
    if wrapped >= 360.0 - 1.0e-4 {
        0.0
    } else {
        wrapped.min(359.0)
    }
}

/// Angle used for a plane cut. Older callers that only set Slice 90° still cut at 90°.
pub fn plane_angle_for(mode: SliceMode, angle_deg: f32) -> f32 {
    let angle = clamp_slice_angle_deg(angle_deg);
    if mode == SliceMode::Angle90 && angle < 0.5 {
        90.0
    } else {
        angle
    }
}

/// Short canvas label, for example `SLICE 30°`.
pub fn slice_angle_label(mode: SliceMode, angle_deg: f32) -> String {
    if mode == SliceMode::AzimuthalAverage {
        "AZIMUTHAL".into()
    } else {
        format!("SLICE {:.0}°", plane_angle_for(mode, angle_deg))
    }
}

/// How the bore axis is placed before the mesh is centered.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BoreAxisMode {
    /// Fit the baffle-hole centers. Concentric cans stay on the outer center.
    Auto,
    /// Keep the v0.2.38 outer bounding-box center.
    OuterCenter,
    /// Shift by a manual offset from the outer center, in metres.
    Manual { x_m: f32, y_m: f32 },
}

impl Default for BoreAxisMode {
    fn default() -> Self {
        Self::Auto
    }
}

#[derive(Clone, Debug)]
pub struct OrientOptions {
    pub flip_breech: bool,
    /// None = auto (longest bbox axis). Some(0/1/2) = X/Y/Z.
    pub axis_override: Option<usize>,
    pub bore_axis: BoreAxisMode,
}

impl Default for OrientOptions {
    fn default() -> Self {
        Self {
            flip_breech: false,
            axis_override: None,
            bore_axis: BoreAxisMode::Auto,
        }
    }
}

#[derive(Clone, Debug, Default)]
pub(crate) struct ThreadCache {
    insert_m: f32,
    socket_r: f32,
}

#[derive(Debug)]
pub struct LoadedCan {
    pub name: String,
    pub tris: Vec<Tri>,
    pub bbox: BBox,
    pub length: f32,
    pub od: f32,
    pub axis_index: usize,
    pub breech_at_input_max: bool,
    pub flipped_by_user: bool,
    /// Bore-axis offset from the outer bounding-box center, metres, after orientation.
    pub bore_offset_x_m: f32,
    pub bore_offset_y_m: f32,
    pub(crate) thread_cache: std::sync::OnceLock<ThreadCache>,
}

impl LoadedCan {
    /// Radius from the bore axis that covers the outer wall.
    pub fn outer_radius_m(&self) -> f32 {
        let rx = self.bbox.min[0].abs().max(self.bbox.max[0].abs());
        let ry = self.bbox.min[1].abs().max(self.bbox.max[1].abs());
        rx.max(ry).max(self.od * 0.5)
    }

    pub fn bore_offset_mm(&self) -> f32 {
        (self.bore_offset_x_m.hypot(self.bore_offset_y_m)) * 1000.0
    }
}

impl Clone for LoadedCan {
    fn clone(&self) -> Self {
        let thread_cache = std::sync::OnceLock::new();
        if let Some(cached) = self.thread_cache.get() {
            let _ = thread_cache.set(cached.clone());
        }
        Self {
            name: self.name.clone(),
            tris: self.tris.clone(),
            bbox: self.bbox,
            length: self.length,
            od: self.od,
            axis_index: self.axis_index,
            breech_at_input_max: self.breech_at_input_max,
            flipped_by_user: self.flipped_by_user,
            bore_offset_x_m: self.bore_offset_x_m,
            bore_offset_y_m: self.bore_offset_y_m,
            thread_cache,
        }
    }
}

impl LoadedCan {
    pub fn from_mesh(mesh: StlMesh, opt: &OrientOptions) -> Self {
        let mut tris = mesh.tris;
        let bb0 = bbox_of(&tris);
        let ext = bb0.extent();
        let axis = opt.axis_override.unwrap_or_else(|| {
            if ext[0] >= ext[1] && ext[0] >= ext[2] {
                0
            } else if ext[1] >= ext[0] && ext[1] >= ext[2] {
                1
            } else {
                2
            }
        });
        rotate_axis_to_z(&mut tris, axis);
        center_xy_shift_z(&mut tris);
        let (bore_offset_x_m, bore_offset_y_m) = align_bore_axis(&mut tris, opt.bore_axis);

        let mut breech_at_max = detect_breech_at_max(&tris);
        if opt.flip_breech {
            breech_at_max = !breech_at_max;
        }
        if breech_at_max {
            flip_z(&mut tris);
        }
        // Breech at z=0, muzzle at z=length, flow +Z.
        let bbox = bbox_of(&tris);
        let length = bbox.max[2] - bbox.min[2];
        let od = (bbox.max[0] - bbox.min[0]).max(bbox.max[1] - bbox.min[1]);
        LoadedCan {
            name: mesh.name,
            tris,
            bbox,
            length,
            od,
            axis_index: axis,
            breech_at_input_max: breech_at_max ^ opt.flip_breech,
            flipped_by_user: opt.flip_breech,
            bore_offset_x_m,
            bore_offset_y_m,
            thread_cache: std::sync::OnceLock::new(),
        }
    }

    fn thread_cache(&self) -> &ThreadCache {
        self.thread_cache.get_or_init(|| {
            let samples = opening_profile(self);
            ThreadCache {
                insert_m: detect_barrel_insert_from_profile(self, &samples),
                socket_r: socket_radius_from_profile(self, &samples).unwrap_or(0.0),
            }
        })
    }
}

fn bbox_of(tris: &[Tri]) -> BBox {
    let mut bb = BBox::empty();
    for t in tris {
        bb.include(t.a);
        bb.include(t.b);
        bb.include(t.c);
    }
    bb
}

fn rotate_axis_to_z(tris: &mut [Tri], axis: usize) {
    if axis == 2 {
        return;
    }
    for t in tris.iter_mut() {
        for p in [&mut t.n, &mut t.a, &mut t.b, &mut t.c] {
            *p = match axis {
                0 => [p[1], p[2], p[0]], // X -> Z
                1 => [p[2], p[0], p[1]], // Y -> Z
                _ => *p,
            };
        }
    }
}

/// Move the detected bore axis onto x = y = 0. Returns the offset from the
/// outer bounding-box center, in metres.
fn align_bore_axis(tris: &mut [Tri], mode: BoreAxisMode) -> (f32, f32) {
    let bb = bbox_of(tris);
    let outer_x = 0.5 * (bb.min[0] + bb.max[0]);
    let outer_y = 0.5 * (bb.min[1] + bb.max[1]);
    let (bx, by, tilt_x, tilt_y) = match mode {
        BoreAxisMode::OuterCenter => (outer_x, outer_y, 0.0, 0.0),
        BoreAxisMode::Manual { x_m, y_m } => (outer_x + x_m, outer_y + y_m, 0.0, 0.0),
        BoreAxisMode::Auto => detect_bore_line(tris, &bb).unwrap_or((outer_x, outer_y, 0.0, 0.0)),
    };
    // Concentric cans: keep the historical outer-center shift so results stay put.
    let offset = (bx - outer_x).hypot(by - outer_y);
    // Concentric cans can pick up a fraction of a millimetre of fit noise.
    // Keep those on the outer center so V21 and V22 stay unchanged.
    if matches!(mode, BoreAxisMode::Auto) && offset < 0.00120 {
        return (0.0, 0.0);
    }
    if tilt_x.abs() > 1.0e-5 || tilt_y.abs() > 1.0e-5 {
        untwist_bore(tris, tilt_x, tilt_y, bb);
    }
    let bb2 = bbox_of(tris);
    let z_mid = 0.5 * (bb2.min[2] + bb2.max[2]);
    let ax = bx; // after untwist the line is parallel; re-detect the intercept
    let ay = by;
    let _ = z_mid;
    for t in tris.iter_mut() {
        for p in [&mut t.a, &mut t.b, &mut t.c] {
            p[0] -= ax;
            p[1] -= ay;
        }
    }
    (bx - outer_x, by - outer_y)
}

fn detect_bore_line(tris: &[Tri], bb: &BBox) -> Option<(f32, f32, f32, f32)> {
    let z0 = bb.min[2];
    let z1 = bb.max[2];
    let len = (z1 - z0).max(1.0e-4);
    let od = (bb.max[0] - bb.min[0]).max(bb.max[1] - bb.min[1]);
    let mut stations = Vec::new();
    let n = 18usize;
    let mut track: Option<(f32, f32)> = None;
    // Seed from the breech, where the thread socket is a clear bore-sized opening.
    for i in 1..5 {
        let z = z0 + (0.004 + 0.003 * i as f32).min(len * 0.2);
        if let Some((x, y, r)) = opening_center(tris, z, bb, od) {
            if (0.0030..=0.0075).contains(&r) {
                track = Some((x, y));
                stations.push((z, x, y, r));
                break;
            }
        }
    }
    for i in 1..n {
        let z = z0 + len * (i as f32) / (n as f32);
        let found = if let Some((px, py)) = track {
            opening_center_near(tris, z, bb, od, px, py)
        } else {
            opening_center(tris, z, bb, od)
        };
        if let Some((x, y, r)) = found {
            track = Some((x, y));
            stations.push((z, x, y, r));
        }
    }
    if stations.len() < 3 {
        return None;
    }
    let mut radii: Vec<f32> = stations.iter().map(|s| s.3).collect();
    radii.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let hole = radii[radii.len() / 4];
    let holes: Vec<(f32, f32, f32)> = stations
        .iter()
        .filter(|s| s.3 <= hole * 1.35 && s.3 > 0.0008)
        .map(|s| (s.0, s.1, s.2))
        .collect();
    if holes.len() < 3 {
        return None;
    }
    let z_mid = 0.5 * (z0 + z1);
    let (x0, tx) = fit_line(&holes, z_mid, true);
    let (y0, ty) = fit_line(&holes, z_mid, false);
    Some((x0, y0, tx, ty))
}

fn fit_line(holes: &[(f32, f32, f32)], z_mid: f32, x_axis: bool) -> (f32, f32) {
    let n = holes.len() as f32;
    let mut sz = 0.0;
    let mut sv = 0.0;
    let mut szz = 0.0;
    let mut szv = 0.0;
    for &(z, x, y) in holes {
        let v = if x_axis { x } else { y };
        let dz = z - z_mid;
        sz += dz;
        sv += v;
        szz += dz * dz;
        szv += dz * v;
    }
    let denom = n * szz - sz * sz;
    let slope = if denom.abs() > 1.0e-12 {
        (n * szv - sz * sv) / denom
    } else {
        0.0
    };
    let intercept = (sv - slope * sz) / n;
    (intercept, slope)
}

fn untwist_bore(tris: &mut [Tri], tilt_x: f32, tilt_y: f32, bb: BBox) {
    let z_mid = 0.5 * (bb.min[2] + bb.max[2]);
    for t in tris.iter_mut() {
        for p in [&mut t.a, &mut t.b, &mut t.c] {
            let dz = p[2] - z_mid;
            p[0] -= tilt_x * dz;
            p[1] -= tilt_y * dz;
        }
    }
}

fn opening_center_near(
    tris: &[Tri],
    z: f32,
    bb: &BBox,
    od: f32,
    px: f32,
    py: f32,
) -> Option<(f32, f32, f32)> {
    let local: Vec<&Tri> = tris
        .iter()
        .filter(|t| {
            let zmin = t.a[2].min(t.b[2]).min(t.c[2]);
            let zmax = t.a[2].max(t.b[2]).max(t.c[2]);
            zmin <= z && zmax >= z
        })
        .collect();
    let mut best: Option<(f32, f32, f32)> = None;
    let span = 0.006;
    let step = 0.0006;
    let mut x = px - span;
    while x <= px + span {
        let mut y = py - span;
        while y <= py + span {
            if let Some(r) = balanced_opening_local(&local, x, y, z, od) {
                let closer = best
                    .map(|b| (x - px).hypot(y - py) < (b.0 - px).hypot(b.1 - py) - 1.0e-6 || ((x - px).hypot(y - py) - (b.0 - px).hypot(b.1 - py)).abs() < 1.0e-6 && r < b.2)
                    .unwrap_or(true);
                if closer {
                    best = Some((x, y, r));
                }
            }
            y += step;
        }
        x += step;
    }
    let _ = bb;
    best
}

fn opening_center(tris: &[Tri], z: f32, bb: &BBox, od: f32) -> Option<(f32, f32, f32)> {
    let local: Vec<&Tri> = tris
        .iter()
        .filter(|t| {
            let zmin = t.a[2].min(t.b[2]).min(t.c[2]);
            let zmax = t.a[2].max(t.b[2]).max(t.c[2]);
            zmin <= z && zmax >= z
        })
        .collect();
    if local.len() < 8 {
        return None;
    }
    let step = (od / 22.0).clamp(0.0010, 0.0020);
    let mut best: Option<(f32, f32, f32)> = None;
    let mut x = bb.min[0] + step;
    while x < bb.max[0] - step {
        let mut y = bb.min[1] + step;
        while y < bb.max[1] - step {
            if let Some(r) = balanced_opening_local(&local, x, y, z, od) {
                if best.map(|b| r < b.2).unwrap_or(true) {
                    best = Some((x, y, r));
                }
            }
            y += step;
        }
        x += step;
    }
    let (mut x, mut y, mut r) = best?;
    // Refine around the smallest opening.
    let mut span = step;
    for _ in 0..4 {
        span *= 0.5;
        let mut refined = (x, y, r);
        for dx in [-span, 0.0, span] {
            for dy in [-span, 0.0, span] {
                if let Some(rr) = balanced_opening_local(&local, x + dx, y + dy, z, od) {
                    let spread = opening_spread(&local, x + dx, y + dy, z, od).unwrap_or(f32::MAX);
                    let best_spread = opening_spread(&local, refined.0, refined.1, z, od).unwrap_or(f32::MAX);
                    if spread + 1.0e-6 < best_spread || ((spread - best_spread).abs() < 1.0e-6 && rr < refined.2) {
                        refined = (x + dx, y + dy, rr);
                    }
                }
            }
        }
        x = refined.0;
        y = refined.1;
        r = refined.2;
    }
    Some((x, y, r))
}

fn opening_spread(tris: &[&Tri], x: f32, y: f32, z: f32, od: f32) -> Option<f32> {
    let mut hits = [0.0f32; 8];
    for k in 0..8 {
        let th = (k as f32) * std::f32::consts::TAU / 8.0;
        hits[k] = ray_radius_local(tris, [x, y, z], [th.cos(), th.sin(), 0.0], od)?;
    }
    let mut sorted = hits;
    sorted.sort_by(|a, b| a.partial_cmp(b).unwrap());
    Some(sorted[7] - sorted[0])
}

fn balanced_opening_local(tris: &[&Tri], x: f32, y: f32, z: f32, od: f32) -> Option<f32> {
    let mut hits = [0.0f32; 8];
    for k in 0..8 {
        let th = (k as f32) * std::f32::consts::TAU / 8.0;
        hits[k] = ray_radius_local(tris, [x, y, z], [th.cos(), th.sin(), 0.0], od)?;
    }
    let mut sorted = hits;
    sorted.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let med = sorted[4];
    // Baffle and bore holes are a few millimetres. Sub-millimetre vents and
    // the blast chamber are not the bullet path.
    if med < 0.0022 || med > od * 0.36 {
        return None;
    }
    let spread = sorted[7] - sorted[0];
    if spread > med * 0.28 {
        return None;
    }
    Some(med)
}

fn center_xy_shift_z(tris: &mut [Tri]) {
    let bb = bbox_of(tris);
    let cx = 0.5 * (bb.min[0] + bb.max[0]);
    let cy = 0.5 * (bb.min[1] + bb.max[1]);
    let z0 = bb.min[2];
    for t in tris.iter_mut() {
        for p in [&mut t.a, &mut t.b, &mut t.c] {
            p[0] -= cx;
            p[1] -= cy;
            p[2] -= z0;
        }
    }
}

fn flip_z(tris: &mut [Tri]) {
    let bb = bbox_of(tris);
    let z1 = bb.max[2];
    for t in tris.iter_mut() {
        for p in [&mut t.a, &mut t.b, &mut t.c] {
            p[2] = z1 - p[2];
        }
        t.n[2] = -t.n[2];
        std::mem::swap(&mut t.b, &mut t.c);
    }
}

fn inner_radius_near(tris: &[Tri], z0: f32, z1: f32, od: f32) -> f32 {
    let r_cut = 0.42 * od;
    let mut rs: Vec<f32> = Vec::new();
    for t in tris {
        for p in [t.a, t.b, t.c] {
            if p[2] >= z0 && p[2] <= z1 {
                let r = (p[0] * p[0] + p[1] * p[1]).sqrt();
                if r < r_cut {
                    rs.push(r);
                }
            }
        }
    }
    if rs.is_empty() {
        return 0.0;
    }
    rs.sort_by(|a, b| a.partial_cmp(b).unwrap());
    rs[rs.len() / 10]
}

fn detect_breech_at_max(tris: &[Tri]) -> bool {
    let bb = bbox_of(tris);
    let len = (bb.max[2] - bb.min[2]).max(1e-6);
    let od = (bb.max[0] - bb.min[0]).max(bb.max[1] - bb.min[1]);
    let band = (0.06 * len).max(0.004);
    let r_lo = inner_radius_near(tris, bb.min[2], bb.min[2] + band, od);
    let r_hi = inner_radius_near(tris, bb.max[2] - band, bb.max[2], od);
    // Thread / breech end has the wider bore opening.
    r_hi > r_lo * 1.08
}

#[derive(Clone, Debug)]
pub struct Domain {
    pub x0: f32,
    pub y0: f32,
    pub z0: f32,
    pub x1: f32,
    pub y1: f32,
    pub z1: f32,
}

#[derive(Clone, Debug)]
pub struct Grid3 {
    pub nx: usize,
    pub ny: usize,
    pub nz: usize,
    pub dx: f32,
    pub origin: [f32; 3],
    pub solid: Vec<bool>,
}

impl Grid3 {
    #[inline]
    pub fn idx(&self, i: usize, j: usize, k: usize) -> usize {
        (k * self.ny + j) * self.nx + i
    }

    #[inline]
    pub fn center(&self, i: usize, j: usize, k: usize) -> [f32; 3] {
        [
            self.origin[0] + (i as f32 + 0.5) * self.dx,
            self.origin[1] + (j as f32 + 0.5) * self.dx,
            self.origin[2] + (k as f32 + 0.5) * self.dx,
        ]
    }

    pub fn sample_solid(&self, x: f32, y: f32, z: f32) -> bool {
        let i = ((x - self.origin[0]) / self.dx).floor() as i32;
        let j = ((y - self.origin[1]) / self.dx).floor() as i32;
        let k = ((z - self.origin[2]) / self.dx).floor() as i32;
        if i < 0 || j < 0 || k < 0 {
            return false;
        }
        let (i, j, k) = (i as usize, j as usize, k as usize);
        if i >= self.nx || j >= self.ny || k >= self.nz {
            return false;
        }
        self.solid[self.idx(i, j, k)]
    }
}

pub fn make_domain(can: &LoadedCan, stub: f32, exterior_z: f32, r_max: f32) -> Domain {
    Domain {
        x0: -r_max,
        y0: -r_max,
        z0: can.bbox.min[2] - stub,
        x1: r_max,
        y1: r_max,
        z1: can.bbox.max[2] + exterior_z,
    }
}

/// Radial shell kept live around the suppressor OD so side ports can vent.
pub const BODY_SHELL_MARGIN_M: f32 = 0.007;
/// Soft display fade from the muzzle blast zone into the unsimulated body exterior.
pub const BLAST_FADE_M: f32 = 0.010;

/// Axial station where the wide muzzle-blast exterior begins.
///
/// Behind this plane the 3D solver keeps only the can interior plus a thin
/// shell. Ahead of it the domain opens to the virtual mic.
pub fn blast_zone_start_z(muzzle_z: f32, mic_distance_m: f32) -> f32 {
    let lead = (0.5 * mic_distance_m).max(0.020);
    muzzle_z - lead
}

/// Live radius around the tube behind the muzzle blast zone.
pub fn body_shell_radius_m(can_od: f32) -> f32 {
    can_od * 0.5 + BODY_SHELL_MARGIN_M
}

/// Mark unused exterior air along the suppressor body as inactive.
///
/// Cells stay in the Cartesian grid so 360° re-slice still has a symmetric
/// box, but the solver skips them and the cutaway paints them as background.
pub fn body_exterior_active(grid: &Grid3, shell_r: f32, z_blast_start: f32) -> Vec<bool> {
    let n = grid.nx * grid.ny * grid.nz;
    let mut active = vec![true; n];
    for k in 0..grid.nz {
        for j in 0..grid.ny {
            for i in 0..grid.nx {
                let c = grid.center(i, j, k);
                let r = (c[0] * c[0] + c[1] * c[1]).sqrt();
                let id = grid.idx(i, j, k);
                if c[2] < z_blast_start && r > shell_r && !grid.solid[id] {
                    active[id] = false;
                }
            }
        }
    }
    active
}

/// Approximate solved volume after the body-exterior mask, used to size `dx`.
pub fn active_domain_volume(
    r_max: f32,
    z0: f32,
    z1: f32,
    shell_r: f32,
    z_blast_start: f32,
) -> f32 {
    let z_blast = z_blast_start.clamp(z0, z1);
    let body_len = (z_blast - z0).max(0.0);
    let blast_len = (z1 - z_blast).max(0.0);
    let body = std::f32::consts::PI * shell_r * shell_r * body_len;
    let blast = (2.0 * r_max) * (2.0 * r_max) * blast_len;
    (body + blast).max(1.0e-9)
}

/// Longest rear thread engagement CanSim will seat the stub barrel into.
pub const BARREL_INSERT_MAX_M: f32 = 0.035;

pub fn clamp_barrel_insert_m(insert_m: f32) -> f32 {
    if !insert_m.is_finite() {
        return 0.0;
    }
    insert_m.clamp(0.0, BARREL_INSERT_MAX_M)
}

/// Axial station of the barrel muzzle after the stub is seated in the threads.
pub fn barrel_muzzle_z(can: &LoadedCan, insert_m: f32) -> f32 {
    can.bbox.min[2] + clamp_barrel_insert_m(insert_m)
}

/// Resolve a run setting. Negative means auto-detect from the STL.
pub fn resolve_barrel_insert_m(can: &LoadedCan, requested_m: f64) -> f32 {
    if requested_m < 0.0 {
        detect_barrel_insert_m(can)
    } else {
        clamp_barrel_insert_m(requested_m as f32)
    }
}

/// Inner radius of the rear thread socket, measured from the STL opening.
///
/// Returns 0 when the breech has no usable socket, so callers can fall back to
/// a caliber-sized barrel wall.
pub fn detect_socket_radius_m(can: &LoadedCan) -> f32 {
    can.thread_cache().socket_r
}

/// Barrel outer radius: the thread/mount opening, never the blast chamber or can OD.
pub fn barrel_outer_radius_m(can: &LoadedCan, bore_r: f32) -> f32 {
    let bore = bore_r.max(0.0008);
    let min_od = (bore + 0.00115).max(bore * 1.28);
    let socket = detect_socket_radius_m(can);
    let cap = (can.od * 0.42).max(min_od);
    if socket > bore + 0.00035 {
        socket.max(min_od).min(cap)
    } else {
        min_od.min(cap)
    }
}

/// Scan forward from the breech face and return the thread-socket depth.
///
/// The tight socket opens outward into the blast chamber. The returned depth is
/// the distance from the rear face to the *start* of that shoulder or taper,
/// capped at 35 mm. A can with no clear step returns 0 so a flush adapter stays
/// available.
pub fn detect_barrel_insert_m(can: &LoadedCan) -> f32 {
    can.thread_cache().insert_m
}

fn detect_barrel_insert_from_profile(can: &LoadedCan, samples: &[(f32, f32)]) -> f32 {
    let z_breech = can.bbox.min[2];
    if samples.len() < 8 {
        return 0.0;
    }
    let Some(socket) = socket_radius_from_profile(can, &samples) else {
        return 0.0;
    };
    let smooth = smooth_profile(&samples);
    // Thread teeth chatter around the socket. The envelope is the widest opening
    // that still belongs to the threaded mount, so a later taper is the first
    // station that leaves that envelope.
    let envelope = socket_envelope(can, &smooth, socket);
    let jump = (socket * 0.07).max(0.00050);
    let need = 0.0010f32;
    let dz = profile_dz(&samples);
    let mut run = 0.0f32;
    let mut step_z = None;
    for (zz, r) in &smooth {
        if *zz < z_breech + 0.003 {
            continue;
        }
        if *r >= envelope + jump {
            run += dz;
            if run >= need {
                step_z = Some(*zz - run + dz);
                break;
            }
        } else {
            run = 0.0;
        }
    }
    let Some(step) = step_z else {
        return 0.0;
    };
    clamp_barrel_insert_m(step - z_breech)
}

fn opening_profile(can: &LoadedCan) -> Vec<(f32, f32)> {
    let z_breech = can.bbox.min[2];
    // The mesh is centered on the bore axis, which is the origin.
    let cx = 0.0;
    let cy = 0.0;
    let dz = 0.00035f32;
    let z_limit = (z_breech + BARREL_INSERT_MAX_M).min(can.bbox.max[2] - 0.006);
    let mut samples = Vec::new();
    if z_limit <= z_breech + 0.004 {
        return samples;
    }
    let mut z = z_breech + 0.0008;
    while z <= z_limit {
        if let Some(r) = opening_radius(can, cx, cy, z) {
            samples.push((z, r));
        }
        z += dz;
    }
    samples
}

fn socket_radius_from_profile(can: &LoadedCan, samples: &[(f32, f32)]) -> Option<f32> {
    let band = socket_band_radii(can, samples);
    if band.len() < 3 {
        return None;
    }
    let socket = median(&band);
    if socket < 0.002 || socket > can.od * 0.42 {
        None
    } else {
        Some(socket)
    }
}

fn socket_band_radii(can: &LoadedCan, samples: &[(f32, f32)]) -> Vec<f32> {
    let z_breech = can.bbox.min[2];
    // Use only the tight breech opening. A short mount opens into the chamber
    // inside the first few millimetres, and that wider radius is not the barrel OD.
    let early: Vec<f32> = samples
        .iter()
        .filter(|(zz, _)| *zz >= z_breech + 0.0012 && *zz <= z_breech + 0.0032)
        .map(|(_, r)| *r)
        .collect();
    if early.len() < 2 {
        return Vec::new();
    }
    let r_ref = median(&early);
    let keep = (r_ref * 0.10).max(0.00055);
    samples
        .iter()
        .filter(|(zz, r)| {
            *zz >= z_breech + 0.0012 && *zz <= z_breech + 0.008 && (*r - r_ref).abs() <= keep
        })
        .map(|(_, r)| *r)
        .collect()
}

fn socket_envelope(can: &LoadedCan, samples: &[(f32, f32)], socket: f32) -> f32 {
    let mut band = socket_band_radii(can, samples);
    if band.is_empty() {
        return socket;
    }
    band.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let hi = band[((band.len() - 1) * 9) / 10];
    hi.max(socket)
}

fn smooth_profile(samples: &[(f32, f32)]) -> Vec<(f32, f32)> {
    if samples.len() < 3 {
        return samples.to_vec();
    }
    let mut out = Vec::with_capacity(samples.len());
    out.push(samples[0]);
    for i in 1..samples.len() - 1 {
        let mut trio = [samples[i - 1].1, samples[i].1, samples[i + 1].1];
        trio.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        out.push((samples[i].0, trio[1]));
    }
    out.push(samples[samples.len() - 1]);
    out
}

fn profile_dz(samples: &[(f32, f32)]) -> f32 {
    if samples.len() < 2 {
        0.00035
    } else {
        (samples[1].0 - samples[0].0).abs().max(1.0e-5)
    }
}

fn median(values: &[f32]) -> f32 {
    let mut v = values.to_vec();
    v.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    v[v.len() / 2]
}

fn opening_radius(can: &LoadedCan, cx: f32, cy: f32, z: f32) -> Option<f32> {
    let mut hits = Vec::new();
    for k in 0..8 {
        let th = (k as f32) * std::f32::consts::TAU / 8.0;
        let dir = [th.cos(), th.sin(), 0.0];
        if let Some(r) = ray_radius(&can.tris, [cx, cy, z], dir, can.od) {
            hits.push(r);
        }
    }
    if hits.len() < 4 {
        None
    } else {
        Some(median(&hits))
    }
}

fn ray_radius(tris: &[Tri], origin: [f32; 3], dir: [f32; 3], od: f32) -> Option<f32> {
    let mut best = od;
    let mut hit = false;
    for t in tris {
        if let Some(dist) = ray_triangle(origin, dir, t) {
            if dist > 0.00015 && dist < best {
                best = dist;
                hit = true;
            }
        }
    }
    hit.then_some(best)
}

fn ray_radius_local(tris: &[&Tri], origin: [f32; 3], dir: [f32; 3], od: f32) -> Option<f32> {
    let mut best = od;
    let mut hit = false;
    for t in tris {
        if let Some(dist) = ray_triangle(origin, dir, t) {
            if dist > 0.00015 && dist < best {
                best = dist;
                hit = true;
            }
        }
    }
    hit.then_some(best)
}

fn ray_triangle(origin: [f32; 3], dir: [f32; 3], t: &Tri) -> Option<f32> {
    let eps = 1e-8;
    let e1 = sub(t.b, t.a);
    let e2 = sub(t.c, t.a);
    let p = cross(dir, e2);
    let det = dot(e1, p);
    if det.abs() < eps {
        return None;
    }
    let inv = 1.0 / det;
    let s = sub(origin, t.a);
    let u = dot(s, p) * inv;
    if !(0.0..=1.0).contains(&u) {
        return None;
    }
    let q = cross(s, e1);
    let v = dot(dir, q) * inv;
    if v < 0.0 || u + v > 1.0 {
        return None;
    }
    let dist = dot(e2, q) * inv;
    (dist > eps).then_some(dist)
}

fn cross(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// Seat a cylindrical stub barrel and seal the rear mount.
///
/// The barrel is a true tube: bore ID stays open and the OD is capped at the
/// thread/mount opening. It never expands into the blast chamber. Behind the
/// breech the stub is the same cylinder. Inside the threaded mount a short
/// collar closes voxel gaps between the barrel OD and the thread wall, and the
/// rear face is sealed out to the can OD so gas cannot leak backwards.
pub fn seat_barrel_insert(grid: &mut Grid3, can: &LoadedCan, bore_r: f32, insert_m: f32) {
    let insert = clamp_barrel_insert_m(insert_m);
    let z_breech = can.bbox.min[2];
    let z_muzzle = barrel_muzzle_z(can, insert);
    let barrel_od = barrel_outer_radius_m(can, bore_r);
    let mount_depth = detect_barrel_insert_m(can);
    let z_mount_end = if mount_depth > 0.0 {
        z_breech + mount_depth
    } else {
        z_breech
    };
    let collar_r = (barrel_od + 0.0015).min(can.outer_radius_m());
    let rear_seal_r = can.outer_radius_m();
    let rear_band = 1.6 * grid.dx;
    for k in 0..grid.nz {
        let z = grid.origin[2] + (k as f32 + 0.5) * grid.dx;
        if z >= z_muzzle && insert > 0.0 {
            continue;
        }
        if insert <= 0.0 && z >= z_breech {
            continue;
        }
        for j in 0..grid.ny {
            let y = grid.origin[1] + (j as f32 + 0.5) * grid.dx;
            for i in 0..grid.nx {
                let x = grid.origin[0] + (i as f32 + 0.5) * grid.dx;
                let r = (x * x + y * y).sqrt();
                let id = grid.idx(i, j, k);
                if z < z_breech {
                    // Upstream stub is the same cylinder as the inserted barrel.
                    if r <= bore_r {
                        grid.solid[id] = false;
                    } else if r <= barrel_od {
                        grid.solid[id] = true;
                    } else if r < can.outer_radius_m() * 1.10 {
                        grid.solid[id] = false;
                    }
                    continue;
                }
                if insert <= 0.0 {
                    continue;
                }
                if r <= bore_r {
                    grid.solid[id] = false;
                } else if r <= barrel_od {
                    grid.solid[id] = true;
                } else if z <= z_breech + rear_band && r <= rear_seal_r {
                    // Rear mount face: close the annulus so the breech cannot leak.
                    grid.solid[id] = true;
                } else if z <= z_mount_end + 0.4 * grid.dx && r <= collar_r {
                    // Thread collar only. Past the mount the barrel stays a tube.
                    grid.solid[id] = true;
                }
            }
        }
    }
}

pub fn voxelize(can: &LoadedCan, domain: &Domain, dx: f32, bore_r: f32) -> Grid3 {
    let nx = (((domain.x1 - domain.x0) / dx).ceil() as usize).max(4);
    let ny = (((domain.y1 - domain.y0) / dx).ceil() as usize).max(4);
    let nz = (((domain.z1 - domain.z0) / dx).ceil() as usize).max(8);
    let origin = [domain.x0, domain.y0, domain.z0];
    let n = nx * ny * nz;
    let mut shell = vec![false; n];

    // Bin triangles for local queries.
    let bins = 32usize;
    let mut buckets: Vec<Vec<usize>> = vec![Vec::new(); bins * bins * bins];
    let sx = (domain.x1 - domain.x0).max(1e-6);
    let sy = (domain.y1 - domain.y0).max(1e-6);
    let sz = (domain.z1 - domain.z0).max(1e-6);
    let bin_of = |p: [f32; 3]| -> (usize, usize, usize) {
        let ix = (((p[0] - domain.x0) / sx) * bins as f32).floor() as i32;
        let iy = (((p[1] - domain.y0) / sy) * bins as f32).floor() as i32;
        let iz = (((p[2] - domain.z0) / sz) * bins as f32).floor() as i32;
        (
            ix.clamp(0, bins as i32 - 1) as usize,
            iy.clamp(0, bins as i32 - 1) as usize,
            iz.clamp(0, bins as i32 - 1) as usize,
        )
    };
    for (ti, t) in can.tris.iter().enumerate() {
        let mut mn = t.a;
        let mut mx = t.a;
        for p in [t.b, t.c] {
            for d in 0..3 {
                mn[d] = mn[d].min(p[d]);
                mx[d] = mx[d].max(p[d]);
            }
        }
        let (i0, j0, k0) = bin_of(mn);
        let (i1, j1, k1) = bin_of(mx);
        for k in k0..=k1 {
            for j in j0..=j1 {
                for i in i0..=i1 {
                    buckets[(k * bins + j) * bins + i].push(ti);
                }
            }
        }
    }

    let thick = 0.55 * dx;
    let barrel_od = barrel_outer_radius_m(can, bore_r);
    let mark: Vec<bool> = (0..n)
        .into_par_iter()
        .map(|id| {
            let i = id % nx;
            let j = (id / nx) % ny;
            let k = id / (nx * ny);
            let c = [
                origin[0] + (i as f32 + 0.5) * dx,
                origin[1] + (j as f32 + 0.5) * dx,
                origin[2] + (k as f32 + 0.5) * dx,
            ];
            // Stub barrel wall upstream of the can: a cylinder at the thread OD.
            if c[2] < can.bbox.min[2] + 0.25 * dx {
                let r = (c[0] * c[0] + c[1] * c[1]).sqrt();
                if r > bore_r && r <= barrel_od {
                    return true;
                }
            }
            if c[2] < can.bbox.min[2] - dx || c[2] > can.bbox.max[2] + dx {
                return false;
            }
            let r = (c[0] * c[0] + c[1] * c[1]).sqrt();
            if r > 0.5 * can.od + 3.0 * dx {
                return false;
            }
            let (bi, bj, bk) = bin_of(c);
            let mut near = false;
            'search: for kk in bk.saturating_sub(1)..=(bk + 1).min(bins - 1) {
                for jj in bj.saturating_sub(1)..=(bj + 1).min(bins - 1) {
                    for ii in bi.saturating_sub(1)..=(bi + 1).min(bins - 1) {
                        for &ti in &buckets[(kk * bins + jj) * bins + ii] {
                            let t = &can.tris[ti];
                            if point_tri_dist(c, t.a, t.b, t.c) <= thick {
                                near = true;
                                break 'search;
                            }
                        }
                    }
                }
            }
            near
        })
        .collect();
    shell.copy_from_slice(&mark);

    // Flood fluid from domain boundary and bore centreline.
    let mut fluid = vec![false; n];
    let mut q = VecDeque::new();
    let idx = |i: usize, j: usize, k: usize| (k * ny + j) * nx + i;
    let try_seed = |i: usize, j: usize, k: usize, fluid: &mut [bool], q: &mut VecDeque<(usize, usize, usize)>| {
        let id = idx(i, j, k);
        if !shell[id] && !fluid[id] {
            fluid[id] = true;
            q.push_back((i, j, k));
        }
    };
    for k in 0..nz {
        for j in 0..ny {
            try_seed(0, j, k, &mut fluid, &mut q);
            try_seed(nx - 1, j, k, &mut fluid, &mut q);
        }
        for i in 0..nx {
            try_seed(i, 0, k, &mut fluid, &mut q);
            try_seed(i, ny - 1, k, &mut fluid, &mut q);
        }
    }
    for j in 0..ny {
        for i in 0..nx {
            try_seed(i, j, 0, &mut fluid, &mut q);
            try_seed(i, j, nz - 1, &mut fluid, &mut q);
        }
    }
    // Bore seeds through the can. A coarse 3D cell can sit on the shell, so
    // also seed every non-shell cell inside the bore radius.
    let ic = ((0.0 - origin[0]) / dx).floor() as i32;
    let jc = ((0.0 - origin[1]) / dx).floor() as i32;
    if ic >= 0 && jc >= 0 && (ic as usize) < nx && (jc as usize) < ny {
        for k in 0..nz {
            try_seed(ic as usize, jc as usize, k, &mut fluid, &mut q);
        }
    }
    for k in 0..nz {
        for j in 0..ny {
            for i in 0..nx {
                let c = [
                    origin[0] + (i as f32 + 0.5) * dx,
                    origin[1] + (j as f32 + 0.5) * dx,
                    origin[2] + (k as f32 + 0.5) * dx,
                ];
                let r = (c[0] * c[0] + c[1] * c[1]).sqrt();
                if r <= bore_r {
                    try_seed(i, j, k, &mut fluid, &mut q);
                }
            }
        }
    }
    let neigh = [
        (1i32, 0, 0),
        (-1, 0, 0),
        (0, 1, 0),
        (0, -1, 0),
        (0, 0, 1),
        (0, 0, -1),
    ];
    while let Some((i, j, k)) = q.pop_front() {
        for (di, dj, dk) in neigh {
            let ni = i as i32 + di;
            let nj = j as i32 + dj;
            let nk = k as i32 + dk;
            if ni < 0 || nj < 0 || nk < 0 {
                continue;
            }
            let (ni, nj, nk) = (ni as usize, nj as usize, nk as usize);
            if ni >= nx || nj >= ny || nk >= nz {
                continue;
            }
            let id = idx(ni, nj, nk);
            if !shell[id] && !fluid[id] {
                fluid[id] = true;
                q.push_back((ni, nj, nk));
            }
        }
    }

    let mut solid = vec![false; n];
    for id in 0..n {
        solid[id] = shell[id] || !fluid[id];
        // Keep stub bore open even if a seed missed a cell.
        let i = id % nx;
        let j = (id / nx) % ny;
        let k = id / (nx * ny);
        let c = [
            origin[0] + (i as f32 + 0.5) * dx,
            origin[1] + (j as f32 + 0.5) * dx,
            origin[2] + (k as f32 + 0.5) * dx,
        ];
        if c[2] < can.bbox.min[2] {
            let r = (c[0] * c[0] + c[1] * c[1]).sqrt();
            if r <= bore_r {
                solid[id] = false;
            } else if r <= barrel_od {
                solid[id] = true;
            } else {
                solid[id] = false;
            }
        }
        // Domain corners and the outer margin stay air even if a shell leak
        // tried to paint the bounding box solid.
        let on_corner = (i == 0 || i + 1 == nx) && (j == 0 || j + 1 == ny) && (k == 0 || k + 1 == nz);
        let r = (c[0] * c[0] + c[1] * c[1]).sqrt();
        if on_corner || r > can.outer_radius_m() + 3.0 * dx {
            if c[2] >= can.bbox.min[2] {
                solid[id] = false;
            }
        }
    }

    Grid3 {
        nx,
        ny,
        nz,
        dx,
        origin,
        solid,
    }
}

#[derive(Clone, Debug)]
pub struct Mask2D {
    pub nz: usize,
    pub nr: usize,
    pub dz: f32,
    pub dr: f32,
    pub z0: f32,
    pub solid: Vec<bool>,
}

impl Mask2D {
    #[inline]
    pub fn idx(&self, iz: usize, ir: usize) -> usize {
        iz * self.nr + ir
    }
    #[inline]
    pub fn is_solid(&self, iz: usize, ir: usize) -> bool {
        self.solid[self.idx(iz, ir)]
    }
}

pub fn extract_cutaway(grid: &Grid3, mode: SliceMode) -> Mask2D {
    let angle = if mode == SliceMode::Angle90 { 90.0 } else { 0.0 };
    extract_cutaway_angled(grid, mode, angle)
}

/// 2D wall mask from the STL voxel grid.
///
/// Plane modes sample the cross-section at `angle_deg` around the bore.
/// Open clips and azimuthal average keep their circumferential rules.
pub fn extract_cutaway_angled(grid: &Grid3, mode: SliceMode, angle_deg: f32) -> Mask2D {
    let nr = (grid.nx / 2).max(4);
    let nz = grid.nz;
    let mut solid = vec![false; nz * nr];
    let angle = plane_angle_for(mode, angle_deg);
    let th = angle.to_radians();
    let (ct, st) = (th.cos(), th.sin());
    for iz in 0..nz {
        for ir in 0..nr {
            let r = (ir as f32 + 0.5) * grid.dx;
            let z = grid.origin[2] + (iz as f32 + 0.5) * grid.dx;
            let is_solid = match mode {
                SliceMode::Angle0 | SliceMode::Angle90 => {
                    grid.sample_solid(r * ct, r * st, z) || grid.sample_solid(-r * ct, -r * st, z)
                }
                SliceMode::AzimuthalAverage => {
                    let samples = 16;
                    let mut n_solid = 0;
                    for s in 0..samples {
                        let th = (s as f32) * std::f32::consts::TAU / samples as f32;
                        if grid.sample_solid(r * th.cos(), r * th.sin(), z) {
                            n_solid += 1;
                        }
                    }
                    n_solid * 2 >= samples
                }
                SliceMode::OpenClip => {
                    // Keep a chamber open if any clip or lattice port connects it.
                    let samples = 16;
                    let mut n_solid = 0;
                    for s in 0..samples {
                        let th = (s as f32) * std::f32::consts::TAU / samples as f32;
                        if grid.sample_solid(r * th.cos(), r * th.sin(), z) {
                            n_solid += 1;
                        }
                    }
                    n_solid * 4 >= samples * 3
                }
            };
            solid[iz * nr + ir] = is_solid;
        }
    }
    Mask2D {
        nz,
        nr,
        dz: grid.dx,
        dr: grid.dx,
        z0: grid.origin[2],
        solid,
    }
}

pub fn extend_mask_radius(mask: &Mask2D, nr_new: usize) -> Mask2D {
    let nr_new = nr_new.max(mask.nr);
    let mut solid = vec![false; mask.nz * nr_new];
    for iz in 0..mask.nz {
        for ir in 0..mask.nr {
            solid[iz * nr_new + ir] = mask.solid[iz * mask.nr + ir];
        }
    }
    Mask2D {
        nz: mask.nz,
        nr: nr_new,
        dz: mask.dz,
        dr: mask.dr,
        z0: mask.z0,
        solid,
    }
}

pub fn preview_mask(can: &LoadedCan, bore_r: f32, mode: SliceMode) -> Mask2D {
    preview_mask_seated(can, bore_r, mode, 0.0)
}

pub fn preview_mask_seated(can: &LoadedCan, bore_r: f32, mode: SliceMode, insert_m: f32) -> Mask2D {
    let angle = if mode == SliceMode::Angle90 { 90.0 } else { 0.0 };
    preview_mask_seated_angled(can, bore_r, mode, insert_m, angle)
}

pub fn preview_mask_seated_angled(
    can: &LoadedCan,
    bore_r: f32,
    mode: SliceMode,
    insert_m: f32,
    angle_deg: f32,
) -> Mask2D {
    // Slice the STL onto the 2D cutaway. A full 3D voxelize is reserved for Run.
    crate::walls::preview_cutaway_mask(can, bore_r, mode, insert_m, angle_deg)
}

fn point_tri_dist(p: [f32; 3], a: [f32; 3], b: [f32; 3], c: [f32; 3]) -> f32 {
    let ab = sub(b, a);
    let ac = sub(c, a);
    let ap = sub(p, a);
    let d1 = dot(ab, ap);
    let d2 = dot(ac, ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return dist(p, a);
    }
    let bp = sub(p, b);
    let d3 = dot(ab, bp);
    let d4 = dot(ac, bp);
    if d3 >= 0.0 && d4 <= d3 {
        return dist(p, b);
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return dist(p, add(a, scale(ab, v)));
    }
    let cp = sub(p, c);
    let d5 = dot(ab, cp);
    let d6 = dot(ac, cp);
    if d6 >= 0.0 && d5 <= d6 {
        return dist(p, c);
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return dist(p, add(a, scale(ac, w)));
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return dist(p, add(b, scale(sub(c, b), w)));
    }
    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    dist(p, add(a, add(scale(ab, v), scale(ac, w))))
}

#[inline]
fn sub(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
#[inline]
fn add(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
#[inline]
fn scale(a: [f32; 3], s: f32) -> [f32; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}
#[inline]
fn dot(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
#[inline]
fn dist(a: [f32; 3], b: [f32; 3]) -> f32 {
    let d = sub(a, b);
    dot(d, d).sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::stl::load_stl;
    use std::path::Path;

    #[test]
    fn body_exterior_mask_keeps_tube_shell_and_muzzle_blast_zone() {
        let can = crate::walls::synthetic_suppressor();
        let r_max = can.od * 0.5 + 0.034;
        let domain = make_domain(&can, 0.014, 0.040, r_max);
        let dx = 0.0020;
        let grid = voxelize(&can, &domain, dx, 0.0028);
        let muzzle = can.bbox.max[2];
        let z_blast = blast_zone_start_z(muzzle, 0.035);
        let shell = body_shell_radius_m(can.od);
        let active = body_exterior_active(&grid, shell, z_blast);
        let mut inactive_body = 0usize;
        let mut live_blast = 0usize;
        let mut live_shell = 0usize;
        for k in 0..grid.nz {
            for j in 0..grid.ny {
                for i in 0..grid.nx {
                    let c = grid.center(i, j, k);
                    let r = (c[0] * c[0] + c[1] * c[1]).sqrt();
                    let id = grid.idx(i, j, k);
                    if c[2] < z_blast && r > shell + dx && !grid.solid[id] {
                        assert!(!active[id], "body exterior should be inactive");
                        inactive_body += 1;
                    }
                    if c[2] > z_blast + dx && r > can.od * 0.5 + 0.012 && r < r_max - dx {
                        assert!(active[id], "muzzle blast exterior must stay live");
                        live_blast += 1;
                    }
                    if c[2] < z_blast && r < shell - dx && r > can.od * 0.5 + dx && !grid.solid[id]
                    {
                        assert!(active[id], "thin shell around the tube stays live");
                        live_shell += 1;
                    }
                }
            }
        }
        assert!(inactive_body > 50, "expected a large unused body exterior");
        assert!(live_blast > 20, "muzzle blast zone missing live exterior cells");
        assert!(live_shell > 5, "port shell around the tube was masked away");
        let full = (2.0 * r_max) * (2.0 * r_max) * (domain.z1 - domain.z0);
        let trimmed = active_domain_volume(r_max, domain.z0, domain.z1, shell, z_blast);
        assert!(
            trimmed < full,
            "mask should drop body exterior volume, trimmed {trimmed} full {full}"
        );
    }

    #[test]
    fn v21_v22_orient_breech_and_muzzle() {
        for name in [
            "testdata/V21_Slim_CF_30mm_180mm_9baffle_PRINT_threads_up.stl",
            "testdata/V22_Scorpius_CF_30mm_180mm_PRINT_threads_up.stl",
        ] {
            let mesh = load_stl(Path::new(name)).expect(name);
            let can = LoadedCan::from_mesh(mesh, &OrientOptions::default());
            assert!(can.length > 0.17 && can.length < 0.19, "length {}", can.length);
            assert!(can.od > 0.028 && can.od < 0.032, "od {}", can.od);
            // After orient, breech is z≈0 with a wider opening than the muzzle.
            let r_b = inner_radius_near(&can.tris, 0.0, 0.012, can.od);
            let r_m = inner_radius_near(&can.tris, can.length - 0.012, can.length, can.od);
            assert!(
                r_b > r_m,
                "{name}: breech r {r_b} should exceed muzzle r {r_m}"
            );
        }
    }

    #[test]
    fn v21_voxel_and_slice_keep_chamber_air_and_wall_solid() {
        let path = Path::new("testdata/V21_Slim_CF_30mm_180mm_9baffle_PRINT_threads_up.stl");
        if !path.exists() {
            return;
        }
        let mesh = load_stl(path).unwrap();
        let can = LoadedCan::from_mesh(mesh, &OrientOptions::default());
        let r_max = can.od * 0.5 + 0.012;
        let domain = make_domain(&can, 0.012, 0.020, r_max);
        let dx = 0.0016;
        let grid = voxelize(&can, &domain, dx, 0.0028);
        assert!(!grid.solid[0], "3D domain corner must be air");
        let z = can.bbox.min[2] + 0.5 * can.length;
        assert!(
            !grid.sample_solid(0.0004, 0.0, z),
            "3D bore centre must be air"
        );
        assert!(
            !grid.sample_solid(can.od * 0.5 + 0.006, 0.0, z),
            "3D exterior must be air"
        );
        let mut wall = false;
        let mut r = can.od * 0.40;
        while r < can.od * 0.52 {
            if grid.sample_solid(r, 0.0, z) || grid.sample_solid(-r, 0.0, z) {
                wall = true;
            }
            r += dx;
        }
        assert!(wall, "3D outer wall must be solid");
        let mask = extract_cutaway(&grid, SliceMode::Angle0);
        let iz = (((z - mask.z0) / mask.dz).floor() as usize).min(mask.nz - 1);
        assert!(!mask.is_solid(iz, 0), "2D slice bore must be air");
        let mut wall2 = false;
        for ir in 0..mask.nr {
            let rr = (ir as f32 + 0.5) * mask.dr;
            if rr > can.od * 0.40 && rr < can.od * 0.52 && mask.is_solid(iz, ir) {
                wall2 = true;
            }
        }
        assert!(wall2, "2D slice outer wall must be solid");
    }

    #[test]
    fn synthetic_voxel_keeps_chamber_air_and_wall_solid() {
        let can = crate::walls::synthetic_suppressor();
        let r_max = can.od * 0.5 + 0.012;
        let domain = make_domain(&can, 0.012, 0.020, r_max);
        for dx in [0.0016_f32, 0.0030] {
            let grid = voxelize(&can, &domain, dx, 0.0028);
            assert!(!grid.solid[0], "dx={dx}: domain corner must be air");
            let z = 0.018;
            assert!(
                !grid.sample_solid(0.0004, 0.0, z),
                "dx={dx}: bore centre must be air"
            );
            assert!(
                !grid.sample_solid(0.012, 0.0, z),
                "dx={dx}: blast chamber must be air"
            );
            assert!(
                grid.sample_solid(0.0225, 0.0, z) || grid.sample_solid(-0.0225, 0.0, z),
                "dx={dx}: outer tube wall must be solid"
            );
            assert!(
                !grid.sample_solid(can.od * 0.5 + 0.006, 0.0, z),
                "dx={dx}: outside the tube must be air"
            );
        }
    }

    fn threaded_socket_can(depth: f32) -> LoadedCan {
        let r_out = 0.015f32;
        let r_socket = 0.0065f32;
        let r_chamber = 0.012f32;
        let length = 0.080f32;
        let mut tris = Vec::new();
        let segs = 24usize;
        let cyl = |r: f32, th: f32, z: f32| [r * th.cos(), r * th.sin(), z];
        let push_quad = |tris: &mut Vec<Tri>, a: [f32; 3], b: [f32; 3], c: [f32; 3], d: [f32; 3]| {
            tris.push(Tri {
                n: [0.0, 0.0, 1.0],
                a,
                b,
                c,
            });
            tris.push(Tri {
                n: [0.0, 0.0, 1.0],
                a,
                b: c,
                c: d,
            });
        };
        for i in 0..segs {
            let t0 = i as f32 * std::f32::consts::TAU / segs as f32;
            let t1 = (i + 1) as f32 * std::f32::consts::TAU / segs as f32;
            // Outer tube.
            push_quad(
                &mut tris,
                cyl(r_out, t0, 0.0),
                cyl(r_out, t1, 0.0),
                cyl(r_out, t1, length),
                cyl(r_out, t0, length),
            );
            // Thread socket, then the wider blast chamber.
            push_quad(
                &mut tris,
                cyl(r_socket, t0, 0.0),
                cyl(r_socket, t0, depth),
                cyl(r_socket, t1, depth),
                cyl(r_socket, t1, 0.0),
            );
            push_quad(
                &mut tris,
                cyl(r_chamber, t0, depth),
                cyl(r_chamber, t0, length),
                cyl(r_chamber, t1, length),
                cyl(r_chamber, t1, depth),
            );
            // Rear face, chamber step, and muzzle face.
            push_quad(
                &mut tris,
                cyl(r_socket, t0, 0.0),
                cyl(r_out, t0, 0.0),
                cyl(r_out, t1, 0.0),
                cyl(r_socket, t1, 0.0),
            );
            push_quad(
                &mut tris,
                cyl(r_socket, t0, depth),
                cyl(r_chamber, t0, depth),
                cyl(r_chamber, t1, depth),
                cyl(r_socket, t1, depth),
            );
            push_quad(
                &mut tris,
                cyl(r_chamber, t0, length),
                cyl(r_out, t0, length),
                cyl(r_out, t1, length),
                cyl(r_chamber, t1, length),
            );
        }
        LoadedCan {
            name: "threaded-socket".into(),
            tris,
            bbox: BBox {
                min: [-r_out, -r_out, 0.0],
                max: [r_out, r_out, length],
            },
            length,
            od: r_out * 2.0,
            axis_index: 2,
            breech_at_input_max: false,
            thread_cache: std::sync::OnceLock::new(),
            flipped_by_user: false,
            bore_offset_x_m: 0.0,
            bore_offset_y_m: 0.0,
        }
    }

    fn tapered_throat_can(thread_depth: f32, taper_len: f32) -> LoadedCan {
        let r_out = 0.015f32;
        let r_socket = 0.0065f32;
        let r_chamber = 0.012f32;
        let length = 0.080f32;
        let z_taper_end = thread_depth + taper_len;
        let mut tris = Vec::new();
        let segs = 24usize;
        let cyl = |r: f32, th: f32, z: f32| [r * th.cos(), r * th.sin(), z];
        let push_quad = |tris: &mut Vec<Tri>, a: [f32; 3], b: [f32; 3], c: [f32; 3], d: [f32; 3]| {
            tris.push(Tri {
                n: [0.0, 0.0, 1.0],
                a,
                b,
                c,
            });
            tris.push(Tri {
                n: [0.0, 0.0, 1.0],
                a,
                b: c,
                c: d,
            });
        };
        for i in 0..segs {
            let t0 = i as f32 * std::f32::consts::TAU / segs as f32;
            let t1 = (i + 1) as f32 * std::f32::consts::TAU / segs as f32;
            push_quad(
                &mut tris,
                cyl(r_out, t0, 0.0),
                cyl(r_out, t1, 0.0),
                cyl(r_out, t1, length),
                cyl(r_out, t0, length),
            );
            push_quad(
                &mut tris,
                cyl(r_socket, t0, 0.0),
                cyl(r_socket, t0, thread_depth),
                cyl(r_socket, t1, thread_depth),
                cyl(r_socket, t1, 0.0),
            );
            push_quad(
                &mut tris,
                cyl(r_socket, t0, thread_depth),
                cyl(r_chamber, t0, z_taper_end),
                cyl(r_chamber, t1, z_taper_end),
                cyl(r_socket, t1, thread_depth),
            );
            push_quad(
                &mut tris,
                cyl(r_chamber, t0, z_taper_end),
                cyl(r_chamber, t0, length),
                cyl(r_chamber, t1, length),
                cyl(r_chamber, t1, z_taper_end),
            );
            push_quad(
                &mut tris,
                cyl(r_socket, t0, 0.0),
                cyl(r_out, t0, 0.0),
                cyl(r_out, t1, 0.0),
                cyl(r_socket, t1, 0.0),
            );
            push_quad(
                &mut tris,
                cyl(r_chamber, t0, length),
                cyl(r_out, t0, length),
                cyl(r_out, t1, length),
                cyl(r_chamber, t1, length),
            );
        }
        LoadedCan {
            name: "tapered-throat".into(),
            tris,
            bbox: BBox {
                min: [-r_out, -r_out, 0.0],
                max: [r_out, r_out, length],
            },
            length,
            od: r_out * 2.0,
            axis_index: 2,
            breech_at_input_max: false,
            thread_cache: std::sync::OnceLock::new(),
            flipped_by_user: false,
            bore_offset_x_m: 0.0,
            bore_offset_y_m: 0.0,
        }
    }

    #[test]
    fn threaded_socket_depth_is_detected_from_the_bore_step() {
        let can = threaded_socket_can(0.019);
        let insert = detect_barrel_insert_m(&can);
        assert!(
            (insert - 0.019).abs() < 0.0015,
            "expected about 19 mm thread depth, got {:.2} mm",
            insert * 1000.0
        );
        let path = Path::new("testdata/V21_Slim_CF_30mm_180mm_9baffle_PRINT_threads_up.stl");
        if path.exists() {
            let mesh = load_stl(path).unwrap();
            let v21 = LoadedCan::from_mesh(mesh, &OrientOptions::default());
            let v21_insert = detect_barrel_insert_m(&v21);
            assert!(
                (0.017..0.022).contains(&v21_insert),
                "V21 thread depth should stop at the blast-chamber shoulder, got {:.2} mm",
                v21_insert * 1000.0
            );
        }
    }

    #[test]
    fn tapered_throat_depth_stops_at_the_thread_shoulder() {
        let can = tapered_throat_can(0.016, 0.010);
        let insert = detect_barrel_insert_m(&can);
        assert!(
            (insert - 0.016).abs() < 0.0018,
            "tapered throat should seat at the 16 mm shoulder, got {:.2} mm",
            insert * 1000.0
        );
        assert!(
            insert < 0.020,
            "detector overshot into the blast-chamber taper: {:.2} mm",
            insert * 1000.0
        );
    }

    #[test]
    fn barrel_muzzle_z_is_strictly_monotonic_with_insertion_mm() {
        let can = threaded_socket_can(0.019);
        let bore = 0.0028f32;
        let breech = can.bbox.min[2];
        let depths_mm = [0.0_f32, 15.0, 20.0, 22.0, 25.0, 26.5, 27.0];
        let mut prev_z = f32::NEG_INFINITY;
        let mut prev_wall_z = f32::NEG_INFINITY;
        for mm in depths_mm {
            let insert = mm / 1000.0;
            let z = barrel_muzzle_z(&can, insert);
            assert!(
                (z - (breech + insert)).abs() < 1e-6,
                "{mm:.1} mm must place the muzzle exactly {mm:.1} mm past the breech face, got {:.4} mm",
                (z - breech) * 1000.0
            );
            assert!(
                z > prev_z,
                "barrel muzzle Z must increase with insertion: {mm:.1} mm produced {z:.6}, previous {prev_z:.6}"
            );
            prev_z = z;

            let wall = crate::walls::build_wall_overlay_angled(
                &can,
                SliceMode::Angle0,
                bore,
                insert,
                0.0,
            );
            assert!(
                (wall.muzzle_z - z).abs() < 1e-6,
                "cutaway muzzle at {mm:.1} mm must match barrel_muzzle_z"
            );
            assert!(
                wall.muzzle_z > prev_wall_z,
                "cutaway muzzle Z must increase with insertion at {mm:.1} mm"
            );
            prev_wall_z = wall.muzzle_z;
        }

        let z20 = barrel_muzzle_z(&can, 0.020);
        let z25 = barrel_muzzle_z(&can, 0.025);
        let z265 = barrel_muzzle_z(&can, 0.0265);
        let z27 = barrel_muzzle_z(&can, 0.027);
        assert!(z20 < z25 && z25 < z265 && z265 < z27);
        assert!((z27 - z20 - 0.007).abs() < 1e-6);
    }

    #[test]
    fn seated_stub_seals_the_rear_thread_socket() {
        let can = threaded_socket_can(0.019);
        let bore = 0.0028f32;
        let r_max = can.od * 0.5 + 0.012;
        let domain = make_domain(&can, 0.012, 0.020, r_max);
        let dx = 0.0008;
        let mut open = voxelize(&can, &domain, dx, bore);
        let mut seated = open.clone();
        seat_barrel_insert(&mut seated, &can, bore, 0.019);
        let z = 0.010;
        assert!(
            !open.sample_solid(0.0045, 0.0, z),
            "unseated thread socket should stay open beside the bore"
        );
        assert!(
            seated.sample_solid(0.0045, 0.0, z),
            "seated barrel must fill the socket between the bore and the thread wall"
        );
        assert!(
            !seated.sample_solid(0.0010, 0.0, z),
            "barrel bore must stay open through the seated threads"
        );
        assert!(
            !seated.sample_solid(0.0080, 0.0, 0.030),
            "blast chamber must stay open past the barrel muzzle"
        );
        // No fluid bridge from the rear exterior into the socket annulus.
        let mut leak = false;
        for k in 0..seated.nz {
            let zz = seated.origin[2] + (k as f32 + 0.5) * seated.dx;
            if zz < -0.001 || zz > 0.018 {
                continue;
            }
            for j in 0..seated.ny {
                for i in 0..seated.nx {
                    let c = seated.center(i, j, k);
                    let r = (c[0] * c[0] + c[1] * c[1]).sqrt();
                    if r > bore + dx && r < 0.0062 && !seated.solid[seated.idx(i, j, k)] {
                        leak = true;
                    }
                }
            }
        }
        assert!(!leak, "rear mount seam still has a fluid gap");
        let _ = &mut open;
    }

    #[test]
    fn barrel_od_never_widens_inside_the_blast_chamber() {
        let can = threaded_socket_can(0.019);
        let bore = 0.0028f32;
        let insert = 0.030f32;
        let barrel_od = barrel_outer_radius_m(&can, bore);
        assert!(
            barrel_od < 0.0080,
            "barrel OD must stay at the thread opening, got {:.2} mm",
            barrel_od * 1000.0
        );
        let r_max = can.od * 0.5 + 0.012;
        let domain = make_domain(&can, 0.012, 0.020, r_max);
        let dx = 0.0008;
        let mut grid = voxelize(&can, &domain, dx, bore);
        seat_barrel_insert(&mut grid, &can, bore, insert);
        let z_chamber = 0.024;
        assert!(
            grid.sample_solid(0.0045, 0.0, z_chamber),
            "overshot barrel wall must stay solid at the thread OD"
        );
        assert!(
            !grid.sample_solid(0.0080, 0.0, z_chamber),
            "barrel OD widened into the blast chamber"
        );
        assert!(
            !grid.sample_solid(0.0010, 0.0, z_chamber),
            "barrel bore must stay open through the overshot muzzle"
        );
        assert!(
            !grid.sample_solid(barrel_od + 0.0025, 0.0, z_chamber),
            "annulus around an overshot barrel must stay chamber air"
        );
        // Upstream stub is the same cylinder, not a plug out to the can OD.
        assert!(grid.sample_solid(0.0045, 0.0, -0.004));
        assert!(
            !grid.sample_solid(0.0120, 0.0, -0.004),
            "upstream stub widened past the thread OD"
        );
        let z_muzzle = barrel_muzzle_z(&can, insert);
        assert!((z_muzzle - 0.030).abs() < 1e-6);
        assert!(
            !grid.sample_solid(0.0010, 0.0, z_muzzle + 0.0015),
            "bore must open into the chamber at the requested muzzle plane"
        );
        // Rear face remains sealed beside the barrel.
        assert!(
            grid.sample_solid(0.010, 0.0, 0.0004),
            "breech face must stay sealed around the barrel"
        );
        let mask = extract_cutaway(&grid, SliceMode::Angle0);
        let iz = (((z_chamber - mask.z0) / mask.dz).floor() as usize).min(mask.nz - 1);
        let mut wide_solid = false;
        for ir in 0..mask.nr {
            let rr = (ir as f32 + 0.5) * mask.dr;
            if rr > barrel_od + 0.002 && rr < 0.011 && mask.is_solid(iz, ir) {
                wide_solid = true;
            }
        }
        assert!(
            !wide_solid,
            "2D solver mask grew the barrel past the thread OD inside the chamber"
        );
    }

    #[test]
    fn wall_overlay_barrel_stays_cylindrical_when_insert_overshoots() {
        let can = threaded_socket_can(0.019);
        let bore = 0.0028f32;
        let wall = crate::walls::build_wall_overlay_angled(
            &can,
            SliceMode::Angle0,
            bore,
            0.030,
            0.0,
        );
        assert!(wall.sample(0.024, 0.0045), "barrel wall missing in the chamber");
        assert!(
            !wall.sample(0.024, 0.0080),
            "visual barrel widened inside the blast chamber"
        );
        assert!(wall.sample_barrel(0.010, 0.0045));
        assert!(!wall.sample_barrel(0.010, 0.0120));
        assert!((wall.muzzle_z - 0.030).abs() < 1e-6);
    }

    #[test]
    fn bullet_and_blowdown_start_at_the_seated_barrel_muzzle() {
        let can = threaded_socket_can(0.019);
        let bore = 0.0028f32;
        let insert = 0.019f32;
        let r_max = can.od * 0.5 + 0.012;
        let domain = make_domain(&can, 0.016, 0.020, r_max);
        let dx = 0.0008;
        let mut grid = voxelize(&can, &domain, dx, bore);
        seat_barrel_insert(&mut grid, &can, bore, insert);
        let mask = extract_cutaway(&grid, SliceMode::Angle0);
        let breech = barrel_muzzle_z(&can, insert) as f64;
        let drive = crate::ammo::BlastDrive::from_preset(crate::ammo::AmmoPreset::Lr22Standard, 16.0);
        let mut solver = crate::axi::AxiSolver::new(
            &mask,
            drive.clone(),
            can.bbox.max[2] as f64,
            breech,
            0.12,
            0.035,
        );
        let bullet = crate::bullet::spec_for(&drive);
        solver.enable_bullet(bullet);
        assert!(
            (solver.bullet_nose_z - breech).abs() < 1e-9,
            "bullet nose must start at the barrel muzzle"
        );
        assert!(
            (breech - 0.019).abs() < 1e-6,
            "barrel muzzle must sit at the end of the threads"
        );
        solver.prime_inlet();
        let sample = |z: f64, r: f64| solver.field.sample(z, r).p;
        assert!(
            sample(-0.004, 0.0) > 120_000.0,
            "barrel bore behind the bullet must carry the blowdown"
        );
        assert!(
            sample(0.024, 0.0) < 110_000.0,
            "blast chamber must not be primed inside the threads"
        );
    }
}
