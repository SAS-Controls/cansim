//! High-resolution suppressor wall mask for display.
//!
//! The CFD grid stays coarse. The visual cutaway is one flat slice through the
//! mesh axis center, so baffle cones and threads draw as CAD edges instead of
//! voxel stairs or an azimuthal smear.

use crate::mesh::{clamp_slice_angle_deg, plane_angle_for, LoadedCan, SliceMode};
use crate::stl::Tri;
use rayon::prelude::*;
use std::collections::{HashMap, HashSet};

const PITCH: f32 = 0.00008;
const STUB: f32 = 0.020;
/// Weld slice-segment endpoints closer than this so a microscopic STL seam
/// cannot split one wall into two crossings. 0.05 mm, enough for a 0.02 mm gap
/// and fine enough to keep thread teeth apart.
const SNAP_GAP: f32 = 0.00005;
/// Drop only numerically empty segments. Fine CAD tessellations produce many
/// real slice chords shorter than `SNAP_GAP`; those still have to cross scanlines.
const DEGEN_SEG: f32 = 1.0e-7;
/// Vertices closer than this to the cutting plane count as on-plane.
const PLANE_EPS: f32 = 1.0e-7;

#[derive(Clone, Debug)]
pub struct WallOverlay {
    pub z0: f32,
    pub dz: f32,
    pub dr: f32,
    pub nz: usize,
    pub nr: usize,
    pub solid: Vec<bool>,
    /// Solid cells that touch air. Empty after a `.cansim` load, in which case
    /// the renderer falls back to the solid-boundary test.
    pub outline: Vec<bool>,
    /// Barrel metal, distinct from the suppressor body. Empty after a legacy load.
    pub barrel: Vec<bool>,
    pub breech_z: f32,
    pub muzzle_z: f32,
    pub barrel_od: f32,
}

impl WallOverlay {
    #[inline]
    pub fn idx(&self, iz: usize, ir: usize) -> usize {
        iz * self.nr + ir
    }

    pub fn sample(&self, z: f32, r: f32) -> bool {
        if r < 0.0 {
            return self.sample(z, -r);
        }
        let iz = ((z - self.z0) / self.dz).floor() as i32;
        let ir = (r / self.dr).floor() as i32;
        if iz < 0 || ir < 0 {
            return false;
        }
        let (iz, ir) = (iz as usize, ir as usize);
        if iz >= self.nz || ir >= self.nr {
            return false;
        }
        self.solid[self.idx(iz, ir)]
    }

    pub fn outline_hit(&self, z: f32, r: f32) -> bool {
        if self.outline.len() != self.solid.len() {
            return false;
        }
        let r = r.abs();
        let iz = ((z - self.z0) / self.dz).floor() as i32;
        let ir = (r / self.dr).floor() as i32;
        if iz < 0 || ir < 0 {
            return false;
        }
        let (iz, ir) = (iz as usize, ir as usize);
        if iz >= self.nz || ir >= self.nr {
            return false;
        }
        self.outline[self.idx(iz, ir)]
    }

    pub fn edge(&self, z: f32, r: f32) -> bool {
        if self.outline_hit(z, r) {
            return true;
        }
        if !self.sample(z, r) {
            return false;
        }
        let dz = self.dz;
        let dr = self.dr;
        !self.sample(z - dz, r)
            || !self.sample(z + dz, r)
            || !self.sample(z, r - dr)
            || !self.sample(z, (r + dr).max(0.0))
    }

    pub fn sample_barrel(&self, z: f32, r: f32) -> bool {
        if self.barrel.len() == self.solid.len() {
            let r = r.abs();
            let iz = ((z - self.z0) / self.dz).floor() as i32;
            let ir = (r / self.dr).floor() as i32;
            if iz < 0 || ir < 0 {
                return false;
            }
            let (iz, ir) = (iz as usize, ir as usize);
            if iz >= self.nz || ir >= self.nr {
                return false;
            }
            return self.barrel[self.idx(iz, ir)];
        }
        self.infer_barrel(z, r)
    }

    pub fn muzzle_face_hit(&self, z: f32, r: f32) -> bool {
        let muzzle = if self.muzzle_z.is_finite() {
            self.muzzle_z
        } else {
            return false;
        };
        let od = if self.barrel_od > 0.0 {
            self.barrel_od
        } else {
            self.infer_barrel_od()
        };
        let r = r.abs();
        (z - muzzle).abs() <= self.dz * 1.6 && r <= od + self.dr
    }

    fn infer_barrel_od(&self) -> f32 {
        let z = self.z0 + 0.004;
        let mut od = 0.0f32;
        let mut r = 0.0002;
        let r_max = self.nr as f32 * self.dr;
        while r < r_max * 0.48 {
            if self.sample(z, r) {
                od = r;
            } else if od > 0.0 {
                break;
            }
            r += self.dr;
        }
        od
    }

    fn infer_barrel(&self, z: f32, r: f32) -> bool {
        let od = if self.barrel_od > 0.0 {
            self.barrel_od
        } else {
            self.infer_barrel_od()
        };
        if od <= 0.0 {
            return false;
        }
        let breech = if self.breech_z.is_finite() {
            self.breech_z
        } else {
            self.z0 + STUB
        };
        let muzzle = if self.muzzle_z.is_finite() {
            self.muzzle_z
        } else {
            breech
        };
        let r = r.abs();
        z < muzzle + self.dz && r <= od + self.dr && self.sample(z, r) && (z < breech || r > 0.0004)
    }
}

/// Slice-plane normal and in-plane radial axis. Both stay orthogonal to +Z.
pub fn slice_plane_axes(angle_deg: f32) -> ([f32; 3], [f32; 3]) {
    let th = clamp_slice_angle_deg(angle_deg).to_radians();
    let (ct, st) = (th.cos(), th.sin());
    ([-st, ct, 0.0], [ct, st, 0.0])
}

pub fn build_wall_overlay(can: &LoadedCan, mode: SliceMode, bore_r: f32) -> WallOverlay {
    build_wall_overlay_seated(can, mode, bore_r, 0.0)
}

pub fn build_wall_overlay_seated(
    can: &LoadedCan,
    mode: SliceMode,
    bore_r: f32,
    insert_m: f32,
) -> WallOverlay {
    let angle = if mode == SliceMode::Angle90 { 90.0 } else { 0.0 };
    build_wall_overlay_angled(can, mode, bore_r, insert_m, angle)
}

/// Crisp wall mask for one plane cut at `angle_deg` around the bore axis.
pub fn build_wall_overlay_angled(
    can: &LoadedCan,
    mode: SliceMode,
    bore_r: f32,
    insert_m: f32,
    angle_deg: f32,
) -> WallOverlay {
    let mut wall = build_wall_cutaway(can, mode, bore_r, angle_deg);
    seat_wall_overlay(&mut wall, can, bore_r, insert_m);
    wall
}

/// Slice the STL onto the cutaway plane without seating the barrel.
///
/// Thread-depth edits reuse this mask and only repaint the cylindrical barrel.
pub fn build_wall_cutaway(
    can: &LoadedCan,
    mode: SliceMode,
    bore_r: f32,
    angle_deg: f32,
) -> WallOverlay {
    let z0 = can.bbox.min[2] - STUB;
    let z1 = can.bbox.max[2] + 0.004;
    let r_max = can.outer_radius_m() + 0.003;
    let dz = PITCH;
    let dr = PITCH;
    let nz = (((z1 - z0) / dz).ceil() as usize).max(8);
    let nr = ((r_max / dr).ceil() as usize).max(8);
    let mut solid = vec![false; nz * nr];
    let mut outline = vec![false; nz * nr];
    let barrel = vec![false; nz * nr];

    match mode {
        SliceMode::AzimuthalAverage => {
            fill_azimuth_rule(can, mode, z0, dz, dr, nz, nr, &mut solid);
            // Azimuthal winding can leave 0.08 mm pinholes. The plane slice stays crisp.
            close_mask(&mut solid, nz, nr, 2);
        }
        // One flat cut through the true axis center, rotated by Slice angle.
        // 0° is the X-Z plane and 90° is the Y-Z plane.
        SliceMode::Angle0 | SliceMode::Angle90 | SliceMode::OpenClip => {
            let angle = plane_angle_for(mode, angle_deg);
            fill_plane_slice_angle(can, angle, z0, dz, dr, nz, nr, &mut solid);
        }
    }
    // Exterior air is the polarity anchor. A dropped slice hit must never leave
    // the chamber solid and the outer wall empty.
    repair_slice_polarity(can, z0, dz, dr, nz, nr, &mut solid);
    // Draw the white edge from the filled solid, not from every triangle-plane
    // chord. Overlapping shells and coplanar CAD edges otherwise paint
    // criss-cross lines that the gray fill does not contain.
    outline_from_solid(&solid, nz, nr, &mut outline);

    WallOverlay {
        z0,
        dz,
        dr,
        nz,
        nr,
        solid,
        outline,
        barrel,
        breech_z: can.bbox.min[2],
        muzzle_z: can.bbox.min[2],
        barrel_od: crate::mesh::barrel_outer_radius_m(can, bore_r),
    }
}

/// Paint the cylindrical barrel onto a cached unseated cutaway.
pub fn seat_wall_overlay(wall: &mut WallOverlay, can: &LoadedCan, bore_r: f32, insert_m: f32) {
    if wall.barrel.len() != wall.solid.len() {
        wall.barrel = vec![false; wall.solid.len()];
    } else {
        wall.barrel.fill(false);
    }
    // The seated barrel is a smooth cylinder, so the solid boundary loses the
    // female thread teeth. Keep the unseated STL edges and put them back after
    // the seated outline is rebuilt from the fill.
    let thread_edges = wall.outline.clone();
    paint_stub(
        can,
        bore_r,
        insert_m,
        wall.z0,
        wall.dz,
        wall.dr,
        wall.nz,
        wall.nr,
        &mut wall.solid,
        &mut wall.barrel,
        &mut wall.outline,
    );
    repair_slice_polarity(
        can,
        wall.z0,
        wall.dz,
        wall.dr,
        wall.nz,
        wall.nr,
        &mut wall.solid,
    );
    outline_from_solid(&wall.solid, wall.nz, wall.nr, &mut wall.outline);
    restore_thread_outline(wall, can, bore_r, insert_m, &thread_edges);
    let insert = crate::mesh::clamp_barrel_insert_m(insert_m);
    wall.muzzle_z = crate::mesh::barrel_muzzle_z(can, insert);
    wall.barrel_od = crate::mesh::barrel_outer_radius_m(can, bore_r);
    wall.breech_z = can.bbox.min[2];
}

/// Put the STL thread profile back on the seated barrel. Seating fills the
/// socket with a cylinder, so these edges are the only remaining CAD teeth.
fn restore_thread_outline(
    wall: &mut WallOverlay,
    can: &LoadedCan,
    bore_r: f32,
    insert_m: f32,
    thread_edges: &[bool],
) {
    let insert = crate::mesh::clamp_barrel_insert_m(insert_m);
    if insert <= 0.0 || thread_edges.len() != wall.outline.len() {
        return;
    }
    let breech = can.bbox.min[2];
    let mount = crate::mesh::detect_barrel_insert_m(can).max(insert);
    let z0 = breech - wall.dz;
    let z1 = breech + mount + wall.dz;
    let barrel_od = crate::mesh::barrel_outer_radius_m(can, bore_r);
    let r0 = (bore_r - wall.dr).max(0.0);
    let r1 = barrel_od + 0.0025;
    for iz in 0..wall.nz {
        let z = wall.z0 + (iz as f32 + 0.5) * wall.dz;
        if z < z0 || z > z1 {
            continue;
        }
        for ir in 0..wall.nr {
            let r = (ir as f32 + 0.5) * wall.dr;
            if r < r0 || r > r1 {
                continue;
            }
            let id = iz * wall.nr + ir;
            if thread_edges[id] {
                wall.outline[id] = true;
            }
        }
    }
}

/// Fast 2D preview mask from the triangle cutaway, not a 3D voxel grid.
pub fn preview_cutaway_mask(
    can: &LoadedCan,
    bore_r: f32,
    mode: SliceMode,
    insert_m: f32,
    angle_deg: f32,
) -> crate::mesh::Mask2D {
    let wall = build_wall_overlay_angled(can, mode, bore_r, insert_m, angle_deg);
    crate::mesh::Mask2D {
        nz: wall.nz,
        nr: wall.nr,
        dz: wall.dz,
        dr: wall.dr,
        z0: wall.z0,
        solid: wall.solid,
    }
}

fn close_mask(solid: &mut [bool], nz: usize, nr: usize, rad: i32) {
    let dil = morph(solid, nz, nr, rad, true);
    let ero = morph(&dil, nz, nr, rad, false);
    solid.copy_from_slice(&ero);
}

fn morph(src: &[bool], nz: usize, nr: usize, rad: i32, dilate: bool) -> Vec<bool> {
    let mut out = vec![false; src.len()];
    for iz in 0..nz as i32 {
        for ir in 0..nr as i32 {
            let mut hit = !dilate;
            'scan: for dz in -rad..=rad {
                for dr in -rad..=rad {
                    let jz = iz + dz;
                    let jr = ir + dr;
                    let solid = if jz < 0 || jr < 0 || jz >= nz as i32 || jr >= nr as i32 {
                        false
                    } else {
                        src[jz as usize * nr + jr as usize]
                    };
                    if dilate && solid {
                        hit = true;
                        break 'scan;
                    }
                    if !dilate && !solid {
                        hit = false;
                        break 'scan;
                    }
                }
            }
            out[iz as usize * nr + ir as usize] = hit;
        }
    }
    out
}

fn paint_stub(
    can: &LoadedCan,
    bore_r: f32,
    insert_m: f32,
    z0: f32,
    dz: f32,
    dr: f32,
    nz: usize,
    nr: usize,
    solid: &mut [bool],
    barrel: &mut [bool],
    outline: &mut [bool],
) {
    let breech = can.bbox.min[2];
    let insert = crate::mesh::clamp_barrel_insert_m(insert_m);
    let z_muzzle = breech + insert;
    let barrel_od = crate::mesh::barrel_outer_radius_m(can, bore_r);
    let mount_depth = crate::mesh::detect_barrel_insert_m(can);
    let z_mount_end = if mount_depth > 0.0 {
        breech + mount_depth
    } else {
        breech
    };
    let collar_r = (barrel_od + 0.0015).min(can.outer_radius_m());
    let rear_seal_r = can.outer_radius_m();
    for iz in 0..nz {
        let z = z0 + (iz as f32 + 0.5) * dz;
        if z >= z_muzzle && insert > 0.0 {
            // Muzzle face marker so the barrel end is obvious on the cutaway.
            if (z - z_muzzle).abs() <= dz * 1.6 {
                for ir in 0..nr {
                    let r = (ir as f32 + 0.5) * dr;
                    if r > bore_r && r <= barrel_od {
                        outline[iz * nr + ir] = true;
                    }
                }
            }
            continue;
        }
        if insert <= 0.0 && z >= breech {
            if (z - breech).abs() <= dz * 1.6 {
                for ir in 0..nr {
                    let r = (ir as f32 + 0.5) * dr;
                    if r > bore_r && r <= barrel_od {
                        outline[iz * nr + ir] = true;
                    }
                }
            }
            continue;
        }
        for ir in 0..nr {
            let r = (ir as f32 + 0.5) * dr;
            let id = iz * nr + ir;
            if z < breech {
                let wall = r > bore_r && r <= barrel_od;
                solid[id] = wall;
                barrel[id] = wall;
                if wall && (r + dr > barrel_od || r - dr <= bore_r) {
                    outline[id] = true;
                }
            } else if r <= bore_r {
                // Barrel bore stays open through the seated thread socket.
                solid[id] = false;
                barrel[id] = false;
            } else if r <= barrel_od {
                solid[id] = true;
                barrel[id] = true;
                if r + dr > barrel_od || r - dr <= bore_r {
                    outline[id] = true;
                }
            } else if z <= breech + 0.0012 && r <= rear_seal_r {
                // Rear mount face stays sealed; this metal belongs to the can.
                solid[id] = true;
            } else if z <= z_mount_end + 0.0004 && r <= collar_r {
                // Close thread-root gaps without growing the barrel OD.
                solid[id] = true;
            }
        }
        if (z - z_muzzle).abs() <= dz * 1.6 {
            for ir in 0..nr {
                let r = (ir as f32 + 0.5) * dr;
                if r > bore_r && r <= barrel_od {
                    outline[iz * nr + ir] = true;
                }
            }
        }
    }
}

fn axis_center(can: &LoadedCan) -> (f32, f32) {
    let c = can.bbox.center();
    (c[0], c[1])
}

fn fill_plane_slice_angle(
    can: &LoadedCan,
    angle_deg: f32,
    z0: f32,
    dz: f32,
    dr: f32,
    nz: usize,
    nr: usize,
    solid: &mut [bool],
) {
    // Slice the true bbox/axis center. STLs are often stored in the positive
    // octant, so the plane is not the world origin.
    let (cx, cy) = axis_center(can);
    let (_n, u) = slice_plane_axes(angle_deg);
    let (ct, st) = (u[0], u[1]);
    let shells = connected_shells(&can.tris);
    if shells.len() <= 1 {
        let tris: Vec<&Tri> = can.tris.iter().collect();
        fill_shell_slice(&tris, cx, cy, ct, st, z0, dz, dr, nz, nr, solid);
        return;
    }
    // Even-odd fill of every shell at once cancels the overlap of separate
    // closed bodies. Slice each shell, then union the solids.
    solid.fill(false);
    let mut part = vec![false; solid.len()];
    for shell in &shells {
        part.fill(false);
        let tris: Vec<&Tri> = shell.iter().map(|&i| &can.tris[i]).collect();
        fill_shell_slice(&tris, cx, cy, ct, st, z0, dz, dr, nz, nr, &mut part);
        for (dst, src) in solid.iter_mut().zip(part.iter()) {
            *dst |= *src;
        }
    }
}

fn fill_shell_slice(
    tris: &[&Tri],
    cx: f32,
    cy: f32,
    ct: f32,
    st: f32,
    z0: f32,
    dz: f32,
    dr: f32,
    nz: usize,
    nr: usize,
    solid: &mut [bool],
) {
    let segs: Vec<([f32; 2], [f32; 2])> = tris
        .par_iter()
        .filter_map(|t| {
            tri_plane_segment_angle(t, cx, cy, ct, st).and_then(|(a, b)| clip_positive_radial(a, b))
        })
        .collect();
    // Keep every unique segment. Loop closure is never a keep/discard test.
    let segs = dedup_slice_segments(&segs, SNAP_GAP);
    fill_scanline_segments(&segs, z0, dz, dr, nz, nr, solid);
}

/// Group triangles into vertex-connected shells. Suppressor STLs are often
/// exported as a tube plus separate baffle or clip bodies.
fn connected_shells(tris: &[Tri]) -> Vec<Vec<usize>> {
    const WELD: f32 = 1.0e-5;
    let mut weld = ShellWeld::new(WELD);
    let mut tri_vert = Vec::with_capacity(tris.len());
    for t in tris {
        let ia = weld.intern(t.a);
        let ib = weld.intern(t.b);
        let ic = weld.intern(t.c);
        tri_vert.push(ia);
        weld.union(ia, ib);
        weld.union(ib, ic);
    }

    let mut groups: HashMap<usize, Vec<usize>> = HashMap::new();
    for (ti, &v) in tri_vert.iter().enumerate() {
        let root = weld.find(v);
        groups.entry(root).or_default().push(ti);
    }
    let mut shells: Vec<Vec<usize>> = groups.into_values().collect();
    shells.sort_by_key(|s| std::cmp::Reverse(s.len()));
    shells
}

struct ShellWeld {
    weld: f32,
    weld2: f32,
    pts: Vec<[f32; 3]>,
    bins: HashMap<(i32, i32, i32), Vec<usize>>,
    parent: Vec<usize>,
    rank: Vec<u8>,
}

impl ShellWeld {
    fn new(weld: f32) -> Self {
        Self {
            weld,
            weld2: weld * weld,
            pts: Vec::new(),
            bins: HashMap::new(),
            parent: Vec::new(),
            rank: Vec::new(),
        }
    }

    fn intern(&mut self, p: [f32; 3]) -> usize {
        let key = (
            (p[0] / self.weld).floor() as i32,
            (p[1] / self.weld).floor() as i32,
            (p[2] / self.weld).floor() as i32,
        );
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(ids) = self.bins.get(&(key.0 + dx, key.1 + dy, key.2 + dz)) {
                        for &id in ids {
                            let q = self.pts[id];
                            let d0 = q[0] - p[0];
                            let d1 = q[1] - p[1];
                            let d2 = q[2] - p[2];
                            if d0 * d0 + d1 * d1 + d2 * d2 <= self.weld2 {
                                return id;
                            }
                        }
                    }
                }
            }
        }
        let id = self.pts.len();
        self.pts.push(p);
        self.parent.push(id);
        self.rank.push(0);
        self.bins.entry(key).or_default().push(id);
        id
    }

    fn find(&mut self, mut x: usize) -> usize {
        while self.parent[x] != x {
            self.parent[x] = self.parent[self.parent[x]];
            x = self.parent[x];
        }
        x
    }

    fn union(&mut self, a: usize, b: usize) {
        let mut ra = self.find(a);
        let mut rb = self.find(b);
        if ra == rb {
            return;
        }
        if self.rank[ra] < self.rank[rb] {
            std::mem::swap(&mut ra, &mut rb);
        }
        self.parent[rb] = ra;
        if self.rank[ra] == self.rank[rb] {
            self.rank[ra] = self.rank[ra].saturating_add(1);
        }
    }
}

/// Mark solid cells that share an edge with air. This is the visible cutaway
/// boundary. Raw slice chords include internal CAD edges and the hidden side of
/// an overlapping shell, which do not belong on the drawing.
fn outline_from_solid(solid: &[bool], nz: usize, nr: usize, outline: &mut [bool]) {
    outline.fill(false);
    for iz in 0..nz {
        for ir in 0..nr {
            let id = iz * nr + ir;
            if !solid[id] {
                continue;
            }
            let air = |jz: isize, jr: isize| -> bool {
                if jz < 0 || jr < 0 || jz >= nz as isize || jr >= nr as isize {
                    return true;
                }
                !solid[jz as usize * nr + jr as usize]
            };
            let iz = iz as isize;
            let ir = ir as isize;
            outline[id] = air(iz - 1, ir) || air(iz + 1, ir) || air(iz, ir - 1) || air(iz, ir + 1);
        }
    }
}

/// Keep the +radial half of the center plane. Folding the opposite half onto
/// the same radius ORs staggered thread teeth across the bore.
fn clip_positive_radial(a: [f32; 2], b: [f32; 2]) -> Option<([f32; 2], [f32; 2])> {
    let eps = 1.0e-7;
    let ar = a[1];
    let br = b[1];
    if ar < -eps && br < -eps {
        return None;
    }
    if ar >= -eps && br >= -eps {
        let mut a = a;
        let mut b = b;
        if a[1] < 0.0 {
            a[1] = 0.0;
        }
        if b[1] < 0.0 {
            b[1] = 0.0;
        }
        // A segment that lies on the axis is the bore centerline, not a wall.
        if a[1] <= eps && b[1] <= eps {
            return None;
        }
        return Some((a, b));
    }
    let u = ar / (ar - br);
    let mid = [a[0] + u * (b[0] - a[0]), 0.0];
    if ar >= 0.0 {
        if (a[0] - mid[0]).hypot(a[1] - mid[1]) <= eps {
            return None;
        }
        Some((a, mid))
    } else if (b[0] - mid[0]).hypot(b[1] - mid[1]) <= eps {
        None
    } else {
        Some((mid, b))
    }
}

fn dist2(a: [f32; 2], b: [f32; 2]) -> f32 {
    let dz = a[0] - b[0];
    let dr = a[1] - b[1];
    dz * dz + dr * dr
}

/// Weld nearby endpoints and drop duplicate undirected segments.
/// Coincident triangle edges stay in the slice; they are never chained away.
///
/// A fine STL can cut into chords shorter than the weld gap. Those chords are
/// kept in their original coordinates so a scanline still sees the wall. Only
/// numerically empty segments are discarded.
fn dedup_slice_segments(segs: &[([f32; 2], [f32; 2])], gap: f32) -> Vec<([f32; 2], [f32; 2])> {
    let gap2 = gap * gap;
    let cell = gap.max(1.0e-6);
    let mut pts: Vec<[f32; 2]> = Vec::new();
    let mut bins: HashMap<(i32, i32), Vec<usize>> = HashMap::new();
    let mut seen: HashSet<(usize, usize)> = HashSet::new();
    let mut seen_short: HashSet<(i32, i32, i32, i32)> = HashSet::new();
    let mut out = Vec::with_capacity(segs.len());

    let key = |p: [f32; 2]| -> (i32, i32) {
        ((p[0] / cell).floor() as i32, (p[1] / cell).floor() as i32)
    };
    let intern =
        |p: [f32; 2], pts: &mut Vec<[f32; 2]>, bins: &mut HashMap<(i32, i32), Vec<usize>>| {
            let (kx, ky) = key(p);
            for dx in -1..=1 {
                for dy in -1..=1 {
                    if let Some(ids) = bins.get(&(kx + dx, ky + dy)) {
                        for &id in ids {
                            if dist2(pts[id], p) <= gap2 {
                                return id;
                            }
                        }
                    }
                }
            }
            let id = pts.len();
            pts.push(p);
            bins.entry((kx, ky)).or_default().push(id);
            id
        };
    let short_key = |a: [f32; 2], b: [f32; 2]| -> (i32, i32, i32, i32) {
        let qa = (
            (a[0] / DEGEN_SEG).round() as i32,
            (a[1] / DEGEN_SEG).round() as i32,
        );
        let qb = (
            (b[0] / DEGEN_SEG).round() as i32,
            (b[1] / DEGEN_SEG).round() as i32,
        );
        if qa <= qb {
            (qa.0, qa.1, qb.0, qb.1)
        } else {
            (qb.0, qb.1, qa.0, qa.1)
        }
    };

    for (a, b) in segs {
        if dist2(*a, *b) <= DEGEN_SEG * DEGEN_SEG {
            continue;
        }
        let ia = intern(*a, &mut pts, &mut bins);
        let ib = intern(*b, &mut pts, &mut bins);
        if ia == ib {
            // Welding would collapse a real short chord. Keep the original
            // endpoints so the wall crossing is not lost.
            if seen_short.insert(short_key(*a, *b)) {
                out.push((*a, *b));
            }
            continue;
        }
        let edge = if ia < ib { (ia, ib) } else { (ib, ia) };
        if seen.insert(edge) {
            out.push((pts[ia], pts[ib]));
        }
    }
    out
}

/// Even-odd fill from the raw slice segments. No loop chaining.
fn fill_scanline_segments(
    segs: &[([f32; 2], [f32; 2])],
    z0: f32,
    dz: f32,
    dr: f32,
    nz: usize,
    nr: usize,
    fill: &mut [bool],
) {
    let mut buckets: Vec<Vec<usize>> = vec![Vec::new(); nz];
    for (ei, (a, b)) in segs.iter().enumerate() {
        let zmin = a[0].min(b[0]);
        let zmax = a[0].max(b[0]);
        let i0 = (((zmin - z0) / dz).floor() as i32 - 1).clamp(0, nz as i32 - 1) as usize;
        let i1 = (((zmax - z0) / dz).ceil() as i32 + 1).clamp(0, nz as i32 - 1) as usize;
        for bucket in buckets.iter_mut().take(i1 + 1).skip(i0) {
            bucket.push(ei);
        }
    }

    let mut odd = vec![false; nz];
    let mut hits: Vec<f32> = Vec::new();
    for iz in 0..nz {
        let z = z0 + (iz as f32 + 0.5) * dz;
        hits.clear();
        for &ei in &buckets[iz] {
            let (a, b) = segs[ei];
            let (za, ra) = (a[0], a[1]);
            let (zb, rb) = (b[0], b[1]);
            // Half-open: a shared vertex belongs to exactly one of the two edges.
            if (za <= z) != (zb <= z) {
                let denom = zb - za;
                if denom.abs() < 1.0e-20 {
                    continue;
                }
                let u = (z - za) / denom;
                let r = ra + u * (rb - ra);
                if r > 1.0e-7 {
                    hits.push(r);
                }
            }
        }
        hits.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        // Duplicate edges land within a few microns. Keep the gap well below
        // thread-tooth and baffle-wall thickness so a real thin wall survives.
        merge_close_hits(&mut hits, 8.0e-6);
        odd[iz] = hits.len() % 2 == 1;
        let mut hi = 0usize;
        let mut inside = false;
        for ir in 0..nr {
            let r = (ir as f32 + 0.5) * dr;
            while hi < hits.len() && hits[hi] <= r {
                inside = !inside;
                hi += 1;
            }
            fill[iz * nr + ir] = inside;
        }
        // r = 0 is the bore axis and r past the last cell is exterior: both air.
        fill[iz * nr] = false;
        if nr > 0 {
            fill[iz * nr + (nr - 1)] = false;
        }
    }

    // A seam or a vertex-on-scanline miss can leave an odd crossing count.
    // Copy each bad row from the nearest even row so a multi-row band cannot
    // keep leaking just because both immediate neighbours are also odd.
    if nz >= 3 {
        let snapshot = fill.to_vec();
        for iz in 0..nz {
            if !odd[iz] {
                continue;
            }
            if let Some(src) = nearest_even_row(&odd, iz) {
                let dst = iz * nr;
                let from = src * nr;
                fill[dst..dst + nr].copy_from_slice(&snapshot[from..from + nr]);
            }
        }
    }
}

fn merge_close_hits(hits: &mut Vec<f32>, gap: f32) {
    if hits.len() < 2 {
        return;
    }
    let gap = gap.max(1.0e-7);
    let mut merged = Vec::with_capacity(hits.len());
    let mut i = 0usize;
    while i < hits.len() {
        let mut j = i + 1;
        let mut sum = hits[i];
        let mut n = 1.0f32;
        while j < hits.len() && hits[j] - hits[j - 1] <= gap {
            sum += hits[j];
            n += 1.0;
            j += 1;
        }
        // An even cluster is a duplicated edge: both crossings cancel.
        // An odd cluster is one real wall with a numerical double.
        if (j - i) % 2 == 1 {
            merged.push(sum / n);
        }
        i = j;
    }
    *hits = merged;
}

fn nearest_even_row(odd: &[bool], iz: usize) -> Option<usize> {
    let n = odd.len();
    for d in 1..n {
        if iz >= d && !odd[iz - d] {
            return Some(iz - d);
        }
        if iz + d < n && !odd[iz + d] {
            return Some(iz + d);
        }
    }
    None
}

/// Intersect a triangle with the plane through `(cx, cy)` whose radial axis is
/// `(cos, sin)`. Returns the segment as `[z, radial]`.
fn tri_plane_segment_angle(
    t: &Tri,
    cx: f32,
    cy: f32,
    ct: f32,
    st: f32,
) -> Option<([f32; 2], [f32; 2])> {
    let pts = [t.a, t.b, t.c];
    let signed = |p: [f32; 3]| -(p[0] - cx) * st + (p[1] - cy) * ct;
    let radial = |p: [f32; 3]| (p[0] - cx) * ct + (p[1] - cy) * st;
    let d = [signed(pts[0]), signed(pts[1]), signed(pts[2])];
    let on = |v: f32| v.abs() <= PLANE_EPS;
    if on(d[0]) && on(d[1]) && on(d[2]) {
        // Coplanar faces are bounded by neighbouring cuts. Skipping them
        // avoids painting the triangle interior as a filled plate.
        return None;
    }

    let mut hits: Vec<[f32; 2]> = Vec::with_capacity(3);
    let push_hit = |hits: &mut Vec<[f32; 2]>, p: [f32; 3]| {
        let h = [p[2], radial(p)];
        if hits.iter().all(|q| dist2(*q, h) > 1.0e-16) {
            hits.push(h);
        }
    };
    for i in 0..3 {
        if on(d[i]) {
            push_hit(&mut hits, pts[i]);
        }
    }
    for i in 0..3 {
        let j = (i + 1) % 3;
        if on(d[i]) || on(d[j]) {
            continue;
        }
        if (d[i] < 0.0) == (d[j] < 0.0) {
            continue;
        }
        let u = d[i] / (d[i] - d[j]);
        let hit = [
            pts[i][0] + u * (pts[j][0] - pts[i][0]),
            pts[i][1] + u * (pts[j][1] - pts[i][1]),
            pts[i][2] + u * (pts[j][2] - pts[i][2]),
        ];
        push_hit(&mut hits, hit);
    }
    if hits.len() < 2 {
        return None;
    }
    if hits.len() == 2 {
        return Some((hits[0], hits[1]));
    }
    // Three hits: keep the longest chord so a grazing vertex cannot drop the wall.
    let mut best = (hits[0], hits[1]);
    let mut best_d = dist2(hits[0], hits[1]);
    for i in 0..hits.len() {
        for j in (i + 1)..hits.len() {
            let d2 = dist2(hits[i], hits[j]);
            if d2 > best_d {
                best_d = d2;
                best = (hits[i], hits[j]);
            }
        }
    }
    Some(best)
}

fn repair_slice_polarity(
    can: &LoadedCan,
    z0: f32,
    dz: f32,
    dr: f32,
    nz: usize,
    nr: usize,
    solid: &mut [bool],
) {
    let r_out = can.outer_radius_m();
    for iz in 0..nz {
        let z = z0 + (iz as f32 + 0.5) * dz;
        if z < can.bbox.min[2] + 0.001 || z > can.bbox.max[2] - 0.001 {
            continue;
        }
        let sample = |r: f32, solid: &[bool]| -> bool {
            let ir = (r / dr).floor() as i32;
            if ir < 0 || ir >= nr as i32 {
                return false;
            }
            solid[iz * nr + ir as usize]
        };
        let bore = sample(0.0004, solid);
        let mut wall = false;
        // The outer metal is often inset from the STL bounding box, so search
        // the outer fifth of the radius instead of a 1 mm band at the bbox.
        let mut r = (r_out * 0.72).max(0.0);
        while r <= r_out + 0.0008 {
            if sample(r, solid) {
                wall = true;
                break;
            }
            r += dr;
        }
        let outside = sample(r_out + 0.0022, solid);
        // Inverted row: bore filled and the outer wall missing.
        if bore && !wall && !outside {
            for ir in 0..nr {
                let rr = (ir as f32 + 0.5) * dr;
                if rr <= r_out + 0.0015 {
                    solid[iz * nr + ir] = !solid[iz * nr + ir];
                } else {
                    solid[iz * nr + ir] = false;
                }
            }
        }
        // Outer margin is always air.
        for ir in 0..nr {
            let rr = (ir as f32 + 0.5) * dr;
            if rr > r_out + 0.0025 {
                solid[iz * nr + ir] = false;
            }
        }
    }
    let _ = outside_guard(solid, nz, nr);
}

fn outside_guard(solid: &[bool], nz: usize, nr: usize) -> bool {
    if nz == 0 || nr == 0 {
        return true;
    }
    !solid[nr - 1] && !solid[(nz - 1) * nr + (nr - 1)]
}

fn fill_azimuth_rule(
    can: &LoadedCan,
    mode: SliceMode,
    z0: f32,
    dz: f32,
    dr: f32,
    _nz: usize,
    nr: usize,
    solid: &mut [bool],
) {
    let accel = MeshAccel::new(&can.tris);
    let (cx, cy) = axis_center(can);
    let samples = 16usize;
    solid.par_chunks_mut(nr).enumerate().for_each(|(iz, row)| {
        let z = z0 + (iz as f32 + 0.5) * dz;
        if z < can.bbox.min[2] - 0.001 || z > can.bbox.max[2] + 0.001 {
            return;
        }
        for ir in 0..nr {
            let r = (ir as f32 + 0.5) * dr;
            if r > can.outer_radius_m() + 0.002 {
                continue;
            }
            let mut n_solid = 0usize;
            for s in 0..samples {
                let th = (s as f32) * std::f32::consts::TAU / samples as f32;
                let p = [cx + r * th.cos(), cy + r * th.sin(), z];
                if accel.inside(p) {
                    n_solid += 1;
                }
            }
            row[ir] = match mode {
                SliceMode::AzimuthalAverage => n_solid * 2 >= samples,
                _ => n_solid * 4 >= samples * 3,
            };
        }
    });
}

struct MeshAccel<'a> {
    tris: &'a [Tri],
    y0: f32,
    z0: f32,
    dy: f32,
    dz: f32,
    ny: usize,
    nz: usize,
    bins: Vec<Vec<u32>>,
}

impl<'a> MeshAccel<'a> {
    fn new(tris: &'a [Tri]) -> Self {
        let mut ymin = f32::INFINITY;
        let mut ymax = f32::NEG_INFINITY;
        let mut zmin = f32::INFINITY;
        let mut zmax = f32::NEG_INFINITY;
        for t in tris {
            for p in [t.a, t.b, t.c] {
                ymin = ymin.min(p[1]);
                ymax = ymax.max(p[1]);
                zmin = zmin.min(p[2]);
                zmax = zmax.max(p[2]);
            }
        }
        let ny = 96usize;
        let nz = 192usize;
        let dy = ((ymax - ymin) / ny as f32).max(1e-6);
        let dz = ((zmax - zmin) / nz as f32).max(1e-6);
        let mut bins = vec![Vec::new(); ny * nz];
        for (ti, t) in tris.iter().enumerate() {
            let mut y_lo = f32::INFINITY;
            let mut y_hi = f32::NEG_INFINITY;
            let mut z_lo = f32::INFINITY;
            let mut z_hi = f32::NEG_INFINITY;
            for p in [t.a, t.b, t.c] {
                y_lo = y_lo.min(p[1]);
                y_hi = y_hi.max(p[1]);
                z_lo = z_lo.min(p[2]);
                z_hi = z_hi.max(p[2]);
            }
            let j0 = (((y_lo - ymin) / dy).floor() as i32).clamp(0, ny as i32 - 1) as usize;
            let j1 = (((y_hi - ymin) / dy).floor() as i32).clamp(0, ny as i32 - 1) as usize;
            let k0 = (((z_lo - zmin) / dz).floor() as i32).clamp(0, nz as i32 - 1) as usize;
            let k1 = (((z_hi - zmin) / dz).floor() as i32).clamp(0, nz as i32 - 1) as usize;
            for k in k0..=k1 {
                for j in j0..=j1 {
                    bins[k * ny + j].push(ti as u32);
                }
            }
        }
        Self {
            tris,
            y0: ymin,
            z0: zmin,
            dy,
            dz,
            ny,
            nz,
            bins,
        }
    }

    fn inside(&self, p: [f32; 3]) -> bool {
        // Offset the query off triangle edges so a shared vertex is not counted twice.
        let q = [p[0], p[1] + 1.7e-7, p[2] + 2.3e-7];
        let j = (((q[1] - self.y0) / self.dy).floor() as i32).clamp(0, self.ny as i32 - 1) as usize;
        let k = (((q[2] - self.z0) / self.dz).floor() as i32).clamp(0, self.nz as i32 - 1) as usize;
        let mut winding = 0i32;
        for &ti in &self.bins[k * self.ny + j] {
            let t = &self.tris[ti as usize];
            if let Some(sign) = ray_hit_pos_x(q, t) {
                winding += sign;
            }
        }
        winding != 0
    }
}

fn ray_hit_pos_x(orig: [f32; 3], t: &Tri) -> Option<i32> {
    // Moller-Trumbore, ray direction +X. Sign follows the geometric normal.
    let eps = 1e-8;
    let e1 = sub(t.b, t.a);
    let e2 = sub(t.c, t.a);
    let dir = [1.0f32, 0.0, 0.0];
    let pvec = cross(dir, e2);
    let det = dot(e1, pvec);
    if det.abs() < eps {
        return None;
    }
    let inv = 1.0 / det;
    let tvec = sub(orig, t.a);
    let u = dot(tvec, pvec) * inv;
    if u < -1e-6 || u > 1.0 + 1e-6 {
        return None;
    }
    let qvec = cross(tvec, e1);
    let v = dot(dir, qvec) * inv;
    if v < -1e-6 || u + v > 1.0 + 1e-6 {
        return None;
    }
    let dist = dot(e2, qvec) * inv;
    if dist <= 1e-7 {
        return None;
    }
    let n = cross(e1, e2);
    Some(if dot(n, dir) >= 0.0 { 1 } else { -1 })
}

fn sub(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn dot(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// Watertight hollow can used by `--self-test` and the polarity unit tests.
/// Chambers open into the bore through the baffle holes.
pub(crate) fn synthetic_suppressor() -> LoadedCan {
    use crate::stl::{BBox, Tri};
    let n_theta = 48usize;
    let r_hole = 0.0035;
    let r_in = 0.020;
    let r_out = 0.025;
    let length = 0.060;
    let cap = 0.003;
    let half = 0.0008;
    // Closed r-z profile of the metal, chambers connected to the bore.
    let mut profile = vec![
        [r_hole, 0.0],
        [r_out, 0.0],
        [r_out, length],
        [r_hole, length],
        [r_hole, length - cap],
        [r_in, length - cap],
    ];
    for k in (1..5).rev() {
        let zc = length * k as f32 / 5.0;
        profile.push([r_in, zc + half]);
        profile.push([r_hole, zc + half]);
        profile.push([r_hole, zc - half]);
        profile.push([r_in, zc - half]);
    }
    profile.push([r_in, cap]);
    profile.push([r_hole, cap]);
    profile.push([r_hole, 0.0]);

    let mut tris = Vec::new();
    let cyl = |r: f32, th: f32, z: f32| [r * th.cos(), r * th.sin(), z];
    for w in profile.windows(2) {
        let (r0, z0) = (w[0][0], w[0][1]);
        let (r1, z1) = (w[1][0], w[1][1]);
        if (r0 - r1).abs() < 1e-9 && (z0 - z1).abs() < 1e-9 {
            continue;
        }
        for it in 0..n_theta {
            let t0 = std::f32::consts::TAU * it as f32 / n_theta as f32;
            let t1 = std::f32::consts::TAU * (it + 1) as f32 / n_theta as f32;
            let a = cyl(r0, t0, z0);
            let b = cyl(r0, t1, z0);
            let c = cyl(r1, t1, z1);
            let d = cyl(r1, t0, z1);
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
        }
    }
    LoadedCan {
        name: "synthetic".into(),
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

/// Hollow baffle disc with six radial bypass holes, one every 60°.
///
/// Hole centers sit at 30°, 90°, 150°, 210°, 270°, and 330°, so a 0° cut
/// lands on solid wall and a 30° cut passes through open holes.
pub fn synthetic_six_hole_baffle() -> LoadedCan {
    use crate::stl::{BBox, Tri};
    let r_bore = 0.0055f32;
    let r_out = 0.0160f32;
    let z0 = 0.0100f32;
    let z1 = 0.0160f32;
    let zmid = 0.0130f32;
    let hole_r = 0.0023f32;
    let holes = [30.0f32, 90.0, 150.0, 210.0, 270.0, 330.0];
    let n_theta = 144usize;
    let n_z = 28usize;
    let n_hole = 28usize;

    let in_hole = |radius: f32, th: f32, z: f32| -> bool {
        let x = radius * th.cos();
        let y = radius * th.sin();
        for deg in holes {
            let a = deg.to_radians();
            let (ct, st) = (a.cos(), a.sin());
            // Distance from the radial hole axis through the origin.
            let along = x * ct + y * st;
            if along < r_bore - hole_r || along > r_out + hole_r {
                continue;
            }
            let px = x - along * ct;
            let py = y - along * st;
            let pz = z - zmid;
            if px * px + py * py + pz * pz <= hole_r * hole_r {
                return true;
            }
        }
        false
    };

    let mut tris = Vec::new();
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

    // Outer and inner cylinders, with the hole mouths left open for the tubes.
    for &(radius, outward) in &[(r_out, true), (r_bore, false)] {
        for iz in 0..n_z {
            let za = z0 + (z1 - z0) * iz as f32 / n_z as f32;
            let zb = z0 + (z1 - z0) * (iz + 1) as f32 / n_z as f32;
            let zc = 0.5 * (za + zb);
            for it in 0..n_theta {
                let t0 = std::f32::consts::TAU * it as f32 / n_theta as f32;
                let t1 = std::f32::consts::TAU * (it + 1) as f32 / n_theta as f32;
                let tc = 0.5 * (t0 + t1);
                if in_hole(radius, tc, zc) {
                    continue;
                }
                let p = |th: f32, z: f32| [radius * th.cos(), radius * th.sin(), z];
                if outward {
                    push_quad(&mut tris, p(t0, za), p(t1, za), p(t1, zb), p(t0, zb));
                } else {
                    push_quad(&mut tris, p(t0, za), p(t0, zb), p(t1, zb), p(t1, za));
                }
            }
        }
    }

    // Annular end faces. Radial holes do not pierce these caps.
    let n_rad = 10usize;
    for &(z, up) in &[(z0, false), (z1, true)] {
        for ir in 0..n_rad {
            let ra = r_bore + (r_out - r_bore) * ir as f32 / n_rad as f32;
            let rb = r_bore + (r_out - r_bore) * (ir + 1) as f32 / n_rad as f32;
            for it in 0..n_theta {
                let t0 = std::f32::consts::TAU * it as f32 / n_theta as f32;
                let t1 = std::f32::consts::TAU * (it + 1) as f32 / n_theta as f32;
                let p = |r: f32, th: f32| [r * th.cos(), r * th.sin(), z];
                if up {
                    push_quad(&mut tris, p(ra, t0), p(rb, t0), p(rb, t1), p(ra, t1));
                } else {
                    push_quad(&mut tris, p(ra, t0), p(ra, t1), p(rb, t1), p(rb, t0));
                }
            }
        }
    }

    // Hole tubes from the bore wall to the outside.
    for deg in holes {
        let a = deg.to_radians();
        let (ct, st) = (a.cos(), a.sin());
        // Local frame: radial axis, and two perpendiculars.
        let ux = -st;
        let uy = ct;
        for ir in 0..12 {
            let r0 = r_bore + (r_out - r_bore) * ir as f32 / 12.0;
            let r1 = r_bore + (r_out - r_bore) * (ir + 1) as f32 / 12.0;
            for ih in 0..n_hole {
                let p0 = std::f32::consts::TAU * ih as f32 / n_hole as f32;
                let p1 = std::f32::consts::TAU * (ih + 1) as f32 / n_hole as f32;
                let pt = |r: f32, ph: f32| {
                    let ox = hole_r * ph.cos();
                    let oy = hole_r * ph.sin();
                    [
                        r * ct + ox * ux,
                        r * st + ox * uy,
                        zmid + oy,
                    ]
                };
                // Inward winding so the tube interior stays air.
                push_quad(
                    &mut tris,
                    pt(r0, p0),
                    pt(r0, p1),
                    pt(r1, p1),
                    pt(r1, p0),
                );
            }
        }
    }

    LoadedCan {
        name: "six-hole-baffle".into(),
        tris,
        bbox: BBox {
            min: [-r_out, -r_out, z0],
            max: [r_out, r_out, z1],
        },
        length: z1 - z0,
        od: r_out * 2.0,
        axis_index: 2,
        breech_at_input_max: false,
        thread_cache: std::sync::OnceLock::new(),
            flipped_by_user: false,
            bore_offset_x_m: 0.0,
            bore_offset_y_m: 0.0,
    }
}

/// 0° must hit the wall between holes; 30° must cut through a bypass hole.
pub fn self_test_six_hole_slice() -> Result<(), String> {
    let can = synthetic_six_hole_baffle();
    let z = 0.0130;
    let r_hole = 0.0110;
    let wall0 = build_wall_overlay_angled(&can, SliceMode::Angle0, 0.0028, 0.0, 0.0);
    let wall30 = build_wall_overlay_angled(&can, SliceMode::Angle0, 0.0028, 0.0, 30.0);
    if !wall0.sample(z, r_hole) {
        return Err("0° slice missed the solid wall between bypass holes".into());
    }
    if wall30.sample(z, r_hole) {
        return Err("30° slice did not cut through the open bypass hole".into());
    }
    if wall0.sample(z, 0.0004) || wall30.sample(z, 0.0004) {
        return Err("six-hole baffle bore inverted to solid".into());
    }

    let r_max = can.od * 0.5 + 0.008;
    let domain = crate::mesh::make_domain(&can, 0.004, 0.004, r_max);
    let grid = crate::mesh::voxelize(&can, &domain, 0.00055, 0.0028);
    let mask0 = crate::mesh::extract_cutaway_angled(&grid, SliceMode::Angle0, 0.0);
    let mask30 = crate::mesh::extract_cutaway_angled(&grid, SliceMode::Angle0, 30.0);
    let solid_at = |mask: &crate::mesh::Mask2D, radius: f32| -> bool {
        let iz = (((z - mask.z0) / mask.dz).floor() as i32).clamp(0, mask.nz as i32 - 1) as usize;
        let ir = ((radius / mask.dr).floor() as i32).clamp(0, mask.nr as i32 - 1) as usize;
        mask.is_solid(iz, ir)
    };
    if !solid_at(&mask0, r_hole) {
        return Err("0° solver slice missed the solid wall between bypass holes".into());
    }
    if solid_at(&mask30, r_hole) {
        return Err("30° solver slice did not cut through the open bypass hole".into());
    }
    Ok(())
}

/// Off-origin hollow suppressor with a 0.02 mm outer-wall seam and a T-junction.
///
/// The mesh sits in `[0..50, 0..50, 0..168]` mm, matching a millimetre CAD export
/// that is not centered on the world origin.
pub fn synthetic_open_seam_suppressor() -> LoadedCan {
    use crate::stl::{BBox, Tri};
    let cx = 0.025f32;
    let cy = 0.025f32;
    let r_out = 0.025f32;
    let r_in = 0.019f32;
    let r_hole = 0.004f32;
    let length = 0.168f32;
    let n_theta = 48usize;
    let n_z = 84usize;
    let seam_z0 = 0.08000f32;
    let seam_z1 = 0.08002f32;
    let t_band_z0 = 0.100f32;
    let t_band_z1 = 0.104f32;

    let inner_r = |z: f32| -> f32 {
        if z < 0.003 || z > length - 0.003 {
            return r_hole;
        }
        for &zc in &[0.055f32, 0.090, 0.125] {
            if (z - zc).abs() <= 0.0014 {
                return r_hole;
            }
        }
        r_in
    };

    let mut tris = Vec::new();
    let pt = |r: f32, th: f32, z: f32| [cx + r * th.cos(), cy + r * th.sin(), z];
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

    let emit_outer_band = |tris: &mut Vec<Tri>, z0: f32, z1: f32, theta: usize, t_junction: bool| {
        for it in 0..theta {
            let t0 = std::f32::consts::TAU * it as f32 / theta as f32;
            let t1 = std::f32::consts::TAU * (it + 1) as f32 / theta as f32;
            if t_junction {
                let tm = 0.5 * (t0 + t1);
                // Mid-edge vertex on the lower ring: a T-junction against the
                // neighbouring band that only stores the coarse endpoints.
                tris.push(Tri {
                    n: [0.0, 0.0, 1.0],
                    a: pt(r_out, t0, z0),
                    b: pt(r_out, tm, z0),
                    c: pt(r_out, t0, z1),
                });
                tris.push(Tri {
                    n: [0.0, 0.0, 1.0],
                    a: pt(r_out, tm, z0),
                    b: pt(r_out, t1, z0),
                    c: pt(r_out, t1, z1),
                });
                tris.push(Tri {
                    n: [0.0, 0.0, 1.0],
                    a: pt(r_out, tm, z0),
                    b: pt(r_out, t1, z1),
                    c: pt(r_out, t0, z1),
                });
            } else {
                push_quad(
                    tris,
                    pt(r_out, t0, z0),
                    pt(r_out, t1, z0),
                    pt(r_out, t1, z1),
                    pt(r_out, t0, z1),
                );
            }
        }
    };

    // Outer wall, with a 0.02 mm circumferential seam and one T-junction band.
    for iz in 0..n_z {
        let z0 = length * iz as f32 / n_z as f32;
        let z1 = length * (iz + 1) as f32 / n_z as f32;
        // Inner wall stays continuous so the seam is an outer-shell defect only.
        for it in 0..n_theta {
            let t0 = std::f32::consts::TAU * it as f32 / n_theta as f32;
            let t1 = std::f32::consts::TAU * (it + 1) as f32 / n_theta as f32;
            let i00 = inner_r(z0);
            let i10 = inner_r(z0);
            let i01 = inner_r(z1);
            let i11 = inner_r(z1);
            push_quad(
                &mut tris,
                pt(i00, t0, z0),
                pt(i01, t0, z1),
                pt(i11, t1, z1),
                pt(i10, t1, z0),
            );
        }
        if z1 <= seam_z0 || z0 >= seam_z1 {
            let t_junction = z0 + 1.0e-6 >= t_band_z0 && z1 <= t_band_z1 + 1.0e-6;
            emit_outer_band(&mut tris, z0, z1, n_theta, t_junction);
        } else if z0 < seam_z0 {
            emit_outer_band(&mut tris, z0, seam_z0, n_theta, false);
            if z1 > seam_z1 {
                emit_outer_band(&mut tris, seam_z1, z1, n_theta, false);
            }
        } else if z1 > seam_z1 {
            emit_outer_band(&mut tris, seam_z1, z1, n_theta, false);
        }
    }

    for it in 0..n_theta {
        let t0 = std::f32::consts::TAU * it as f32 / n_theta as f32;
        let t1 = std::f32::consts::TAU * (it + 1) as f32 / n_theta as f32;
        let i0 = inner_r(0.0);
        let i1 = inner_r(0.0);
        push_quad(
            &mut tris,
            pt(i0, t0, 0.0),
            pt(r_out, t0, 0.0),
            pt(r_out, t1, 0.0),
            pt(i1, t1, 0.0),
        );
        let j0 = inner_r(length);
        let j1 = inner_r(length);
        push_quad(
            &mut tris,
            pt(j0, t0, length),
            pt(j1, t1, length),
            pt(r_out, t1, length),
            pt(r_out, t0, length),
        );
    }

    let mut bb = BBox::empty();
    for t in &tris {
        bb.include(t.a);
        bb.include(t.b);
        bb.include(t.c);
    }
    LoadedCan {
        name: "open-seam-suppressor".into(),
        tris,
        bbox: bb,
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

fn outer_shell_hits(wall: &WallOverlay, z: f32, r_out: f32) -> usize {
    let mut hits = 0usize;
    let mut r = (r_out * 0.72).max(0.0);
    while r <= r_out + 0.0008 {
        if wall.sample(z, r) {
            hits += 1;
        }
        r += wall.dr;
    }
    hits
}

fn outline_hits(wall: &WallOverlay, z: f32, r_out: f32) -> usize {
    let mut hits = 0usize;
    let mut r = (r_out * 0.72).max(0.0);
    while r <= r_out + 0.0012 {
        if wall.outline_hit(z, r) || wall.edge(z, r) {
            hits += 1;
        }
        r += wall.dr;
    }
    hits
}

/// Open seam + T-junction: outer shell, bore air, and exterior air at every angle.
pub fn self_test_open_seam_slice() -> Result<(), String> {
    let can = synthetic_open_seam_suppressor();
    if (can.bbox.min[0] - 0.0).abs() > 1.0e-4
        || (can.bbox.max[0] - 0.050).abs() > 1.0e-4
        || (can.bbox.min[1] - 0.0).abs() > 1.0e-4
        || (can.bbox.max[1] - 0.050).abs() > 1.0e-4
        || (can.bbox.max[2] - 0.168).abs() > 1.0e-3
    {
        return Err("open-seam fixture left the [0..50, 0..50, 0..168] mm box".into());
    }
    let z = 0.072;
    let r_out = can.od * 0.5;
    let mut area0 = 0usize;
    for angle in [0.0f32, 30.0, 60.0, 80.0, 90.0] {
        let wall = build_wall_overlay_angled(&can, SliceMode::Angle0, 0.0028, 0.012, angle);
        let area = wall.solid.iter().filter(|s| **s).count();
        if angle == 0.0 {
            area0 = area;
        }
        if wall.sample(z, 0.0004) {
            return Err(format!("{angle:.0}° bore inverted to solid"));
        }
        if wall.sample(z, r_out + 0.0022) {
            return Err(format!("{angle:.0}° exterior inverted to solid"));
        }
        if outer_shell_hits(&wall, z, r_out) == 0 {
            return Err(format!("{angle:.0}° outer shell vanished"));
        }
        if outline_hits(&wall, z, r_out) == 0 {
            return Err(format!("{angle:.0}° white outline vanished"));
        }
        if area0 > 0 && area * 10 < area0 * 7 {
            return Err(format!(
                "{angle:.0}° outer shell area collapsed ({area} vs {area0} at 0°)"
            ));
        }
        // Seated thread seal stays aligned with the bore at every slice angle.
        let z_seal = can.bbox.min[2] + 0.006;
        if wall.sample(z_seal, 0.0012) {
            return Err(format!("{angle:.0}° seated barrel bore closed"));
        }
        // The seated barrel is a cylinder at the breech opening, not a plug
        // that fills the blast chamber. r = 3.4 mm sits in the barrel wall;
        // r = 8 mm is chamber air once the 3 mm breech hole has opened.
        if !wall.sample(z_seal, 0.0034) {
            return Err(format!("{angle:.0}° seated barrel wall missing"));
        }
        if wall.sample(z_seal, 0.0080) {
            return Err(format!("{angle:.0}° barrel widened into the blast chamber"));
        }
    }
    Ok(())
}

/// Fast polarity check: chamber and bore stay air, the tube wall stays solid.
pub fn self_test_cutaway_polarity() -> Result<(), String> {
    let can = synthetic_suppressor();
    let z = 0.018;
    for mode in [SliceMode::Angle0, SliceMode::OpenClip] {
        let wall = build_wall_overlay(&can, mode, 0.0028);
        if wall.sample(z, 0.0004) {
            return Err(format!("{} bore inverted to solid", mode.label()));
        }
        if !wall.sample(z, 0.0225) {
            return Err(format!("{} outer wall inverted to air", mode.label()));
        }
        if wall.sample(z, 0.027) {
            return Err(format!("{} exterior inverted to solid", mode.label()));
        }
        if wall.sample(
            wall.z0 + wall.dz * 0.5,
            wall.nr as f32 * wall.dr - wall.dr * 0.5,
        ) {
            return Err(format!("{} slice corner is not air", mode.label()));
        }
    }
    let r_max = can.od * 0.5 + 0.012;
    let domain = crate::mesh::make_domain(&can, 0.012, 0.020, r_max);
    let grid = crate::mesh::voxelize(&can, &domain, 0.0016, 0.0028);
    if grid.solid[0] {
        return Err("3D domain corner is solid".into());
    }
    if grid.sample_solid(0.0004, 0.0, z) {
        return Err("3D bore inverted to solid".into());
    }
    if !grid.sample_solid(0.0225, 0.0, z) && !grid.sample_solid(-0.0225, 0.0, z) {
        return Err("3D outer wall inverted to air".into());
    }
    if grid.sample_solid(0.031, 0.0, z) {
        return Err("3D exterior inverted to solid".into());
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::{LoadedCan, OrientOptions, SliceMode};
    use crate::stl::load_stl;
    use std::path::Path;

    fn watertight_can() -> LoadedCan {
        synthetic_suppressor()
    }

    fn assert_polarity(wall: &WallOverlay, z: f32, r_wall: f32, r_out: f32, label: &str) {
        assert!(
            !wall.sample(z, 0.0004),
            "{label}: blast chamber / bore centre must be air"
        );
        assert!(
            wall.sample(z, r_wall),
            "{label}: outer tube wall must be solid"
        );
        assert!(
            !wall.sample(z, r_out + 0.002),
            "{label}: outside the outer tube must be air"
        );
        // Fill and outline share this mask: a solid wall cell next to air is an edge.
        let mut saw_edge = false;
        let mut r = (r_wall - 0.004).max(0.0);
        while r < r_out + 0.001 {
            if wall.edge(z, r) {
                saw_edge = true;
            }
            r += wall.dr;
        }
        assert!(
            saw_edge,
            "{label}: white outline must sit on the solid fill boundary"
        );
    }

    #[test]
    fn synthetic_can_fill_matches_outline_in_2d_slices() {
        let can = watertight_can();
        let z = 0.018; // between baffles, inside a chamber
        for mode in [SliceMode::Angle0, SliceMode::Angle90, SliceMode::OpenClip] {
            let wall = build_wall_overlay(&can, mode, 0.0028);
            assert_polarity(&wall, z, 0.0225, 0.025, mode.label());
            assert!(
                !wall.sample(z, 0.012),
                "{}: chamber annulus must stay air",
                mode.label()
            );
            assert!(
                wall.sample(0.024, 0.0040),
                "{}: baffle hole wall must stay solid",
                mode.label()
            );
            assert!(
                wall.sample(0.024, 0.012),
                "{}: baffle must stay solid",
                mode.label()
            );
        }
    }

    #[test]
    fn open_clip_wall_mask_keeps_bore_open() {
        let path = Path::new("testdata/V21_Slim_CF_30mm_180mm_9baffle_PRINT_threads_up.stl");
        if !path.exists() {
            return;
        }
        let mesh = load_stl(path).unwrap();
        let can = LoadedCan::from_mesh(mesh, &OrientOptions::default());
        let wall = build_wall_overlay(&can, SliceMode::OpenClip, 0.0028);
        let z = can.bbox.min[2] + 0.5 * can.length;
        assert!(!wall.sample(z, 0.0004), "bore should stay open");
        let mut outer = false;
        let mut r = 0.010f32;
        while r < can.od * 0.5 {
            if wall.sample(z, r) {
                outer = true;
            }
            r += wall.dr;
        }
        assert!(outer, "outer wall should be solid");
        let plane = build_wall_overlay(&can, SliceMode::Angle0, 0.0028);
        assert!(!plane.sample(z, 0.0004), "slice bore should stay open");
        let mut plane_wall = false;
        let mut r = can.od * 0.35;
        while r < can.od * 0.52 {
            if plane.sample(z, r) {
                plane_wall = true;
            }
            r += plane.dr;
        }
        assert!(plane_wall, "slice outer wall should be solid");
        assert!(
            !plane.sample(z, can.od * 0.5 + 0.002),
            "slice exterior must stay air"
        );
    }

    /// Off-origin tube in the same octant as a millimetre CAD export.
    /// Helical-like teeth stagger on +X and -X, so a slice that assumes the
    /// origin or ORs both halves paints hash marks across the bore.
    fn off_origin_threaded_can() -> LoadedCan {
        use crate::stl::{BBox, Tri};
        let n_theta = 64usize;
        let n_z = 168usize;
        let cx = 0.025f32;
        let cy = 0.025f32;
        let r_out = 0.025f32;
        let r_groove = 0.0048f32;
        let tooth = 0.0008f32;
        let pitch = 0.0016f32;
        let length = 0.168f32;
        let r_chamber = 0.020f32;
        let r_hole = 0.0040f32;

        let inner_r = |z: f32, th: f32| -> f32 {
            if z < 0.003 || z > length - 0.003 {
                return r_hole;
            }
            // Baffle plates.
            for &zc in &[0.055f32, 0.090, 0.125] {
                if (z - zc).abs() <= 0.0012 {
                    return r_hole;
                }
            }
            if (0.006..0.030).contains(&z) {
                let phase = z / pitch * std::f32::consts::TAU + th;
                if phase.sin() > 0.0 {
                    return r_groove - tooth;
                }
                return r_groove;
            }
            r_chamber
        };

        let mut tris = Vec::new();
        let pt = |r: f32, th: f32, z: f32| [cx + r * th.cos(), cy + r * th.sin(), z];
        let push_quad =
            |tris: &mut Vec<Tri>, a: [f32; 3], b: [f32; 3], c: [f32; 3], d: [f32; 3]| {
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

        for iz in 0..n_z {
            let z0 = length * iz as f32 / n_z as f32;
            let z1 = length * (iz + 1) as f32 / n_z as f32;
            for it in 0..n_theta {
                let t0 = std::f32::consts::TAU * it as f32 / n_theta as f32;
                let t1 = std::f32::consts::TAU * (it + 1) as f32 / n_theta as f32;
                let i00 = inner_r(z0, t0);
                let i10 = inner_r(z0, t1);
                let i01 = inner_r(z1, t0);
                let i11 = inner_r(z1, t1);
                // Outer wall, inner wall, and the two end annuli.
                push_quad(
                    &mut tris,
                    pt(r_out, t0, z0),
                    pt(r_out, t1, z0),
                    pt(r_out, t1, z1),
                    pt(r_out, t0, z1),
                );
                push_quad(
                    &mut tris,
                    pt(i00, t0, z0),
                    pt(i01, t0, z1),
                    pt(i11, t1, z1),
                    pt(i10, t1, z0),
                );
            }
        }
        for it in 0..n_theta {
            let t0 = std::f32::consts::TAU * it as f32 / n_theta as f32;
            let t1 = std::f32::consts::TAU * (it + 1) as f32 / n_theta as f32;
            let i0 = inner_r(0.0, t0);
            let i1 = inner_r(0.0, t1);
            push_quad(
                &mut tris,
                pt(i0, t0, 0.0),
                pt(r_out, t0, 0.0),
                pt(r_out, t1, 0.0),
                pt(i1, t1, 0.0),
            );
            let j0 = inner_r(length, t0);
            let j1 = inner_r(length, t1);
            push_quad(
                &mut tris,
                pt(j0, t0, length),
                pt(j1, t1, length),
                pt(r_out, t1, length),
                pt(r_out, t0, length),
            );
        }

        let mut bb = BBox::empty();
        for t in &tris {
            bb.include(t.a);
            bb.include(t.b);
            bb.include(t.c);
        }
        LoadedCan {
            name: "off-origin-threads".into(),
            tris,
            bbox: bb,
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
    fn off_origin_thread_slice_keeps_bore_open() {
        let can = off_origin_threaded_can();
        assert!(
            (can.bbox.min[0] - 0.0).abs() < 1e-4,
            "fixture stays off origin"
        );
        assert!((can.bbox.max[0] - 0.050).abs() < 1e-4);
        assert!((can.bbox.min[1] - 0.0).abs() < 1e-4);
        assert!((can.bbox.max[1] - 0.050).abs() < 1e-4);
        assert!((can.bbox.max[2] - 0.168).abs() < 1e-3);
        let cy = 0.5 * (can.bbox.min[1] + can.bbox.max[1]);
        assert!((cy - 0.025).abs() < 1e-5, "true center plane is y = 25 mm");

        for mode in [SliceMode::OpenClip, SliceMode::Angle0, SliceMode::Angle90] {
            let wall = build_wall_overlay(&can, mode, 0.0028);
            // Open bore between the thread teeth: no vertical hash or speckles.
            let mut z = 0.007f32;
            while z < 0.028 {
                let mut r = 0.0002f32;
                while r < 0.0030 {
                    assert!(
                        !wall.sample(z, r),
                        "{}: bore hash at z={z} r={r}",
                        mode.label()
                    );
                    r += wall.dr;
                }
                z += wall.dz * 2.0;
            }
            // Teeth and grooves alternate on the kept half of the center plane.
            let mut teeth = 0usize;
            let mut grooves = 0usize;
            let mut z = 0.007f32;
            while z < 0.028 {
                if wall.sample(z, 0.0044) {
                    teeth += 1;
                } else if wall.sample(z, 0.0053) {
                    grooves += 1;
                }
                z += wall.dz;
            }
            assert!(
                teeth > 8,
                "{}: expected thread teeth, got {teeth}",
                mode.label()
            );
            assert!(
                grooves > 8,
                "{}: expected open thread grooves, got {grooves}",
                mode.label()
            );
            // Baffle metal, chamber air, outer wall, muzzle bore.
            assert!(wall.sample(0.055, 0.012), "{}: baffle solid", mode.label());
            assert!(
                !wall.sample(0.055, 0.0015),
                "{}: baffle hole open",
                mode.label()
            );
            assert!(!wall.sample(0.072, 0.012), "{}: chamber air", mode.label());
            assert!(wall.sample(0.072, 0.023), "{}: outer wall", mode.label());
            assert!(
                !wall.sample(0.1665, 0.0012),
                "{}: muzzle bore must stay open",
                mode.label()
            );
            assert!(
                !wall.sample(0.1672, 0.0020),
                "{}: no hairline across the muzzle bore",
                mode.label()
            );
        }
    }

    #[test]
    fn six_hole_baffle_slice_hits_wall_at_0_and_hole_at_30() {
        self_test_six_hole_slice().expect("six-hole slice");
        let can = synthetic_six_hole_baffle();
        let z = 0.0130;
        let r_hole = 0.0110;
        // The other five holes sit on the same 60° spacing.
        for angle in [30.0, 90.0, 150.0, 210.0, 270.0, 330.0] {
            let wall = build_wall_overlay_angled(&can, SliceMode::Angle0, 0.0028, 0.0, angle);
            assert!(
                !wall.sample(z, r_hole),
                "{angle}° should cut through a bypass hole"
            );
        }
        for angle in [0.0, 60.0, 120.0, 180.0, 240.0, 300.0] {
            let wall = build_wall_overlay_angled(&can, SliceMode::Angle0, 0.0028, 0.0, angle);
            assert!(
                wall.sample(z, r_hole),
                "{angle}° should land on solid wall between holes"
            );
        }
    }

    #[test]
    fn slice_plane_axes_stay_centered_and_orthogonal() {
        let can = synthetic_open_seam_suppressor();
        let c = can.bbox.center();
        assert!((c[0] - 0.025).abs() < 1.0e-5);
        assert!((c[1] - 0.025).abs() < 1.0e-5);
        for deg in 0..360 {
            let angle = deg as f32;
            let (n, u) = slice_plane_axes(angle);
            let n_len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
            let u_len = (u[0] * u[0] + u[1] * u[1] + u[2] * u[2]).sqrt();
            assert!((n_len - 1.0).abs() < 1.0e-5, "{angle}° normal length");
            assert!((u_len - 1.0).abs() < 1.0e-5, "{angle}° radial length");
            assert!(n[2].abs() < 1.0e-6, "{angle}° normal must stay orthogonal to Z");
            assert!(u[2].abs() < 1.0e-6, "{angle}° radial axis must stay orthogonal to Z");
            let ndotu = n[0] * u[0] + n[1] * u[1] + n[2] * u[2];
            assert!(ndotu.abs() < 1.0e-5, "{angle}° normal and radial axis must be orthogonal");
            // Plane through the true bbox center: signed distance of (cx, cy, z) is 0.
            let signed = n[0] * (c[0] - c[0]) + n[1] * (c[1] - c[1]);
            assert!(signed.abs() < 1.0e-7, "{angle}° plane missed the bbox center");
            let on_axis = [c[0] + 0.010 * u[0], c[1] + 0.010 * u[1], c[2]];
            let plane_d = n[0] * (on_axis[0] - c[0]) + n[1] * (on_axis[1] - c[1]);
            assert!(
                plane_d.abs() < 1.0e-6,
                "{angle}° radial sample left the cutting plane"
            );
        }
    }

    #[test]
    fn open_seam_suppressor_keeps_shell_at_rotated_angles() {
        self_test_open_seam_slice().expect("open-seam rotated slice");
    }

    #[test]
    fn testdata_rotated_slices_keep_outer_shell() {
        for name in [
            "testdata/V21_Slim_CF_30mm_180mm_9baffle_PRINT_threads_up.stl",
            "testdata/V22_Scorpius_CF_30mm_180mm_PRINT_threads_up.stl",
        ] {
            let path = Path::new(name);
            if !path.exists() {
                continue;
            }
            let mesh = load_stl(path).unwrap();
            let can = LoadedCan::from_mesh(mesh, &OrientOptions::default());
            let z = can.bbox.min[2] + 0.55 * can.length;
            let mut area0 = 0usize;
            for angle in [0.0f32, 30.0, 60.0, 80.0, 90.0] {
                let wall = build_wall_overlay_angled(&can, SliceMode::Angle0, 0.0028, 0.0, angle);
                let area = wall.solid.iter().filter(|s| **s).count();
                if angle == 0.0 {
                    area0 = area;
                }
                assert!(
                    !wall.sample(z, 0.0004),
                    "{} {angle:.0}° bore should stay air",
                    can.name
                );
                assert!(
                    !wall.sample(z, can.od * 0.5 + 0.002),
                    "{} {angle:.0}° exterior should stay air",
                    can.name
                );
                let mut outer = false;
                let mut r = can.od * 0.30;
                while r < can.od * 0.52 {
                    if wall.sample(z, r) {
                        outer = true;
                    }
                    r += wall.dr;
                }
                assert!(outer, "{} {angle:.0}° outer shell vanished", can.name);
                assert!(
                    area * 10 >= area0 * 6,
                    "{} {angle:.0}° solid area {area} collapsed vs {area0} at 0°",
                    can.name
                );
            }
        }
    }

    fn push_box(tris: &mut Vec<Tri>, min: [f32; 3], max: [f32; 3]) {
        let p = |x: f32, y: f32, z: f32| [x, y, z];
        let quad = |tris: &mut Vec<Tri>, a: [f32; 3], b: [f32; 3], c: [f32; 3], d: [f32; 3]| {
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
        let (x0, y0, z0) = (min[0], min[1], min[2]);
        let (x1, y1, z1) = (max[0], max[1], max[2]);
        quad(tris, p(x0, y0, z0), p(x1, y0, z0), p(x1, y1, z0), p(x0, y1, z0));
        quad(tris, p(x0, y0, z1), p(x0, y1, z1), p(x1, y1, z1), p(x1, y0, z1));
        quad(tris, p(x0, y0, z0), p(x0, y0, z1), p(x1, y0, z1), p(x1, y0, z0));
        quad(tris, p(x0, y1, z0), p(x1, y1, z0), p(x1, y1, z1), p(x0, y1, z1));
        quad(tris, p(x0, y0, z0), p(x0, y1, z0), p(x0, y1, z1), p(x0, y0, z1));
        quad(tris, p(x1, y0, z0), p(x1, y0, z1), p(x1, y1, z1), p(x1, y1, z0));
    }

    fn overlapping_shell_can() -> LoadedCan {
        let mut tris = Vec::new();
        // Two closed bodies that overlap on the +X side of a 0° cut.
        push_box(&mut tris, [0.004, -0.003, 0.010], [0.012, 0.003, 0.020]);
        push_box(&mut tris, [0.008, -0.003, 0.010], [0.016, 0.003, 0.020]);
        LoadedCan {
            name: "overlapping-shells".into(),
            tris,
            bbox: crate::stl::BBox {
                min: [-0.020, -0.020, 0.0],
                max: [0.020, 0.020, 0.040],
            },
            length: 0.040,
            od: 0.040,
            axis_index: 2,
            breech_at_input_max: false,
            flipped_by_user: false,
            bore_offset_x_m: 0.0,
            bore_offset_y_m: 0.0,
            thread_cache: std::sync::OnceLock::new(),
        }
    }

    #[test]
    fn overlapping_shells_union_instead_of_cancelling() {
        let can = overlapping_shell_can();
        assert_eq!(connected_shells(&can.tris).len(), 2);
        let wall = build_wall_overlay_angled(&can, SliceMode::Angle0, 0.0028, 0.0, 0.0);
        let z = 0.015;
        assert!(wall.sample(z, 0.006), "first shell must stay solid");
        assert!(
            wall.sample(z, 0.010),
            "overlap of two closed shells must stay solid"
        );
        assert!(wall.sample(z, 0.014), "second shell must stay solid");
        assert!(!wall.sample(z, 0.002), "air inside the first shell");
        assert!(!wall.sample(z, 0.018), "air outside the second shell");
        assert!(!wall.sample(z, 0.0004), "bore centre must stay air");
    }

    #[test]
    fn seated_barrel_keeps_the_stl_thread_outline() {
        let can = off_origin_threaded_can();
        let insert = 0.012;
        let wall = build_wall_overlay_angled(&can, SliceMode::Angle0, 0.0028, insert, 0.0);
        let mut teeth = 0usize;
        let mut z = 0.007f32;
        while z < 0.011 {
            let mut saw = false;
            let mut r = 0.0032f32;
            while r < 0.0056 {
                if wall.outline_hit(z, r) {
                    saw = true;
                    break;
                }
                r += wall.dr;
            }
            if saw {
                teeth += 1;
            }
            z += wall.dz;
        }
        assert!(
            teeth > 12,
            "seated barrel lost the STL thread outline, hits={teeth}"
        );
        // The restored teeth stay in the socket. They must not repaint baffle chords.
        assert!(
            !wall.outline_hit(0.055, 0.012),
            "thread restore leaked onto the baffle interior"
        );
    }

    #[test]
    fn outline_follows_the_solid_boundary() {
        let can = watertight_can();
        for angle in [0.0, 30.0, 60.0, 90.0] {
            let wall = build_wall_overlay_angled(&can, SliceMode::Angle0, 0.0028, 0.0, angle);
            assert_eq!(wall.outline.len(), wall.solid.len());
            let mut boundary = 0usize;
            for iz in 0..wall.nz {
                for ir in 0..wall.nr {
                    let id = iz * wall.nr + ir;
                    if !wall.outline[id] {
                        continue;
                    }
                    assert!(
                        wall.solid[id],
                        "{angle}° outline left the solid fill at z-index {iz}, r-index {ir}"
                    );
                    let air = |jz: isize, jr: isize| -> bool {
                        if jz < 0
                            || jr < 0
                            || jz >= wall.nz as isize
                            || jr >= wall.nr as isize
                        {
                            return true;
                        }
                        !wall.solid[jz as usize * wall.nr + jr as usize]
                    };
                    let on_edge = air(iz as isize - 1, ir as isize)
                        || air(iz as isize + 1, ir as isize)
                        || air(iz as isize, ir as isize - 1)
                        || air(iz as isize, ir as isize + 1);
                    assert!(
                        on_edge,
                        "{angle}° outline painted an interior solid cell at {iz},{ir}"
                    );
                    boundary += 1;
                }
            }
            assert!(boundary > 20, "{angle}° outline vanished");
        }
    }

    #[test]
    fn short_slice_chords_survive_endpoint_weld() {
        // 0.02 mm is a real CAD chord and shorter than the 0.05 mm weld gap.
        // Collapsing it used to drop the wall crossing and invert the scanline.
        let segs = [
            ([0.01000, 0.0120], [0.01002, 0.0120]),
            ([0.02000, 0.0000], [0.02000, 0.0150]),
        ];
        let out = dedup_slice_segments(&segs, SNAP_GAP);
        assert_eq!(out.len(), 2, "short wall chords must stay in the slice");
        let short = out
            .iter()
            .any(|(a, b)| dist2(*a, *b) < SNAP_GAP * SNAP_GAP && dist2(*a, *b) > DEGEN_SEG * DEGEN_SEG);
        assert!(short, "the sub-weld chord was discarded");
    }

    #[test]
    fn fine_rectangle_of_short_chords_fills_without_leak() {
        let z0 = 0.0;
        let dz = 0.00008;
        let dr = 0.00008;
        let nz = 90;
        let nr = 50;
        let mut segs = Vec::new();
        let step = 0.00002f32;
        let z_lo = 0.0012f32;
        let z_hi = 0.0056f32;
        let r_lo = 0.0016f32;
        let r_hi = 0.0032f32;
        let mut z = z_lo;
        while z < z_hi - 1.0e-7 {
            let z2 = (z + step).min(z_hi);
            segs.push(([z, r_lo], [z2, r_lo]));
            segs.push(([z, r_hi], [z2, r_hi]));
            z = z2;
        }
        let mut r = r_lo;
        while r < r_hi - 1.0e-7 {
            let r2 = (r + step).min(r_hi);
            segs.push(([z_lo, r], [z_lo, r2]));
            segs.push(([z_hi, r], [z_hi, r2]));
            r = r2;
        }
        let segs = dedup_slice_segments(&segs, SNAP_GAP);
        assert!(
            segs.len() > 20,
            "short rectangle chords were welded away: {}",
            segs.len()
        );
        let mut solid = vec![false; nz * nr];
        fill_scanline_segments(&segs, z0, dz, dr, nz, nr, &mut solid);
        let sample = |z: f32, r: f32| {
            let iz = ((z - z0) / dz).floor() as usize;
            let ir = (r / dr).floor() as usize;
            solid[iz * nr + ir]
        };
        assert!(sample(0.0034, 0.0024), "rectangle interior must stay solid");
        assert!(!sample(0.0034, 0.0006), "inside the bore side must stay air");
        assert!(!sample(0.0034, 0.0038), "outside the wall must stay air");
        assert!(!sample(0.0004, 0.0024), "upstream of the rectangle must stay air");
    }
}
