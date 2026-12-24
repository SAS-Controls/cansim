//! High-resolution suppressor wall mask for display.
//!
//! The CFD grid stays coarse. The visual cutaway is one flat slice through the
//! mesh axis center, so baffle cones and threads draw as CAD edges instead of
//! voxel stairs or an azimuthal smear.

use crate::mesh::{plane_angle_for, LoadedCan, SliceMode};
use crate::stl::Tri;
use rayon::prelude::*;
use std::collections::{HashMap, VecDeque};

const PITCH: f32 = 0.00008;
const STUB: f32 = 0.020;
/// Bridge slice-segment endpoints closer than this so a microscopic STL seam
/// cannot leak the exterior flood or break a closed loop. 0.05 mm.
const LOOP_GAP: f32 = 0.00005;

#[derive(Clone, Debug)]
pub struct WallOverlay {
    pub z0: f32,
    pub dz: f32,
    pub dr: f32,
    pub nz: usize,
    pub nr: usize,
    pub solid: Vec<bool>,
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

    pub fn edge(&self, z: f32, r: f32) -> bool {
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
    let z0 = can.bbox.min[2] - STUB;
    let z1 = can.bbox.max[2] + 0.004;
    let r_max = can.od * 0.5 + 0.003;
    let dz = PITCH;
    let dr = PITCH;
    let nz = (((z1 - z0) / dz).ceil() as usize).max(8);
    let nr = ((r_max / dr).ceil() as usize).max(8);
    let mut solid = vec![false; nz * nr];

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
    paint_stub(can, bore_r, insert_m, z0, dz, dr, nz, nr, &mut solid);
    // Exterior air is the polarity anchor. A dropped slice hit must never leave
    // the chamber solid and the outer wall empty.
    repair_slice_polarity(can, z0, dz, dr, nz, nr, &mut solid);

    WallOverlay {
        z0,
        dz,
        dr,
        nz,
        nr,
        solid,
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
) {
    let breech = can.bbox.min[2];
    let insert = crate::mesh::clamp_barrel_insert_m(insert_m);
    let z_muzzle = breech + insert;
    let outer = can.od * 0.55;
    let seal_r = can.od * 0.5;
    for iz in 0..nz {
        let z = z0 + (iz as f32 + 0.5) * dz;
        if z >= z_muzzle {
            continue;
        }
        for ir in 0..nr {
            let r = (ir as f32 + 0.5) * dr;
            if z < breech {
                solid[iz * nr + ir] = r > bore_r && r < outer;
            } else if r <= bore_r {
                // Barrel bore stays open through the seated thread socket.
                solid[iz * nr + ir] = false;
            } else if r <= seal_r {
                // Solid barrel wall fills the socket out into the thread root.
                solid[iz * nr + ir] = true;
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
    let th = angle_deg.to_radians();
    let (ct, st) = (th.cos(), th.sin());
    let mut segs: Vec<([f32; 2], [f32; 2])> = Vec::new();
    for t in &can.tris {
        if let Some((a, b)) = tri_plane_segment_angle(t, cx, cy, ct, st) {
            if let Some(seg) = clip_positive_radial(a, b) {
                segs.push(seg);
            }
        }
    }

    let loops = chain_closed_loops(&segs, LOOP_GAP);
    let mut fill = vec![false; nz * nr];
    fill_even_odd(&loops, z0, dz, dr, nz, nr, &mut fill);

    let mut barrier = vec![false; nz * nr];
    for (a, b) in &segs {
        raster_slice_segment(&mut barrier, nz, nr, z0, dz, dr, *a, *b);
    }

    // flooded[i] is true where the exterior flood cannot reach.
    let mut flooded = vec![false; nz * nr];
    flood_slice_air(&barrier, nz, nr, &mut flooded);
    if loops.is_empty() {
        // No closed contour: fall back to the sealed-barrier flood.
        solid.copy_from_slice(&flooded);
        return;
    }
    // Polygon fill is the metal. Cells the exterior flood reaches stay air,
    // so a microscopic seam cannot leave the bore solid. Barrier stamps are
    // not painted solid by themselves, so a stray segment cannot draw a
    // hairline across the muzzle.
    for i in 0..solid.len() {
        let exterior_air = !flooded[i];
        solid[i] = fill[i] && !exterior_air;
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

fn raster_slice_segment(
    barrier: &mut [bool],
    nz: usize,
    nr: usize,
    z0: f32,
    dz: f32,
    dr: f32,
    a: [f32; 2],
    b: [f32; 2],
) {
    let za = a[0];
    let zb = b[0];
    let ra = a[1].max(0.0);
    let rb = b[1].max(0.0);
    let span = ((zb - za) / dz).hypot((rb - ra) / dr);
    let steps = (span * 4.0).ceil().max(1.0) as i32;
    for s in 0..=steps {
        let u = s as f32 / steps as f32;
        let z = za + u * (zb - za);
        let r = ra + u * (rb - ra);
        stamp_barrier(barrier, nz, nr, z0, dz, dr, z, r);
    }
}

fn dist2(a: [f32; 2], b: [f32; 2]) -> f32 {
    let dz = a[0] - b[0];
    let dr = a[1] - b[1];
    dz * dz + dr * dr
}

fn chain_closed_loops(segs: &[([f32; 2], [f32; 2])], gap: f32) -> Vec<Vec<[f32; 2]>> {
    let gap2 = gap * gap;
    let cell = gap.max(1.0e-6);
    let mut pts: Vec<[f32; 2]> = Vec::new();
    let mut bins: HashMap<(i32, i32), Vec<usize>> = HashMap::new();
    let mut edges: Vec<(usize, usize)> = Vec::new();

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

    for (a, b) in segs {
        let ia = intern(*a, &mut pts, &mut bins);
        let ib = intern(*b, &mut pts, &mut bins);
        if ia != ib {
            edges.push((ia, ib));
        }
    }

    let mut adj: Vec<Vec<usize>> = vec![Vec::new(); pts.len()];
    for (ei, (a, b)) in edges.iter().enumerate() {
        adj[*a].push(ei);
        adj[*b].push(ei);
    }
    let mut used = vec![false; edges.len()];
    let mut loops = Vec::new();
    for start in 0..edges.len() {
        if used[start] {
            continue;
        }
        used[start] = true;
        let (mut prev, mut cur) = edges[start];
        let origin = prev;
        let mut poly = vec![pts[prev], pts[cur]];
        let mut closed = false;
        for _ in 0..edges.len() {
            if cur == origin {
                closed = true;
                break;
            }
            let mut next_edge = None;
            for &ei in &adj[cur] {
                if used[ei] {
                    continue;
                }
                let (a, b) = edges[ei];
                let nxt = if a == cur { b } else { a };
                if nxt == prev && adj[cur].len() > 1 {
                    continue;
                }
                next_edge = Some((ei, nxt));
                break;
            }
            let Some((ei, nxt)) = next_edge else {
                break;
            };
            used[ei] = true;
            prev = cur;
            cur = nxt;
            poly.push(pts[cur]);
        }
        if cur == origin {
            closed = true;
        }
        if closed && poly.len() >= 4 {
            if poly.first() == poly.last() {
                poly.pop();
            }
            loops.push(poly);
        }
    }
    loops
}

fn fill_even_odd(
    loops: &[Vec<[f32; 2]>],
    z0: f32,
    dz: f32,
    dr: f32,
    nz: usize,
    nr: usize,
    fill: &mut [bool],
) {
    let mut edges: Vec<([f32; 2], [f32; 2])> = Vec::new();
    for lp in loops {
        if lp.len() < 3 {
            continue;
        }
        for i in 0..lp.len() {
            edges.push((lp[i], lp[(i + 1) % lp.len()]));
        }
    }
    let mut buckets: Vec<Vec<usize>> = vec![Vec::new(); nz];
    for (ei, (a, b)) in edges.iter().enumerate() {
        let zmin = a[0].min(b[0]);
        let zmax = a[0].max(b[0]);
        let i0 = (((zmin - z0) / dz).floor() as i32 - 1).clamp(0, nz as i32 - 1) as usize;
        let i1 = (((zmax - z0) / dz).ceil() as i32 + 1).clamp(0, nz as i32 - 1) as usize;
        for bucket in buckets.iter_mut().take(i1 + 1).skip(i0) {
            bucket.push(ei);
        }
    }
    for iz in 0..nz {
        let z = z0 + (iz as f32 + 0.5) * dz;
        let mut hits: Vec<f32> = Vec::new();
        for &ei in &buckets[iz] {
            let (a, b) = edges[ei];
            let (za, ra) = (a[0], a[1]);
            let (zb, rb) = (b[0], b[1]);
            if (za <= z && zb > z) || (zb <= z && za > z) {
                let u = (z - za) / (zb - za);
                hits.push(ra + u * (rb - ra));
            }
        }
        hits.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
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
    }
}

fn stamp_barrier(
    barrier: &mut [bool],
    nz: usize,
    nr: usize,
    z0: f32,
    dz: f32,
    dr: f32,
    z: f32,
    r: f32,
) {
    let iz = ((z - z0) / dz).floor() as i32;
    let ir = (r / dr).floor() as i32;
    let reach = 0.72 * dz.max(dr);
    for jz in (iz - 1)..=(iz + 1) {
        for jr in (ir - 1)..=(ir + 1) {
            if jz < 0 || jr < 0 || jz >= nz as i32 || jr >= nr as i32 {
                continue;
            }
            let cz = z0 + (jz as f32 + 0.5) * dz;
            let cr = (jr as f32 + 0.5) * dr;
            if (cz - z).hypot(cr - r) <= reach {
                barrier[jz as usize * nr + jr as usize] = true;
            }
        }
    }
}

fn flood_slice_air(barrier: &[bool], nz: usize, nr: usize, solid: &mut [bool]) {
    let mut air = vec![false; nz * nr];
    let mut q = VecDeque::new();
    let seed = |iz: usize, ir: usize, air: &mut [bool], q: &mut VecDeque<(usize, usize)>| {
        let id = iz * nr + ir;
        if !barrier[id] && !air[id] {
            air[id] = true;
            q.push_back((iz, ir));
        }
    };
    for iz in 0..nz {
        seed(iz, 0, &mut air, &mut q);
        seed(iz, nr - 1, &mut air, &mut q);
    }
    for ir in 0..nr {
        seed(0, ir, &mut air, &mut q);
        seed(nz - 1, ir, &mut air, &mut q);
    }
    let neigh = [(1i32, 0i32), (-1, 0), (0, 1), (0, -1)];
    while let Some((iz, ir)) = q.pop_front() {
        for (dz, dr) in neigh {
            let jz = iz as i32 + dz;
            let jr = ir as i32 + dr;
            if jz < 0 || jr < 0 || jz >= nz as i32 || jr >= nr as i32 {
                continue;
            }
            let (jz, jr) = (jz as usize, jr as usize);
            let id = jz * nr + jr;
            if !barrier[id] && !air[id] {
                air[id] = true;
                q.push_back((jz, jr));
            }
        }
    }
    for i in 0..solid.len() {
        solid[i] = !air[i];
    }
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
    let mut hits: Vec<[f32; 2]> = Vec::with_capacity(2);
    for i in 0..3 {
        let p = pts[i];
        let q = pts[(i + 1) % 3];
        let dp = signed(p);
        let dq = signed(q);
        // Half-open: the shared vertex is owned by exactly one of the two edges.
        if (dp < 0.0) == (dq < 0.0) {
            continue;
        }
        let u = if (dq - dp).abs() < 1e-20 {
            0.0
        } else {
            dp / (dp - dq)
        };
        let z = p[2] + u * (q[2] - p[2]);
        let hit = [
            p[0] + u * (q[0] - p[0]),
            p[1] + u * (q[1] - p[1]),
            z,
        ];
        hits.push([z, radial(hit)]);
    }
    if hits.len() != 2 {
        return None;
    }
    // Orient the segment with the triangle walk so winding has a consistent sign.
    Some((hits[0], hits[1]))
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
    let r_out = can.od * 0.5;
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
            if r > can.od * 0.5 + 0.002 {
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
        flipped_by_user: false,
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
        flipped_by_user: false,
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
            flipped_by_user: false,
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
}
