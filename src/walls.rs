//! High-resolution suppressor wall mask for display.
//!
//! The CFD grid stays coarse. This mask is sampled from the oriented STL so
//! baffle cones, clips, and threads draw as CAD edges instead of voxel stairs.

use crate::mesh::{LoadedCan, SliceMode};
use crate::stl::Tri;
use rayon::prelude::*;

const PITCH: f32 = 0.00008;
const STUB: f32 = 0.020;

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
    let z0 = can.bbox.min[2] - STUB;
    let z1 = can.bbox.max[2] + 0.004;
    let r_max = can.od * 0.5 + 0.003;
    let dz = PITCH;
    let dr = PITCH;
    let nz = (((z1 - z0) / dz).ceil() as usize).max(8);
    let nr = ((r_max / dr).ceil() as usize).max(8);
    let mut solid = vec![false; nz * nr];

    match mode {
        SliceMode::Angle0 => fill_plane_slice(can, 1, z0, dz, dr, nz, nr, &mut solid),
        SliceMode::Angle90 => fill_plane_slice(can, 0, z0, dz, dr, nz, nr, &mut solid),
        SliceMode::OpenClip | SliceMode::AzimuthalAverage => {
            fill_azimuth_rule(can, mode, z0, dz, dr, nz, nr, &mut solid);
        }
    }
    // Close pinholes and baffle-tip nicks left by the azimuth rule at 0.08 mm.
    // Clip ports are millimetres wide, so a 2-cell close leaves them open.
    close_mask(&mut solid, nz, nr, 2);
    paint_stub(can, bore_r, z0, dz, dr, nz, nr, &mut solid);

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
    z0: f32,
    dz: f32,
    dr: f32,
    nz: usize,
    nr: usize,
    solid: &mut [bool],
) {
    let breech = can.bbox.min[2];
    let outer = can.od * 0.55;
    for iz in 0..nz {
        let z = z0 + (iz as f32 + 0.5) * dz;
        if z >= breech {
            continue;
        }
        for ir in 0..nr {
            let r = (ir as f32 + 0.5) * dr;
            solid[iz * nr + ir] = r > bore_r && r < outer;
        }
    }
}

fn fill_plane_slice(
    can: &LoadedCan,
    plane_axis: usize,
    z0: f32,
    dz: f32,
    dr: f32,
    _nz: usize,
    nr: usize,
    solid: &mut [bool],
) {
    let mut segs: Vec<(f32, f32, f32, f32)> = Vec::new();
    for t in &can.tris {
        if let Some((a, b)) = tri_plane_segment(t, plane_axis) {
            segs.push((a[0], a[1], b[0], b[1]));
        }
    }
    solid.par_chunks_mut(nr).enumerate().for_each(|(iz, row)| {
        let z = z0 + (iz as f32 + 0.5) * dz;
        let mut xs: Vec<f32> = Vec::new();
        for &(z_a, x_a, z_b, x_b) in &segs {
            if (z_a - z_b).abs() < 1e-9 {
                continue;
            }
            let (z_lo, z_hi) = if z_a < z_b { (z_a, z_b) } else { (z_b, z_a) };
            if z < z_lo || z >= z_hi {
                continue;
            }
            let u = (z - z_a) / (z_b - z_a);
            xs.push(x_a + u * (x_b - x_a));
        }
        xs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        // Drop near-duplicate hits from shared vertices.
        xs.dedup_by(|a, b| (*a - *b).abs() < 1e-7);
        let mut i = 0;
        while i + 1 < xs.len() {
            let x0 = xs[i];
            let x1 = xs[i + 1];
            for ir in 0..nr {
                let r = (ir as f32 + 0.5) * dr;
                if (r >= x0.min(x1) && r <= x0.max(x1))
                    || (-r >= x0.min(x1) && -r <= x0.max(x1))
                {
                    row[ir] = true;
                }
            }
            i += 2;
        }
    });
}

fn tri_plane_segment(t: &Tri, plane_axis: usize) -> Option<([f32; 2], [f32; 2])> {
    let pts = [t.a, t.b, t.c];
    let mut hits: Vec<[f32; 2]> = Vec::with_capacity(2);
    for i in 0..3 {
        let p = pts[i];
        let q = pts[(i + 1) % 3];
        let dp = p[plane_axis];
        let dq = q[plane_axis];
        if dp == 0.0 && dq == 0.0 {
            continue;
        }
        if (dp > 0.0 && dq > 0.0) || (dp < 0.0 && dq < 0.0) {
            continue;
        }
        let u = if (dq - dp).abs() < 1e-12 {
            0.0
        } else {
            dp / (dp - dq)
        };
        let z = p[2] + u * (q[2] - p[2]);
        let radial_axis = if plane_axis == 1 { 0 } else { 1 };
        let x = p[radial_axis] + u * (q[radial_axis] - p[radial_axis]);
        hits.push([z, x]);
    }
    if hits.len() < 2 {
        return None;
    }
    Some((hits[0], hits[1]))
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
                let p = [r * th.cos(), r * th.sin(), z];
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
        let j = (((p[1] - self.y0) / self.dy).floor() as i32).clamp(0, self.ny as i32 - 1) as usize;
        let k = (((p[2] - self.z0) / self.dz).floor() as i32).clamp(0, self.nz as i32 - 1) as usize;
        let mut hits = 0u32;
        for &ti in &self.bins[k * self.ny + j] {
            let t = &self.tris[ti as usize];
            if ray_hits_pos_x(p, t) {
                hits += 1;
            }
        }
        hits % 2 == 1
    }
}

fn ray_hits_pos_x(orig: [f32; 3], t: &Tri) -> bool {
    // Moller-Trumbore, ray direction +X.
    let eps = 1e-8;
    let e1 = sub(t.b, t.a);
    let e2 = sub(t.c, t.a);
    let dir = [1.0f32, 0.0, 0.0];
    let pvec = cross(dir, e2);
    let det = dot(e1, pvec);
    if det.abs() < eps {
        return false;
    }
    let inv = 1.0 / det;
    let tvec = sub(orig, t.a);
    let u = dot(tvec, pvec) * inv;
    if !(0.0..=1.0).contains(&u) {
        return false;
    }
    let qvec = cross(tvec, e1);
    let v = dot(dir, qvec) * inv;
    if v < 0.0 || u + v > 1.0 {
        return false;
    }
    let dist = dot(e2, qvec) * inv;
    dist > 1e-7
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::{LoadedCan, OrientOptions, SliceMode};
    use crate::stl::load_stl;
    use std::path::Path;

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
    }
}
