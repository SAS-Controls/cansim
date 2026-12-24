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
}

#[derive(Clone, Debug)]
pub struct OrientOptions {
    pub flip_breech: bool,
    /// None = auto (longest bbox axis). Some(0/1/2) = X/Y/Z.
    pub axis_override: Option<usize>,
}

impl Default for OrientOptions {
    fn default() -> Self {
        Self {
            flip_breech: false,
            axis_override: None,
        }
    }
}

#[derive(Clone, Debug)]
pub struct LoadedCan {
    pub name: String,
    pub tris: Vec<Tri>,
    pub bbox: BBox,
    pub length: f32,
    pub od: f32,
    pub axis_index: usize,
    pub breech_at_input_max: bool,
    pub flipped_by_user: bool,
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
        }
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
            // Stub barrel wall upstream of the can.
            if c[2] < can.bbox.min[2] + 0.25 * dx {
                let r = (c[0] * c[0] + c[1] * c[1]).sqrt();
                if r > bore_r && r < bore_r + 2.4 * dx {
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
            } else if r < can.od * 0.55 {
                solid[id] = true;
            }
        }
        // Domain corners and the outer margin stay air even if a shell leak
        // tried to paint the bounding box solid.
        let on_corner = (i == 0 || i + 1 == nx) && (j == 0 || j + 1 == ny) && (k == 0 || k + 1 == nz);
        let r = (c[0] * c[0] + c[1] * c[1]).sqrt();
        if on_corner || r > can.od * 0.5 + 3.0 * dx {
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
    let nr = (grid.nx / 2).max(4);
    let nz = grid.nz;
    let mut solid = vec![false; nz * nr];
    for iz in 0..nz {
        for ir in 0..nr {
            let r = (ir as f32 + 0.5) * grid.dx;
            let z = grid.origin[2] + (iz as f32 + 0.5) * grid.dx;
            let is_solid = match mode {
                SliceMode::Angle0 => grid.sample_solid(r, 0.0, z) || grid.sample_solid(-r, 0.0, z),
                SliceMode::Angle90 => grid.sample_solid(0.0, r, z) || grid.sample_solid(0.0, -r, z),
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
    let r_max = can.od * 0.5 + 0.008;
    let domain = make_domain(can, 0.012, 0.020, r_max);
    let dx = (can.length / 420.0).clamp(0.00032, 0.00070);
    let grid = voxelize(can, &domain, dx, bore_r);
    extract_cutaway(&grid, mode)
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
}
