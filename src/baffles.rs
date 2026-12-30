//! Baffle detection, bore profile, and bullet-clearance checks.
//!
//! The STL is already oriented with the breech at `z = 0` and the muzzle at
//! `z = length`. Stations along the bore record the smallest opening radius.
//! Local minima of that opening are baffle throats. The last throat near the
//! muzzle is the end cap.

use crate::mesh::LoadedCan;
use crate::stl::Tri;

/// Extra diametral clearance required past the bullet, metres.
pub const CLEARANCE_MARGIN_M: f32 = 0.00020;

/// One detected bore station: a baffle throat or the end cap.
#[derive(Clone, Debug)]
pub struct BaffleStation {
    /// `B1`…`Bn`, or `Cap`.
    pub label: String,
    /// Axial station of the throat, metres, breech at 0.
    pub z_m: f32,
    /// Throat radius, metres.
    pub bore_r_m: f32,
    /// True for the end cap.
    pub is_cap: bool,
}

/// Sampled half-section used by the lower profile view.
#[derive(Clone, Debug, Default)]
pub struct BoreProfile {
    pub z_m: Vec<f32>,
    pub inner_r_m: Vec<f32>,
    pub outer_r_m: Vec<f32>,
}

/// Result of comparing the selected bullet with every detected bore.
#[derive(Clone, Debug, Default)]
pub struct ClearanceReport {
    pub hits: Vec<ClearanceHit>,
    pub warning: Option<String>,
}

#[derive(Clone, Debug)]
pub struct ClearanceHit {
    pub label: String,
    pub z_m: f32,
    pub bore_diameter_m: f32,
    pub needed_diameter_m: f32,
}

/// One segment of the STL cut on the plane y = 0, in metres.
#[derive(Clone, Copy, Debug)]
pub struct SectionSeg {
    pub x0: f32,
    pub z0: f32,
    pub x1: f32,
    pub z1: f32,
}

/// Plane cut used by the half-section drawing.
#[derive(Clone, Debug, Default)]
pub struct SectionCut {
    pub segments: Vec<SectionSeg>,
}

/// Intersect the oriented mesh with y = 0.
pub fn cut_section(can: &LoadedCan) -> SectionCut {
    let mut segments = Vec::new();
    for t in &can.tris {
        // A face lying in the cut plane is triangulation, not a wall crossing.
        if t.a[1].abs() < 2.0e-6 && t.b[1].abs() < 2.0e-6 && t.c[1].abs() < 2.0e-6 {
            continue;
        }
        if let Some(seg) = triangle_plane_y0(t) {
            segments.push(seg);
        }
    }
    SectionCut { segments }
}

/// Wall crossings on the cut at one axial station, metres, left to right.
pub fn wall_hits(cut: &SectionCut, z: f32) -> Vec<f32> {
    let mut hits = Vec::new();
    for seg in &cut.segments {
        let z_lo = seg.z0.min(seg.z1);
        let z_hi = seg.z0.max(seg.z1);
        if z < z_lo || z > z_hi {
            continue;
        }
        let dz = seg.z1 - seg.z0;
        if dz.abs() < 1.0e-8 {
            hits.push(seg.x0);
            hits.push(seg.x1);
        } else {
            let t = ((z - seg.z0) / dz).clamp(0.0, 1.0);
            hits.push(seg.x0 + (seg.x1 - seg.x0) * t);
        }
    }
    hits.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    // Shared triangle edges report the same wall more than once.
    let mut walls = Vec::new();
    let mut i = 0;
    while i < hits.len() {
        let mut j = i + 1;
        let mut sum = hits[i];
        while j < hits.len() && hits[j] - hits[j - 1] < 2.2e-4 {
            sum += hits[j];
            j += 1;
        }
        walls.push(sum / (j - i) as f32);
        i = j;
    }
    walls
}

/// Metal intervals on the cut at one axial station, as signed x pairs.
pub fn metal_spans(cut: &SectionCut, z: f32) -> Vec<(f32, f32)> {
    let walls = wall_hits(cut, z);
    let mut spans = Vec::new();
    let mut k = 0;
    while k + 1 < walls.len() {
        let a = walls[k];
        let b = walls[k + 1];
        // A span that swallows the bore is a missed wall, not solid metal.
        let crosses_bore = a < -0.0012 && b > 0.0012;
        if b - a > 4.0e-5 && !crosses_bore {
            spans.push((a, b));
        }
        k += 2;
    }
    spans
}

/// Bore radius from the walls nearest the axis. Uses whichever side was cut.
pub fn bore_radius_at(cut: &SectionCut, z: f32) -> Option<f32> {
    let walls = wall_hits(cut, z);
    let left = walls.iter().copied().filter(|x| *x < -2.0e-4).fold(None, |best: Option<f32>, x| {
        Some(best.map(|b| b.max(x)).unwrap_or(x))
    });
    let right = walls.iter().copied().filter(|x| *x > 2.0e-4).fold(None, |best: Option<f32>, x| {
        Some(best.map(|b| b.min(x)).unwrap_or(x))
    });
    match (left, right) {
        (Some(l), Some(r)) => Some((-l).min(r)),
        (Some(l), None) => Some(-l),
        (None, Some(r)) => Some(r),
        _ => None,
    }
}

fn triangle_plane_y0(t: &crate::stl::Tri) -> Option<SectionSeg> {
    let pts = [t.a, t.b, t.c];
    let mut hits: Vec<(f32, f32)> = Vec::new();
    for i in 0..3 {
        let a = pts[i];
        let b = pts[(i + 1) % 3];
        let ya = a[1];
        let yb = b[1];
        if ya.abs() < 1.0e-7 && yb.abs() < 1.0e-7 {
            hits.push((a[0], a[2]));
            hits.push((b[0], b[2]));
            continue;
        }
        if ya.abs() < 1.0e-7 {
            hits.push((a[0], a[2]));
            continue;
        }
        if (ya > 0.0 && yb > 0.0) || (ya < 0.0 && yb < 0.0) {
            continue;
        }
        let u = ya / (ya - yb);
        hits.push((a[0] + (b[0] - a[0]) * u, a[2] + (b[2] - a[2]) * u));
    }
    hits.dedup_by(|p, q| (p.0 - q.0).abs() < 1.0e-7 && (p.1 - q.1).abs() < 1.0e-7);
    if hits.len() < 2 {
        return None;
    }
    // A triangle crosses the plane in one segment. Keep the farthest pair.
    let mut best = (0usize, 1usize, -1.0f32);
    for i in 0..hits.len() {
        for j in i + 1..hits.len() {
            let d = (hits[i].0 - hits[j].0).hypot(hits[i].1 - hits[j].1);
            if d > best.2 {
                best = (i, j, d);
            }
        }
    }
    if best.2 < 1.0e-7 {
        return None;
    }
    Some(SectionSeg {
        x0: hits[best.0].0,
        z0: hits[best.0].1,
        x1: hits[best.1].0,
        z1: hits[best.1].1,
    })
}

/// Sample the inner and outer radius along the bore from the plane cut.
pub fn bore_profile(can: &LoadedCan) -> BoreProfile {
    let cut = cut_section(can);
    let z0 = can.bbox.min[2];
    let z1 = can.bbox.max[2];
    let len = (z1 - z0).max(1.0e-4);
    let n = ((len / 0.00040).ceil() as usize).clamp(64, 720);
    let mut profile = BoreProfile::default();
    let mut last_inner = can.od * 0.15;
    let mut last_outer = can.od * 0.5;
    for i in 0..n {
        let z = z0 + (i as f32 + 0.5) * len / n as f32;
        let spans = metal_spans(&cut, z);
        let (mut inner, outer) = radii_from_spans(&spans, last_inner, last_outer);
        if let Some(bore) = bore_radius_at(&cut, z) {
            if bore > 0.0008 && bore < outer {
                inner = bore;
            }
        }
        last_inner = inner;
        last_outer = outer.max(inner + 0.0003);
        profile.z_m.push(z);
        profile.inner_r_m.push(inner);
        profile.outer_r_m.push(last_outer);
    }
    smooth_profile(&mut profile.inner_r_m);
    profile
}

fn radii_from_spans(spans: &[(f32, f32)], last_inner: f32, last_outer: f32) -> (f32, f32) {
    if spans.is_empty() {
        return (last_inner, last_outer);
    }
    let mut outer = 0.0f32;
    for (a, b) in spans {
        outer = outer.max(a.abs()).max(b.abs());
    }
    // Bore opening is the gap that contains the axis. If metal covers the
    // axis, the station is closed and the opening radius is zero.
    let mut inner = outer;
    let mut covered = false;
    for (a, b) in spans {
        if *a <= 0.0 && *b >= 0.0 {
            covered = true;
            break;
        }
        if *b < 0.0 {
            inner = inner.min(-*b);
        } else if *a > 0.0 {
            inner = inner.min(*a);
        }
    }
    if covered {
        inner = 0.0;
    }
    if !inner.is_finite() || inner > outer {
        inner = last_inner;
    }
    (inner, outer.max(0.001))
}

/// Detect baffle throats and the end cap from the bore profile.
pub fn detect_baffles(can: &LoadedCan) -> Vec<BaffleStation> {
    let profile = bore_profile(can);
    detect_from_profile(can, &profile)
}

pub fn detect_from_profile(can: &LoadedCan, profile: &BoreProfile) -> Vec<BaffleStation> {
    if profile.z_m.len() < 8 {
        return Vec::new();
    }
    let insert = crate::mesh::detect_barrel_insert_m(can);
    let z_start = can.bbox.min[2] + insert + 0.004;
    let z_end = can.bbox.max[2] - 0.0015;
    let radii: Vec<f32> = profile
        .inner_r_m
        .iter()
        .copied()
        .filter(|r| *r > 0.0008)
        .collect();
    if radii.is_empty() {
        return Vec::new();
    }
    let mut sorted = radii.clone();
    sorted.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let throat_ref = sorted[sorted.len() / 8];
    let chamber_ref = sorted[sorted.len() * 3 / 4];
    let rise = (chamber_ref - throat_ref).max(0.0006);

    let mut minima: Vec<(f32, f32)> = Vec::new();
    for i in 2..profile.z_m.len() - 2 {
        let z = profile.z_m[i];
        if z < z_start || z > z_end {
            continue;
        }
        let r = profile.inner_r_m[i];
        if r > throat_ref + 0.55 * rise {
            continue;
        }
        let window = 3;
        let mut is_min = true;
        for k in i.saturating_sub(window)..=(i + window).min(profile.z_m.len() - 1) {
            if k != i && profile.inner_r_m[k] + 1.0e-5 < r {
                is_min = false;
                break;
            }
        }
        if !is_min {
            continue;
        }
        if let Some(prev) = minima.last() {
            if z - prev.0 < 0.006 {
                if r < prev.1 {
                    minima.pop();
                    minima.push((z, r));
                }
                continue;
            }
        }
        minima.push((z, r));
    }

    // If the profile never produced a clear throat, fall back to evenly
    // spaced constrictions so a coarse mesh still gets labels.
    if minima.is_empty() {
        return fallback_stations(can, profile, z_start);
    }

    let muzzle = can.bbox.max[2];
    let mut stations = Vec::new();
    let mut baffle_i = 1usize;
    for (idx, (z, r)) in minima.iter().copied().enumerate() {
        let near_muzzle = muzzle - z < 0.012;
        let last = idx + 1 == minima.len();
        if last && (near_muzzle || minima.len() == 1) {
            stations.push(BaffleStation {
                label: "Cap".into(),
                z_m: z,
                bore_r_m: r,
                is_cap: true,
            });
        } else {
            stations.push(BaffleStation {
                label: format!("B{baffle_i}"),
                z_m: z,
                bore_r_m: r,
                is_cap: false,
            });
            baffle_i += 1;
        }
    }
    if !stations.iter().any(|s| s.is_cap) {
        let r = profile
            .inner_r_m
            .last()
            .copied()
            .unwrap_or(throat_ref)
            .max(0.001);
        stations.push(BaffleStation {
            label: "Cap".into(),
            z_m: muzzle - 0.002,
            bore_r_m: r,
            is_cap: true,
        });
    }
    stations
}

fn fallback_stations(can: &LoadedCan, profile: &BoreProfile, z_start: f32) -> Vec<BaffleStation> {
    let mut stations = Vec::new();
    let span = (can.bbox.max[2] - z_start).max(0.01);
    let count = ((span / 0.018).round() as usize).clamp(2, 12);
    for i in 0..count {
        let z = z_start + (i as f32 + 0.6) * span / count as f32;
        let r = sample_inner(profile, z).unwrap_or(0.004);
        let last = i + 1 == count;
        stations.push(BaffleStation {
            label: if last {
                "Cap".into()
            } else {
                format!("B{}", i + 1)
            },
            z_m: z,
            bore_r_m: r,
            is_cap: last,
        });
    }
    stations
}

/// Compare bullet diameter plus a small margin with every detected bore.
pub fn check_clearance(
    stations: &[BaffleStation],
    bullet_diameter_m: f32,
    margin_m: f32,
) -> ClearanceReport {
    let needed = bullet_diameter_m + margin_m.max(0.0);
    let mut hits = Vec::new();
    for s in stations {
        let bore = 2.0 * s.bore_r_m;
        if needed > bore {
            hits.push(ClearanceHit {
                label: s.label.clone(),
                z_m: s.z_m,
                bore_diameter_m: bore,
                needed_diameter_m: needed,
            });
        }
    }
    let warning = clearance_warning(&hits);
    ClearanceReport { hits, warning }
}

pub fn clearance_warning(hits: &[ClearanceHit]) -> Option<String> {
    if hits.is_empty() {
        return None;
    }
    let first = &hits[0];
    let name = if first.label == "Cap" {
        "the end cap".to_string()
    } else {
        format!("baffle {}", first.label.trim_start_matches('B'))
    };
    if hits.len() == 1 {
        Some(format!("Bullet hits {name}"))
    } else {
        Some(format!(
            "Bullet hits {name} and {} more parts",
            hits.len() - 1
        ))
    }
}

pub fn sample_inner(profile: &BoreProfile, z: f32) -> Option<f32> {
    sample_series(&profile.z_m, &profile.inner_r_m, z)
}

pub fn sample_outer(profile: &BoreProfile, z: f32) -> Option<f32> {
    sample_series(&profile.z_m, &profile.outer_r_m, z)
}

fn sample_series(z: &[f32], v: &[f32], at: f32) -> Option<f32> {
    if z.is_empty() || z.len() != v.len() {
        return None;
    }
    if at <= z[0] {
        return Some(v[0]);
    }
    if at >= *z.last().unwrap() {
        return v.last().copied();
    }
    let mut i = 1;
    while i < z.len() && z[i] < at {
        i += 1;
    }
    let z0 = z[i - 1];
    let z1 = z[i];
    let t = ((at - z0) / (z1 - z0).max(1.0e-9)).clamp(0.0, 1.0);
    Some(v[i - 1] * (1.0 - t) + v[i] * t)
}

#[allow(dead_code)]
fn percentile(values: &mut [f32], q: f32) -> Option<f32> {
    if values.is_empty() {
        return None;
    }
    values.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let i = ((values.len() - 1) as f32 * q.clamp(0.0, 1.0)).round() as usize;
    Some(values[i.min(values.len() - 1)])
}

fn smooth_profile(v: &mut [f32]) {
    if v.len() < 3 {
        return;
    }
    let src = v.to_vec();
    for i in 1..v.len() - 1 {
        v[i] = 0.25 * src[i - 1] + 0.50 * src[i] + 0.25 * src[i + 1];
    }
}

/// How far the barrel muzzle sits inside the suppressor, millimetres.
/// This is the insertion depth: the muzzle is that far past the rear face.
pub fn muzzle_inside_mm(can: &LoadedCan, insert_m: f32) -> f32 {
    let insert = crate::mesh::clamp_barrel_insert_m(insert_m);
    let inside = insert.min(can.length).max(0.0);
    inside * 1000.0
}

#[allow(dead_code)]
fn _tri_count(tris: &[Tri]) -> usize {
    tris.len()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::{LoadedCan, OrientOptions};
    use crate::stl::{load_stl, StlMesh, Tri};

    fn can_from(path: &str) -> LoadedCan {
        let mesh = load_stl(std::path::Path::new(path)).expect(path);
        LoadedCan::from_mesh(mesh, &OrientOptions::default())
    }

    #[test]
    fn v21_section_keeps_the_outer_wall_near_the_od() {
        let path = "testdata/V21_Slim_CF_30mm_180mm_9baffle_PRINT_threads_up.stl";
        if !std::path::Path::new(path).exists() {
            return;
        }
        let can = can_from(path);
        let profile = bore_profile(&can);
        let cut = cut_section(&can);
        assert!(cut.segments.len() > 100, "section cut is empty");
        let mut near_od = 0usize;
        for r in &profile.outer_r_m {
            if (*r - can.od * 0.5).abs() < can.od * 0.12 {
                near_od += 1;
            }
        }
        assert!(
            near_od * 2 > profile.outer_r_m.len(),
            "outer wall wandered off the OD: near {near_od} of {}",
            profile.outer_r_m.len()
        );
        let mid = can.bbox.min[2] + can.length * 0.55;
        let spans = metal_spans(&cut, mid);
        assert!(
            spans.iter().any(|(a, b)| *a < 0.0 && *b < 0.0) && spans.iter().any(|(a, b)| *a > 0.0 && *b > 0.0),
            "mid-can cut should show metal on both sides of the bore: {spans:?}"
        );
    }

    #[test]
    fn v21_nine_baffle_can_detects_throats_and_cap() {
        let path = "testdata/V21_Slim_CF_30mm_180mm_9baffle_PRINT_threads_up.stl";
        if !std::path::Path::new(path).exists() {
            return;
        }
        let can = can_from(path);
        let stations = detect_baffles(&can);
        let baffles = stations.iter().filter(|s| !s.is_cap).count();
        assert!(
            baffles >= 6,
            "expected a stack of baffle throats, got {stations:?}"
        );
        assert!(stations.iter().any(|s| s.is_cap), "missing Cap: {stations:?}");
        assert_eq!(stations.iter().filter(|s| s.label == "B1").count(), 1);
        for pair in stations.windows(2) {
            assert!(pair[1].z_m > pair[0].z_m, "stations must run breech to muzzle");
        }
        for s in &stations {
            assert!(s.bore_r_m > 0.001 && s.bore_r_m < can.od * 0.4);
        }
    }

    #[test]
    fn clearance_flags_tight_bores_and_counts_extra_hits() {
        let stations = vec![
            BaffleStation {
                label: "B1".into(),
                z_m: 0.04,
                bore_r_m: 0.0040,
                is_cap: false,
            },
            BaffleStation {
                label: "B2".into(),
                z_m: 0.06,
                bore_r_m: 0.0055,
                is_cap: false,
            },
            BaffleStation {
                label: "Cap".into(),
                z_m: 0.12,
                bore_r_m: 0.0041,
                is_cap: true,
            },
        ];
        let report = check_clearance(&stations, 0.0090, CLEARANCE_MARGIN_M);
        assert_eq!(report.hits.len(), 2);
        assert_eq!(
            report.warning.as_deref(),
            Some("Bullet hits baffle 1 and 1 more parts")
        );
        let clear = check_clearance(&stations, 0.0056, CLEARANCE_MARGIN_M);
        assert!(clear.hits.is_empty());
        assert!(clear.warning.is_none());
    }

    #[test]
    fn synthetic_cone_stack_finds_each_throat() {
        let can = synthetic_baffle_can(4);
        let stations = detect_baffles(&can);
        let baffles: Vec<_> = stations.iter().filter(|s| !s.is_cap).collect();
        assert!(
            baffles.len() >= 3,
            "synthetic 4-baffle can produced {stations:?}"
        );
        assert!(stations.last().map(|s| s.is_cap).unwrap_or(false));
    }

    fn synthetic_baffle_can(n_baffle: usize) -> LoadedCan {
        let mut tris = Vec::new();
        let od = 0.018f32;
        let wall = 0.0016f32;
        let throat = 0.0046f32;
        let chamber = 0.0145f32;
        let pitch = 0.016f32;
        let insert = 0.012f32;
        let length = insert + 0.018 + n_baffle as f32 * pitch + 0.008;
        // Outer tube.
        tube(&mut tris, od, 0.0, length, 48);
        // Rear socket.
        tube(&mut tris, 0.0075, 0.0, insert, 32);
        let mut z = insert + 0.010;
        for _ in 0..n_baffle {
            cone(&mut tris, chamber, throat, z, z + 0.007, 32);
            tube(&mut tris, throat, z + 0.007, z + 0.010, 24);
            z += pitch;
        }
        // End cap.
        tube(&mut tris, throat + 0.0003, length - 0.006, length, 24);
        annulus(&mut tris, throat + 0.0003, od, length, 32);
        let _ = wall;
        LoadedCan::from_mesh(
            StlMesh {
                tris,
                name: "synthetic".into(),
                unit_scale: 1.0,
            },
            &OrientOptions {
                flip_breech: false,
                axis_override: Some(2),
            },
        )
    }

    fn tube(tris: &mut Vec<Tri>, r: f32, z0: f32, z1: f32, n: usize) {
        for i in 0..n {
            let a0 = i as f32 / n as f32 * std::f32::consts::TAU;
            let a1 = (i + 1) as f32 / n as f32 * std::f32::consts::TAU;
            let p = |a: f32, z: f32| [r * a.cos(), r * a.sin(), z];
            push_quad(tris, p(a0, z0), p(a1, z0), p(a1, z1), p(a0, z1));
        }
    }

    fn cone(tris: &mut Vec<Tri>, r0: f32, r1: f32, z0: f32, z1: f32, n: usize) {
        for i in 0..n {
            let a0 = i as f32 / n as f32 * std::f32::consts::TAU;
            let a1 = (i + 1) as f32 / n as f32 * std::f32::consts::TAU;
            let p = |r: f32, a: f32, z: f32| [r * a.cos(), r * a.sin(), z];
            push_quad(tris, p(r0, a0, z0), p(r0, a1, z0), p(r1, a1, z1), p(r1, a0, z1));
        }
    }

    fn annulus(tris: &mut Vec<Tri>, r0: f32, r1: f32, z: f32, n: usize) {
        for i in 0..n {
            let a0 = i as f32 / n as f32 * std::f32::consts::TAU;
            let a1 = (i + 1) as f32 / n as f32 * std::f32::consts::TAU;
            let p = |r: f32, a: f32| [r * a.cos(), r * a.sin(), z];
            push_quad(tris, p(r0, a0), p(r0, a1), p(r1, a1), p(r1, a0));
        }
    }

    fn push_quad(tris: &mut Vec<Tri>, a: [f32; 3], b: [f32; 3], c: [f32; 3], d: [f32; 3]) {
        tris.push(tri(a, b, c));
        tris.push(tri(a, c, d));
    }

    fn tri(a: [f32; 3], b: [f32; 3], c: [f32; 3]) -> Tri {
        let n = {
            let u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
            let v = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
            let n = [
                u[1] * v[2] - u[2] * v[1],
                u[2] * v[0] - u[0] * v[2],
                u[0] * v[1] - u[1] * v[0],
            ];
            let l = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt().max(1e-9);
            [n[0] / l, n[1] / l, n[2] / l]
        };
        Tri { n, a, b, c }
    }
}
