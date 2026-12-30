//! Streamlines and tracer particles drawn from a recorded cutaway frame.
//!
//! Streamlines follow the instantaneous velocity and are coloured by speed.
//! Tracer particles keep two populations: orange propellant gas that entered
//! from the barrel, and blue air that started inside the can. The first frame
//! of a run is ambient air filling the can.

use crate::viz::CutawayFrame;

#[derive(Clone, Copy, Debug)]
pub struct StreamSeg {
    pub z0: f32,
    pub r0: f32,
    pub z1: f32,
    pub r1: f32,
    pub speed: f32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ParticleKind {
    CanAir,
    Propellant,
}

#[derive(Clone, Copy, Debug)]
pub struct Tracer {
    pub z: f32,
    pub r: f32,
    pub kind: ParticleKind,
}

/// Integrate short streamlines on the cutaway velocity field.
pub fn streamlines(frame: &CutawayFrame, seeds: usize) -> Vec<StreamSeg> {
    let mut out = Vec::new();
    if frame.nz < 4 || frame.nr < 2 {
        return out;
    }
    let z1 = frame.z0 + frame.dz * frame.nz as f32;
    let r1 = frame.dr * frame.nr as f32;
    let n_z = seeds.clamp(8, 28);
    let n_r = 7;
    for iz in 0..n_z {
        for ir in 0..n_r {
            let mut z = frame.z0 + (iz as f32 + 0.5) * (z1 - frame.z0) / n_z as f32;
            let mut r = (ir as f32 + 0.35) * r1 / n_r as f32;
            for _ in 0..16 {
                let (u, v, solid) = sample_uv(frame, z, r);
                if solid {
                    break;
                }
                let speed = (u * u + v * v).sqrt();
                if speed < 4.0 {
                    break;
                }
                let step = 0.0024;
                let nz = z + u / speed * step;
                let nr = (r + v / speed * step).max(0.0);
                out.push(StreamSeg {
                    z0: z,
                    r0: r,
                    z1: nz,
                    r1: nr,
                    speed,
                });
                // Mirror the lower half so the section reads as a full cut.
                out.push(StreamSeg {
                    z0: z,
                    r0: -r,
                    z1: nz,
                    r1: -nr,
                    speed,
                });
                z = nz;
                r = nr;
                if z < frame.z0 || z > z1 + 0.01 || r > r1 {
                    break;
                }
            }
        }
    }
    out
}

/// Seed the can with ambient air. Call once when a result is opened.
pub fn seed_can_air(frame: &CutawayFrame, can_z0: f32, can_z1: f32, can_r: f32) -> Vec<Tracer> {
    let mut out = Vec::new();
    let nz = 36;
    let nr = 8;
    for iz in 0..nz {
        for ir in 0..nr {
            let z = can_z0 + (iz as f32 + 0.5) * (can_z1 - can_z0) / nz as f32;
            let r = (ir as f32 + 0.4) * can_r / nr as f32;
            let (_, _, solid) = sample_uv(frame, z, r.max(frame.dr * 0.5));
            if solid {
                continue;
            }
            out.push(Tracer {
                z,
                r,
                kind: ParticleKind::CanAir,
            });
            out.push(Tracer {
                z,
                r: -r,
                kind: ParticleKind::CanAir,
            });
        }
    }
    out
}

/// Advance tracers with the current velocity and inject propellant at the breech.
pub fn advect_tracers(
    tracers: &mut Vec<Tracer>,
    frame: &CutawayFrame,
    dt: f32,
    breech_z: f32,
    bore_r: f32,
) {
    let z_max = frame.z0 + frame.dz * frame.nz as f32 + 0.02;
    let r_max = frame.dr * frame.nr as f32;
    for p in tracers.iter_mut() {
        let (u, v, solid) = sample_uv(frame, p.z, p.r.abs());
        if solid {
            continue;
        }
        let sign = if p.r < 0.0 { -1.0 } else { 1.0 };
        p.z += u * dt;
        p.r = sign * (p.r.abs() + v * dt).max(0.0);
    }
    tracers.retain(|p| p.z > frame.z0 - 0.01 && p.z < z_max && p.r.abs() < r_max + 0.004);

    // Propellant enters from the barrel once gas is moving.
    let (u_in, _, _) = sample_uv(frame, breech_z + 0.002, bore_r * 0.3);
    if u_in > 20.0 {
        for k in 0..6 {
            let r = (k as f32 + 0.5) * bore_r / 6.0;
            tracers.push(Tracer {
                z: breech_z,
                r,
                kind: ParticleKind::Propellant,
            });
            tracers.push(Tracer {
                z: breech_z,
                r: -r,
                kind: ParticleKind::Propellant,
            });
        }
    }
    if tracers.len() > 1800 {
        let drop = tracers.len() - 1800;
        tracers.drain(0..drop);
    }
}

/// True when the frame is still ambient: the can should read as still air.
pub fn frame_is_ambient(frame: &CutawayFrame) -> bool {
    if frame.speed.is_empty() {
        return true;
    }
    let mut peak: f32 = 0.0;
    for (s, solid) in frame.speed.iter().zip(frame.solid.iter()) {
        if !*solid {
            peak = peak.max(*s);
        }
    }
    peak < 8.0
}

fn sample_uv(frame: &CutawayFrame, z: f32, r: f32) -> (f32, f32, bool) {
    if frame.nz == 0 || frame.nr == 0 {
        return (0.0, 0.0, true);
    }
    let iz = (((z - frame.z0) / frame.dz).floor() as isize).clamp(0, frame.nz as isize - 1) as usize;
    let ir = ((r / frame.dr).floor() as isize).clamp(0, frame.nr as isize - 1) as usize;
    let i = iz * frame.nr + ir;
    if i >= frame.u.len() {
        return (0.0, 0.0, true);
    }
    (frame.u[i], frame.v[i], frame.solid[i])
}

/// Bench-style temperature colour: ambient air is near black, hot gas is bright.
pub fn temperature_rgb(temp_k: f32) -> [u8; 3] {
    let t = ((temp_k - 288.0) / (1600.0 - 288.0)).clamp(0.0, 1.0);
    let r = (6.0 + 249.0 * t.powf(0.55)) as u8;
    let g = (4.0 + 150.0 * t.powf(1.05)) as u8;
    let b = (8.0 + 18.0 * (1.0 - t) + 70.0 * t.powf(3.2)) as u8;
    [r, g, b]
}

pub fn speed_rgb(speed: f32, vmax: f32) -> [u8; 3] {
    let t = (speed / vmax.max(1.0)).clamp(0.0, 1.0);
    // Dark blue → cyan → pale yellow, matching the streamline legend.
    let r = (20.0 + 220.0 * t.powf(1.4)) as u8;
    let g = (40.0 + 200.0 * t) as u8;
    let b = (90.0 + 80.0 * (1.0 - t) - 40.0 * t) as u8;
    [r, g, b]
}

pub fn pressure_rgb(p_pa: f32) -> [u8; 3] {
    let t = ((p_pa - 101_325.0) / 2.5e6).clamp(0.0, 1.0);
    let r = (12.0 + 230.0 * t) as u8;
    let g = (16.0 + 90.0 * t) as u8;
    let b = (28.0 + 40.0 * (1.0 - t)) as u8;
    [r, g, b]
}

pub fn mach_rgb(mach: f32) -> [u8; 3] {
    speed_rgb(mach, 2.4)
}

/// Rasterize a temperature cutaway for GIF export. Ambient air stays dark.
pub fn temperature_image(frame: &CutawayFrame, width: u32, height: u32, radial_m: f32) -> Vec<u8> {
    let w = width.max(8) as usize;
    let h = height.max(8) as usize;
    let mut img = vec![8u8; w * h * 3];
    let z0 = frame.z0;
    let z1 = frame.z0 + frame.dz * frame.nz as f32;
    let r1 = radial_m.max(0.012);
    for y in 0..h {
        for x in 0..w {
            let z = z0 + (x as f32 + 0.5) / w as f32 * (z1 - z0);
            let r = ((y as f32 + 0.5) / h as f32 - 0.5) * 2.0 * r1;
            let iz = (((z - frame.z0) / frame.dz).floor() as isize).clamp(0, frame.nz as isize - 1) as usize;
            let ir = ((r.abs() / frame.dr).floor() as isize).clamp(0, frame.nr as isize - 1) as usize;
            let i = iz * frame.nr + ir;
            let rgb = if i >= frame.solid.len() || frame.solid[i] {
                [46, 50, 56]
            } else if i < frame.temp.len() {
                temperature_rgb(frame.temp[i])
            } else {
                [8, 8, 10]
            };
            let o = (y * w + x) * 3;
            img[o..o + 3].copy_from_slice(&rgb);
        }
    }
    img
}
