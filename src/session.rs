//! Saved CanSim runs. A `.cansim` file reopens metrics, waveforms, frames, and
//! the crisp wall mask without the original STL or a second solve.

use crate::ammo::{AmmoPreset, BlastDrive};
use crate::mesh::{LoadedCan, Mask2D, OrientOptions, SliceMode};
use crate::metrics::{CompareDelta, Metrics, Trace};
use crate::sim::{Quality, SimConfig, SimMode, SimResult};
use crate::stl::BBox;
use crate::walls::WallOverlay;
use flate2::read::GzDecoder;
use flate2::write::GzEncoder;
use flate2::Compression;
use std::fs;
use std::io::{Read, Write};
use std::path::Path;
use std::sync::Arc;

const MAGIC: &[u8; 8] = b"CANSIM01";
/// Combined format: PR #4 Can B settings plus PR #5 3D blast metadata.
const VERSION: u32 = 10;
const VERSION_RECEIVERS: u32 = 10;
const VERSION_BORE: u32 = 9;
const VERSION_AFTERBURN: u32 = 8;
const VERSION_FAR: u32 = 7;
const VERSION_BLAST: u32 = 6;
/// v0.2.20 saved-comparison files. Same as v4 plus optional Can B settings.
const VERSION_COMPARE: u32 = 5;
const VERSION_SLICE: u32 = 4;
const VERSION_THREAD: u32 = 3;
const VERSION_BULLET: u32 = 2;
const VERSION_LEGACY: u32 = 1;
const MAX_DECOMPRESSED: u64 = 768 * 1024 * 1024;
const MAX_FRAMES: usize = 512;
const MAX_CELLS: usize = 4_000_000;
const MAX_WALL_CELLS: usize = 8_000_000;

/// One completed single or Compare run, ready to save or reopen.
#[derive(Clone, Debug)]
pub struct SavedSession {
    pub config: SimConfig,
    /// Can B settings when a mixed saved comparison used a different setup.
    /// Older files leave this empty and both cans share [`SavedSession::config`].
    pub config_b: Option<SimConfig>,
    pub compare: bool,
    pub a: SavedCan,
    pub b: Option<SavedCan>,
    pub delta: Option<CompareDelta>,
}

#[derive(Clone, Debug)]
pub struct SavedCan {
    pub stl_name: String,
    pub bbox_min: [f32; 3],
    pub bbox_max: [f32; 3],
    pub length: f32,
    pub od: f32,
    pub axis_index: usize,
    pub breech_at_input_max: bool,
    pub flipped_by_user: bool,
    /// Thread engagement used for this can, in metres. Older sessions store 0.
    pub barrel_insert_m: f32,
    pub result: SimResult,
}

impl SavedCan {
    pub fn from_result(can: Option<&LoadedCan>, result: &SimResult) -> Self {
        if let Some(can) = can {
            Self {
                stl_name: can.name.clone(),
                bbox_min: can.bbox.min,
                bbox_max: can.bbox.max,
                length: can.length,
                od: can.od,
                axis_index: can.axis_index,
                breech_at_input_max: can.breech_at_input_max,
                flipped_by_user: can.flipped_by_user,
                barrel_insert_m: 0.0,
                result: result.clone(),
            }
        } else {
            Self {
                stl_name: result.name.clone(),
                bbox_min: [0.0; 3],
                bbox_max: [0.0; 3],
                length: 0.0,
                od: 0.0,
                axis_index: 2,
                breech_at_input_max: false,
                flipped_by_user: false,
                barrel_insert_m: 0.0,
                result: result.clone(),
            }
        }
    }

    pub fn loaded_can(&self) -> LoadedCan {
        LoadedCan {
            name: self.stl_name.clone(),
            tris: Vec::new(),
            bbox: BBox {
                min: self.bbox_min,
                max: self.bbox_max,
            },
            length: self.length,
            od: self.od,
            axis_index: self.axis_index,
            breech_at_input_max: self.breech_at_input_max,
            thread_cache: std::sync::OnceLock::new(),
            flipped_by_user: self.flipped_by_user,
            bore_offset_x_m: 0.0,
            bore_offset_y_m: 0.0,
        }
    }
}

pub fn save_session(path: &Path, session: &SavedSession) -> Result<(), String> {
    let mut raw = Vec::new();
    write_session(&mut raw, session)?;
    let file =
        fs::File::create(path).map_err(|e| format!("Could not write {}: {e}", path.display()))?;
    let mut enc = GzEncoder::new(file, Compression::default());
    enc.write_all(MAGIC)
        .and_then(|_| enc.write_all(&VERSION.to_le_bytes()))
        .and_then(|_| enc.write_all(&raw))
        .map_err(|e| format!("Could not compress {}: {e}", path.display()))?;
    enc.finish()
        .map_err(|e| format!("Could not finish {}: {e}", path.display()))?;
    Ok(())
}

pub fn load_session(path: &Path) -> Result<SavedSession, String> {
    let file =
        fs::File::open(path).map_err(|e| format!("Could not open {}: {e}", path.display()))?;
    let mut dec = GzDecoder::new(file);
    let mut magic = [0u8; 8];
    if dec.read_exact(&mut magic).is_err() {
        return Err("This file is not a CanSim session.".into());
    }
    if &magic != MAGIC {
        return Err("This file is not a CanSim session.".into());
    }
    let mut ver = [0u8; 4];
    dec.read_exact(&mut ver)
        .map_err(|_| "This CanSim session is truncated.".to_string())?;
    let version = u32::from_le_bytes(ver);
    if version != VERSION
        && version != VERSION_RECEIVERS
        && version != VERSION_AFTERBURN
        && version != VERSION_FAR
        && version != VERSION_BLAST
        && version != VERSION_COMPARE
        && version != VERSION_SLICE
        && version != VERSION_THREAD
        && version != VERSION_BULLET
        && version != VERSION_LEGACY
    {
        return Err(format!(
            "This CanSim session uses format {version}, and this build reads format {VERSION}."
        ));
    }
    let mut raw = Vec::new();
    dec.take(MAX_DECOMPRESSED + 1)
        .read_to_end(&mut raw)
        .map_err(|e| format!("Could not read {}: {e}", path.display()))?;
    if raw.len() as u64 > MAX_DECOMPRESSED {
        return Err("This CanSim session is too large to open.".into());
    }
    read_session(&raw, version)
}

pub fn self_test_session() -> Result<(), String> {
    let dir = std::env::temp_dir();
    let single = dir.join("cansim_selftest_single.cansim");
    let compare = dir.join("cansim_selftest_compare.cansim");
    let one = synthetic_session(false);
    save_session(&single, &one)?;
    let loaded = load_session(&single)?;
    assert_same(&one, &loaded)?;
    let two = synthetic_session(true);
    save_session(&compare, &two)?;
    let loaded_b = load_session(&compare)?;
    assert_same(&two, &loaded_b)?;
    let _ = fs::remove_file(&single);
    let _ = fs::remove_file(&compare);
    if load_session(Path::new("/no/such/cansim-session.cansim")).is_ok() {
        return Err("missing session should fail".into());
    }
    Ok(())
}

fn assert_same(a: &SavedSession, b: &SavedSession) -> Result<(), String> {
    if a.compare != b.compare || a.a.result.frames.len() != b.a.result.frames.len() {
        return Err("session frame count changed".into());
    }
    if (a.a.result.metrics.peak_spl_db - b.a.result.metrics.peak_spl_db).abs() > 1e-9 {
        return Err("session metrics changed".into());
    }
    if a.a.result.trace.p_mic != b.a.result.trace.p_mic {
        return Err("session waveform changed".into());
    }
    let wall_a = a.a.result.wall.as_ref().ok_or("saved wall missing")?;
    let wall_b = b.a.result.wall.as_ref().ok_or("loaded wall missing")?;
    if wall_a.solid != wall_b.solid {
        return Err("session wall mask changed".into());
    }
    if a.a.result.frames[0].p != b.a.result.frames[0].p {
        return Err("session pressure frame changed".into());
    }
    if a.config.simulate_bullet != b.config.simulate_bullet {
        return Err("session bullet toggle changed".into());
    }
    if (a.a.barrel_insert_m - b.a.barrel_insert_m).abs() > 1e-6 {
        return Err("session thread depth changed".into());
    }
    if (a.config.slice_angle_deg - b.config.slice_angle_deg).abs() > 1e-3 {
        return Err("session slice angle changed".into());
    }
    if a.a.result.frames[0].bullet_x_mm() != b.a.result.frames[0].bullet_x_mm() {
        return Err("session bullet position changed".into());
    }
    if a.compare {
        let bb = b.b.as_ref().ok_or("compare session lost Can B")?;
        if bb.result.trace.t != a.b.as_ref().unwrap().result.trace.t {
            return Err("compare waveform changed".into());
        }
        let d0 = a.delta.as_ref().ok_or("compare delta missing")?;
        let d1 = b.delta.as_ref().ok_or("loaded compare delta missing")?;
        if (d0.peak_spl_db - d1.peak_spl_db).abs() > 1e-9 {
            return Err("compare delta changed".into());
        }
    }
    Ok(())
}

fn synthetic_session(compare: bool) -> SavedSession {
    let a = synthetic_can("can_a", 162.4, 0.012);
    let b = if compare {
        Some(synthetic_can("can_b", 159.1, 0.008))
    } else {
        None
    };
    let delta = match &b {
        Some(b) => Some(CompareDelta::b_minus_a(
            &a.result.metrics,
            &b.result.metrics,
        )),
        None => None,
    };
    SavedSession {
        config: SimConfig {
            ammo: AmmoPreset::Nato556,
            barrel_in: 16.0,
            mic_distance_m: 0.035,
            mic_angle_deg: 90.0,
            ..SimConfig::default()
        },
        config_b: None,
        compare,
        a,
        b,
        delta,
    }
}

fn synthetic_can(name: &str, spl: f64, wall_r: f32) -> SavedCan {
    let mut trace = Trace::default();
    trace.push(0.0, 101_325.0, 101_325.0, 0.0);
    trace.push(0.0004, 101_325.0 + 2400.0, 180_000.0, 220.0);
    trace.push(0.0012, 101_325.0 - 400.0, 140_000.0, 80.0);
    let mut metrics = trace.metrics();
    metrics.peak_spl_db = spl;
    let wall = WallOverlay {
        z0: -0.01,
        dz: 0.00008,
        dr: 0.00008,
        nz: 6,
        nr: 4,
        solid: vec![
            false, false, true, false, false, true, true, false, false, false, true, false, false,
            false, false, false, false, true, true, false, false, false, true, false,
        ],
        outline: Vec::new(),
        barrel: Vec::new(),
        breech_z: 0.0,
        muzzle_z: 0.0,
        barrel_od: 0.0,
    };
    let frame = crate::viz::CutawayFrame {
        nz: 3,
        nr: 2,
        z0: 0.0,
        dz: 0.002,
        dr: 0.002,
        solid: vec![false, true, false, false, false, true],
        rho: vec![1.2, 1.3, 1.1, 1.0, 1.4, 1.25],
        p: vec![101325.0, 120000.0, 99000.0, 101000.0, 130000.0, 110000.0],
        u: vec![10.0, 0.0, 40.0, 20.0, 5.0, 0.0],
        v: vec![0.0; 6],
        speed: vec![10.0, 0.0, 40.0, 20.0, 5.0, 0.0],
        mach: vec![0.03, 0.0, 0.12, 0.06, 0.01, 0.0],
        temp: vec![300.0, 320.0, 290.0, 295.0, 340.0, 310.0],
        t: 0.0004,
        bullet_nose_m: Some(0.042),
        bullet_len_m: 0.012,
        bullet_radius_m: 0.00274,
    };
    let result = SimResult {
        name: name.into(),
        frames: vec![frame],
        preview: Mask2D {
            nz: 2,
            nr: 2,
            dz: 0.002,
            dr: 0.002,
            z0: 0.0,
            solid: vec![false, true, false, true],
        },
        trace,
        metrics,
        steps: 12,
        t_end: 0.0012,
        wall_s: 1.5,
        notes: "synthetic".into(),
        mic_z: 0.18,
        mic_r: 0.035,
        wall: Some(Arc::new(wall)),
        volumes: None,
        solved_slice_angle_deg: 0.0,
        blast_z0: f32::NAN,
        body_shell_r: 0.0,
        backend: "CPU".into(),
        farfield: crate::farfield::FarFieldReport::default(),
        bare: None,
        bare_delta: None,
        afterburn: None,
    };
    let _ = wall_r;
    SavedCan {
        stl_name: format!("{name}.stl"),
        bbox_min: [-0.015, -0.015, 0.0],
        bbox_max: [0.015, 0.015, 0.16],
        length: 0.16,
        od: 0.03,
        axis_index: 2,
        breech_at_input_max: false,
        flipped_by_user: false,
        barrel_insert_m: 0.0,
        result,
    }
}

fn write_session(out: &mut Vec<u8>, session: &SavedSession) -> Result<(), String> {
    write_config(out, &session.config);
    write_u8(out, session.config.simulate_bullet as u8);
    write_u8(out, session.compare as u8);
    write_can(out, &session.a)?;
    if session.compare {
        let b = session
            .b
            .as_ref()
            .ok_or_else(|| "Compare session is missing Can B.".to_string())?;
        write_can(out, b)?;
        let d = session.delta.clone().unwrap_or_default();
        write_f64(out, d.peak_spl_db);
        write_f64(out, d.a_sel_db);
        write_f64(out, d.breech_impulse_pa_s);
        write_f64(out, d.exit_jet_peak_mps);
    }
    write_f32(
        out,
        session
            .a
            .barrel_insert_m
            .clamp(0.0, crate::mesh::BARREL_INSERT_MAX_M),
    );
    if session.compare {
        let insert_b = session
            .b
            .as_ref()
            .map(|can| can.barrel_insert_m)
            .unwrap_or(0.0);
        write_f32(out, insert_b.clamp(0.0, crate::mesh::BARREL_INSERT_MAX_M));
    }
    write_f32(
        out,
        crate::mesh::clamp_slice_angle_deg(session.config.slice_angle_deg as f32),
    );
    if session.compare {
        match &session.config_b {
            Some(cfg) => {
                write_u8(out, 1);
                write_full_config(out, cfg);
            }
            None => write_u8(out, 0),
        }
    }
    write_u8(out, session.config.afterburn as u8);
    write_u8(out, session.config.afterburn_mode.to_u8());
    write_f64(out, session.config.afterburn_t_ignite_k);
    write_f64(out, session.config.afterburn_t_sustain_k);
    write_f64(out, session.config.afterburn_strain_a);
    write_u8(
        out,
        match session.config.orient.bore_axis {
            crate::mesh::BoreAxisMode::Auto => 0,
            crate::mesh::BoreAxisMode::OuterCenter => 1,
            crate::mesh::BoreAxisMode::Manual { .. } => 2,
        },
    );
    let (bx, by) = match session.config.orient.bore_axis {
        crate::mesh::BoreAxisMode::Manual { x_m, y_m } => (x_m, y_m),
        _ => (0.0, 0.0),
    };
    write_f32(out, bx);
    write_f32(out, by);
    write_u32(out, session.config.receivers.len() as u32);
    for rx in &session.config.receivers {
        write_string(out, &rx.name)?;
        write_f64(out, rx.distance_m);
        write_f64(out, rx.angle_deg);
        write_f64(out, rx.height_m);
    }
    Ok(())
}

fn write_full_config(out: &mut Vec<u8>, cfg: &SimConfig) {
    write_config(out, cfg);
    write_u8(out, cfg.simulate_bullet as u8);
    write_f32(
        out,
        (cfg.barrel_insert_m as f32).clamp(0.0, crate::mesh::BARREL_INSERT_MAX_M),
    );
    write_f32(
        out,
        crate::mesh::clamp_slice_angle_deg(cfg.slice_angle_deg as f32),
    );
}

fn read_full_config(cur: &mut Cursor<'_>) -> Result<SimConfig, String> {
    let mut cfg = read_config(cur)?;
    cfg.simulate_bullet = cur.u8()? != 0;
    cfg.barrel_insert_m = cur.f32()?.clamp(0.0, crate::mesh::BARREL_INSERT_MAX_M) as f64;
    cfg.slice_angle_deg = crate::mesh::clamp_slice_angle_deg(cur.f32()?) as f64;
    Ok(cfg)
}

fn read_session(raw: &[u8], version: u32) -> Result<SavedSession, String> {
    let mut cur = Cursor { raw, pos: 0 };
    let mut config = read_config(&mut cur)?;
    if version >= VERSION_BULLET {
        config.simulate_bullet = cur.u8()? != 0;
    } else {
        // v0.2.10 and v0.2.11 sessions were gas-only.
        config.simulate_bullet = false;
    }
    let compare = cur.u8()? != 0;
    let mut a = read_can(&mut cur, version)?;
    let (b, delta) = if compare {
        let b = read_can(&mut cur, version)?;
        let delta = CompareDelta {
            peak_spl_db: cur.f64()?,
            a_sel_db: cur.f64()?,
            breech_impulse_pa_s: cur.f64()?,
            exit_jet_peak_mps: cur.f64()?,
        };
        (Some(b), Some(delta))
    } else {
        (None, None)
    };
    let mut b = b;
    if version >= VERSION_THREAD {
        a.barrel_insert_m = cur.f32()?.clamp(0.0, crate::mesh::BARREL_INSERT_MAX_M);
        if let Some(can_b) = b.as_mut() {
            can_b.barrel_insert_m = cur.f32()?.clamp(0.0, crate::mesh::BARREL_INSERT_MAX_M);
        }
        config.barrel_insert_m = a.barrel_insert_m as f64;
        config.barrel_insert_b_m = b
            .as_ref()
            .map(|can| can.barrel_insert_m as f64)
            .unwrap_or(0.0);
    } else {
        // v0.2.10 through v0.2.14 seated the stub flush on the rear face.
        a.barrel_insert_m = 0.0;
        if let Some(can_b) = b.as_mut() {
            can_b.barrel_insert_m = 0.0;
        }
        config.barrel_insert_m = 0.0;
        config.barrel_insert_b_m = 0.0;
    }
    if version >= VERSION_SLICE {
        config.slice_angle_deg = crate::mesh::clamp_slice_angle_deg(cur.f32()?) as f64;
    } else {
        // Older sessions stored only the named slice. Slice 90° reopens at 90°.
        config.slice_angle_deg = if config.slice == SliceMode::Angle90 {
            90.0
        } else {
            0.0
        };
    }
    let mut config_b = None;
    if version >= VERSION_COMPARE && compare {
        if cur.u8()? != 0 {
            config_b = Some(read_full_config(&mut cur)?);
        }
    }
    let solved = config.slice_angle();
    a.result.solved_slice_angle_deg = solved;
    if let Some(can_b) = b.as_mut() {
        can_b.result.solved_slice_angle_deg = solved;
    }
    if version >= VERSION_AFTERBURN {
        config.afterburn = cur.u8()? != 0;
        config.afterburn_mode = crate::afterburn::AfterburnMode::from_u8(cur.u8()?);
        config.afterburn_t_ignite_k = cur.f64()?;
        config.afterburn_t_sustain_k = cur.f64()?;
        config.afterburn_strain_a = cur.f64()?;
    } else {
        config.afterburn = false;
        config.afterburn_mode = crate::afterburn::AfterburnMode::First;
    }
    if version >= VERSION_BORE {
        config.orient.bore_axis = match cur.u8()? {
            1 => crate::mesh::BoreAxisMode::OuterCenter,
            2 => crate::mesh::BoreAxisMode::Manual {
                x_m: cur.f32()?,
                y_m: cur.f32()?,
            },
            _ => {
                let _ = cur.f32()?;
                let _ = cur.f32()?;
                crate::mesh::BoreAxisMode::Auto
            }
        };
    } else {
        config.orient.bore_axis = crate::mesh::BoreAxisMode::Auto;
    }
    if version >= VERSION_RECEIVERS {
        let n = cur.u32()? as usize;
        if n > 32 {
            return Err("This CanSim session has too many receivers.".into());
        }
        config.receivers.clear();
        for _ in 0..n {
            config.receivers.push(crate::farfield::ReceiverSpec {
                name: cur.string()?,
                distance_m: cur.f64()?,
                angle_deg: cur.f64()?,
                height_m: cur.f64()?,
            });
        }
    } else {
        config.receivers.clear();
    }
    if cur.pos != raw.len() {
        return Err("This CanSim session has trailing data.".into());
    }
    Ok(SavedSession {
        config,
        config_b,
        compare,
        a,
        b,
        delta,
    })
}

fn write_config(out: &mut Vec<u8>, cfg: &SimConfig) {
    write_u8(out, mode_id(cfg.mode));
    write_u8(out, quality_id(cfg.quality));
    write_u8(out, slice_id(cfg.slice));
    write_u8(out, ammo_id(cfg.ammo));
    write_f64(out, cfg.barrel_in);
    write_f64(out, cfg.mic_distance_m);
    write_f64(out, cfg.mic_angle_deg);
    write_u8(out, cfg.orient.flip_breech as u8);
    match cfg.orient.axis_override {
        Some(axis) => {
            write_u8(out, 1);
            write_u8(out, axis as u8);
        }
        None => {
            write_u8(out, 0);
            write_u8(out, 0);
        }
    }
    if let Some(c) = &cfg.custom {
        write_u8(out, 1);
        write_f64(out, c.peak_pressure_pa);
        write_f64(out, c.gas_temp_k);
        write_f64(out, c.tau_s);
        write_f64(out, c.bore_diameter_m);
        write_f64(out, c.gamma);
        write_f64(out, c.jet_speed_mps);
    } else {
        write_u8(out, 0);
    }
}

fn read_config(cur: &mut Cursor<'_>) -> Result<SimConfig, String> {
    let mode = mode_from(cur.u8()?)?;
    let quality = quality_from(cur.u8()?)?;
    let slice = slice_from(cur.u8()?)?;
    let ammo = ammo_from(cur.u8()?)?;
    let barrel_in = cur.f64()?;
    let mic_distance_m = cur.f64()?;
    let mic_angle_deg = cur.f64()?;
    let flip_breech = cur.u8()? != 0;
    let has_axis = cur.u8()? != 0;
    let axis = cur.u8()? as usize;
    let axis_override = if has_axis {
        if axis > 2 {
            return Err("This CanSim session has an invalid bore axis.".into());
        }
        Some(axis)
    } else {
        None
    };
    let custom = if cur.u8()? != 0 {
        Some(BlastDrive {
            preset: AmmoPreset::Custom,
            peak_pressure_pa: cur.f64()?,
            gas_temp_k: cur.f64()?,
            tau_s: cur.f64()?,
            bore_diameter_m: cur.f64()?,
            gamma: cur.f64()?,
            barrel_in,
            jet_speed_mps: cur.f64()?,
        })
    } else {
        None
    };
    Ok(SimConfig {
        mode,
        quality,
        slice,
        ammo,
        barrel_in,
        custom,
        mic_distance_m,
        mic_angle_deg,
        orient: OrientOptions {
            flip_breech,
            axis_override,
            bore_axis: crate::mesh::BoreAxisMode::Auto,
        },
        t_end_override: None,
        max_steps: None,
        simulate_bullet: false,
        barrel_insert_m: 0.0,
        barrel_insert_b_m: 0.0,
        slice_angle_deg: 0.0,
        include_bare_baseline: true,
        afterburn: false,
        afterburn_mode: crate::afterburn::AfterburnMode::First,
        afterburn_t_ignite_k: crate::afterburn::T_IGNITE_K,
        afterburn_t_sustain_k: crate::afterburn::T_SUSTAIN_K,
        afterburn_strain_a: crate::afterburn::STRAIN_A,
        receivers: Vec::new(),
    })
}

fn write_can(out: &mut Vec<u8>, can: &SavedCan) -> Result<(), String> {
    write_string(out, &can.stl_name)?;
    for v in can.bbox_min.into_iter().chain(can.bbox_max) {
        write_f32(out, v);
    }
    write_f32(out, can.length);
    write_f32(out, can.od);
    write_u8(out, can.axis_index as u8);
    write_u8(out, can.breech_at_input_max as u8);
    write_u8(out, can.flipped_by_user as u8);
    write_result(out, &can.result)
}

fn read_can(cur: &mut Cursor<'_>, version: u32) -> Result<SavedCan, String> {
    let stl_name = cur.string()?;
    let mut bbox_min = [0.0f32; 3];
    let mut bbox_max = [0.0f32; 3];
    for v in &mut bbox_min {
        *v = cur.f32()?;
    }
    for v in &mut bbox_max {
        *v = cur.f32()?;
    }
    Ok(SavedCan {
        stl_name,
        bbox_min,
        bbox_max,
        length: cur.f32()?,
        od: cur.f32()?,
        axis_index: cur.u8()? as usize,
        breech_at_input_max: cur.u8()? != 0,
        flipped_by_user: cur.u8()? != 0,
        barrel_insert_m: 0.0,
        result: read_result(cur, version)?,
    })
}

fn write_result(out: &mut Vec<u8>, result: &SimResult) -> Result<(), String> {
    write_string(out, &result.name)?;
    write_u32(out, result.steps as u32);
    write_f64(out, result.t_end);
    write_f64(out, result.wall_s);
    write_string(out, &result.notes)?;
    write_f64(out, result.mic_z);
    write_f64(out, result.mic_r);
    write_f32(out, result.blast_z0);
    write_f32(out, result.body_shell_r);
    write_metrics(out, &result.metrics);
    write_f64(out, result.metrics.peak_a_db);
    write_trace(out, &result.trace)?;
    write_mask(out, &result.preview)?;
    match &result.wall {
        Some(wall) => {
            write_u8(out, 1);
            write_wall(out, wall)?;
        }
        None => write_u8(out, 0),
    }
    if result.frames.len() > MAX_FRAMES {
        return Err("This run has too many frames to save.".into());
    }
    write_u32(out, result.frames.len() as u32);
    for frame in &result.frames {
        write_frame(out, frame)?;
    }
    write_farfield(out, &result.farfield)?;
    write_bare(out, result.bare.as_ref())?;
    write_bare_delta(out, result.bare_delta.as_ref())?;
    Ok(())
}

fn read_result(cur: &mut Cursor<'_>, version: u32) -> Result<SimResult, String> {
    let name = cur.string()?;
    let steps = cur.u32()? as usize;
    let t_end = cur.f64()?;
    let wall_s = cur.f64()?;
    let notes = cur.string()?;
    let mic_z = cur.f64()?;
    let mic_r = cur.f64()?;
    let blast_z0 = if version >= VERSION_BLAST {
        cur.f32()?
    } else {
        f32::NAN
    };
    let body_shell_r = if version >= VERSION_BLAST {
        cur.f32()?
    } else {
        0.0
    };
    let mut metrics = read_metrics(cur)?;
    if version >= VERSION_FAR {
        metrics.peak_a_db = cur.f64()?;
    }
    let trace = read_trace(cur)?;
    let preview = read_mask(cur)?;
    let wall = if cur.u8()? != 0 {
        Some(Arc::new(read_wall(cur)?))
    } else {
        None
    };
    let n = cur.u32()? as usize;
    if n == 0 || n > MAX_FRAMES {
        return Err("This CanSim session has an invalid frame count.".into());
    }
    let mut frames = Vec::with_capacity(n);
    for _ in 0..n {
        frames.push(read_frame(cur, version)?);
    }
    Ok(SimResult {
        name,
        frames,
        preview,
        trace,
        metrics,
        steps,
        t_end,
        wall_s,
        notes,
        mic_z,
        mic_r,
        wall,
        volumes: None,
        solved_slice_angle_deg: 0.0,
        blast_z0,
        body_shell_r,
        backend: String::new(),
        farfield: if version >= VERSION_FAR {
            read_farfield(cur, version)?
        } else {
            crate::farfield::FarFieldReport::default()
        },
        bare: if version >= VERSION_FAR {
            read_bare(cur, version)?
        } else {
            None
        },
        bare_delta: if version >= VERSION_FAR {
            read_bare_delta(cur, version)?
        } else {
            None
        },
        afterburn: None,
    })
}

fn write_metrics(out: &mut Vec<u8>, m: &Metrics) {
    write_f64(out, m.peak_overpressure_pa);
    write_f64(out, m.peak_spl_db);
    write_f64(out, m.peak_swing_pa);
    write_f64(out, m.peak_swing_db);
    write_f64(out, m.a_sel_db);
    write_f64(out, m.exit_jet_peak_mps);
    write_f64(out, m.breech_impulse_pa_s);
    write_f64(out, m.peak_breech_pa);
}

fn read_metrics(cur: &mut Cursor<'_>) -> Result<Metrics, String> {
    Ok(Metrics {
        peak_overpressure_pa: cur.f64()?,
        peak_spl_db: cur.f64()?,
        peak_swing_pa: cur.f64()?,
        peak_swing_db: cur.f64()?,
        a_sel_db: cur.f64()?,
        peak_a_db: 0.0,
        exit_jet_peak_mps: cur.f64()?,
        breech_impulse_pa_s: cur.f64()?,
        peak_breech_pa: cur.f64()?,
    })
}

fn write_far_mic(out: &mut Vec<u8>, m: &crate::farfield::FarMic) -> Result<(), String> {
    write_f64(out, m.peak_overpressure_pa);
    write_f64(out, m.peak_spl_db);
    write_f64(out, m.peak_a_db);
    write_f64(out, m.a_sel_db);
    let n = m.t.len().min(m.p.len());
    if n > 80_000 {
        return Err("Far-field waveform is too long to save.".into());
    }
    write_u32(out, n as u32);
    for i in 0..n {
        write_f64(out, m.t[i]);
        write_f64(out, m.p[i]);
    }
    Ok(())
}

fn read_far_mic(cur: &mut Cursor<'_>) -> Result<crate::farfield::FarMic, String> {
    let peak_overpressure_pa = cur.f64()?;
    let peak_spl_db = cur.f64()?;
    let peak_a_db = cur.f64()?;
    let a_sel_db = cur.f64()?;
    let n = cur.u32()? as usize;
    if n > 80_000 {
        return Err("This CanSim session has an invalid far-field waveform.".into());
    }
    let mut t = Vec::with_capacity(n);
    let mut p = Vec::with_capacity(n);
    for _ in 0..n {
        t.push(cur.f64()?);
        p.push(cur.f64()?);
    }
    Ok(crate::farfield::FarMic {
        peak_overpressure_pa,
        peak_spl_db,
        peak_a_db,
        a_sel_db,
        t,
        p,
    })
}

fn write_farfield(out: &mut Vec<u8>, f: &crate::farfield::FarFieldReport) -> Result<(), String> {
    write_far_mic(out, &f.mic_1m)?;
    write_far_mic(out, &f.mic_ear)?;
    write_f64(out, f.ear_behind_exit_m);
    write_f64(out, f.ear_lateral_m);
    write_f64(out, f.surface_radius_m);
    write_f64(out, f.surface_z0);
    write_f64(out, f.surface_z1);
    write_u8(out, f.too_short as u8);
    write_string(out, &f.warning)?;
    write_u32(out, f.receivers.len() as u32);
    for rx in &f.receivers {
        write_string(out, &rx.spec.name)?;
        write_f64(out, rx.spec.distance_m);
        write_f64(out, rx.spec.angle_deg);
        write_f64(out, rx.spec.height_m);
        write_far_mic(out, &rx.mic)?;
        match rx.bullet_peak_pa {
            Some(p) => {
                write_u8(out, 1);
                write_f64(out, p);
                write_f64(out, rx.bullet_peak_db.unwrap_or(0.0));
            }
            None => write_u8(out, 0),
        }
        write_u8(out, rx.passage_overlaps_blast as u8);
    }
    Ok(())
}

fn read_farfield(cur: &mut Cursor<'_>, version: u32) -> Result<crate::farfield::FarFieldReport, String> {
    let mut report = crate::farfield::FarFieldReport {
        mic_1m: read_far_mic(cur)?,
        mic_ear: read_far_mic(cur)?,
        ear_behind_exit_m: cur.f64()?,
        ear_lateral_m: cur.f64()?,
        surface_radius_m: cur.f64()?,
        surface_z0: cur.f64()?,
        surface_z1: cur.f64()?,
        too_short: cur.u8()? != 0,
        warning: cur.string()?,
        receivers: Vec::new(),
    };
    if version >= VERSION_RECEIVERS {
        let n = cur.u32()? as usize;
        if n > 32 {
            return Err("This CanSim session has too many receivers.".into());
        }
        for _ in 0..n {
            let spec = crate::farfield::ReceiverSpec {
                name: cur.string()?,
                distance_m: cur.f64()?,
                angle_deg: cur.f64()?,
                height_m: cur.f64()?,
            };
            let mic = read_far_mic(cur)?;
            let (bullet_peak_pa, bullet_peak_db) = if cur.u8()? != 0 {
                (Some(cur.f64()?), Some(cur.f64()?))
            } else {
                (None, None)
            };
            let passage_overlaps_blast = cur.u8()? != 0;
            report.receivers.push(crate::farfield::ReceiverResult {
                spec,
                mic,
                bullet_peak_pa,
                bullet_peak_db,
                passage_overlaps_blast,
            });
        }
    }
    Ok(report)
}

fn write_metrics_full(out: &mut Vec<u8>, m: &Metrics) {
    write_metrics(out, m);
    write_f64(out, m.peak_a_db);
}

fn read_metrics_full(cur: &mut Cursor<'_>) -> Result<Metrics, String> {
    let mut m = read_metrics(cur)?;
    m.peak_a_db = cur.f64()?;
    Ok(m)
}

fn write_bare(out: &mut Vec<u8>, bare: Option<&crate::baseline::BareBaseline>) -> Result<(), String> {
    match bare {
        Some(b) => {
            write_u8(out, 1);
            write_metrics_full(out, &b.metrics);
            write_farfield(out, &b.farfield)?;
            write_f64(out, b.wall_s);
            write_string(out, &b.notes)?;
            write_u8(out, b.from_cache as u8);
        }
        None => write_u8(out, 0),
    }
    Ok(())
}

fn read_bare(cur: &mut Cursor<'_>, version: u32) -> Result<Option<crate::baseline::BareBaseline>, String> {
    if cur.u8()? == 0 {
        return Ok(None);
    }
    Ok(Some(crate::baseline::BareBaseline {
        metrics: read_metrics_full(cur)?,
        farfield: read_farfield(cur, version)?,
        wall_s: cur.f64()?,
        notes: cur.string()?,
        from_cache: cur.u8()? != 0,
    }))
}

fn write_bare_delta(
    out: &mut Vec<u8>,
    d: Option<&crate::baseline::BareDelta>,
) -> Result<(), String> {
    match d {
        Some(d) => {
            write_u8(out, 1);
            write_f64(out, d.near_spl_db);
            write_f64(out, d.near_a_db);
            write_f64(out, d.m1_spl_db);
            write_f64(out, d.m1_a_db);
            write_f64(out, d.ear_spl_db);
            write_f64(out, d.ear_a_db);
            write_u32(out, d.receivers_a_db.len() as u32);
            for (name, db) in &d.receivers_a_db {
                write_string(out, name)?;
                write_f64(out, *db);
            }
        }
        None => write_u8(out, 0),
    }
    Ok(())
}

fn read_bare_delta(
    cur: &mut Cursor<'_>,
    version: u32,
) -> Result<Option<crate::baseline::BareDelta>, String> {
    if cur.u8()? == 0 {
        return Ok(None);
    }
    let mut delta = crate::baseline::BareDelta {
        near_spl_db: cur.f64()?,
        near_a_db: cur.f64()?,
        m1_spl_db: cur.f64()?,
        m1_a_db: cur.f64()?,
        ear_spl_db: cur.f64()?,
        ear_a_db: cur.f64()?,
        receivers_a_db: Vec::new(),
    };
    if version >= VERSION_RECEIVERS {
        let n = cur.u32()? as usize;
        if n > 32 {
            return Err("This CanSim session has too many receiver deltas.".into());
        }
        for _ in 0..n {
            delta.receivers_a_db.push((cur.string()?, cur.f64()?));
        }
    }
    Ok(Some(delta))
}

fn write_trace(out: &mut Vec<u8>, trace: &Trace) -> Result<(), String> {
    let n = trace.t.len();
    if trace.p_mic.len() != n || trace.p_breech.len() != n || trace.v_exit.len() != n {
        return Err("Waveform channels have different lengths.".into());
    }
    write_u32(out, n as u32);
    for i in 0..n {
        write_f64(out, trace.t[i]);
        write_f64(out, trace.p_mic[i]);
        write_f64(out, trace.p_breech[i]);
        write_f64(out, trace.v_exit[i]);
    }
    Ok(())
}

fn read_trace(cur: &mut Cursor<'_>) -> Result<Trace, String> {
    let n = cur.u32()? as usize;
    if n > 2_000_000 {
        return Err("This CanSim session waveform is too large.".into());
    }
    let mut trace = Trace::default();
    for _ in 0..n {
        trace.push(cur.f64()?, cur.f64()?, cur.f64()?, cur.f64()?);
    }
    Ok(trace)
}

fn write_mask(out: &mut Vec<u8>, mask: &Mask2D) -> Result<(), String> {
    write_grid(
        out,
        mask.nz,
        mask.nr,
        mask.z0,
        mask.dz,
        mask.dr,
        &mask.solid,
    )
}

fn read_mask(cur: &mut Cursor<'_>) -> Result<Mask2D, String> {
    let (nz, nr, z0, dz, dr, solid) = read_grid(cur, MAX_CELLS)?;
    Ok(Mask2D {
        nz,
        nr,
        z0,
        dz,
        dr,
        solid,
    })
}

fn write_wall(out: &mut Vec<u8>, wall: &WallOverlay) -> Result<(), String> {
    write_grid(
        out,
        wall.nz,
        wall.nr,
        wall.z0,
        wall.dz,
        wall.dr,
        &wall.solid,
    )
}

fn read_wall(cur: &mut Cursor<'_>) -> Result<WallOverlay, String> {
    let (nz, nr, z0, dz, dr, solid) = read_grid(cur, MAX_WALL_CELLS)?;
    Ok(WallOverlay {
        z0,
        dz,
        dr,
        nz,
        nr,
        solid,
        outline: Vec::new(),
        barrel: Vec::new(),
        breech_z: f32::NAN,
        muzzle_z: f32::NAN,
        barrel_od: 0.0,
    })
}

fn write_frame(out: &mut Vec<u8>, frame: &crate::viz::CutawayFrame) -> Result<(), String> {
    write_grid(
        out,
        frame.nz,
        frame.nr,
        frame.z0,
        frame.dz,
        frame.dr,
        &frame.solid,
    )?;
    write_f64(out, frame.t);
    let n = frame.nz.saturating_mul(frame.nr);
    for field in [
        &frame.rho,
        &frame.p,
        &frame.u,
        &frame.v,
        &frame.speed,
        &frame.mach,
        &frame.temp,
    ] {
        if field.len() != n {
            return Err("A simulation frame field does not match the grid.".into());
        }
        for v in field {
            write_f32(out, *v);
        }
    }
    match frame.bullet_x_mm() {
        Some(x) => {
            write_u8(out, 1);
            write_f32(out, x);
            write_f32(out, frame.bullet_len_m * 1000.0);
            write_f32(out, frame.bullet_radius_m * 2000.0);
        }
        None => write_u8(out, 0),
    }
    Ok(())
}

fn read_frame(cur: &mut Cursor<'_>, version: u32) -> Result<crate::viz::CutawayFrame, String> {
    let (nz, nr, z0, dz, dr, solid) = read_grid(cur, MAX_CELLS)?;
    let t = cur.f64()?;
    let n = nz * nr;
    let mut fields = Vec::with_capacity(7);
    for _ in 0..7 {
        let mut field = Vec::with_capacity(n);
        for _ in 0..n {
            field.push(cur.f32()?);
        }
        fields.push(field);
    }
    let mut frame = crate::viz::CutawayFrame {
        nz,
        nr,
        z0,
        dz,
        dr,
        solid,
        rho: fields.remove(0),
        p: fields.remove(0),
        u: fields.remove(0),
        v: fields.remove(0),
        speed: fields.remove(0),
        mach: fields.remove(0),
        temp: fields.remove(0),
        t,
        bullet_nose_m: None,
        bullet_len_m: 0.0,
        bullet_radius_m: 0.0,
    };
    if version >= VERSION_BULLET && cur.u8()? != 0 {
        let nose_mm = cur.f32()?;
        let len_mm = cur.f32()?;
        let dia_mm = cur.f32()?;
        frame.bullet_nose_m = Some(nose_mm / 1000.0);
        frame.bullet_len_m = len_mm / 1000.0;
        frame.bullet_radius_m = dia_mm / 2000.0;
    }
    Ok(frame)
}

fn write_grid(
    out: &mut Vec<u8>,
    nz: usize,
    nr: usize,
    z0: f32,
    dz: f32,
    dr: f32,
    solid: &[bool],
) -> Result<(), String> {
    let n = nz.saturating_mul(nr);
    if solid.len() != n {
        return Err("A solid mask does not match its grid.".into());
    }
    write_u32(out, nz as u32);
    write_u32(out, nr as u32);
    write_f32(out, z0);
    write_f32(out, dz);
    write_f32(out, dr);
    let mut packed = vec![0u8; n.div_ceil(8)];
    for (i, bit) in solid.iter().enumerate() {
        if *bit {
            packed[i / 8] |= 1 << (i % 8);
        }
    }
    out.extend_from_slice(&packed);
    Ok(())
}

fn read_grid(
    cur: &mut Cursor<'_>,
    max_cells: usize,
) -> Result<(usize, usize, f32, f32, f32, Vec<bool>), String> {
    let nz = cur.u32()? as usize;
    let nr = cur.u32()? as usize;
    let z0 = cur.f32()?;
    let dz = cur.f32()?;
    let dr = cur.f32()?;
    let n = nz.saturating_mul(nr);
    if nz == 0 || nr == 0 || n > max_cells {
        return Err("This CanSim session has an invalid grid.".into());
    }
    let nbytes = n.div_ceil(8);
    let packed = cur.bytes(nbytes)?;
    let mut solid = vec![false; n];
    for i in 0..n {
        solid[i] = packed[i / 8] & (1 << (i % 8)) != 0;
    }
    Ok((nz, nr, z0, dz, dr, solid))
}

fn write_u8(out: &mut Vec<u8>, v: u8) {
    out.push(v);
}
fn write_u32(out: &mut Vec<u8>, v: u32) {
    out.extend_from_slice(&v.to_le_bytes());
}
fn write_f32(out: &mut Vec<u8>, v: f32) {
    out.extend_from_slice(&v.to_le_bytes());
}
fn write_f64(out: &mut Vec<u8>, v: f64) {
    out.extend_from_slice(&v.to_le_bytes());
}
fn write_string(out: &mut Vec<u8>, s: &str) -> Result<(), String> {
    if s.len() > 4096 {
        return Err("A saved name is too long.".into());
    }
    write_u32(out, s.len() as u32);
    out.extend_from_slice(s.as_bytes());
    Ok(())
}

struct Cursor<'a> {
    raw: &'a [u8],
    pos: usize,
}

impl<'a> Cursor<'a> {
    fn bytes(&mut self, n: usize) -> Result<&'a [u8], String> {
        let end = self
            .pos
            .checked_add(n)
            .ok_or_else(|| "This CanSim session is truncated.".to_string())?;
        if end > self.raw.len() {
            return Err("This CanSim session is truncated.".into());
        }
        let slice = &self.raw[self.pos..end];
        self.pos = end;
        Ok(slice)
    }
    fn u8(&mut self) -> Result<u8, String> {
        Ok(self.bytes(1)?[0])
    }
    fn u32(&mut self) -> Result<u32, String> {
        let b = self.bytes(4)?;
        Ok(u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
    }
    fn f32(&mut self) -> Result<f32, String> {
        let b = self.bytes(4)?;
        Ok(f32::from_le_bytes([b[0], b[1], b[2], b[3]]))
    }
    fn f64(&mut self) -> Result<f64, String> {
        let b = self.bytes(8)?;
        Ok(f64::from_le_bytes([
            b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7],
        ]))
    }
    fn string(&mut self) -> Result<String, String> {
        let n = self.u32()? as usize;
        if n > 4096 {
            return Err("This CanSim session has an invalid name.".into());
        }
        let b = self.bytes(n)?;
        String::from_utf8(b.to_vec()).map_err(|_| "This CanSim session has an invalid name.".into())
    }
}

fn mode_id(mode: SimMode) -> u8 {
    match mode {
        SimMode::Axisymmetric => 0,
        SimMode::Full3D => 1,
    }
}
fn mode_from(id: u8) -> Result<SimMode, String> {
    match id {
        0 => Ok(SimMode::Axisymmetric),
        1 => Ok(SimMode::Full3D),
        _ => Err("This CanSim session has an invalid solver mode.".into()),
    }
}
fn quality_id(q: Quality) -> u8 {
    match q {
        Quality::Fast => 0,
        Quality::Standard => 1,
        Quality::High => 2,
        Quality::Ultra => 3,
        Quality::Max => 4,
    }
}
fn quality_from(id: u8) -> Result<Quality, String> {
    match id {
        0 => Ok(Quality::Fast),
        1 => Ok(Quality::Standard),
        2 => Ok(Quality::High),
        3 => Ok(Quality::Ultra),
        4 => Ok(Quality::Max),
        _ => Err("This CanSim session has an invalid quality preset.".into()),
    }
}
fn slice_id(s: SliceMode) -> u8 {
    match s {
        SliceMode::Angle0 => 0,
        SliceMode::Angle90 => 1,
        SliceMode::AzimuthalAverage => 2,
        SliceMode::OpenClip => 3,
    }
}
fn slice_from(id: u8) -> Result<SliceMode, String> {
    match id {
        0 => Ok(SliceMode::Angle0),
        1 => Ok(SliceMode::Angle90),
        2 => Ok(SliceMode::AzimuthalAverage),
        3 => Ok(SliceMode::OpenClip),
        _ => Err("This CanSim session has an invalid slice mode.".into()),
    }
}
fn ammo_id(a: AmmoPreset) -> u8 {
    match a {
        AmmoPreset::Lr22Quiet => 0,
        AmmoPreset::Lr22Standard => 1,
        AmmoPreset::Lr22HighVel => 2,
        AmmoPreset::Mm9Sub147 => 3,
        AmmoPreset::Mm9Super115 => 4,
        AmmoPreset::Blk300Sub => 5,
        AmmoPreset::Nato556 => 6,
        AmmoPreset::Custom => 7,
    }
}
fn ammo_from(id: u8) -> Result<AmmoPreset, String> {
    match id {
        0 => Ok(AmmoPreset::Lr22Quiet),
        1 => Ok(AmmoPreset::Lr22Standard),
        2 => Ok(AmmoPreset::Lr22HighVel),
        3 => Ok(AmmoPreset::Mm9Sub147),
        4 => Ok(AmmoPreset::Mm9Super115),
        5 => Ok(AmmoPreset::Blk300Sub),
        6 => Ok(AmmoPreset::Nato556),
        7 => Ok(AmmoPreset::Custom),
        _ => Err("This CanSim session has an invalid ammo preset.".into()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::Path;

    #[test]
    fn save_load_roundtrip_keeps_single_and_compare_runs() {
        self_test_session().expect("session roundtrip");
    }

    #[test]
    fn thread_depth_roundtrip_and_legacy_default() {
        let dir = std::env::temp_dir();
        let path = dir.join("cansim_selftest_thread.cansim");
        let mut session = synthetic_session(true);
        session.a.barrel_insert_m = 0.019;
        if let Some(b) = session.b.as_mut() {
            b.barrel_insert_m = 0.016;
        }
        save_session(&path, &session).expect("save thread depth");
        let loaded = load_session(&path).expect("load thread depth");
        assert!((loaded.a.barrel_insert_m - 0.019).abs() < 1e-6);
        assert!((loaded.b.as_ref().unwrap().barrel_insert_m - 0.016).abs() < 1e-6);
        assert!((loaded.config.barrel_insert_m - 0.019).abs() < 1e-6);
        assert!((loaded.config.barrel_insert_b_m - 0.016).abs() < 1e-6);

        let legacy = dir.join("cansim_selftest_thread_legacy.cansim");
        save_legacy_v1(&legacy, &synthetic_session(false)).expect("save legacy");
        let old = load_session(&legacy).expect("load legacy");
        assert_eq!(old.a.barrel_insert_m, 0.0);
        assert_eq!(old.config.barrel_insert_m, 0.0);
        assert_eq!(old.config.slice_angle_deg, 0.0);
        let _ = fs::remove_file(&path);
        let _ = fs::remove_file(&legacy);
    }

    #[test]
    fn slice_angle_roundtrip_and_legacy_default() {
        let dir = std::env::temp_dir();
        let path = dir.join("cansim_selftest_slice_angle.cansim");
        let mut session = synthetic_session(false);
        session.config.slice = SliceMode::Angle0;
        session.config.slice_angle_deg = 30.0;
        save_session(&path, &session).expect("save slice angle");
        let loaded = load_session(&path).expect("load slice angle");
        assert!((loaded.config.slice_angle_deg - 30.0).abs() < 1e-3);

        let legacy = dir.join("cansim_selftest_slice_angle_legacy.cansim");
        save_legacy_v1(&legacy, &synthetic_session(false)).expect("save legacy");
        let old = load_session(&legacy).expect("load legacy slice");
        assert_eq!(old.config.slice_angle_deg, 0.0);
        let _ = fs::remove_file(&path);
        let _ = fs::remove_file(&legacy);
    }

    #[test]
    fn bullet_roundtrip_preserves_toggle_and_positions() {
        let dir = std::env::temp_dir();
        let path = dir.join("cansim_selftest_bullet.cansim");
        let mut session = synthetic_session(false);
        session.config.simulate_bullet = true;
        session.a.result.frames[0].bullet_nose_m = Some(0.055);
        session.a.result.frames[0].bullet_len_m = 0.015;
        session.a.result.frames[0].bullet_radius_m = 0.0044;
        save_session(&path, &session).expect("save bullet session");
        let loaded = load_session(&path).expect("load bullet session");
        assert!(loaded.config.simulate_bullet);
        assert_eq!(loaded.a.result.frames[0].bullet_x_mm(), Some(55.0));
        assert!((loaded.a.result.frames[0].bullet_len_m - 0.015).abs() < 1e-6);
        assert!((loaded.a.result.frames[0].bullet_radius_m - 0.0044).abs() < 1e-6);

        session.config.simulate_bullet = false;
        session.a.result.frames[0].set_bullet(None);
        save_session(&path, &session).expect("save gas-only session");
        let loaded = load_session(&path).expect("load gas-only session");
        assert!(!loaded.config.simulate_bullet);
        assert_eq!(loaded.a.result.frames[0].bullet_x_mm(), None);
        let _ = fs::remove_file(&path);
    }

    #[test]
    fn legacy_v1_session_loads_as_gas_only() {
        let dir = std::env::temp_dir();
        let path = dir.join("cansim_selftest_legacy_v1.cansim");
        let session = synthetic_session(false);
        save_legacy_v1(&path, &session).expect("save legacy session");
        let loaded = load_session(&path).expect("load legacy session");
        assert!(!loaded.config.simulate_bullet);
        assert_eq!(loaded.a.result.frames[0].bullet_x_mm(), None);
        assert_eq!(loaded.a.result.frames[0].p, session.a.result.frames[0].p);
        let _ = fs::remove_file(&path);
    }

    fn save_legacy_v1(path: &Path, session: &SavedSession) -> Result<(), String> {
        let mut raw = Vec::new();
        write_config(&mut raw, &session.config);
        write_u8(&mut raw, session.compare as u8);
        write_can_legacy(&mut raw, &session.a)?;
        let file = fs::File::create(path).map_err(|e| e.to_string())?;
        let mut enc = GzEncoder::new(file, Compression::default());
        enc.write_all(MAGIC)
            .and_then(|_| enc.write_all(&VERSION_LEGACY.to_le_bytes()))
            .and_then(|_| enc.write_all(&raw))
            .map_err(|e| e.to_string())?;
        enc.finish().map_err(|e| e.to_string())?;
        Ok(())
    }

    fn write_can_legacy(out: &mut Vec<u8>, can: &SavedCan) -> Result<(), String> {
        write_string(out, &can.stl_name)?;
        for v in can.bbox_min.into_iter().chain(can.bbox_max) {
            write_f32(out, v);
        }
        write_f32(out, can.length);
        write_f32(out, can.od);
        write_u8(out, can.axis_index as u8);
        write_u8(out, can.breech_at_input_max as u8);
        write_u8(out, can.flipped_by_user as u8);
        write_result_legacy(out, &can.result)
    }

    fn write_result_legacy(out: &mut Vec<u8>, result: &SimResult) -> Result<(), String> {
        write_string(out, &result.name)?;
        write_u32(out, result.steps as u32);
        write_f64(out, result.t_end);
        write_f64(out, result.wall_s);
        write_string(out, &result.notes)?;
        write_f64(out, result.mic_z);
        write_f64(out, result.mic_r);
        write_metrics(out, &result.metrics);
        write_trace(out, &result.trace)?;
        write_mask(out, &result.preview)?;
        match &result.wall {
            Some(wall) => {
                write_u8(out, 1);
                write_wall(out, wall)?;
            }
            None => write_u8(out, 0),
        }
        write_u32(out, result.frames.len() as u32);
        for frame in &result.frames {
            write_frame_legacy(out, frame)?;
        }
        Ok(())
    }

    fn write_frame_legacy(
        out: &mut Vec<u8>,
        frame: &crate::viz::CutawayFrame,
    ) -> Result<(), String> {
        write_grid(
            out,
            frame.nz,
            frame.nr,
            frame.z0,
            frame.dz,
            frame.dr,
            &frame.solid,
        )?;
        write_f64(out, frame.t);
        for field in [
            &frame.rho,
            &frame.p,
            &frame.u,
            &frame.v,
            &frame.speed,
            &frame.mach,
            &frame.temp,
        ] {
            for v in field {
                write_f32(out, *v);
            }
        }
        Ok(())
    }

    fn write_result_compare_v5(out: &mut Vec<u8>, result: &SimResult) -> Result<(), String> {
        write_string(out, &result.name)?;
        write_u32(out, result.steps as u32);
        write_f64(out, result.t_end);
        write_f64(out, result.wall_s);
        write_string(out, &result.notes)?;
        write_f64(out, result.mic_z);
        write_f64(out, result.mic_r);
        write_metrics(out, &result.metrics);
        write_trace(out, &result.trace)?;
        write_mask(out, &result.preview)?;
        match &result.wall {
            Some(wall) => {
                write_u8(out, 1);
                write_wall(out, wall)?;
            }
            None => write_u8(out, 0),
        }
        write_u32(out, result.frames.len() as u32);
        for frame in &result.frames {
            write_frame(out, frame)?;
        }
        Ok(())
    }

    fn save_compare_v5(path: &Path, session: &SavedSession) -> Result<(), String> {
        let mut raw = Vec::new();
        write_config(&mut raw, &session.config);
        write_u8(&mut raw, session.config.simulate_bullet as u8);
        write_u8(&mut raw, session.compare as u8);
        write_string(&mut raw, &session.a.stl_name)?;
        for v in session.a.bbox_min.into_iter().chain(session.a.bbox_max) {
            write_f32(&mut raw, v);
        }
        write_f32(&mut raw, session.a.length);
        write_f32(&mut raw, session.a.od);
        write_u8(&mut raw, session.a.axis_index as u8);
        write_u8(&mut raw, session.a.breech_at_input_max as u8);
        write_u8(&mut raw, session.a.flipped_by_user as u8);
        write_result_compare_v5(&mut raw, &session.a.result)?;
        if session.compare {
            let b = session.b.as_ref().ok_or("missing Can B")?;
            write_string(&mut raw, &b.stl_name)?;
            for v in b.bbox_min.into_iter().chain(b.bbox_max) {
                write_f32(&mut raw, v);
            }
            write_f32(&mut raw, b.length);
            write_f32(&mut raw, b.od);
            write_u8(&mut raw, b.axis_index as u8);
            write_u8(&mut raw, b.breech_at_input_max as u8);
            write_u8(&mut raw, b.flipped_by_user as u8);
            write_result_compare_v5(&mut raw, &b.result)?;
            let d = session.delta.clone().unwrap_or_default();
            write_f64(&mut raw, d.peak_spl_db);
            write_f64(&mut raw, d.a_sel_db);
            write_f64(&mut raw, d.breech_impulse_pa_s);
            write_f64(&mut raw, d.exit_jet_peak_mps);
        }
        write_f32(&mut raw, session.a.barrel_insert_m);
        if session.compare {
            write_f32(
                &mut raw,
                session.b.as_ref().map(|c| c.barrel_insert_m).unwrap_or(0.0),
            );
        }
        write_f32(
            &mut raw,
            crate::mesh::clamp_slice_angle_deg(session.config.slice_angle_deg as f32),
        );
        if session.compare {
            match &session.config_b {
                Some(cfg) => {
                    write_u8(&mut raw, 1);
                    write_full_config(&mut raw, cfg);
                }
                None => write_u8(&mut raw, 0),
            }
        }
        let file = fs::File::create(path).map_err(|e| e.to_string())?;
        let mut enc = GzEncoder::new(file, Compression::default());
        enc.write_all(MAGIC)
            .and_then(|_| enc.write_all(&VERSION_COMPARE.to_le_bytes()))
            .and_then(|_| enc.write_all(&raw))
            .map_err(|e| e.to_string())?;
        enc.finish().map_err(|e| e.to_string())?;
        Ok(())
    }

    #[test]
    fn compare_v5_sessions_still_load_without_blast_metadata() {
        let dir = std::env::temp_dir();
        let path = dir.join("cansim_selftest_compare_v5.cansim");
        let mut session = synthetic_session(true);
        let mut cfg_b = session.config.clone();
        cfg_b.quality = Quality::Fast;
        session.config_b = Some(cfg_b.clone());
        save_compare_v5(&path, &session).expect("save v5 compare");
        let loaded = load_session(&path).expect("load v5 compare");
        assert!(loaded.compare);
        assert_eq!(loaded.config_b.expect("Can B settings").quality, Quality::Fast);
        assert!(!loaded.a.result.blast_z0.is_finite());
        let _ = fs::remove_file(&path);
    }

    #[test]
    fn mixed_compare_roundtrip_keeps_can_b_settings() {
        let dir = std::env::temp_dir();
        let path = dir.join("cansim_selftest_mixed_compare.cansim");
        let mut session = synthetic_session(true);
        let mut cfg_b = session.config.clone();
        cfg_b.ammo = AmmoPreset::Lr22Standard;
        cfg_b.quality = crate::sim::Quality::Fast;
        cfg_b.simulate_bullet = true;
        session.config_b = Some(cfg_b.clone());
        save_session(&path, &session).expect("save mixed compare");
        let loaded = load_session(&path).expect("load mixed compare");
        let loaded_b = loaded.config_b.expect("saved comparison stores Can B settings");
        assert_eq!(loaded_b.ammo, cfg_b.ammo);
        assert_eq!(loaded_b.quality, cfg_b.quality);
        assert!(loaded_b.simulate_bullet);
        let _ = fs::remove_file(&path);
    }

    #[test]
    fn two_saved_sessions_load_and_compare_by_time() {
        let dir = std::env::temp_dir();
        let path_a = dir.join("cansim_selftest_pair_a.cansim");
        let path_b = dir.join("cansim_selftest_pair_b.cansim");
        let mut a = synthetic_session(false);
        a.a.result.frames[0].t = 0.00040;
        a.a.result.metrics.peak_spl_db = 162.4;
        let mut b = synthetic_session(false);
        b.config.ammo = AmmoPreset::Lr22Standard;
        b.a.stl_name = "can_b.stl".into();
        b.a.result.name = "can_b".into();
        b.a.result.frames[0].t = 0.00055;
        b.a.result.metrics.peak_spl_db = 159.1;
        save_session(&path_a, &a).expect("save A");
        save_session(&path_b, &b).expect("save B");
        let loaded_a = load_session(&path_a).expect("load A");
        let loaded_b = load_session(&path_b).expect("load B");
        let pair = crate::compare::compare_loaded_cans(
            loaded_a.a.stl_name.clone(),
            loaded_a.config.clone(),
            loaded_a.a.result.clone(),
            loaded_b.a.stl_name.clone(),
            loaded_b.config.clone(),
            loaded_b.a.result.clone(),
        );
        assert_eq!(pair.result_a.frames.len(), 1);
        assert_eq!(pair.result_b.frames.len(), 1);
        let fa = crate::compare::frame_at_time(&pair.result_a, 0.00050).unwrap();
        let fb = crate::compare::frame_at_time(&pair.result_b, 0.00050).unwrap();
        assert!((fa.t - 0.00040).abs() < 1e-12);
        assert!((fb.t - 0.00055).abs() < 1e-12);
        assert!((pair.deltas.peak_spl_db + 3.3).abs() < 1e-9);
        assert!(!pair.mismatches.is_empty());
        let _ = fs::remove_file(&path_a);
        let _ = fs::remove_file(&path_b);
    }

    #[test]
    fn truncated_session_returns_a_clear_error() {
        let dir = std::env::temp_dir();
        let path = dir.join("cansim_selftest_bad.cansim");
        fs::write(&path, b"not a cansim file").unwrap();
        let err = load_session(&path).unwrap_err();
        assert!(
            err.contains("not a CanSim session")
                || err.contains("truncated")
                || err.contains("Could not")
        );
        let _ = fs::remove_file(&path);
    }

    #[test]
    fn max_quality_roundtrip() {
        let dir = std::env::temp_dir();
        let path = dir.join("cansim_selftest_quality_max.cansim");
        let mut session = synthetic_session(false);
        session.config.quality = Quality::Max;
        save_session(&path, &session).expect("save Max quality");
        let loaded = load_session(&path).expect("load Max quality");
        assert_eq!(loaded.config.quality, Quality::Max);
        let _ = fs::remove_file(&path);
    }
}
