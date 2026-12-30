//! Read a suppressor-sim `.gcsim` result (zip of JSON + STL).
//!
//! Lengths in the file are millimetres from the can rear face. CanSim converts
//! them to metres so the same viewer and dashboard can show the run.

use crate::flowviz::{speed_rgb, temperature_rgb};
use crate::viz::CutawayFrame;
use base64::Engine;
use serde::Deserialize;
use std::io::{Cursor, Read};
use std::path::Path;

#[derive(Clone, Debug, Default)]
pub struct GcsimMetrics {
    pub quieter_db: Option<f32>,
    pub can_1m_dba: Option<f32>,
    pub bare_1m_dba: Option<f32>,
    pub can_ear_dba: Option<f32>,
    pub bare_ear_dba: Option<f32>,
    pub can_1m_db: Option<f32>,
    pub bare_1m_db: Option<f32>,
    pub can_ear_db: Option<f32>,
    pub bare_ear_db: Option<f32>,
}

#[derive(Clone, Debug)]
pub struct GcsimRun {
    pub name: String,
    pub stl_bytes: Vec<u8>,
    pub metrics: GcsimMetrics,
    pub frames: Vec<CutawayFrame>,
    pub notes: String,
}

#[derive(Debug, Deserialize)]
struct Manifest {
    #[serde(default)]
    results: ManifestResults,
}

#[derive(Debug, Default, Deserialize)]
struct ManifestResults {
    #[serde(default)]
    can: SideResults,
    #[serde(default)]
    bare: SideResults,
}

#[derive(Debug, Default, Deserialize)]
struct SideResults {
    #[serde(default)]
    front_dB: Option<serde_json::Value>,
    #[serde(default)]
    spl_1m_dB: Option<f32>,
    #[serde(default)]
    spl_1m_dBA: Option<f32>,
    #[serde(default)]
    spl_ear_dB: Option<f32>,
    #[serde(default)]
    spl_ear_dBA: Option<f32>,
}

pub fn load_gcsim_path(path: &Path) -> Result<GcsimRun, String> {
    let bytes = std::fs::read(path).map_err(|e| format!("could not read .gcsim: {e}"))?;
    load_gcsim_bytes(&bytes, path.file_stem().and_then(|s| s.to_str()).unwrap_or("gcsim"))
}

pub fn load_gcsim_bytes(bytes: &[u8], name: &str) -> Result<GcsimRun, String> {
    let mut zip = zip::ZipArchive::new(Cursor::new(bytes.to_vec()))
        .map_err(|e| format!(".gcsim is not a zip: {e}"))?;
    let manifest_txt = read_zip(&mut zip, "manifest.json")?;
    let manifest: Manifest = serde_json::from_str(&manifest_txt)
        .map_err(|e| format!("manifest.json: {e}"))?;
    let stl_bytes = find_stl(&mut zip).unwrap_or_default();
    let frames = read_plane_frames(&mut zip).unwrap_or_default();
    let quieter = parse_db(manifest.results.can.front_dB.as_ref());
    let metrics = GcsimMetrics {
        quieter_db: quieter,
        can_1m_dba: manifest.results.can.spl_1m_dBA,
        bare_1m_dba: manifest.results.bare.spl_1m_dBA,
        can_ear_dba: manifest.results.can.spl_ear_dBA,
        bare_ear_dba: manifest.results.bare.spl_ear_dBA,
        can_1m_db: manifest.results.can.spl_1m_dB,
        bare_1m_db: manifest.results.bare.spl_1m_dB,
        can_ear_db: manifest.results.can.spl_ear_dB,
        bare_ear_db: manifest.results.bare.spl_ear_dB,
    };
    Ok(GcsimRun {
        name: name.to_string(),
        stl_bytes,
        metrics,
        frames,
        notes: "Opened suppressor-sim .gcsim".into(),
    })
}

fn parse_db(v: Option<&serde_json::Value>) -> Option<f32> {
    let v = v?;
    if let Some(n) = v.as_f64() {
        return Some(n as f32);
    }
    let s = v.as_str()?;
    s.split_whitespace()
        .next()
        .and_then(|t| t.trim_end_matches("dB").parse().ok())
}

fn read_zip(zip: &mut zip::ZipArchive<Cursor<Vec<u8>>>, name: &str) -> Result<String, String> {
    let mut file = zip
        .by_name(name)
        .map_err(|_| format!(".gcsim is missing {name}"))?;
    let mut txt = String::new();
    file.read_to_string(&mut txt)
        .map_err(|e| format!("{name}: {e}"))?;
    Ok(txt)
}

fn find_stl(zip: &mut zip::ZipArchive<Cursor<Vec<u8>>>) -> Option<Vec<u8>> {
    let names: Vec<String> = (0..zip.len())
        .filter_map(|i| zip.by_index(i).ok().map(|f| f.name().to_string()))
        .collect();
    let stl_name = names.iter().find(|n| n.to_ascii_lowercase().ends_with(".stl"))?;
    let mut file = zip.by_name(stl_name).ok()?;
    let mut bytes = Vec::new();
    file.read_to_end(&mut bytes).ok()?;
    Some(bytes)
}

fn read_plane_frames(
    zip: &mut zip::ZipArchive<Cursor<Vec<u8>>>,
) -> Result<Vec<CutawayFrame>, String> {
    let txt = read_zip(zip, "results/flow-can.json").or_else(|_| read_zip(zip, "flow-can.json"))?;
    let root: serde_json::Value = serde_json::from_str(&txt).map_err(|e| e.to_string())?;
    let plane = root.get("plane").ok_or("flow-can.json has no plane")?;
    let nx = plane.get("nx").and_then(|v| v.as_u64()).unwrap_or(0) as usize;
    let nz = plane.get("nz").and_then(|v| v.as_u64()).unwrap_or(0) as usize;
    let h_mm = plane.get("h").and_then(|v| v.as_f64()).unwrap_or(1.0) as f32;
    let z0_mm = plane.get("z0").and_then(|v| v.as_f64()).unwrap_or(0.0) as f32;
    let times = plane
        .get("times")
        .and_then(|v| v.as_array())
        .cloned()
        .unwrap_or_default();
    if nx < 2 || nz < 2 || times.is_empty() {
        return Err("plane grid is empty".into());
    }
    let fields = plane.get("fields").ok_or("plane has no fields")?;
    let temp = decode_field(fields.get("temperature"), times.len(), nx, nz)?;
    let speed = decode_field(fields.get("speed"), times.len(), nx, nz).unwrap_or_else(|_| {
        vec![0u8; times.len() * nx * nz]
    });
    let pressure = decode_field(fields.get("pressure"), times.len(), nx, nz).ok();
    let mach = decode_field(fields.get("mach"), times.len(), nx, nz).ok();
    let mut frames = Vec::new();
    // Axisymmetric display uses nr = half the plane height.
    let nr = (nx / 2).max(2);
    for (ti, tval) in times.iter().enumerate() {
        let t_ms = tval.as_f64().unwrap_or(0.0);
        let mut frame = CutawayFrame {
            nz,
            nr,
            z0: z0_mm * 0.001,
            dz: h_mm * 0.001,
            dr: h_mm * 0.001,
            solid: vec![false; nz * nr],
            rho: vec![1.2; nz * nr],
            p: vec![101_325.0; nz * nr],
            u: vec![0.0; nz * nr],
            v: vec![0.0; nz * nr],
            speed: vec![0.0; nz * nr],
            mach: vec![0.0; nz * nr],
            temp: vec![288.15; nz * nr],
            t: t_ms * 0.001,
            bullet_nose_m: None,
            bullet_len_m: 0.0,
            bullet_radius_m: 0.0,
        };
        for iz in 0..nz {
            for ir in 0..nr {
                // Plane x runs across the bore; take the +x half.
                let ix = (nx / 2 + ir).min(nx - 1);
                let src = ti * nx * nz + ix * nz + iz;
                let dst = iz * nr + ir;
                let tc = *temp.get(src).unwrap_or(&0);
                let sc = *speed.get(src).unwrap_or(&0);
                frame.solid[dst] = tc == 0;
                if tc > 0 {
                    frame.temp[dst] = decode_linear(fields.get("temperature"), tc);
                    frame.speed[dst] = decode_linear(fields.get("speed"), sc);
                    frame.u[dst] = frame.speed[dst];
                    frame.mach[dst] = if let Some(m) = mach.as_ref() {
                        decode_linear(fields.get("mach"), *m.get(src).unwrap_or(&0))
                    } else {
                        frame.speed[dst] / 340.0
                    };
                    if let Some(p) = pressure.as_ref() {
                        let pc = *p.get(src).unwrap_or(&0);
                        frame.p[dst] = 101_325.0 + 1000.0 * decode_log(fields.get("pressure"), pc);
                    }
                }
            }
        }
        frames.push(frame);
    }
    Ok(frames)
}

fn decode_field(
    field: Option<&serde_json::Value>,
    nt: usize,
    nx: usize,
    nz: usize,
) -> Result<Vec<u8>, String> {
    let field = field.ok_or("missing field")?;
    let packed = field
        .get("d")
        .and_then(|v| v.as_str())
        .ok_or("field has no packed data")?;
    let raw = unpack(packed)?;
    if raw.len() < nt * nx * nz {
        return Err("packed field is short".into());
    }
    Ok(raw)
}

fn unpack(packed: &str) -> Result<Vec<u8>, String> {
    let bytes = base64::engine::general_purpose::STANDARD
        .decode(packed.trim())
        .map_err(|e| format!("base64: {e}"))?;
    if bytes.len() >= 2 && bytes[0] == 0x1f && bytes[1] == 0x8b {
        let mut decoder = flate2::read::GzDecoder::new(bytes.as_slice());
        let mut out = Vec::new();
        decoder
            .read_to_end(&mut out)
            .map_err(|e| format!("gzip: {e}"))?;
        Ok(out)
    } else {
        Ok(bytes)
    }
}

fn decode_linear(field: Option<&serde_json::Value>, code: u8) -> f32 {
    if code == 0 {
        return 0.0;
    }
    let (lo, hi) = field_range(field);
    let x = (code as f32 - 1.0) / 254.0;
    lo + (hi - lo) * x
}

fn decode_log(field: Option<&serde_json::Value>, code: u8) -> f32 {
    if code == 0 {
        return 0.0;
    }
    let (lo, hi) = field_range(field);
    let x = (code as f32 - 1.0) / 254.0;
    (hi + 1.0).powf(x) - 1.0 + lo * 0.0
}

fn field_range(field: Option<&serde_json::Value>) -> (f32, f32) {
    let lo = field
        .and_then(|f| f.get("lo"))
        .and_then(|v| v.as_f64())
        .unwrap_or(0.0) as f32;
    let hi = field
        .and_then(|f| f.get("hi"))
        .and_then(|v| v.as_f64())
        .unwrap_or(1.0) as f32;
    (lo, hi)
}

/// Colour a decoded temperature sample for tests and legends.
pub fn preview_temperature_rgb(temp_k: f32) -> [u8; 3] {
    temperature_rgb(temp_k)
}

pub fn preview_speed_rgb(speed: f32) -> [u8; 3] {
    speed_rgb(speed, 900.0)
}

/// Build a tiny `.gcsim` zip for tests.
pub fn write_minimal_gcsim(path: &Path, stl: &[u8]) -> Result<(), String> {
    let file = std::fs::File::create(path).map_err(|e| e.to_string())?;
    let mut zip = zip::ZipWriter::new(file);
    let opts = zip::write::FileOptions::default()
        .compression_method(zip::CompressionMethod::Stored);
    zip.start_file("mimetype", opts)
        .map_err(|e| e.to_string())?;
    use std::io::Write;
    zip.write_all(b"application/x-ssim")
        .map_err(|e| e.to_string())?;
    let manifest = serde_json::json!({
        "results": {
            "can": {
                "front_dB": "18.4 dB",
                "spl_1m_dB": 140.2,
                "spl_1m_dBA": 136.1,
                "spl_ear_dB": 148.0,
                "spl_ear_dBA": 144.5
            },
            "bare": {
                "spl_1m_dB": 158.6,
                "spl_1m_dBA": 154.0,
                "spl_ear_dB": 166.2,
                "spl_ear_dBA": 162.8
            }
        }
    });
    zip.start_file("manifest.json", opts)
        .map_err(|e| e.to_string())?;
    zip.write_all(manifest.to_string().as_bytes())
        .map_err(|e| e.to_string())?;
    zip.start_file("can.stl", opts).map_err(|e| e.to_string())?;
    zip.write_all(stl).map_err(|e| e.to_string())?;
    zip.finish().map_err(|e| e.to_string())?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gcsim_import_reads_manifest_metrics_and_stl() {
        let dir = std::env::temp_dir().join("cansim-gcsim-test");
        let _ = std::fs::create_dir_all(&dir);
        let path = dir.join("sample.gcsim");
        let stl = b"solid test\nendsolid test\n";
        write_minimal_gcsim(&path, stl).expect("write gcsim");
        let run = load_gcsim_path(&path).expect("load gcsim");
        assert_eq!(run.stl_bytes, stl);
        assert!((run.metrics.quieter_db.unwrap() - 18.4).abs() < 0.05);
        assert!((run.metrics.can_ear_dba.unwrap() - 144.5).abs() < 0.05);
        assert!((run.metrics.bare_1m_dba.unwrap() - 154.0).abs() < 0.05);
    }
}
