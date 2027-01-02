//! Bare-muzzle baseline: same load, barrel, and solver settings, no can.
//!
//! Results are cached per ammunition, barrel length, quality, mode, and
//! bullet toggle so a second can on the same setup does not solve the
//! bare muzzle again.

use crate::ammo::AmmoPreset;
use crate::farfield::FarFieldReport;
use crate::mesh::LoadedCan;
use crate::metrics::Metrics;
use crate::sim::{run_simulation_can, Quality, SimConfig, SimMode};
use crate::stl::BBox;
use std::collections::HashMap;
use std::fs;
use std::path::PathBuf;
use std::sync::atomic::AtomicBool;
use std::sync::{Arc, Mutex, OnceLock};

/// Compact bare-muzzle numbers used for "X dB quieter than bare".
#[derive(Clone, Debug, Default)]
pub struct BareBaseline {
    pub metrics: Metrics,
    pub farfield: FarFieldReport,
    pub wall_s: f64,
    pub notes: String,
    pub from_cache: bool,
}

/// Quieter-than-bare deltas. Positive means the can is quieter.
#[derive(Clone, Debug, Default)]
pub struct BareDelta {
    pub near_spl_db: f64,
    pub near_a_db: f64,
    pub m1_spl_db: f64,
    pub m1_a_db: f64,
    pub ear_spl_db: f64,
    pub ear_a_db: f64,
    /// Quieter-than-bare peak dB(A) for each extra receiver, same order as the run.
    pub receivers_a_db: Vec<(String, f64)>,
}

impl BareDelta {
    pub fn from_pair(can_m: &Metrics, can_f: &FarFieldReport, bare: &BareBaseline) -> Self {
        Self {
            near_spl_db: bare.metrics.peak_spl_db - can_m.peak_spl_db,
            near_a_db: bare.metrics.peak_a_db - can_m.peak_a_db,
            m1_spl_db: bare.farfield.mic_1m.peak_spl_db - can_f.mic_1m.peak_spl_db,
            m1_a_db: bare.farfield.mic_1m.peak_a_db - can_f.mic_1m.peak_a_db,
            ear_spl_db: bare.farfield.mic_ear.peak_spl_db - can_f.mic_ear.peak_spl_db,
            ear_a_db: bare.farfield.mic_ear.peak_a_db - can_f.mic_ear.peak_a_db,
            receivers_a_db: can_f
                .receivers
                .iter()
                .zip(bare.farfield.receivers.iter())
                .map(|(can, bare_rx)| {
                    (
                        can.spec.name.clone(),
                        bare_rx.mic.peak_a_db - can.mic.peak_a_db,
                    )
                })
                .collect(),
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq, Hash)]
struct CacheKey {
    ammo: u8,
    barrel_c: i32,
    quality: u8,
    mode: u8,
    bullet: bool,
    afterburn: bool,
    afterburn_mode: u8,
    custom: Option<(i32, i32, i32, i32)>,
    receivers: Vec<(i32, i32, i32)>,
}

impl CacheKey {
    fn from_cfg(cfg: &SimConfig) -> Self {
        let custom = cfg.custom.as_ref().map(|c| {
            (
                (c.peak_pressure_pa * 10.0).round() as i32,
                (c.gas_temp_k * 10.0).round() as i32,
                (c.tau_s * 1.0e6).round() as i32,
                (c.bore_diameter_m * 1.0e6).round() as i32,
            )
        });
        Self {
            ammo: ammo_id(cfg.ammo),
            barrel_c: (cfg.barrel_in * 100.0).round() as i32,
            quality: quality_id(cfg.quality),
            mode: mode_id(cfg.mode),
            bullet: cfg.simulate_bullet,
            afterburn: cfg.afterburn,
            afterburn_mode: cfg.afterburn_mode.to_u8(),
            custom: if cfg.ammo == AmmoPreset::Custom {
                custom
            } else {
                None
            },
            receivers: cfg
                .receivers
                .iter()
                .map(|r| {
                    (
                        (r.distance_m * 1000.0).round() as i32,
                        (r.angle_deg * 10.0).round() as i32,
                        (r.height_m * 1000.0).round() as i32,
                    )
                })
                .collect(),
        }
    }

    fn file_stem(&self) -> String {
        format!(
            "bare_a{}_b{}_q{}_m{}_u{}_ab{}{}_{:?}",
            self.ammo,
            self.barrel_c,
            self.quality,
            self.mode,
            self.bullet as u8,
            self.afterburn as u8,
            self.afterburn_mode,
            self.custom
        ) + &if self.receivers.is_empty() {
            String::new()
        } else {
            format!("_rx{:?}", self.receivers)
        }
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

fn quality_id(q: Quality) -> u8 {
    match q {
        Quality::Fast => 0,
        Quality::Standard => 1,
        Quality::High => 2,
        Quality::Ultra => 3,
        Quality::Max => 4,
    }
}

fn mode_id(m: SimMode) -> u8 {
    match m {
        SimMode::Axisymmetric => 0,
        SimMode::Full3D => 1,
    }
}

fn mem_cache() -> &'static Mutex<HashMap<CacheKey, BareBaseline>> {
    static CACHE: OnceLock<Mutex<HashMap<CacheKey, BareBaseline>>> = OnceLock::new();
    CACHE.get_or_init(|| Mutex::new(HashMap::new()))
}

fn cache_dir() -> PathBuf {
    std::env::temp_dir().join("cansim-bare-baseline-v025")
}

/// Dummy can that is only a short barrel crown. The seated stub is the bare muzzle.
pub fn bare_muzzle_can(bore_diameter_m: f64) -> LoadedCan {
    let od = (bore_diameter_m + 0.006).max(0.012) as f32;
    let length = 0.002f32;
    LoadedCan {
        name: "bare muzzle".into(),
        tris: Vec::new(),
        bbox: BBox {
            min: [-0.5 * od, -0.5 * od, 0.0],
            max: [0.5 * od, 0.5 * od, length],
        },
        length,
        od,
        axis_index: 2,
        breech_at_input_max: false,
        flipped_by_user: false,
            bore_offset_x_m: 0.0,
            bore_offset_y_m: 0.0,
        thread_cache: std::sync::OnceLock::new(),
    }
}

/// Look up a cached baseline without solving.
pub fn cached_baseline(cfg: &SimConfig) -> Option<BareBaseline> {
    let key = CacheKey::from_cfg(cfg);
    if let Ok(guard) = mem_cache().lock() {
        if let Some(hit) = guard.get(&key) {
            let mut out = hit.clone();
            out.from_cache = true;
            return Some(out);
        }
    }
    if let Some(disk) = read_disk(&key) {
        if let Ok(mut guard) = mem_cache().lock() {
            guard.insert(key, disk.clone());
        }
        let mut out = disk;
        out.from_cache = true;
        return Some(out);
    }
    None
}

/// Error returned when a bare-muzzle baseline is stopped before completion.
pub(crate) const BARE_STOPPED: &str = "bare-muzzle baseline stopped";

/// Run or reuse the bare-muzzle baseline for `cfg`.
pub fn bare_baseline(
    cfg: &SimConfig,
    stop: Arc<AtomicBool>,
    mut on_progress: impl FnMut(crate::sim::Progress),
) -> Result<BareBaseline, String> {
    if let Some(hit) = cached_baseline(cfg) {
        return Ok(hit);
    }
    let mut bare_cfg = cfg.clone();
    bare_cfg.barrel_insert_m = 0.0;
    bare_cfg.barrel_insert_b_m = 0.0;
    bare_cfg.include_bare_baseline = false;
    let can = bare_muzzle_can(bare_cfg.drive().bore_diameter_m);
    let result = run_simulation_can(
        &can,
        &bare_cfg,
        stop.clone(),
        std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false)),
        &mut on_progress,
        0.0,
    );
    if stop.load(std::sync::atomic::Ordering::Relaxed) {
        return Err(BARE_STOPPED.into());
    }
    let result = result?;
    let stored = BareBaseline {
        metrics: result.metrics,
        farfield: result.farfield,
        wall_s: result.wall_s,
        notes: result.notes,
        from_cache: false,
    };
    let key = CacheKey::from_cfg(cfg);
    if let Ok(mut guard) = mem_cache().lock() {
        guard.insert(key.clone(), stored.clone());
    }
    let _ = write_disk(&key, &stored);
    Ok(stored)
}

/// Drop the in-memory cache. Disk files stay until the temp folder is cleared.
pub fn clear_memory_cache() {
    if let Ok(mut guard) = mem_cache().lock() {
        guard.clear();
    }
}

/// Test helper: insert a fake baseline so a later lookup is a cache hit.
pub fn store_cached_for_test(cfg: &SimConfig, baseline: BareBaseline) {
    let key = CacheKey::from_cfg(cfg);
    if let Ok(mut guard) = mem_cache().lock() {
        guard.insert(key, baseline);
    }
}

fn write_disk(key: &CacheKey, b: &BareBaseline) -> std::io::Result<()> {
    let dir = cache_dir();
    fs::create_dir_all(&dir)?;
    let path = dir.join(format!("{}.txt", key.file_stem()));
    let mut s = String::new();
    s.push_str(&format!("wall_s {:.8}\n", b.wall_s));
    s.push_str(&format!("notes {}\n", b.notes.replace('\n', " ")));
    write_metrics(&mut s, &b.metrics);
    write_far(&mut s, &b.farfield);
    fs::write(path, s)
}

fn read_disk(key: &CacheKey) -> Option<BareBaseline> {
    let path = cache_dir().join(format!("{}.txt", key.file_stem()));
    let text = fs::read_to_string(path).ok()?;
    parse_disk(&text)
}

fn write_metrics(s: &mut String, m: &Metrics) {
    s.push_str(&format!(
        "metrics {:.8} {:.8} {:.8} {:.8} {:.8} {:.8} {:.8} {:.8} {:.8}\n",
        m.peak_overpressure_pa,
        m.peak_spl_db,
        m.peak_swing_pa,
        m.peak_swing_db,
        m.a_sel_db,
        m.peak_a_db,
        m.exit_jet_peak_mps,
        m.breech_impulse_pa_s,
        m.peak_breech_pa
    ));
}

fn write_far(s: &mut String, f: &FarFieldReport) {
    s.push_str(&format!(
        "far {:.8} {:.8} {:.8} {:.8} {:.8} {:.8} {:.8} {:.8} {} {}\n",
        f.mic_1m.peak_overpressure_pa,
        f.mic_1m.peak_spl_db,
        f.mic_1m.peak_a_db,
        f.mic_1m.a_sel_db,
        f.mic_ear.peak_overpressure_pa,
        f.mic_ear.peak_spl_db,
        f.mic_ear.peak_a_db,
        f.mic_ear.a_sel_db,
        f.too_short as u8,
        f.warning.replace('\n', " ")
    ));
}

fn parse_disk(text: &str) -> Option<BareBaseline> {
    let mut wall_s = 0.0;
    let mut notes = String::new();
    let mut metrics = Metrics::default();
    let mut far = FarFieldReport::default();
    for line in text.lines() {
        if let Some(rest) = line.strip_prefix("wall_s ") {
            wall_s = rest.parse().ok()?;
        } else if let Some(rest) = line.strip_prefix("notes ") {
            notes = rest.to_string();
        } else if let Some(rest) = line.strip_prefix("metrics ") {
            let v: Vec<f64> = rest.split_whitespace().filter_map(|x| x.parse().ok()).collect();
            if v.len() != 9 {
                return None;
            }
            metrics = Metrics {
                peak_overpressure_pa: v[0],
                peak_spl_db: v[1],
                peak_swing_pa: v[2],
                peak_swing_db: v[3],
                a_sel_db: v[4],
                peak_a_db: v[5],
                exit_jet_peak_mps: v[6],
                breech_impulse_pa_s: v[7],
                peak_breech_pa: v[8],
            };
        } else if let Some(rest) = line.strip_prefix("far ") {
            let mut parts = rest.splitn(10, ' ');
            let mut nums = [0.0; 8];
            for n in &mut nums {
                *n = parts.next()?.parse().ok()?;
            }
            let too = parts.next()? == "1";
            let warning = parts.next().unwrap_or("").to_string();
            far.mic_1m.peak_overpressure_pa = nums[0];
            far.mic_1m.peak_spl_db = nums[1];
            far.mic_1m.peak_a_db = nums[2];
            far.mic_1m.a_sel_db = nums[3];
            far.mic_ear.peak_overpressure_pa = nums[4];
            far.mic_ear.peak_spl_db = nums[5];
            far.mic_ear.peak_a_db = nums[6];
            far.mic_ear.a_sel_db = nums[7];
            far.too_short = too;
            far.warning = warning;
        }
    }
    Some(BareBaseline {
        metrics,
        farfield: far,
        wall_s,
        notes,
        from_cache: true,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::{Quality, SimConfig, SimMode};

    #[test]
    fn bare_baseline_cache_hits_same_load_barrel_quality_mode() {
        clear_memory_cache();
        let mut cfg = SimConfig::default();
        cfg.mode = SimMode::Axisymmetric;
        cfg.quality = Quality::Fast;
        cfg.ammo = AmmoPreset::Mm9Sub147;
        cfg.barrel_in = 16.0;
        cfg.simulate_bullet = true;
        let fake = BareBaseline {
            metrics: Metrics {
                peak_spl_db: 171.0,
                peak_a_db: 160.0,
                ..Metrics::default()
            },
            farfield: FarFieldReport {
                ..FarFieldReport::default()
            },
            wall_s: 1.0,
            notes: "cached fixture".into(),
            from_cache: false,
        };
        store_cached_for_test(&cfg, fake);
        let hit = cached_baseline(&cfg).expect("cache hit");
        assert!(hit.from_cache);
        assert!((hit.metrics.peak_spl_db - 171.0).abs() < 1e-9);

        let mut other = cfg.clone();
        other.quality = Quality::Standard;
        assert!(cached_baseline(&other).is_none());

        let mut other_mode = cfg.clone();
        other_mode.mode = SimMode::Full3D;
        assert!(cached_baseline(&other_mode).is_none());
        clear_memory_cache();
    }
}
