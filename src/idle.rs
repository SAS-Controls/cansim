//! Idle-frame policy for the desktop viewport.
//!
//! Preview images and CAD wall masks are expensive. They must be rebuilt only
//! when the cache key changes, and the UI must not request another frame while
//! the app is sitting idle.

/// Identity of one loaded suppressor preview.
///
/// Window size is intentionally absent: resizing only rescales the cached
/// texture. STL voxelization and the CAD wall mask stay put until the path,
/// orientation, slice, slice angle, bore, or solver mode changes.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PreviewCacheKey {
    pub path: String,
    pub flip: bool,
    pub axis: Option<usize>,
    pub slice: String,
    pub bore_um: i32,
    pub axisymmetric: bool,
    pub insert_um: i32,
}

impl PreviewCacheKey {
    pub fn new(
        path: impl Into<String>,
        flip: bool,
        axis: Option<usize>,
        slice: impl Into<String>,
        bore_m: f32,
        axisymmetric: bool,
        insert_m: f32,
    ) -> Self {
        Self {
            path: path.into(),
            flip,
            axis,
            slice: slice.into(),
            bore_um: (bore_m * 1.0e6).round() as i32,
            axisymmetric,
            insert_um: (insert_m * 1.0e6).round() as i32,
        }
    }

    /// True when this slot has never been built or the inputs changed.
    pub fn needs_rebuild(cached: Option<&Self>, current: &Self) -> bool {
        cached != Some(current)
    }
}

/// True when a finished preview job still matches the live Thread / slice inputs.
///
/// A background reseat can finish after the slider, typed millimetres, or Auto
/// mode has already moved on. That image must be discarded instead of being
/// cached under the newer insertion depth.
pub fn preview_job_is_current(
    job_key: Option<&PreviewCacheKey>,
    current_key: Option<&PreviewCacheKey>,
) -> bool {
    job_key == current_key
}

/// True when the cutaway on screen was seated at the live barrel depth.
pub fn rendered_insert_matches(rendered_m: Option<f32>, live_m: f32) -> bool {
    match rendered_m {
        Some(rendered) if rendered.is_finite() && live_m.is_finite() => {
            (rendered - live_m).abs() <= 0.5e-6
        }
        _ => false,
    }
}

/// Parse a typed Thread depth. Accepts `20`, `20.0`, and `20.0 mm`.
pub fn parse_thread_mm(text: &str) -> Option<f32> {
    let trimmed = text.trim();
    let numeric = trimmed
        .strip_suffix("mm")
        .or_else(|| trimmed.strip_suffix("MM"))
        .or_else(|| trimmed.strip_suffix("Mm"))
        .or_else(|| trimmed.strip_suffix("mM"))
        .unwrap_or(trimmed)
        .trim();
    let value: f32 = numeric.parse().ok()?;
    if !value.is_finite() {
        return None;
    }
    Some(value.clamp(0.0, 35.0))
}

/// Convert a Thread readout in millimetres to the seated insertion in metres.
pub fn thread_mm_to_insert_m(thread_mm: f32) -> f32 {
    if !thread_mm.is_finite() {
        return 0.0;
    }
    (thread_mm / 1000.0).clamp(0.0, 0.035)
}

/// Work that still needs the UI to wake up.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RepaintActivity {
    pub simulation_running: bool,
    pub playback_running: bool,
    pub mp4_export_running: bool,
    pub background_preview_running: bool,
}

/// Repaint only while a simulation, playback, MP4 export, or preview job is active.
pub fn should_request_repaint(activity: RepaintActivity) -> bool {
    activity.simulation_running
        || activity.playback_running
        || activity.mp4_export_running
        || activity.background_preview_running
}

/// True when the rendered viewport texture must be rebuilt.
pub fn view_cache_needs_rebuild(
    cached_stamp: &str,
    current_stamp: &str,
    texture_missing: bool,
) -> bool {
    texture_missing || cached_stamp != current_stamp
}

/// Stable stamp for the playback viewport. Identical idle frames keep the same stamp.
pub fn view_cache_stamp(
    frame_idx: usize,
    colormap: &str,
    time_s: f64,
    compare: bool,
    wall_ready: bool,
    slice_angle_deg: f32,
) -> String {
    format!("{frame_idx}|{colormap}|{time_s:.6}|{compare}|{wall_ready}|{slice_angle_deg:.0}")
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_key() -> PreviewCacheKey {
        PreviewCacheKey::new("V22.stl", false, None, "Open clips", 0.0028, true, 0.0)
    }

    #[test]
    fn identical_idle_frames_do_not_rebuild_or_repaint() {
        let key = sample_key();
        assert!(
            !PreviewCacheKey::needs_rebuild(Some(&key), &key),
            "identical preview keys must stay cached"
        );
        let stamp = view_cache_stamp(4, "OpenFOAM Pro", 0.00042, true, true, 0.0);
        assert!(
            !view_cache_needs_rebuild(&stamp, &stamp, false),
            "identical viewport stamps must stay cached"
        );
        let rotated = view_cache_stamp(4, "OpenFOAM Pro", 0.00042, true, true, 45.0);
        assert!(
            view_cache_needs_rebuild(&stamp, &rotated, false),
            "slice angle changes must redraw the playback viewport"
        );
        assert!(
            !should_request_repaint(RepaintActivity::default()),
            "idle app must not request another frame"
        );
    }

    #[test]
    fn cache_rebuilds_only_when_preview_inputs_change() {
        let key = sample_key();
        let mut slice = key.clone();
        slice.slice = "Slice 0°".into();
        assert!(PreviewCacheKey::needs_rebuild(Some(&key), &slice));

        let mut other = key.clone();
        other.path = "V21.stl".into();
        assert!(PreviewCacheKey::needs_rebuild(Some(&key), &other));
        assert!(PreviewCacheKey::needs_rebuild(None, &key));

        let stamp = view_cache_stamp(4, "OpenFOAM Pro", 0.00042, true, true, 0.0);
        let next = view_cache_stamp(5, "OpenFOAM Pro", 0.00050, true, true, 0.0);
        assert!(view_cache_needs_rebuild(&stamp, &next, false));
        assert!(view_cache_needs_rebuild(&stamp, &stamp, true));
    }

    #[test]
    fn repaint_only_while_simulation_playback_export_or_preview_job() {
        assert!(should_request_repaint(RepaintActivity {
            simulation_running: true,
            ..RepaintActivity::default()
        }));
        assert!(should_request_repaint(RepaintActivity {
            playback_running: true,
            ..RepaintActivity::default()
        }));
        assert!(should_request_repaint(RepaintActivity {
            mp4_export_running: true,
            ..RepaintActivity::default()
        }));
        assert!(should_request_repaint(RepaintActivity {
            background_preview_running: true,
            ..RepaintActivity::default()
        }));
        assert!(!should_request_repaint(RepaintActivity::default()));
    }

    #[test]
    fn stale_thread_preview_job_is_not_current() {
        let built_at_27 = PreviewCacheKey::new(
            "V21.stl",
            false,
            None,
            "Open clips",
            0.0028,
            false,
            0.027,
        );
        let live_20 = PreviewCacheKey::new(
            "V21.stl",
            false,
            None,
            "Open clips",
            0.0028,
            false,
            0.020,
        );
        assert!(
            !preview_job_is_current(Some(&built_at_27), Some(&live_20)),
            "a 27 mm reseat must not be cached as the live 20 mm preview"
        );
        assert!(preview_job_is_current(Some(&live_20), Some(&live_20)));
        assert!(PreviewCacheKey::needs_rebuild(Some(&built_at_27), &live_20));
    }

    #[test]
    fn rendered_insert_must_match_live_thread_depth() {
        assert!(rendered_insert_matches(Some(0.020), 0.020));
        assert!(!rendered_insert_matches(Some(0.027), 0.020));
        assert!(!rendered_insert_matches(Some(0.0), 0.020));
        assert!(!rendered_insert_matches(None, 0.020));
    }

    #[test]
    fn typed_thread_text_parses_millimetres() {
        assert_eq!(parse_thread_mm("20"), Some(20.0));
        assert_eq!(parse_thread_mm("20.0"), Some(20.0));
        assert_eq!(parse_thread_mm("22.0 mm"), Some(22.0));
        assert_eq!(parse_thread_mm(" 15.5mm "), Some(15.5));
        assert_eq!(parse_thread_mm("26.5"), Some(26.5));
        assert_eq!(parse_thread_mm(""), None);
        assert_eq!(thread_mm_to_insert_m(20.0), 0.020);
        assert_eq!(thread_mm_to_insert_m(0.0), 0.0);
    }
}
