//! Viewport fit, zoom, and dashboard sizing for the desktop viewer.
//!
//! Compare mode has to keep both cans on screen at Fit, including stacked
//! laptop windows. Zoom is a multiplier on that fit scale.

/// Default left settings column width, in points.
pub const SIDEBAR_DEFAULT: f32 = 404.0;
/// Narrowest settings column that still fits Thread and Quality controls.
pub const SIDEBAR_MIN: f32 = 280.0;
/// Widest settings column, leaving room for the cutaway.
pub const SIDEBAR_MAX: f32 = 680.0;

pub fn clamp_sidebar_width(width: f32) -> f32 {
    if !width.is_finite() {
        return SIDEBAR_DEFAULT;
    }
    width.clamp(SIDEBAR_MIN, SIDEBAR_MAX)
}

/// Smallest zoom relative to Fit.
pub const VIEW_ZOOM_MIN: f32 = 0.25;
/// Largest zoom relative to Fit.
pub const VIEW_ZOOM_MAX: f32 = 4.0;
/// Multiplier applied by the `-` and `+` buttons.
pub const VIEW_ZOOM_STEP: f32 = 1.25;

/// Compare pane arrangement.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PairLayout {
    Stacked,
    SideBySide,
}

/// Scale that fits one or two cutaways into a pane.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PairFit {
    pub scale: f32,
    pub slot_w: f32,
    pub slot_h: f32,
}

pub fn clamp_view_zoom(zoom: f32) -> f32 {
    if !zoom.is_finite() {
        return 1.0;
    }
    zoom.clamp(VIEW_ZOOM_MIN, VIEW_ZOOM_MAX)
}

/// Percent readout relative to Fit. Fit itself is 100%.
pub fn zoom_percent(zoom: f32) -> i32 {
    (clamp_view_zoom(zoom) * 100.0).round() as i32
}

pub fn step_view_zoom(zoom: f32, zoom_in: bool) -> f32 {
    let zoom = clamp_view_zoom(zoom);
    if zoom_in {
        clamp_view_zoom(zoom * VIEW_ZOOM_STEP)
    } else {
        clamp_view_zoom(zoom / VIEW_ZOOM_STEP)
    }
}

/// Apply an egui `zoom_delta` (1.0 means no change).
pub fn apply_zoom_factor(zoom: f32, factor: f32) -> f32 {
    if !factor.is_finite() || factor <= 0.0 {
        return clamp_view_zoom(zoom);
    }
    clamp_view_zoom(zoom * factor)
}

/// Fit both compare images into the pane.
///
/// Stacked mode splits the leftover height evenly so Can A and Can B are both
/// fully visible. Side-by-side mode fits each image into half the width and the
/// full leftover height. Aspect ratio is preserved by taking the tighter scale.
pub fn pair_fit(
    avail_w: f32,
    avail_h: f32,
    img_w: f32,
    img_h: f32,
    layout: PairLayout,
    chrome_h: f32,
) -> PairFit {
    let avail_w = avail_w.max(1.0);
    let avail_h = avail_h.max(1.0);
    let img_w = img_w.max(1.0);
    let img_h = img_h.max(1.0);
    let chrome_h = chrome_h.max(0.0);
    match layout {
        PairLayout::Stacked => {
            let slot_h = ((avail_h - chrome_h) * 0.5).max(24.0);
            let scale = (avail_w / img_w).min(slot_h / img_h).clamp(0.05, 8.0);
            PairFit {
                scale,
                slot_w: avail_w,
                slot_h,
            }
        }
        PairLayout::SideBySide => {
            let slot_w = ((avail_w - 8.0) * 0.5).max(24.0);
            let slot_h = (avail_h - chrome_h).max(24.0);
            let scale = (slot_w / img_w).min(slot_h / img_h).clamp(0.05, 8.0);
            PairFit {
                scale,
                slot_w,
                slot_h,
            }
        }
    }
}

/// Height of one fitted image after zoom.
pub fn drawn_height(img_h: f32, fit_scale: f32, zoom: f32) -> f32 {
    img_h.max(1.0) * fit_scale.max(0.0) * clamp_view_zoom(zoom)
}

/// True when both stacked images, plus chrome, fit in the pane at Fit.
pub fn stacked_pair_fits(avail_h: f32, img_h: f32, fit_scale: f32, chrome_h: f32) -> bool {
    let drawn = drawn_height(img_h, fit_scale, 1.0);
    drawn * 2.0 + chrome_h.max(0.0) <= avail_h + 1.0
}

/// Bottom acoustics strip. Prefer a height that shows compare waveforms, but
/// never take so much of a short window that the cutaways disappear. The panel
/// itself scrolls when its contents are taller than this budget.
pub fn dash_panel_height(window_h: f32, compare: bool, has_result: bool) -> f32 {
    let window_h = window_h.max(1.0);
    if !has_result {
        return 34.0;
    }
    let want: f32 = if compare { 276.0 } else { 164.0 };
    let min_h: f32 = if compare { 132.0 } else { 96.0 };
    // 1920×1080, 1366×768, and 1280×800 still have room for the full strip.
    // Shorter windows shrink it and rely on the panel scroll area.
    if window_h >= 680.0 {
        return want;
    }
    let max_share = (window_h * 0.34).max(min_h);
    want.min(max_share).max(min_h.min(want))
}

/// Visualization height left after the header, playback chrome, and dashboard.
pub fn viz_pane_height(window_h: f32, header_h: f32, chrome_h: f32, dash_h: f32) -> f32 {
    (window_h - header_h - chrome_h - dash_h).max(80.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn laptop_cases() -> [(f32, f32); 3] {
        // Client heights below the taskbar and title bar on common laptop panels.
        [(1920.0, 1000.0), (1366.0, 700.0), (1280.0, 720.0)]
    }

    #[test]
    fn stacked_compare_fits_both_cans_on_laptop_windows() {
        // A finished compare cutaway is wide. Width-only scaling used to make
        // each panel taller than half the pane, so Can B fell off the bottom.
        let img_w = 1280.0;
        let img_h = 360.0;
        let chrome = 96.0;
        for (win_w, win_h) in laptop_cases() {
            let dash = dash_panel_height(win_h, true, true);
            let pane_w = (win_w - 404.0 - 24.0).max(320.0);
            let pane_h = viz_pane_height(win_h, 52.0, 118.0, dash);
            let fit = pair_fit(pane_w, pane_h, img_w, img_h, PairLayout::Stacked, chrome);
            assert!(
                stacked_pair_fits(pane_h, img_h, fit.scale, chrome),
                "{win_w}x{win_h}: stacked pair scale {} does not fit pane {pane_w}x{pane_h}",
                fit.scale
            );
            let drawn_w = img_w * fit.scale;
            assert!(
                drawn_w <= pane_w + 1.0,
                "{win_w}x{win_h}: stacked width {drawn_w} exceeds pane {pane_w}"
            );
        }
    }

    #[test]
    fn side_by_side_compare_stays_inside_the_pane() {
        let img_w = 1280.0;
        let img_h = 360.0;
        let chrome = 64.0;
        for (win_w, win_h) in laptop_cases() {
            let dash = dash_panel_height(win_h, true, true);
            let pane_w = (win_w - 404.0 - 24.0).max(320.0);
            let pane_h = viz_pane_height(win_h, 52.0, 118.0, dash);
            let fit = pair_fit(pane_w, pane_h, img_w, img_h, PairLayout::SideBySide, chrome);
            let drawn_w = img_w * fit.scale;
            let drawn_h = img_h * fit.scale;
            assert!(
                drawn_w <= fit.slot_w + 1.0,
                "{win_w}x{win_h}: side-by-side width {drawn_w} exceeds slot {}",
                fit.slot_w
            );
            assert!(
                drawn_h + chrome <= pane_h + 1.0,
                "{win_w}x{win_h}: side-by-side height {drawn_h} exceeds pane {pane_h}"
            );
            assert!(
                fit.slot_w * 2.0 <= pane_w + 1.0,
                "{win_w}x{win_h}: two columns exceed pane width"
            );
        }
    }

    #[test]
    fn width_only_scale_would_overflow_stacked_laptop_pane() {
        let pane_w = 1480.0;
        let pane_h = 520.0;
        let img_w = 1280.0;
        let img_h = 360.0;
        let chrome = 96.0;
        let width_only = pane_w / img_w;
        assert!(
            !stacked_pair_fits(pane_h, img_h, width_only, chrome),
            "the old width-only scale should overflow a 1080p stacked pane"
        );
        let fit = pair_fit(pane_w, pane_h, img_w, img_h, PairLayout::Stacked, chrome);
        assert!(stacked_pair_fits(pane_h, img_h, fit.scale, chrome));
        assert!(fit.scale < width_only);
    }

    #[test]
    fn zoom_steps_readout_and_clamp() {
        assert_eq!(zoom_percent(1.0), 100);
        assert_eq!(zoom_percent(step_view_zoom(1.0, true)), 125);
        assert_eq!(zoom_percent(step_view_zoom(1.0, false)), 80);
        assert_eq!(zoom_percent(0.01), 25);
        assert_eq!(zoom_percent(9.0), 400);
        assert!((apply_zoom_factor(1.0, 1.1) - 1.1).abs() < 1e-5);
        assert_eq!(clamp_view_zoom(f32::NAN), 1.0);
    }

    #[test]
    fn sidebar_width_clamps_and_leaves_room_for_the_view() {
        assert_eq!(clamp_sidebar_width(f32::NAN), SIDEBAR_DEFAULT);
        assert_eq!(clamp_sidebar_width(100.0), SIDEBAR_MIN);
        assert_eq!(clamp_sidebar_width(900.0), SIDEBAR_MAX);
        assert_eq!(clamp_sidebar_width(SIDEBAR_DEFAULT), SIDEBAR_DEFAULT);
        for win_w in [1920.0, 1280.0] {
            for side in [SIDEBAR_MIN, SIDEBAR_DEFAULT, SIDEBAR_MAX] {
                let pane = win_w - side - 24.0;
                assert!(pane > 400.0, "{win_w} with sidebar {side} leaves pane {pane}");
            }
        }
    }

    #[test]
    fn dash_keeps_compare_metrics_reachable_on_short_windows() {
        let tall = dash_panel_height(1000.0, true, true);
        assert!(tall >= 250.0, "1080p compare dash should show waveforms, got {tall}");
        for win_h in [760.0, 720.0, 700.0] {
            let dash = dash_panel_height(win_h, true, true);
            assert!(
                dash >= 250.0,
                "laptop client height {win_h} should keep the full compare strip, got {dash}"
            );
            let viz = viz_pane_height(win_h, 52.0, 130.0, dash);
            assert!(
                viz >= 160.0,
                "laptop client height {win_h} still needs room for both cans, viz={viz}"
            );
        }
        let short = dash_panel_height(560.0, true, true);
        assert!(short < tall, "short windows must shrink the dash and scroll");
        assert!(short >= 132.0);
        let viz = viz_pane_height(560.0, 52.0, 118.0, short);
        assert!(viz >= 160.0, "short window still needs room for both cans, viz={viz}");
        assert_eq!(dash_panel_height(900.0, false, false), 34.0);
    }
}
