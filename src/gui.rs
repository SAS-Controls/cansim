//! Native egui desktop interface with an industrial dark engineering theme.

use cansim::ammo::{AmmoPreset, BlastDrive};
use cansim::compare::{
    frame_at_time, mismatch_badge, setting_mismatches, slot_caption, timeline_for_results,
    MetricDeltas,
};
use cansim::export::{save_compare_mp4, save_csv_with_farfield, save_mp4_with_trace, save_png};
use cansim::idle::{
    parse_thread_mm, preview_job_is_current, rendered_insert_matches, should_request_repaint,
    thread_mm_to_insert_m, view_cache_needs_rebuild, view_cache_stamp, PreviewCacheKey,
    RepaintActivity,
};
use cansim::mesh::{clamp_slice_angle_deg, slice_angle_label, LoadedCan, OrientOptions, SliceMode};
use cansim::metrics::CompareDelta;
use cansim::session::{load_session, save_session, SavedCan, SavedSession};
use cansim::sim::{
    load_can, run_compare, wall_slice_for, Progress, Quality, SimConfig, SimMode,
    SimResult,
};
use cansim::viz::{
    frame_from_wall, frame_from_wall_like, render_scene, single_can_view_radius, ColorMap,
    CutawayFrame, SceneOverlay, SharedCanvas, ThreePanelModes,
};
use cansim::walls::WallOverlay;
use eframe::egui::{
    self, Color32, ColorImage, FontFamily, FontId, Frame, Margin, RichText, Rounding, Stroke,
    TextureHandle, TextureOptions, Vec2,
};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver};
use std::sync::Arc;
use std::thread;
use std::time::Instant;

const BG_DARK: Color32 = Color32::from_rgb(0x1E, 0x1E, 0x1E);
const BG_MEDIUM: Color32 = Color32::from_rgb(0x2B, 0x2B, 0x2B);
const BG_CARD: Color32 = Color32::from_rgb(0x33, 0x33, 0x33);
const BG_CARD_HOVER: Color32 = Color32::from_rgb(0x3E, 0x3E, 0x3E);
const BG_INPUT: Color32 = Color32::from_rgb(0x14, 0x14, 0x14);
const TEXT_PRIMARY: Color32 = Color32::from_rgb(0xEA, 0xEA, 0xEA);
const TEXT_SECONDARY: Color32 = Color32::from_rgb(0x99, 0x99, 0x99);
const TEXT_MUTED: Color32 = Color32::from_rgb(0x66, 0x66, 0x66);
const BORDER: Color32 = Color32::from_rgb(0x44, 0x44, 0x44);
const ACCENT: Color32 = Color32::from_rgb(0x00, 0x70, 0xBB);
const ACCENT_DARK: Color32 = Color32::from_rgb(0x00, 0x5A, 0x96);
const ACCENT_LIGHT: Color32 = Color32::from_rgb(0x4F, 0x81, 0xBD);
const ORANGE: Color32 = Color32::from_rgb(0xE8, 0x72, 0x2A);
const STATUS_GOOD: Color32 = Color32::from_rgb(0x22, 0xC5, 0x5E);
const STATUS_WARN: Color32 = Color32::from_rgb(0xF5, 0x9E, 0x0B);
const STATUS_ERROR: Color32 = Color32::from_rgb(0xEF, 0x44, 0x44);
/// Left settings column, wide enough for Thread presets and Quality through Max.
const SIDEBAR_WIDTH: f32 = cansim::layout::SIDEBAR_DEFAULT;

enum WorkerMsg {
    Progress {
        #[allow(dead_code)]
        slot: char,
        p: Progress,
    },
    DoneA(Result<SimResult, String>),
    DoneB(Result<SimResult, String>),
    DoneCompare(Result<(SimResult, SimResult, CompareDelta), String>),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum CompareLayout {
    Stacked,
    SideBySide,
}

enum ExportMsg {
    Progress { done: usize, total: usize },
    Done(Result<PathBuf, String>),
}

struct PreviewSlot {
    can: LoadedCan,
    wall: Option<Arc<WallOverlay>>,
    /// Unseated cutaway. Thread edits reseat the barrel on this mask.
    cutaway: Option<Arc<WallOverlay>>,
    cutaway_key: String,
    image: image::RgbImage,
    insert_m: f32,
}

enum PreviewMsg {
    Ready {
        gen: u64,
        key_a: Option<PreviewCacheKey>,
        key_b: Option<PreviewCacheKey>,
        a: Option<Result<PreviewSlot, String>>,
        b: Option<Result<PreviewSlot, String>>,
    },
}

pub struct CanSimApp {
    path_a: Option<PathBuf>,
    path_b: Option<PathBuf>,
    can_a: Option<LoadedCan>,
    can_b: Option<LoadedCan>,
    compare: bool,
    compare_layout: CompareLayout,
    baseline_locked: bool,
    config_a: Option<SimConfig>,
    config_b: Option<SimConfig>,
    saved_a: bool,
    saved_b: bool,
    play_t: f64,
    timeline_idx: usize,
    flip: bool,
    axis_override: Option<usize>,
    bore_axis: cansim::mesh::BoreAxisMode,
    bore_manual_x_mm: f32,
    bore_manual_y_mm: f32,
    mode: SimMode,
    quality: Quality,
    slice: SliceMode,
    slice_plain: SliceMode,
    slice_angle_deg: f32,
    ammo: AmmoPreset,
    barrel_in: f32,
    simulate_bullet: bool,
    thread_mm_a: f32,
    thread_mm_b: f32,
    thread_auto_a: bool,
    thread_auto_b: bool,
    custom_p_bar: f32,
    custom_t: f32,
    custom_tau_ms: f32,
    custom_bore_mm: f32,
    mic_mm: f32,
    mic_deg: f32,
    recording_mic: bool,
    extra_receivers: Vec<cansim::farfield::ReceiverSpec>,
    include_bare_baseline: bool,
    afterburn: bool,
    afterburn_mode: cansim::afterburn::AfterburnMode,
    cmap: ColorMap,
    three_panel: ThreePanelModes,
    running: bool,
    stop: Arc<AtomicBool>,
    pause: Arc<AtomicBool>,
    rx: Option<Receiver<WorkerMsg>>,
    started: Option<Instant>,
    progress: f32,
    status: String,
    live_frame: Option<CutawayFrame>,
    live_frame_b: Option<CutawayFrame>,
    live_slot: char,
    result_a: Option<SimResult>,
    result_b: Option<SimResult>,
    delta: Option<CompareDelta>,
    play: bool,
    loop_play: bool,
    play_speed: f32,
    frame_idx: usize,
    last_tick: Instant,
    preview_tex: Option<TextureHandle>,
    preview_b_tex: Option<TextureHandle>,
    view_tex: Option<TextureHandle>,
    view_b_tex: Option<TextureHandle>,
    wall_a: Option<Arc<WallOverlay>>,
    wall_b: Option<Arc<WallOverlay>>,
    cutaway_a: Option<Arc<WallOverlay>>,
    cutaway_b: Option<Arc<WallOverlay>>,
    cutaway_key_a: Option<String>,
    cutaway_key_b: Option<String>,
    preview_key_a: Option<PreviewCacheKey>,
    preview_key_b: Option<PreviewCacheKey>,
    /// Insertion depth actually painted into the current cutaway texture.
    rendered_insert_a: Option<f32>,
    rendered_insert_b: Option<f32>,
    preview_job_key_a: Option<PreviewCacheKey>,
    preview_job_key_b: Option<PreviewCacheKey>,
    preview_rx: Option<Receiver<PreviewMsg>>,
    preview_gen: u64,
    export_rx: Option<Receiver<ExportMsg>>,
    exporting: bool,
    export_done: usize,
    export_total: usize,
    saved_path: Option<String>,
    view_stamp: String,
    view_b_stamp: String,
    theme_ready: bool,
    help_open: bool,
    /// Multiplier on the Fit scale. 1.0 shows the whole cutaway.
    view_zoom: f32,
    /// Left settings column width in points. Remembered across restarts.
    sidebar_width: f32,
}

impl Default for CanSimApp {
    fn default() -> Self {
        Self {
            path_a: None,
            path_b: None,
            can_a: None,
            can_b: None,
            compare: false,
            compare_layout: CompareLayout::Stacked,
            baseline_locked: false,
            config_a: None,
            config_b: None,
            saved_a: false,
            saved_b: false,
            play_t: 0.0,
            timeline_idx: 0,
            flip: false,
            axis_override: None,
            bore_axis: cansim::mesh::BoreAxisMode::Auto,
            bore_manual_x_mm: 0.0,
            bore_manual_y_mm: 0.0,
            mode: SimMode::Full3D,
            quality: Quality::Standard,
            slice: SliceMode::OpenClip,
            slice_plain: SliceMode::OpenClip,
            slice_angle_deg: 0.0,
            ammo: AmmoPreset::Lr22Standard,
            barrel_in: 16.0,
            simulate_bullet: true,
            thread_mm_a: 0.0,
            thread_mm_b: 0.0,
            thread_auto_a: true,
            thread_auto_b: true,
            custom_p_bar: 16.3,
            custom_t: 960.0,
            custom_tau_ms: 1.25,
            custom_bore_mm: 5.60,
            mic_mm: 35.0,
            mic_deg: 90.0,
            recording_mic: false,
            extra_receivers: Vec::new(),
            include_bare_baseline: true,
            afterburn: false,
            afterburn_mode: cansim::afterburn::AfterburnMode::First,
            cmap: ColorMap::OpenFoamPro,
            three_panel: ThreePanelModes::default(),
            running: false,
            stop: Arc::new(AtomicBool::new(false)),
            pause: Arc::new(AtomicBool::new(false)),
            rx: None,
            started: None,
            progress: 0.0,
            status: "Drop an STL or click Browse.".into(),
            live_frame: None,
            live_frame_b: None,
            live_slot: 'A',
            result_a: None,
            result_b: None,
            delta: None,
            play: false,
            loop_play: true,
            play_speed: 1.0,
            frame_idx: 0,
            last_tick: Instant::now(),
            preview_tex: None,
            preview_b_tex: None,
            view_tex: None,
            view_b_tex: None,
            wall_a: None,
            wall_b: None,
            cutaway_a: None,
            cutaway_b: None,
            cutaway_key_a: None,
            cutaway_key_b: None,
            preview_key_a: None,
            preview_key_b: None,
            rendered_insert_a: None,
            rendered_insert_b: None,
            preview_job_key_a: None,
            preview_job_key_b: None,
            preview_rx: None,
            preview_gen: 0,
            export_rx: None,
            exporting: false,
            export_done: 0,
            export_total: 0,
            saved_path: None,
            view_stamp: String::new(),
            view_b_stamp: String::new(),
            theme_ready: false,
            help_open: false,
            view_zoom: 1.0,
            sidebar_width: load_sidebar_width(),
        }
    }
}

impl CanSimApp {
    fn orient(&self) -> OrientOptions {
        OrientOptions {
            flip_breech: self.flip,
            axis_override: self.axis_override,
            bore_axis: self.bore_axis,
        }
    }

    fn config(&self) -> SimConfig {
        let mut cfg = SimConfig::default();
        cfg.mode = self.mode;
        cfg.quality = self.quality;
        cfg.slice = self.slice;
        cfg.slice_angle_deg = clamp_slice_angle_deg(self.slice_angle_deg) as f64;
        cfg.ammo = self.ammo;
        cfg.barrel_in = self.barrel_in as f64;
        cfg.simulate_bullet = self.simulate_bullet;
        cfg.barrel_insert_m = if self.thread_auto_a {
            -1.0
        } else {
            thread_mm_to_insert_m(self.thread_mm_a) as f64
        };
        cfg.barrel_insert_b_m = if self.thread_auto_b {
            -1.0
        } else {
            thread_mm_to_insert_m(self.thread_mm_b) as f64
        };
        cfg.mic_distance_m = self.mic_mm as f64 / 1000.0;
        cfg.mic_angle_deg = self.mic_deg as f64;
        cfg.receivers = self.extra_receivers.clone();
        if self.recording_mic {
            cfg.receivers
                .insert(0, cansim::farfield::ReceiverSpec::recording_mic());
        }
        cfg.include_bare_baseline = self.include_bare_baseline;
        cfg.afterburn = self.afterburn;
        cfg.afterburn_mode = self.afterburn_mode;
        cfg.orient = self.orient();
        if self.ammo == AmmoPreset::Custom {
            cfg.custom = Some(BlastDrive {
                preset: AmmoPreset::Custom,
                peak_pressure_pa: self.custom_p_bar as f64 * 1.0e5,
                gas_temp_k: self.custom_t as f64,
                tau_s: self.custom_tau_ms as f64 * 1.0e-3,
                bore_diameter_m: self.custom_bore_mm as f64 * 1.0e-3,
                gamma: 1.27,
                barrel_in: self.barrel_in as f64,
                jet_speed_mps: 340.0,
            });
        }
        cfg
    }

    fn cutaway_cache_key(&self, path: &Option<PathBuf>) -> String {
        format!(
            "{}|{}|{:?}|{:?}|{}|{:.0}|{:.0}|{}",
            path.as_ref()
                .map(|p| p.display().to_string())
                .unwrap_or_default(),
            self.flip,
            self.axis_override,
            self.bore_axis,
            self.slice.label(),
            clamp_slice_angle_deg(self.slice_angle_deg),
            self.config().drive().bore_radius() * 1.0e6,
            self.mode == SimMode::Axisymmetric
        )
    }

    fn slot_key(
        &self,
        path: &Option<PathBuf>,
        insert_mm: f32,
        auto: bool,
    ) -> Option<PreviewCacheKey> {
        let path = path.as_ref()?;
        // Auto stays encoded as a negative insert. The slider shows the detected
        // millimetres, but filling that readout must not rebuild the cutaway.
        let insert_m = if auto {
            -1.0
        } else {
            thread_mm_to_insert_m(insert_mm)
        };
        Some(PreviewCacheKey::new(
            path.display().to_string(),
            self.flip,
            self.axis_override,
            format!(
                "{}|{:.0}",
                self.slice.label(),
                clamp_slice_angle_deg(self.slice_angle_deg)
            ),
            self.config().drive().bore_radius() as f32,
            self.mode == SimMode::Axisymmetric,
            insert_m,
        ))
    }

    fn preview_job_running(&self) -> bool {
        self.preview_rx.is_some()
    }

    fn live_preview_insert_m(&self, slot_b: bool) -> f32 {
        if slot_b {
            thread_mm_to_insert_m(self.thread_mm_b)
        } else {
            thread_mm_to_insert_m(self.thread_mm_a)
        }
    }

    fn preview_insert_out_of_sync(&self) -> bool {
        let stale_a = self.preview_tex.is_some()
            && !self.thread_auto_a
            && !rendered_insert_matches(self.rendered_insert_a, self.live_preview_insert_m(false));
        let stale_b = self.compare
            && self.preview_b_tex.is_some()
            && !self.thread_auto_b
            && !rendered_insert_matches(self.rendered_insert_b, self.live_preview_insert_m(true));
        stale_a || stale_b
    }

    fn preview_needs_rebuild(&self) -> bool {
        let key_a = self.slot_key(&self.path_a, self.thread_mm_a, self.thread_auto_a);
        let key_b = if self.compare {
            self.slot_key(&self.path_b, self.thread_mm_b, self.thread_auto_b)
        } else {
            None
        };
        let need_a = match &key_a {
            Some(key) => PreviewCacheKey::needs_rebuild(self.preview_key_a.as_ref(), key),
            None => false,
        };
        let need_b = match &key_b {
            Some(key) => PreviewCacheKey::needs_rebuild(self.preview_key_b.as_ref(), key),
            None => false,
        };
        need_a || need_b || self.preview_insert_out_of_sync()
    }

    fn refresh_preview(&mut self) {
        let key_a = self.slot_key(&self.path_a, self.thread_mm_a, self.thread_auto_a);
        let key_b = if self.compare {
            self.slot_key(&self.path_b, self.thread_mm_b, self.thread_auto_b)
        } else {
            None
        };
        if self.preview_rx.is_some() {
            // Thread depth can change while a reseat is still running. Abandon
            // that job so its image cannot land under the newer millimetre value.
            if self.preview_job_key_a != key_a || self.preview_job_key_b != key_b {
                self.preview_gen = self.preview_gen.wrapping_add(1);
            }
            return;
        }
        let need_a = match &key_a {
            Some(key) => {
                PreviewCacheKey::needs_rebuild(self.preview_key_a.as_ref(), key)
                    || (!self.thread_auto_a
                        && self.preview_tex.is_some()
                        && !rendered_insert_matches(
                            self.rendered_insert_a,
                            self.live_preview_insert_m(false),
                        ))
            }
            None => false,
        };
        let need_b = match &key_b {
            Some(key) => {
                PreviewCacheKey::needs_rebuild(self.preview_key_b.as_ref(), key)
                    || (!self.thread_auto_b
                        && self.preview_b_tex.is_some()
                        && !rendered_insert_matches(
                            self.rendered_insert_b,
                            self.live_preview_insert_m(true),
                        ))
            }
            None => false,
        };
        if !need_a && !need_b {
            // An opened .cansim keeps its wall mask even when the original STL path is gone.
            if key_a.is_none() && self.result_a.is_none() {
                self.can_a = None;
                self.wall_a = None;
                self.cutaway_a = None;
                self.cutaway_key_a = None;
                self.preview_tex = None;
                self.preview_key_a = None;
                self.rendered_insert_a = None;
            }
            if key_b.is_none() && self.result_b.is_none() {
                self.can_b = None;
                self.wall_b = None;
                self.cutaway_b = None;
                self.cutaway_key_b = None;
                self.preview_b_tex = None;
                self.preview_key_b = None;
                self.rendered_insert_b = None;
            }
            return;
        }

        let path_a = if need_a { self.path_a.clone() } else { None };
        let path_b = if need_b { self.path_b.clone() } else { None };
        let reuse_a = reusable_can(
            self.can_a.as_ref(),
            self.preview_key_a.as_ref(),
            key_a.as_ref(),
        );
        let reuse_b = reusable_can(
            self.can_b.as_ref(),
            self.preview_key_b.as_ref(),
            key_b.as_ref(),
        );
        let orient = self.orient();
        let slice = self.slice;
        let slice_angle = clamp_slice_angle_deg(self.slice_angle_deg);
        let bore = self.config().drive().bore_radius() as f32;
        let cfg = self.config();
        let insert_a = if self.thread_auto_a {
            -1.0
        } else {
            thread_mm_to_insert_m(self.thread_mm_a)
        };
        let insert_b = if self.thread_auto_b {
            -1.0
        } else {
            thread_mm_to_insert_m(self.thread_mm_b)
        };
        let cut_key = self.cutaway_cache_key(&self.path_a);
        let cut_key_b = self.cutaway_cache_key(&self.path_b);
        let cached_cut_a = if self.cutaway_key_a.as_deref() == Some(cut_key.as_str()) {
            self.cutaway_a.clone()
        } else {
            None
        };
        let cached_cut_b = if self.cutaway_key_b.as_deref() == Some(cut_key_b.as_str()) {
            self.cutaway_b.clone()
        } else {
            None
        };
        self.preview_gen = self.preview_gen.wrapping_add(1);
        let gen = self.preview_gen;
        self.preview_job_key_a = key_a.clone();
        self.preview_job_key_b = key_b.clone();
        if !self.has_frames() {
            self.status = "Building cutaway preview...".into();
        }
        let (tx, rx) = mpsc::channel();
        self.preview_rx = Some(rx);
        thread::spawn(move || {
            let a = path_a.map(|p| {
                build_preview_slot(
                    &p,
                    reuse_a,
                    cached_cut_a,
                    &cut_key,
                    &orient,
                    slice,
                    slice_angle,
                    bore,
                    &cfg,
                    insert_a,
                )
            });
            let b = path_b.map(|p| {
                build_preview_slot(
                    &p,
                    reuse_b,
                    cached_cut_b,
                    &cut_key_b,
                    &orient,
                    slice,
                    slice_angle,
                    bore,
                    &cfg,
                    insert_b,
                )
            });
            let _ = tx.send(PreviewMsg::Ready {
                gen,
                key_a,
                key_b,
                a,
                b,
            });
        });
    }

    fn poll_preview(&mut self, ctx: &egui::Context) {
        let Some(rx) = &self.preview_rx else { return };
        let Ok(PreviewMsg::Ready {
            gen,
            key_a,
            key_b,
            a,
            b,
        }) = rx.try_recv()
        else {
            return;
        };
        self.preview_rx = None;
        self.preview_job_key_a = None;
        self.preview_job_key_b = None;
        if gen != self.preview_gen {
            // A newer load or Thread edit superseded this job. Rebuild from live inputs.
            self.preview_key_a = None;
            self.preview_key_b = None;
            return;
        }
        let live_a = self.slot_key(&self.path_a, self.thread_mm_a, self.thread_auto_a);
        let live_b = if self.compare {
            self.slot_key(&self.path_b, self.thread_mm_b, self.thread_auto_b)
        } else {
            None
        };
        if let Some(result) = a {
            match result {
                Ok(slot) => {
                    if !preview_job_is_current(key_a.as_ref(), live_a.as_ref()) {
                        // Slider, typed millimetres, or Auto moved on while this
                        // reseat was running. Keep the previous texture and rebuild.
                        self.preview_key_a = None;
                    } else {
                        if !self.has_frames() {
                            self.status = format!(
                                "Loaded {}   {:.0} mm OAL   {:.1} mm OD   breech at inlet",
                                slot.can.name,
                                slot.can.length * 1000.0,
                                slot.can.od * 1000.0
                            );
                        }
                        self.preview_tex = Some(Self::texture_from_rgb(ctx, "preview", &slot.image));
                        self.wall_a = slot.wall.clone();
                        self.cutaway_a = slot.cutaway.clone();
                        self.cutaway_key_a = Some(slot.cutaway_key.clone());
                        self.can_a = Some(slot.can);
                        if self.thread_auto_a {
                            self.thread_mm_a = slot.insert_m * 1000.0;
                        }
                        self.rendered_insert_a = Some(slot.insert_m);
                        // Cache the key this job actually built, never the live
                        // Thread value. Stamping the live key hid stale barrels.
                        self.preview_key_a = key_a;
                        if let Some(result) = self.result_a.as_mut() {
                            result.wall = slot.wall.clone();
                        }
                        self.view_stamp.clear();
                    }
                }
                Err(e) => {
                    self.status = e;
                    self.preview_key_a = key_a;
                }
            }
        }
        if let Some(result) = b {
            match result {
                Ok(slot) => {
                    if !preview_job_is_current(key_b.as_ref(), live_b.as_ref()) {
                        self.preview_key_b = None;
                    } else {
                        self.preview_b_tex =
                            Some(Self::texture_from_rgb(ctx, "previewb", &slot.image));
                        self.wall_b = slot.wall.clone();
                        self.cutaway_b = slot.cutaway.clone();
                        self.cutaway_key_b = Some(slot.cutaway_key.clone());
                        self.can_b = Some(slot.can);
                        if self.thread_auto_b {
                            self.thread_mm_b = slot.insert_m * 1000.0;
                        }
                        self.rendered_insert_b = Some(slot.insert_m);
                        self.preview_key_b = key_b;
                        if let Some(result) = self.result_b.as_mut() {
                            result.wall = slot.wall.clone();
                        }
                        self.view_b_stamp.clear();
                        if self.can_a.is_some() && !self.has_frames() {
                            self.status = format!(
                                "Compare ready   A {}   B {}",
                                self.can_a.as_ref().map(|c| c.name.as_str()).unwrap_or("A"),
                                self.can_b.as_ref().map(|c| c.name.as_str()).unwrap_or("B")
                            );
                        }
                    }
                }
                Err(e) => {
                    self.status = e;
                    self.preview_key_b = key_b;
                }
            }
        } else if key_b.is_none() && self.result_b.is_none() {
            self.can_b = None;
            self.wall_b = None;
            self.preview_b_tex = None;
            self.preview_key_b = None;
            self.rendered_insert_b = None;
        }
    }

    fn poll_export(&mut self) {
        let Some(rx) = &self.export_rx else { return };
        let mut finished = false;
        while let Ok(msg) = rx.try_recv() {
            match msg {
                ExportMsg::Progress { done, total } => {
                    self.export_done = done;
                    self.export_total = total;
                }
                ExportMsg::Done(res) => {
                    match res {
                        Ok(path) => {
                            self.saved_path = Some(path.display().to_string());
                            self.status = format!("Saved to {}", path.display());
                        }
                        Err(e) => self.status = format!("Export failed: {e}"),
                    }
                    finished = true;
                }
            }
        }
        if finished {
            self.exporting = false;
            self.export_rx = None;
        }
    }

    fn has_frames(&self) -> bool {
        self.result_a
            .as_ref()
            .map(|r| !r.frames.is_empty())
            .unwrap_or(false)
    }

    fn export_stem(&self) -> String {
        let raw = self
            .can_a
            .as_ref()
            .map(|c| c.name.as_str())
            .or_else(|| self.result_a.as_ref().map(|r| r.name.as_str()))
            .unwrap_or("cansim");
        let mut stem: String = raw
            .chars()
            .map(|c| {
                if c.is_ascii_alphanumeric() || c == '-' || c == '_' {
                    c
                } else {
                    '_'
                }
            })
            .collect();
        if stem.is_empty() {
            stem = "cansim".into();
        }
        if self.result_b.is_some() {
            let b = self
                .can_b
                .as_ref()
                .map(|c| c.name.as_str())
                .unwrap_or("can_b");
            let bstem: String = b
                .chars()
                .map(|c| {
                    if c.is_ascii_alphanumeric() || c == '-' || c == '_' {
                        c
                    } else {
                        '_'
                    }
                })
                .collect();
            format!("{stem}_vs_{bstem}")
        } else {
            stem
        }
    }

    fn begin_export_mp4(&mut self) {
        if self.exporting || !self.has_frames() {
            return;
        }
        let default = format!("{}_animation.mp4", self.export_stem());
        let Some(path) = rfd::FileDialog::new()
            .add_filter("MP4", &["mp4"])
            .set_file_name(&default)
            .save_file()
        else {
            return;
        };
        let Some(result) = self.result_a.clone() else {
            return;
        };
        let result_b = self.result_b.clone();
        let cmap = self.cmap;
        let three_panel = self.three_panel.sanitize();
        let wall_a = result.wall.clone().or_else(|| self.wall_a.clone());
        let wall_b = result_b
            .as_ref()
            .and_then(|r| r.wall.clone())
            .or_else(|| self.wall_b.clone());
        let speed = cansim::playback::clamp_play_speed(self.play_speed);
        let (tx, rx) = mpsc::channel();
        self.export_rx = Some(rx);
        self.exporting = true;
        self.export_done = 0;
        self.export_total = 0;
        self.saved_path = None;
        self.status = "Exporting MP4...".into();
        thread::spawn(move || {
            let tx_prog = tx.clone();
            let outcome = if let Some(b) = result_b {
                save_compare_mp4(
                    &result.frames,
                    &b.frames,
                    cmap,
                    &path,
                    &result.trace,
                    &b.trace,
                    (result.mic_z as f32, result.mic_r as f32),
                    (b.mic_z as f32, b.mic_r as f32),
                    wall_a,
                    wall_b,
                    speed,
                    three_panel,
                    |done, total| {
                        let _ = tx_prog.send(ExportMsg::Progress { done, total });
                    },
                )
            } else {
                save_mp4_with_trace(
                    &result.frames,
                    cmap,
                    &path,
                    Some(&result.trace),
                    result.mic_z as f32,
                    result.mic_r as f32,
                    &result.name,
                    wall_a,
                    speed,
                    three_panel,
                    |done, total| {
                        let _ = tx_prog.send(ExportMsg::Progress { done, total });
                    },
                )
            };
            let _ = tx.send(ExportMsg::Done(
                outcome.map(|_| path).map_err(|e| e.to_string()),
            ));
        });
    }

    fn export_png_dialog(&mut self) {
        if !self.has_frames() {
            return;
        }
        let default = format!("{}_cutaway.png", self.export_stem());
        let Some(path) = rfd::FileDialog::new()
            .add_filter("PNG", &["png"])
            .set_file_name(&default)
            .save_file()
        else {
            return;
        };
        let Some(frame) = self.frame_a_now().or_else(|| self.current_frame().cloned()) else {
            return;
        };
        let mut overlay = self.overlay_for(if self.result_b.is_some() {
            "Can A"
        } else {
            "CanSim"
        });
        if let Some(fb) = self.frame_b_now() {
            overlay.canvas = Some(Self::compare_canvas_export(&frame, &fb));
        }
        let img = render_scene(&frame, self.cmap, true, &overlay);
        let saved = if let Some(rb) = &self.result_b {
            if let Some(fb) = self.frame_b_now() {
                overlay = self.overlay_for("Can B");
                overlay.wave_t = rb.trace.t.clone();
                overlay.wave_p = rb.trace.p_mic.clone();
                overlay.mic_z = rb.mic_z as f32;
                overlay.mic_r = rb.mic_r as f32;
                overlay.wall = rb.wall.clone().or_else(|| self.wall_b.clone());
                overlay.canvas = Some(Self::compare_canvas_export(&frame, &fb));
                let img_b = render_scene(&fb, self.cmap, true, &overlay);
                let stacked = if self.cmap == ColorMap::ThreePanel
                    || self.compare_layout == CompareLayout::SideBySide
                {
                    cansim::viz::stack_horizontal(&img, &img_b)
                } else {
                    stack_png(&img, &img_b)
                };
                save_png(&stacked, &path)
            } else {
                save_png(&img, &path)
            }
        } else {
            save_png(&img, &path)
        };
        match saved {
            Ok(()) => {
                self.saved_path = Some(path.display().to_string());
                self.status = format!("Saved to {}", path.display());
            }
            Err(e) => self.status = format!("Export failed: {e}"),
        }
    }

    fn export_csv_dialog(&mut self) {
        if !self.has_frames() {
            return;
        }
        let default = format!("{}_waveform.csv", self.export_stem());
        let Some(path) = rfd::FileDialog::new()
            .add_filter("CSV", &["csv"])
            .set_file_name(&default)
            .save_file()
        else {
            return;
        };
        let Some(result) = &self.result_a else { return };
        match save_csv_with_farfield(&result.trace, Some(result), &path) {
            Ok(()) => {
                if let Some(dir) = path.parent() {
                    let _ = cansim::export::save_receiver_csvs(result, dir);
                }
                self.saved_path = Some(path.display().to_string());
                self.status = format!("Saved to {}", path.display());
            }
            Err(e) => self.status = format!("Export failed: {e}"),
        }
    }

    fn invalidate_preview(&mut self) {
        self.preview_gen = self.preview_gen.wrapping_add(1);
        self.preview_key_a = None;
        self.preview_key_b = None;
        self.rendered_insert_a = None;
        self.rendered_insert_b = None;
        self.view_stamp.clear();
        self.view_b_stamp.clear();
    }

    fn slice_is_plane(&self) -> bool {
        matches!(self.slice, SliceMode::Angle0 | SliceMode::Angle90)
    }

    fn set_plane_angle(&mut self, angle_deg: f32) {
        self.slice_angle_deg = clamp_slice_angle_deg(angle_deg);
        self.slice = if (self.slice_angle_deg - 90.0).abs() < 0.5 {
            SliceMode::Angle90
        } else {
            SliceMode::Angle0
        };
        self.slice_plain = self.slice;
        self.invalidate_preview();
        self.apply_slice_to_results();
    }

    fn apply_slice_to_results(&mut self) {
        let angle = clamp_slice_angle_deg(self.slice_angle_deg);
        let mut need_rerun = false;
        let mut resliced = false;
        let mut saved_without_volumes = false;
        if let Some(result) = self.result_a.as_mut() {
            if result.can_reslice_3d() {
                resliced |= result.reslice_3d(angle);
            } else if (result.solved_slice_angle_deg - angle).abs() > 0.5 {
                need_rerun = true;
                saved_without_volumes = result.volumes.is_none() && self.mode == SimMode::Full3D;
            }
        }
        if let Some(result) = self.result_b.as_mut() {
            if result.can_reslice_3d() {
                resliced |= result.reslice_3d(angle);
            } else if (result.solved_slice_angle_deg - angle).abs() > 0.5 {
                need_rerun = true;
                saved_without_volumes |= result.volumes.is_none() && self.mode == SimMode::Full3D;
            }
        }
        if resliced {
            self.refresh_result_walls(angle);
            self.status =
                format!("Re-sliced 3D cutaway at {angle:.0}°. Playback keeps the new view angle.");
        } else if saved_without_volumes {
            self.status = format!(
                "Slice {angle:.0}°. This saved run keeps one cut. Reload the STL and run 3D again to rotate during playback."
            );
        } else if need_rerun {
            self.status = format!(
                "Slice {angle:.0}°. Re-run to solve the fluid on this cut. Saved frames stay on the original slice."
            );
        }
        self.view_stamp.clear();
        self.view_b_stamp.clear();
    }

    fn refresh_result_walls(&mut self, angle: f32) {
        let cfg = self.config();
        if let (Some(can), Some(result)) = (self.can_a.as_ref(), self.result_a.as_mut()) {
            if result.can_reslice_3d() {
                let insert = if self.thread_auto_a {
                    cansim::mesh::detect_barrel_insert_m(can)
                } else {
                    cansim::mesh::clamp_barrel_insert_m(self.thread_mm_a / 1000.0)
                };
                let wall = std::sync::Arc::new(cansim::sim::rebuild_display_wall(
                    can, &cfg, insert, angle,
                ));
                result.wall = Some(wall.clone());
                self.wall_a = Some(wall);
            }
        }
        if let (Some(can), Some(result)) = (self.can_b.as_ref(), self.result_b.as_mut()) {
            if result.can_reslice_3d() {
                let insert = if self.thread_auto_b {
                    cansim::mesh::detect_barrel_insert_m(can)
                } else {
                    cansim::mesh::clamp_barrel_insert_m(self.thread_mm_b / 1000.0)
                };
                let mut cfg_b = cfg.clone();
                cfg_b.barrel_insert_m = cfg.barrel_insert_b_m;
                let wall = std::sync::Arc::new(cansim::sim::rebuild_display_wall(
                    can, &cfg_b, insert, angle,
                ));
                result.wall = Some(wall.clone());
                self.wall_b = Some(wall);
            }
        }
    }

    fn slice_angle_fine_print(&self) -> &'static str {
        let live_3d = self.result_a.as_ref().is_some_and(|r| r.can_reslice_3d())
            || self.result_b.as_ref().is_some_and(|r| r.can_reslice_3d());
        if live_3d {
            "Rotates the can to show different view angles. After this 3D run, drag during playback to re-cut the result without solving again."
        } else if self.result_a.is_some() && self.mode == SimMode::Full3D {
            "Rotates the can to show different view angles. This saved 3D run keeps one cut. Reload the STL and run again to rotate during playback."
        } else if self.result_a.is_some() {
            "Rotates the can to show different view angles. 2D Axi solves one cut, so click Run to update the flow on a new angle."
        } else if self.mode == SimMode::Full3D {
            "Rotates the can to show different view angles. After a 3D run you can keep rotating while the frames play back."
        } else {
            "Rotates the can to show different view angles. 2D Axi solves the cut at this angle."
        }
    }

    fn reset_all(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        self.pause.store(false, Ordering::Relaxed);
        self.running = false;
        self.rx = None;
        self.started = None;
        self.progress = 0.0;
        self.preview_gen = self.preview_gen.wrapping_add(1);
        self.preview_rx = None;
        self.export_rx = None;
        self.exporting = false;
        self.export_done = 0;
        self.export_total = 0;
        self.path_a = None;
        self.path_b = None;
        self.can_a = None;
        self.can_b = None;
        self.compare = false;
        self.compare_layout = CompareLayout::Stacked;
        self.baseline_locked = false;
        self.config_a = None;
        self.config_b = None;
        self.saved_a = false;
        self.saved_b = false;
        self.play_t = 0.0;
        self.timeline_idx = 0;
        self.flip = false;
        self.axis_override = None;
        self.mode = SimMode::Full3D;
        self.quality = Quality::Standard;
        self.slice = SliceMode::OpenClip;
        self.slice_plain = SliceMode::OpenClip;
        self.slice_angle_deg = 0.0;
        self.ammo = AmmoPreset::Lr22Standard;
        self.barrel_in = 16.0;
        self.simulate_bullet = true;
        self.thread_mm_a = 0.0;
        self.thread_mm_b = 0.0;
        self.thread_auto_a = true;
        self.thread_auto_b = true;
        self.custom_p_bar = 16.3;
        self.custom_t = 960.0;
        self.custom_tau_ms = 1.25;
        self.custom_bore_mm = 5.60;
        self.mic_mm = 35.0;
        self.mic_deg = 90.0;
        self.recording_mic = false;
        self.extra_receivers.clear();
        self.three_panel = ThreePanelModes::default();
        self.live_frame = None;
        self.live_frame_b = None;
        self.live_slot = 'A';
        self.result_a = None;
        self.result_b = None;
        self.delta = None;
        self.play = false;
        self.frame_idx = 0;
        self.preview_tex = None;
        self.preview_b_tex = None;
        self.view_tex = None;
        self.view_b_tex = None;
        self.wall_a = None;
        self.wall_b = None;
        self.cutaway_a = None;
        self.cutaway_b = None;
        self.cutaway_key_a = None;
        self.cutaway_key_b = None;
        self.preview_key_a = None;
        self.preview_key_b = None;
        self.rendered_insert_a = None;
        self.rendered_insert_b = None;
        self.saved_path = None;
        self.view_stamp.clear();
        self.view_b_stamp.clear();
        self.view_zoom = 1.0;
        self.status = "IDLE  Drop an STL or click Browse.".into();
    }

    fn apply_config(&mut self, cfg: &SimConfig) {
        self.mode = cfg.mode;
        self.quality = cfg.quality;
        self.slice = cfg.slice;
        if cfg.slice != SliceMode::AzimuthalAverage {
            self.slice_plain = cfg.slice;
        }
        self.slice_angle_deg = clamp_slice_angle_deg(cfg.slice_angle());
        self.ammo = cfg.ammo;
        self.barrel_in = cfg.barrel_in as f32;
        self.simulate_bullet = cfg.simulate_bullet;
        self.include_bare_baseline = cfg.include_bare_baseline;
        self.afterburn = cfg.afterburn;
        self.afterburn_mode = cfg.afterburn_mode;
        self.mic_mm = (cfg.mic_distance_m * 1000.0) as f32;
        self.mic_deg = cfg.mic_angle_deg as f32;
        self.recording_mic = cfg
            .receivers
            .iter()
            .any(|r| r.name == "Recording mic");
        self.extra_receivers = cfg
            .receivers
            .iter()
            .filter(|r| r.name != "Recording mic")
            .cloned()
            .collect();
        self.flip = cfg.orient.flip_breech;
        self.axis_override = cfg.orient.axis_override;
        self.bore_axis = cfg.orient.bore_axis;
        if let cansim::mesh::BoreAxisMode::Manual { x_m, y_m } = cfg.orient.bore_axis {
            self.bore_manual_x_mm = x_m * 1000.0;
            self.bore_manual_y_mm = y_m * 1000.0;
        }
        if let Some(c) = &cfg.custom {
            self.custom_p_bar = (c.peak_pressure_pa / 1.0e5) as f32;
            self.custom_t = c.gas_temp_k as f32;
            self.custom_tau_ms = (c.tau_s * 1.0e3) as f32;
            self.custom_bore_mm = (c.bore_diameter_m * 1.0e3) as f32;
        }
    }

    fn apply_session(&mut self, session: SavedSession) {
        self.reset_all();
        self.apply_config(&session.config);
        self.compare = session.compare;
        self.can_a = Some(session.a.loaded_can());
        self.wall_a = session.a.result.wall.clone();
        self.thread_mm_a = session.a.barrel_insert_m * 1000.0;
        self.thread_auto_a = false;
        self.config_a = Some(session.config.clone());
        self.saved_a = true;
        self.result_a = Some(session.a.result);
        if let Some(b) = session.b {
            self.can_b = Some(b.loaded_can());
            self.wall_b = b.result.wall.clone();
            self.thread_mm_b = b.barrel_insert_m * 1000.0;
            self.thread_auto_b = false;
            self.config_b = session
                .config_b
                .clone()
                .or_else(|| Some(session.config.clone()));
            self.saved_b = true;
            self.result_b = Some(b.result);
        }
        self.delta = session
            .delta
            .or_else(|| match (&self.result_a, &self.result_b) {
                (Some(a), Some(b)) => Some(CompareDelta::b_minus_a(&a.metrics, &b.metrics)),
                _ => None,
            });
        self.frame_idx = 0;
        self.timeline_idx = 0;
        self.play_t = 0.0;
        self.play = false;
        self.progress = 1.0;
        self.view_stamp.clear();
        self.view_b_stamp.clear();
        let name = self
            .result_a
            .as_ref()
            .map(|r| r.name.as_str())
            .unwrap_or("session");
        self.status = if self.result_b.is_some() {
            format!("DONE  Opened saved Compare {name}")
        } else {
            format!("DONE  Opened {name}. Keep Baseline or Open 2nd Sim to compare.")
        };
    }

    fn save_sim_dialog(&mut self) {
        if self.running || self.result_a.is_none() {
            self.status = "Run a simulation before saving.".into();
            return;
        }
        let default = format!("{}.cansim", self.export_stem());
        let Some(path) = rfd::FileDialog::new()
            .add_filter("CanSim session", &["cansim"])
            .set_file_name(&default)
            .save_file()
        else {
            return;
        };
        let Some(result_a) = self.result_a.as_ref() else {
            return;
        };
        let mut saved_a = SavedCan::from_result(self.can_a.as_ref(), result_a);
        saved_a.barrel_insert_m = (self.thread_mm_a / 1000.0).clamp(0.0, 0.035);
        let saved_b = self.result_b.as_ref().map(|b| {
            let mut can = SavedCan::from_result(self.can_b.as_ref(), b);
            can.barrel_insert_m = (self.thread_mm_b / 1000.0).clamp(0.0, 0.035);
            can
        });
        let session = SavedSession {
            config: self.config_a.clone().unwrap_or_else(|| self.config()),
            config_b: if self.result_b.is_some() {
                self.config_b.clone().or_else(|| Some(self.config()))
            } else {
                None
            },
            compare: self.result_b.is_some(),
            a: saved_a,
            b: saved_b,
            delta: self.delta.clone(),
        };
        match save_session(&path, &session) {
            Ok(()) => {
                self.saved_path = Some(path.display().to_string());
                self.status = format!("Saved sim to {}", path.display());
            }
            Err(e) => self.status = format!("Save Sim failed: {e}"),
        }
    }

    fn open_sim_path(&mut self, path: &std::path::Path) {
        if self.running {
            self.stop.store(true, Ordering::Relaxed);
        }
        match load_session(path) {
            Ok(session) => self.apply_session(session),
            Err(e) => self.status = format!("Open Sim failed: {e}"),
        }
    }

    fn open_sim_dialog(&mut self) {
        let Some(path) = rfd::FileDialog::new()
            .add_filter("CanSim session", &["cansim"])
            .pick_file()
        else {
            return;
        };
        self.open_sim_path(&path);
    }

    fn keep_as_baseline(&mut self) {
        if self.result_a.is_none() {
            self.status = "Open or run a simulation before keeping it as the baseline.".into();
            return;
        }
        self.baseline_locked = true;
        self.compare = true;
        if self.config_a.is_none() {
            self.config_a = Some(self.config());
        }
        self.status = "Baseline locked. Browse B and Run, or Open 2nd Sim.".into();
    }

    fn close_compare(&mut self) {
        self.compare = false;
        self.baseline_locked = false;
        self.result_b = None;
        self.delta = None;
        self.can_b = None;
        self.path_b = None;
        self.wall_b = None;
        self.live_frame_b = None;
        self.preview_b_tex = None;
        self.view_b_tex = None;
        self.preview_key_b = None;
        self.rendered_insert_b = None;
        self.config_b = None;
        self.saved_b = false;
        self.view_stamp.clear();
        self.view_b_stamp.clear();
        if let Some(r) = &self.result_a {
            self.frame_idx = self.frame_idx.min(r.frames.len().saturating_sub(1));
            self.status = format!("DONE  {}", r.name);
        } else {
            self.status = "Compare closed.".into();
        }
    }

    fn apply_second_session(&mut self, session: SavedSession) {
        if self.result_a.is_none() {
            self.apply_session(session);
            return;
        }
        let can = session.a;
        self.can_b = Some(can.loaded_can());
        self.wall_b = can.result.wall.clone();
        self.thread_mm_b = can.barrel_insert_m * 1000.0;
        self.thread_auto_b = false;
        self.config_b = Some(session.config.clone());
        self.saved_b = true;
        self.result_b = Some(can.result);
        self.compare = true;
        self.path_b = None;
        if let (Some(a), Some(b)) = (&self.result_a, &self.result_b) {
            self.delta = Some(CompareDelta::b_minus_a(&a.metrics, &b.metrics));
        }
        self.play = false;
        self.timeline_idx = 0;
        self.play_t = 0.0;
        self.frame_idx = 0;
        self.view_stamp.clear();
        self.view_b_stamp.clear();
        let b_name = self
            .result_b
            .as_ref()
            .map(|r| r.name.as_str())
            .unwrap_or("Can B");
        self.status = format!("DONE  Comparing saved baseline with {b_name}");
    }

    fn open_second_sim_dialog(&mut self) {
        if self.result_a.is_none() {
            self.status = "Open or run Can A before loading a second saved simulation.".into();
            return;
        }
        let Some(path) = rfd::FileDialog::new()
            .add_filter("CanSim session", &["cansim"])
            .pick_file()
        else {
            return;
        };
        match load_session(&path) {
            Ok(session) => self.apply_second_session(session),
            Err(e) => self.status = format!("Open 2nd Sim failed: {e}"),
        }
    }

    fn open_two_sims_dialog(&mut self) {
        let Some(path_a) = rfd::FileDialog::new()
            .add_filter("CanSim session", &["cansim"])
            .set_title("Open baseline saved simulation")
            .pick_file()
        else {
            return;
        };
        let Some(path_b) = rfd::FileDialog::new()
            .add_filter("CanSim session", &["cansim"])
            .set_title("Open second saved simulation")
            .pick_file()
        else {
            return;
        };
        match (load_session(&path_a), load_session(&path_b)) {
            (Ok(a), Ok(b)) => {
                self.apply_session(a);
                self.apply_second_session(b);
            }
            (Err(e), _) | (_, Err(e)) => self.status = format!("Open Two Sims failed: {e}"),
        }
    }

    fn keep_baseline_run(&self) -> bool {
        self.result_a.is_some()
            && self.compare
            && (self.baseline_locked || self.path_a.is_none() || self.saved_a)
    }

    fn comparing_results(&self) -> bool {
        self.result_b.is_some()
    }

    fn slot_config(&self, slot_b: bool) -> SimConfig {
        if slot_b {
            self.config_b.clone().unwrap_or_else(|| self.config())
        } else {
            self.config_a.clone().unwrap_or_else(|| self.config())
        }
    }

    fn shared_timeline(&self) -> Vec<f64> {
        match (&self.result_a, &self.result_b) {
            (Some(a), Some(b)) => timeline_for_results(a, Some(b)),
            (Some(a), None) => timeline_for_results(a, None),
            _ => Vec::new(),
        }
    }

    fn current_play_t(&self) -> f64 {
        if self.running && self.keep_baseline_run() {
            return self
                .live_frame_b
                .as_ref()
                .or(self.live_frame.as_ref())
                .map(|f| f.t)
                .unwrap_or(0.0);
        }
        if self.comparing_results() {
            let timeline = self.shared_timeline();
            if let Some(&t) = timeline.get(self.timeline_idx.min(timeline.len().saturating_sub(1)))
            {
                return t;
            }
            return self.play_t;
        }
        self.result_a
            .as_ref()
            .and_then(|r| {
                r.frames
                    .get(self.frame_idx.min(r.frames.len().saturating_sub(1)))
            })
            .map(|f| f.t)
            .or_else(|| self.live_frame.as_ref().map(|f| f.t))
            .unwrap_or(0.0)
    }

    fn frame_a_now(&self) -> Option<CutawayFrame> {
        if let Some(r) = &self.result_a {
            if self.comparing_results() || (self.running && self.keep_baseline_run()) {
                return frame_at_time(r, self.current_play_t()).cloned();
            }
            return r
                .frames
                .get(self.frame_idx.min(r.frames.len().saturating_sub(1)))
                .cloned();
        }
        self.live_frame.clone()
    }

    fn frame_b_now(&self) -> Option<CutawayFrame> {
        if let Some(r) = &self.result_b {
            return frame_at_time(r, self.current_play_t()).cloned();
        }
        self.live_frame_b.clone()
    }

    fn slot_name(&self, slot_b: bool) -> String {
        if slot_b {
            self.can_b
                .as_ref()
                .map(|c| c.name.clone())
                .or_else(|| self.result_b.as_ref().map(|r| r.name.clone()))
                .unwrap_or_else(|| "Can B".into())
        } else {
            self.can_a
                .as_ref()
                .map(|c| c.name.clone())
                .or_else(|| self.result_a.as_ref().map(|r| r.name.clone()))
                .unwrap_or_else(|| "Can A".into())
        }
    }

    fn compare_mismatches(&self) -> Vec<cansim::compare::SettingMismatch> {
        if self.result_b.is_none() && !(self.running && self.keep_baseline_run()) {
            return Vec::new();
        }
        setting_mismatches(&self.slot_config(false), &self.slot_config(true))
    }

    fn browse(&mut self, slot_b: bool) {
        if let Some(path) = rfd::FileDialog::new()
            .add_filter("STL", &["stl"])
            .pick_file()
        {
            if slot_b {
                self.path_b = Some(path);
                self.preview_key_b = None;
                self.thread_auto_b = true;
            } else {
                self.path_a = Some(path);
                self.preview_key_a = None;
                self.thread_auto_a = true;
            }
            // Drop any in-flight preview so the newly chosen STL is the one that lands.
            self.preview_gen = self.preview_gen.wrapping_add(1);
            self.view_stamp.clear();
            self.view_b_stamp.clear();
        }
    }

    fn start_run(&mut self) {
        let baseline_only = self.keep_baseline_run();
        if baseline_only {
            let Some(path_b) = self.path_b.clone() else {
                self.status = "Load STL B to simulate against the saved baseline.".into();
                return;
            };
            self.running = true;
            self.stop = Arc::new(AtomicBool::new(false));
            self.pause = Arc::new(AtomicBool::new(false));
            self.started = Some(Instant::now());
            self.progress = 0.0;
            self.result_b = None;
            self.delta = None;
            self.live_frame_b = None;
            self.live_slot = 'B';
            self.saved_b = false;
            self.config_b = Some(self.config());
            if self.config_a.is_none() {
                self.config_a = Some(self.config());
            }
            self.view_b_tex = None;
            self.view_stamp.clear();
            self.view_b_stamp.clear();
            self.play = false;
            self.status = "Baseline held. Building mesh and solving Can B...".into();
            let (tx, rx) = mpsc::channel();
            self.rx = Some(rx);
            let mut cfg = self.config();
            cfg.barrel_insert_m = cfg.barrel_insert_b_m;
            let stop = self.stop.clone();
            let pause = self.pause.clone();
            thread::spawn(move || {
                let tx2 = tx.clone();
                let res = cansim::sim::run_simulation_paused(&path_b, &cfg, stop, pause, |p| {
                    let _ = tx2.send(WorkerMsg::Progress { slot: 'B', p });
                });
                let _ = tx.send(WorkerMsg::DoneB(res));
            });
            return;
        }
        let Some(path_a) = self.path_a.clone() else {
            self.status = "Load a suppressor STL first.".into();
            return;
        };
        self.running = true;
        self.stop = Arc::new(AtomicBool::new(false));
        self.pause = Arc::new(AtomicBool::new(false));
        self.started = Some(Instant::now());
        self.progress = 0.0;
        self.result_a = None;
        self.result_b = None;
        self.delta = None;
        self.live_frame = None;
        self.live_frame_b = None;
        self.live_slot = 'A';
        self.saved_a = false;
        self.saved_b = false;
        self.baseline_locked = false;
        self.config_a = Some(self.config());
        self.config_b = if self.compare {
            Some(self.config())
        } else {
            None
        };
        self.view_tex = None;
        self.view_b_tex = None;
        self.view_stamp.clear();
        self.view_b_stamp.clear();
        self.frame_idx = 0;
        self.timeline_idx = 0;
        self.play_t = 0.0;
        self.status = "Building mesh and starting solver...".into();
        let (tx, rx) = mpsc::channel();
        self.rx = Some(rx);
        let cfg = self.config();
        let stop = self.stop.clone();
        let pause = self.pause.clone();
        let compare = self.compare;
        let path_b = self.path_b.clone();
        thread::spawn(move || {
            if compare {
                if let Some(pb) = path_b {
                    let tx2 = tx.clone();
                    let res = run_compare(&path_a, &pb, &cfg, stop, |slot, p| {
                        let ch = if slot == "B" { 'B' } else { 'A' };
                        let _ = tx2.send(WorkerMsg::Progress { slot: ch, p });
                    });
                    let _ = tx.send(WorkerMsg::DoneCompare(res.map(|c| (c.a, c.b, c.delta))));
                } else {
                    let _ = tx.send(WorkerMsg::DoneA(Err("Compare mode needs STL B".into())));
                }
            } else {
                let tx2 = tx.clone();
                let res = cansim::sim::run_simulation_paused(&path_a, &cfg, stop, pause, |p| {
                    let _ = tx2.send(WorkerMsg::Progress { slot: 'A', p });
                });
                let _ = tx.send(WorkerMsg::DoneA(res));
            }
        });
    }

    fn poll_worker(&mut self) {
        let Some(rx) = &self.rx else { return };
        let mut done = false;
        while let Ok(msg) = rx.try_recv() {
            match msg {
                WorkerMsg::Progress { slot, p } => {
                    self.live_slot = slot;
                    let frac = (p.t / p.t_end.max(1e-9)).clamp(0.0, 1.0) as f32;
                    self.progress = if self.compare {
                        if slot == 'B' {
                            0.5 + 0.5 * frac
                        } else {
                            0.5 * frac
                        }
                    } else {
                        frac
                    };
                    if let Some(f) = p.frame {
                        if slot == 'B' {
                            self.live_frame_b = Some(f);
                        } else {
                            self.live_frame = Some(f);
                        }
                    }
                    self.status = format!(
                        "t = {:.2} ms / {:.2} ms    step {}    mic {:.0} Pa",
                        p.t * 1e3,
                        p.t_end * 1e3,
                        p.step,
                        p.mic_p
                    );
                }
                WorkerMsg::DoneA(res) => {
                    match res {
                        Ok(r) => {
                            let verb = if r.notes.contains("stopped before") {
                                "Stopped"
                            } else {
                                "Done"
                            };
                            self.status = format!("{verb} in {:.1} s. {}", r.wall_s, r.notes);
                            self.frame_idx = r.frames.len().saturating_sub(1);
                            self.play_t = r.frames.last().map(|f| f.t).unwrap_or(0.0);
                            self.result_a = Some(r);
                            self.config_a = Some(self.config());
                            self.play = true;
                        }
                        Err(e) => self.status = e,
                    }
                    done = true;
                }
                WorkerMsg::DoneB(res) => {
                    match res {
                        Ok(r) => {
                            if let Some(a) = &self.result_a {
                                let d = CompareDelta::b_minus_a(&a.metrics, &r.metrics);
                                self.status = format!(
                                    "Baseline compare done.  d peak SPL (B-A) {:+.2} dB",
                                    d.peak_spl_db
                                );
                                self.delta = Some(d);
                            } else {
                                self.status = format!("Done in {:.1} s. {}", r.wall_s, r.notes);
                            }
                            self.result_b = Some(r);
                            self.saved_b = false;
                            self.config_b = Some(self.config());
                            let timeline = self.shared_timeline();
                            self.timeline_idx = timeline.len().saturating_sub(1);
                            self.play_t = timeline.last().copied().unwrap_or(0.0);
                            self.play = true;
                        }
                        Err(e) => self.status = e,
                    }
                    done = true;
                }
                WorkerMsg::DoneCompare(res) => {
                    match res {
                        Ok((a, b, d)) => {
                            self.status =
                                format!("Compare done.  d peak SPL (B-A) {:+.2} dB", d.peak_spl_db);
                            self.frame_idx = a.frames.len().saturating_sub(1);
                            self.result_a = Some(a);
                            self.result_b = Some(b);
                            self.delta = Some(d);
                            let timeline = self.shared_timeline();
                            self.timeline_idx = timeline.len().saturating_sub(1);
                            self.play_t = timeline.last().copied().unwrap_or(0.0);
                            self.play = true;
                        }
                        Err(e) => self.status = e,
                    }
                    done = true;
                }
            }
        }
        if done {
            if self.result_a.is_some() {
                let done_status = self.status.clone();
                self.apply_slice_to_results();
                self.status = done_status;
            }
            self.running = false;
            self.rx = None;
            self.progress = 1.0;
        }
    }

    fn current_frame(&self) -> Option<&CutawayFrame> {
        if let Some(r) = &self.result_a {
            r.frames
                .get(self.frame_idx.min(r.frames.len().saturating_sub(1)))
        } else {
            self.live_frame.as_ref()
        }
    }

    fn compare_slot_title(&self, slot: char) -> String {
        let t = if slot == 'B' {
            self.frame_b_now()
                .map(|f| f.t)
                .unwrap_or(self.current_play_t())
        } else {
            self.frame_a_now()
                .map(|f| f.t)
                .unwrap_or(self.current_play_t())
        };
        let saved = if slot == 'B' {
            self.saved_b
        } else {
            self.saved_a
        };
        let role = if slot == 'B' {
            if self.saved_a || self.baseline_locked {
                "Can B"
            } else {
                "Can B"
            }
        } else if self.saved_a || self.baseline_locked {
            "Baseline"
        } else {
            "Can A"
        };
        if self.running && self.result_b.is_none() {
            if slot == 'A' && (self.saved_a || self.baseline_locked) {
                return slot_caption(
                    "Baseline",
                    &self.slot_name(false),
                    &self.slot_config(false),
                    t,
                    true,
                );
            }
            if slot == 'A' {
                if self.live_slot == 'B' {
                    return format!("CAN A   DONE   t = {:.2} ms", t * 1e3);
                }
                return format!("CAN A   RUNNING   t = {:.2} ms", t * 1e3);
            }
            if self.live_slot == 'B' || self.live_frame_b.is_some() {
                return format!(
                    "{}   RUNNING",
                    slot_caption(
                        "Can B",
                        &self.slot_name(true),
                        &self.slot_config(true),
                        t,
                        false
                    )
                );
            }
            return "CAN B   QUEUED".into();
        }
        slot_caption(
            role,
            &self.slot_name(slot == 'B'),
            &self.slot_config(slot == 'B'),
            t,
            saved,
        )
    }

    fn queued_frame(wall: &WallOverlay) -> CutawayFrame {
        frame_from_wall(wall)
    }

    fn compare_canvas_export(a: &CutawayFrame, b: &CutawayFrame) -> cansim::viz::SharedCanvas {
        cansim::viz::SharedCanvas::for_frames(a, b, 0.00010)
    }

    fn single_canvas(&self, frame: &CutawayFrame, pane_w: f32, pane_h: f32) -> SharedCanvas {
        let wall_r = self
            .result_a
            .as_ref()
            .and_then(|r| r.wall.as_ref())
            .or(self.wall_a.as_ref())
            .map(|w| w.nr as f32 * w.dr)
            .unwrap_or(0.018);
        let mic_r = self
            .result_a
            .as_ref()
            .map(|r| r.mic_r as f32)
            .unwrap_or(self.mic_mm / 1000.0);
        let r_span = single_can_view_radius(frame, wall_r, mic_r, pane_w, pane_h);
        SharedCanvas::for_frame(frame, 0.00010, 1600, r_span)
    }

    fn compare_canvas(&self, a: &CutawayFrame, b: &CutawayFrame) -> cansim::viz::SharedCanvas {
        // Match the idle preview crop: can OD plus a small exterior margin.
        // The solver frame keeps a much taller far-field, and fitting that tall
        // image into half the viewport is what shrank Compare after Run.
        let wall_r = |wall: &Option<Arc<WallOverlay>>| {
            wall.as_ref().map(|w| w.nr as f32 * w.dr).unwrap_or(0.0)
        };
        let base = cansim::viz::SharedCanvas::for_frames_capped(a, b, 0.00010, 1600);
        let r_span =
            (wall_r(&self.wall_a).max(wall_r(&self.wall_b)).max(0.018) + 0.002).min(base.r_span);
        base.with_radial_span(r_span)
    }

    fn overlay_for(&self, title: &str) -> SceneOverlay {
        let slot_b = title.contains('B');
        let result = if slot_b {
            self.result_b.as_ref()
        } else {
            self.result_a.as_ref()
        };
        let (mic_z, mic_r, wave_t, wave_p) = if let Some(r) = result {
            (
                r.mic_z as f32,
                r.mic_r as f32,
                r.trace.t.clone(),
                r.trace.p_mic.clone(),
            )
        } else {
            (f32::NAN, f32::NAN, Vec::new(), Vec::new())
        };
        let wall = if slot_b {
            self.result_b
                .as_ref()
                .and_then(|r| r.wall.clone())
                .or_else(|| self.wall_b.clone())
        } else {
            self.result_a
                .as_ref()
                .and_then(|r| r.wall.clone())
                .or_else(|| self.wall_a.clone())
        };
        SceneOverlay {
            title: format!(
                "{title}   {}",
                slice_angle_label(self.slice, self.slice_angle_deg)
            ),
            mic_z,
            mic_r,
            wave_t,
            wave_p,
            min_width: 960,
            wall,
            colorbar_caption: String::new(),
            compact: false,
            hud: true,
            canvas: None,
            // Keep the live texture near the viewport size. Export still renders finer.
            max_field_w: 1600,
            three_panel: self.three_panel.sanitize(),
            blast_z0: result.map(|r| r.blast_z0).unwrap_or_else(|| {
                if self.mode == SimMode::Full3D {
                    self.can_a
                        .as_ref()
                        .or(self.can_b.as_ref())
                        .map(|can| {
                            cansim::mesh::blast_zone_start_z(
                                can.bbox.max[2],
                                self.mic_mm / 1000.0,
                            )
                        })
                        .unwrap_or(f32::NAN)
                } else {
                    f32::NAN
                }
            }),
            body_shell_r: result.map(|r| r.body_shell_r).unwrap_or_else(|| {
                if self.mode == SimMode::Full3D {
                    self.can_a
                        .as_ref()
                        .or(self.can_b.as_ref())
                        .map(|can| cansim::mesh::body_shell_radius_m(can.od))
                        .unwrap_or(0.0)
                } else {
                    0.0
                }
            }),
        }
    }

    fn view_mode_key(&self) -> String {
        if self.cmap == ColorMap::ThreePanel {
            format!("{}|{}", self.cmap.label(), self.three_panel.cache_key())
        } else {
            self.cmap.label().to_string()
        }
    }

    fn texture_from_rgb(ctx: &egui::Context, name: &str, img: &image::RgbImage) -> TextureHandle {
        let size = [img.width() as usize, img.height() as usize];
        let mut pixels = Vec::with_capacity(size[0] * size[1]);
        for p in img.pixels() {
            pixels.push(egui::Color32::from_rgb(p[0], p[1], p[2]));
        }
        ctx.load_texture(name, ColorImage { size, pixels }, TextureOptions::LINEAR)
    }
}

fn reusable_can(
    can: Option<&LoadedCan>,
    cached: Option<&PreviewCacheKey>,
    next: Option<&PreviewCacheKey>,
) -> Option<LoadedCan> {
    let can = can?;
    if can.tris.is_empty() {
        return None;
    }
    let cached = cached?;
    let next = next?;
    if cached.path == next.path && cached.flip == next.flip && cached.axis == next.axis {
        Some(can.clone())
    } else {
        None
    }
}

fn build_preview_slot(
    path: &std::path::Path,
    loaded: Option<LoadedCan>,
    cached_cutaway: Option<Arc<WallOverlay>>,
    cutaway_key: &str,
    orient: &OrientOptions,
    slice: SliceMode,
    slice_angle: f32,
    bore: f32,
    cfg: &SimConfig,
    insert_m: f32,
) -> Result<PreviewSlot, String> {
    let can = match loaded {
        Some(can) if !can.tris.is_empty() => can,
        _ => load_can(path, orient)?,
    };
    let insert = if insert_m < 0.0 {
        cansim::mesh::detect_barrel_insert_m(&can)
    } else {
        cansim::mesh::clamp_barrel_insert_m(insert_m)
    };
    // 2D and 3D both draw the crisp STL cutaway. 3D uses the midplane that
    // matches the solver slice so the idle preview and the live frame agree.
    // Thread edits reuse the cached unseated slice and only reseat the barrel.
    let wall_mode = wall_slice_for(cfg.mode, slice);
    let cutaway = match cached_cutaway {
        Some(cut) if cut.solid.len() == cut.nz * cut.nr => cut,
        _ => Arc::new(cansim::walls::build_wall_cutaway(
            &can, wall_mode, bore, slice_angle,
        )),
    };
    let mut seated = (*cutaway).clone();
    cansim::walls::seat_wall_overlay(&mut seated, &can, bore, insert);
    let wall = Arc::new(seated);
    let frame = frame_from_wall(&wall);
    let mut overlay = SceneOverlay::default();
    overlay.title = format!(
        "{}   Cutaway preview   {}",
        can.name,
        slice_angle_label(slice, slice_angle)
    );
    overlay.wall = Some(wall.clone());
    let image = render_scene(&frame, ColorMap::OpenFoamPro, true, &overlay);
    Ok(PreviewSlot {
        can,
        wall: Some(wall),
        cutaway: Some(cutaway),
        cutaway_key: cutaway_key.to_string(),
        image,
        insert_m: insert,
    })
}

fn stack_png(a: &image::RgbImage, b: &image::RgbImage) -> image::RgbImage {
    let w = a.width().max(b.width());
    let h = a.height() + b.height() + 8;
    let mut img = image::RgbImage::from_pixel(w, h, image::Rgb([0x14, 0x14, 0x14]));
    for y in 0..a.height() {
        for x in 0..a.width() {
            img.put_pixel(x, y, *a.get_pixel(x, y));
        }
    }
    let y0 = a.height() + 8;
    for y in 0..b.height() {
        for x in 0..b.width() {
            img.put_pixel(x, y0 + y, *b.get_pixel(x, y));
        }
    }
    img
}

const TOOLTIP_FILL: Color32 = Color32::from_rgb(0x12, 0x12, 0x12);
const TOOLTIP_STROKE: Color32 = Color32::from_rgb(0x8A, 0xB4, 0xD6);
const TOOLTIP_TEXT: Color32 = Color32::from_rgb(0xF7, 0xF7, 0xF7);

trait HoverTip {
    fn hover_tip(self, text: impl AsRef<str>) -> Self;
}

impl HoverTip for egui::Response {
    fn hover_tip(self, text: impl AsRef<str>) -> Self {
        let text = text.as_ref().to_owned();
        self.on_hover_ui(move |ui| {
            ui.set_max_width(ui.spacing().tooltip_width);
            ui.spacing_mut().item_spacing.y = 6.0;
            ui.add(
                egui::Label::new(
                    RichText::new(text)
                        .size(15.0)
                        .color(TOOLTIP_TEXT)
                        .line_height(Some(21.0)),
                )
                .wrap(),
            );
        })
    }
}

fn apply_theme(ctx: &egui::Context) {
    let mut style = (*ctx.style()).clone();
    style.visuals = egui::Visuals::dark();
    style.visuals.dark_mode = true;
    style.visuals.override_text_color = Some(TEXT_PRIMARY);
    style.visuals.panel_fill = BG_DARK;
    style.visuals.window_fill = TOOLTIP_FILL;
    style.visuals.window_stroke = Stroke::new(1.5_f32, TOOLTIP_STROKE);
    style.visuals.extreme_bg_color = BG_INPUT;
    style.visuals.faint_bg_color = BG_CARD;
    style.visuals.widgets.noninteractive.bg_fill = BG_CARD;
    style.visuals.widgets.noninteractive.fg_stroke = Stroke::new(1.0_f32, TEXT_SECONDARY);
    style.visuals.widgets.inactive.bg_fill = Color32::from_rgb(0x4A, 0x4A, 0x4A);
    style.visuals.widgets.inactive.weak_bg_fill = BG_INPUT;
    style.visuals.widgets.inactive.fg_stroke = Stroke::new(1.0_f32, TEXT_PRIMARY);
    style.visuals.widgets.hovered.bg_fill = BG_CARD_HOVER;
    style.visuals.slider_trailing_fill = true;
    style.visuals.selection.bg_fill = ACCENT;
    style.visuals.widgets.hovered.fg_stroke = Stroke::new(1.0_f32, TEXT_PRIMARY);
    style.visuals.widgets.active.bg_fill = ACCENT;
    style.visuals.widgets.active.fg_stroke = Stroke::new(1.0_f32, Color32::WHITE);
    style.visuals.selection.bg_fill = ACCENT;
    style.visuals.widgets.inactive.rounding = Rounding::same(6.0);
    style.visuals.widgets.hovered.rounding = Rounding::same(6.0);
    style.visuals.widgets.active.rounding = Rounding::same(6.0);
    style.visuals.window_rounding = Rounding::same(8.0);
    style.visuals.menu_rounding = Rounding::same(8.0);
    style.spacing.item_spacing = Vec2::new(8.0, 6.0);
    style.spacing.button_padding = Vec2::new(10.0, 6.0);
    style.spacing.tooltip_width = 540.0;
    style.spacing.menu_margin = Margin::symmetric(14.0, 12.0);
    style.text_styles.insert(
        egui::TextStyle::Heading,
        FontId::new(18.0, FontFamily::Proportional),
    );
    style.text_styles.insert(
        egui::TextStyle::Body,
        FontId::new(13.0, FontFamily::Proportional),
    );
    style.text_styles.insert(
        egui::TextStyle::Small,
        FontId::new(11.0, FontFamily::Proportional),
    );
    ctx.set_style(style);
}

fn card(ui: &mut egui::Ui, title: &str, add: impl FnOnce(&mut egui::Ui)) {
    Frame::none()
        .fill(BG_CARD)
        .stroke(Stroke::new(1.0_f32, BORDER))
        .rounding(Rounding::same(8.0))
        .inner_margin(Margin {
            left: 12.0,
            right: 12.0,
            top: 10.0,
            bottom: 12.0,
        })
        .show(ui, |ui| {
            ui.label(
                RichText::new(title.to_uppercase())
                    .size(11.0)
                    .color(TEXT_SECONDARY)
                    .strong(),
            );
            ui.add_space(6.0);
            add(ui);
        });
    ui.add_space(8.0);
}

fn accent_button(ui: &mut egui::Ui, label: &str) -> egui::Response {
    ui.add(
        egui::Button::new(RichText::new(label).color(Color32::WHITE).strong())
            .fill(ACCENT)
            .stroke(Stroke::NONE)
            .rounding(Rounding::same(6.0))
            .min_size(Vec2::new(0.0, 32.0)),
    )
}

fn ghost_button(ui: &mut egui::Ui, label: &str) -> egui::Response {
    ui.add(
        egui::Button::new(RichText::new(label).color(TEXT_PRIMARY))
            .fill(BG_MEDIUM)
            .stroke(Stroke::new(1.0_f32, BORDER))
            .rounding(Rounding::same(6.0))
            .min_size(Vec2::new(0.0, 28.0)),
    )
}

fn muted_button(ui: &mut egui::Ui, label: &str) -> egui::Response {
    ui.add(
        egui::Button::new(RichText::new(label).color(TEXT_SECONDARY).size(12.0))
            .fill(BG_CARD)
            .stroke(Stroke::new(1.0_f32, BORDER))
            .rounding(Rounding::same(6.0))
            .min_size(Vec2::new(0.0, 24.0)),
    )
}

fn full_width_button(ui: &mut egui::Ui, button: egui::Button<'_>) -> egui::Response {
    ui.add_sized(Vec2::new(ui.available_width(), 30.0), button)
}

fn field_label(ui: &mut egui::Ui, text: &str, tip: &str) {
    ui.label(RichText::new(text).size(11.0).color(TEXT_SECONDARY))
        .hover_tip(tip);
}

fn filename_chip(ui: &mut egui::Ui, path: Option<&PathBuf>, empty: &str) {
    let (text, tip, color) = match path {
        Some(p) => {
            let name = p
                .file_name()
                .and_then(|s| s.to_str())
                .unwrap_or("STL")
                .to_string();
            (name, p.display().to_string(), TEXT_PRIMARY)
        }
        None => (empty.to_string(), empty.to_string(), TEXT_MUTED),
    };
    let width = ui.available_width().max(48.0);
    Frame::none()
        .fill(BG_INPUT)
        .stroke(Stroke::new(1.0_f32, BORDER))
        .rounding(Rounding::same(6.0))
        .inner_margin(Margin::symmetric(8.0, 5.0))
        .show(ui, |ui| {
            ui.set_min_width((width - 16.0).max(32.0));
            ui.set_max_width((width - 16.0).max(32.0));
            ui.add(egui::Label::new(RichText::new(text).size(11.0).color(color)).truncate())
                .hover_tip(tip);
        });
}

fn thread_depth_controls(
    ui: &mut egui::Ui,
    label: &str,
    value_mm: &mut f32,
    auto: &mut bool,
    preview_key: &mut Option<cansim::idle::PreviewCacheKey>,
    tip: &str,
) {
    let before = *value_mm;
    ui.horizontal(|ui| {
        ui.add_sized(
            Vec2::new(58.0, 22.0),
            egui::Label::new(RichText::new(label).size(12.0).color(TEXT_SECONDARY)),
        )
        .hover_tip(tip);
        let readout_w = 72.0;
        let slider_w = (ui.available_width() - readout_w - 6.0).max(72.0);
        ui.spacing_mut().slider_width = slider_w;
        ui.add(egui::Slider::new(value_mm, 0.0..=35.0).show_value(false))
            .hover_tip(tip);
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            ui.add(
                egui::DragValue::new(value_mm)
                    .range(0.0..=35.0)
                    .speed(0.1)
                    .suffix(" mm")
                    .max_decimals(1)
                    // Commit on Enter or focus loss. Live keystrokes would reseat
                    // the barrel at partial values such as 2 mm while typing 20.
                    .update_while_editing(false)
                    .custom_parser(|text| parse_thread_mm(text).map(|mm| mm as f64)),
            )
            .hover_tip("Type the exact barrel insertion depth in millimetres.");
        });
    });
    ui.horizontal_wrapped(|ui| {
        ui.add_space(58.0);
        let auto_btn = if *auto {
            ui.selectable_label(true, "Auto")
        } else {
            ui.small_button("Auto")
        };
        if auto_btn
            .hover_tip("Measure the thread shoulder from the STL again.")
            .clicked()
        {
            *auto = true;
            *preview_key = None;
        }
        if ui
            .small_button("Flush")
            .hover_tip("Seat the barrel on the rear face.")
            .clicked()
        {
            *value_mm = 0.0;
            *auto = false;
            *preview_key = None;
        }
        if ui
            .small_button("1/2×28")
            .hover_tip("Typical 1/2×28 engagement, about 12.7 mm.")
            .clicked()
        {
            *value_mm = 12.7;
            *auto = false;
            *preview_key = None;
        }
        if ui
            .small_button("5/8×24")
            .hover_tip("Typical 5/8×24 engagement, about 16 mm.")
            .clicked()
        {
            *value_mm = 16.0;
            *auto = false;
            *preview_key = None;
        }
    });
    if (*value_mm - before).abs() > 0.01 {
        *auto = false;
        *preview_key = None;
    }
}

fn setting_slider(
    ui: &mut egui::Ui,
    label: &str,
    value: &mut f32,
    range: std::ops::RangeInclusive<f32>,
    readout: &str,
    tip: &str,
) {
    ui.horizontal(|ui| {
        ui.add_sized(
            Vec2::new(58.0, 22.0),
            egui::Label::new(RichText::new(label).size(12.0).color(TEXT_SECONDARY)),
        )
        .hover_tip(tip);
        let readout_w = 62.0;
        let slider_w = (ui.available_width() - readout_w - 6.0).max(72.0);
        ui.spacing_mut().slider_width = slider_w;
        ui.add(egui::Slider::new(value, range).show_value(false))
            .hover_tip(tip);
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            ui.label(RichText::new(readout).size(12.0).color(TEXT_PRIMARY));
        });
    });
}

fn solver_hint(mode: SimMode, quality: Quality, slice: SliceMode) -> String {
    let mode_txt = match mode {
        SimMode::Axisymmetric => "2D Axi",
        SimMode::Full3D => "3D",
    };
    let detail = match (mode, quality) {
        (SimMode::Axisymmetric, Quality::Fast) => "quickest ranking (~seconds)",
        (SimMode::Axisymmetric, Quality::Standard) => "default balance of speed and detail",
        (SimMode::Axisymmetric, Quality::High) => "finer 2D mesh",
        (SimMode::Axisymmetric, Quality::Ultra) => "fine 2D mesh",
        (SimMode::Axisymmetric, Quality::Max) => "finest 2D mesh",
        (SimMode::Full3D, Quality::Fast) => "captures asymmetric baffles and clips, coarser grid",
        (SimMode::Full3D, Quality::Standard) => "captures asymmetric baffles and clips",
        (SimMode::Full3D, Quality::High) => "captures asymmetric baffles and clips, finer 3D grid",
        (SimMode::Full3D, Quality::Ultra) => "very fine 3D grid, GPU preferred",
        (SimMode::Full3D, Quality::Max) => "finest 3D grid, GPU preferred",
    };
    let slice_txt = if slice == SliceMode::AzimuthalAverage {
        " · azimuthal wall average"
    } else {
        ""
    };
    format!("{mode_txt} · {} — {detail}{slice_txt}", quality.label())
}

fn mic_angle_note(deg: f32) -> &'static str {
    if deg <= 5.0 {
        "0° = straight downrange in the jet"
    } else if deg >= 85.0 {
        "90° = side of muzzle"
    } else {
        "Between the jet and the side of the muzzle"
    }
}

fn status_pill(ui: &mut egui::Ui, text: &str, color: Color32) {
    Frame::none()
        .fill(BG_INPUT)
        .stroke(Stroke::new(1.0_f32, color))
        .rounding(Rounding::same(10.0))
        .inner_margin(Margin::symmetric(8.0, 3.0))
        .show(ui, |ui| {
            ui.label(RichText::new(text).size(11.0).color(color).strong());
        });
}

impl eframe::App for CanSimApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        if !self.theme_ready {
            apply_theme(ctx);
            self.theme_ready = true;
        }
        self.poll_worker();
        self.poll_preview(ctx);
        self.poll_export();
        self.refresh_preview();

        ctx.input(|i| {
            if let Some(f) = i.raw.dropped_files.first() {
                if let Some(path) = &f.path {
                    let ext = path.extension().and_then(|e| e.to_str()).unwrap_or("");
                    if ext.eq_ignore_ascii_case("cansim") {
                        if self.result_a.is_some() {
                            match load_session(path) {
                                Ok(session) => self.apply_second_session(session),
                                Err(e) => self.status = format!("Open 2nd Sim failed: {e}"),
                            }
                        } else {
                            self.open_sim_path(path);
                        }
                    } else if ext.eq_ignore_ascii_case("stl") {
                        if self.path_a.is_none() || !self.compare {
                            self.path_a = Some(path.clone());
                            self.thread_auto_a = true;
                        } else if self.path_b.is_none() {
                            self.path_b = Some(path.clone());
                            self.thread_auto_b = true;
                        } else {
                            self.path_a = Some(path.clone());
                            self.thread_auto_a = true;
                        }
                    }
                }
            }
        });
        if ctx.input(|i| !i.raw.dropped_files.is_empty()) {
            self.invalidate_preview();
        }
        if self.help_open && ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            self.help_open = false;
        }

        if self.play {
            self.play_speed = cansim::playback::clamp_play_speed(self.play_speed);
            let dt = self.last_tick.elapsed().as_secs_f32();
            if dt > cansim::playback::live_frame_interval_s(self.play_speed) {
                if self.comparing_results() {
                    let timeline = self.shared_timeline();
                    if !timeline.is_empty() {
                        self.timeline_idx += 1;
                        if self.timeline_idx >= timeline.len() {
                            if self.loop_play {
                                self.timeline_idx = 0;
                            } else {
                                self.timeline_idx = timeline.len() - 1;
                                self.play = false;
                            }
                        }
                        self.play_t = timeline[self.timeline_idx];
                        if let Some(r) = &self.result_a {
                            self.frame_idx = cansim::compare::frame_index_at_time(
                                &cansim::compare::frame_times(r),
                                self.play_t,
                            );
                        }
                    }
                } else if let Some(r) = &self.result_a {
                    if !r.frames.is_empty() {
                        self.frame_idx += 1;
                        if self.frame_idx >= r.frames.len() {
                            if self.loop_play {
                                self.frame_idx = 0;
                            } else {
                                self.frame_idx = r.frames.len() - 1;
                                self.play = false;
                            }
                        }
                        self.play_t = r.frames[self.frame_idx].t;
                    }
                }
                self.last_tick = Instant::now();
            }
        }

        egui::TopBottomPanel::top("header")
            .exact_height(52.0)
            .frame(Frame::none().fill(BG_MEDIUM).inner_margin(Margin {
                left: 16.0,
                right: 28.0,
                top: 8.0,
                bottom: 8.0,
            }))
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new(cansim::app_title())
                            .size(20.0)
                            .color(TEXT_PRIMARY)
                            .strong(),
                    );
                    ui.label(
                        RichText::new("Suppressor muzzle-blast CFD")
                            .size(12.0)
                            .color(TEXT_SECONDARY),
                    );
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.add_space(12.0);
                        if self.running {
                            status_pill(ui, "RUNNING", STATUS_WARN);
                        } else if self.result_a.is_some() {
                            status_pill(ui, "DONE", STATUS_GOOD);
                        } else {
                            status_pill(ui, "IDLE", TEXT_MUTED);
                        }
                        ui.add_space(8.0);
                        ui.label(
                            RichText::new(cansim::euler3d_gpu::backend_label())
                                .size(11.0)
                                .color(TEXT_SECONDARY),
                        )
                        .hover_tip("3D solve backend. Uses a GPU when a compatible adapter is present, otherwise the CPU.");
                        ui.add_space(8.0);
                        if ghost_button(ui, "? Help")
                            .hover_tip("Open the CanSim Help and Settings Guide. Esc closes it.")
                            .clicked()
                        {
                            self.help_open = true;
                        }
                        ui.add_space(10.0);
                        // Status takes only the width left in the header, and
                        // truncates with a tooltip instead of running off the edge.
                        let status_w = ui.available_width().clamp(48.0, 560.0);
                        let status = RichText::new(&self.status).size(12.0).color(TEXT_PRIMARY);
                        ui.add_sized(
                            Vec2::new(status_w, 18.0),
                            egui::Label::new(status).truncate(),
                        )
                        .hover_tip(&self.status);
                    });
                });
            });

        let sidebar = egui::SidePanel::left("controls")
            .resizable(true)
            .default_width(self.sidebar_width)
            .min_width(cansim::layout::SIDEBAR_MIN)
            .max_width(
                cansim::layout::SIDEBAR_MAX
                    .min((ctx.screen_rect().width() - 320.0).max(cansim::layout::SIDEBAR_MIN)),
            )
            .frame(Frame::none().fill(BG_MEDIUM).inner_margin(Margin::same(10.0)))
            .show(ctx, |ui| {
                ui.set_max_width(ui.available_width());
                ui.horizontal(|ui| {
                    let half = ((ui.available_width() - 8.0) * 0.5).max(80.0);
                    if ui
                        .add_sized(
                            Vec2::new(half, 28.0),
                            egui::Button::new(RichText::new("Save Sim").color(TEXT_PRIMARY))
                                .fill(BG_CARD)
                                .stroke(Stroke::new(1.0_f32, BORDER))
                                .rounding(Rounding::same(6.0)),
                        )
                        .hover_tip("Save the finished single or Compare run as a .cansim file, including frames, waveforms, metrics, and the crisp wall mask.")
                        .clicked()
                    {
                        self.save_sim_dialog();
                    }
                    if ui
                        .add_sized(
                            Vec2::new(half, 28.0),
                            egui::Button::new(RichText::new("Open Sim").color(TEXT_PRIMARY))
                                .fill(BG_CARD)
                                .stroke(Stroke::new(1.0_f32, BORDER))
                                .rounding(Rounding::same(6.0)),
                        )
                        .hover_tip("Open a saved .cansim file and inspect the frames, charts, and exports without running the solver again.")
                        .clicked()
                    {
                        self.open_sim_dialog();
                    }
                });
                ui.add_space(4.0);
                ui.horizontal(|ui| {
                    let half = ((ui.available_width() - 8.0) * 0.5).max(80.0);
                    if ui
                        .add_sized(
                            Vec2::new(half, 26.0),
                            egui::Button::new(RichText::new("Open 2nd Sim").color(TEXT_PRIMARY).size(12.0))
                                .fill(BG_CARD)
                                .stroke(Stroke::new(1.0_f32, BORDER))
                                .rounding(Rounding::same(6.0)),
                        )
                        .hover_tip("Load a second saved .cansim into Can B and compare it with the current baseline, aligned by simulation time.")
                        .clicked()
                    {
                        self.open_second_sim_dialog();
                    }
                    if ui
                        .add_sized(
                            Vec2::new(half, 26.0),
                            egui::Button::new(RichText::new("Open Two Sims").color(TEXT_PRIMARY).size(12.0))
                                .fill(BG_CARD)
                                .stroke(Stroke::new(1.0_f32, BORDER))
                                .rounding(Rounding::same(6.0)),
                        )
                        .hover_tip("Open two saved .cansim files and compare them side by side without solving again.")
                        .clicked()
                    {
                        self.open_two_sims_dialog();
                    }
                });
                if self.result_a.is_some() {
                    ui.add_space(4.0);
                    ui.horizontal(|ui| {
                        let half = ((ui.available_width() - 8.0) * 0.5).max(80.0);
                        if ui
                            .add_sized(
                                Vec2::new(half, 26.0),
                                egui::Button::new(
                                    RichText::new(if self.baseline_locked {
                                        "Baseline locked"
                                    } else {
                                        "Keep Baseline"
                                    })
                                    .color(TEXT_PRIMARY)
                                    .size(12.0),
                                )
                                .fill(if self.baseline_locked { ACCENT_DARK } else { BG_CARD })
                                .stroke(Stroke::new(1.0_f32, BORDER))
                                .rounding(Rounding::same(6.0)),
                            )
                            .hover_tip("Hold the current Can A result. The next Run solves only Can B and matches the saved frames to the live timestamp.")
                            .clicked()
                        {
                            self.keep_as_baseline();
                        }
                        if ui
                            .add_enabled_ui(self.compare || self.result_b.is_some(), |ui| {
                                ui.add_sized(
                                    Vec2::new(half, 26.0),
                                    egui::Button::new(RichText::new("Close Compare").color(TEXT_PRIMARY).size(12.0))
                                        .fill(BG_CARD)
                                        .stroke(Stroke::new(1.0_f32, BORDER))
                                        .rounding(Rounding::same(6.0)),
                                )
                            })
                            .inner
                            .hover_tip("Leave comparison mode and return to the single-can view. Can A stays loaded.")
                            .clicked()
                        {
                            self.close_compare();
                        }
                    });
                }
                ui.add_space(8.0);

                // Keep Run / Stop, the progress bar, and elapsed / ETA pinned
                // above the bottom of the sidebar at every window height.
                let dock_h = 104.0;
                let scroll_h = (ui.available_height() - dock_h).max(120.0);
                egui::ScrollArea::vertical()
                    .id_salt("settings_scroll")
                    .max_height(scroll_h)
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        // Keep cards inside the panel. A min width equal to the
                        // outer sidebar, plus the scrollbar, used to grow the
                        // panel past its clip rect and leave a black gap.
                        let content_w = ui.available_width();
                        ui.set_min_width(content_w);
                        ui.set_max_width(content_w);
                                Frame::none()
                                    .fill(BG_CARD)
                                    .stroke(Stroke::new(1.0_f32, BORDER))
                                    .rounding(Rounding::same(8.0))
                                    .inner_margin(Margin {
                                        left: 12.0,
                                        right: 12.0,
                                        top: 10.0,
                                        bottom: 12.0,
                                    })
                                    .show(ui, |ui| {
                                        ui.horizontal(|ui| {
                                            ui.label(
                                                RichText::new("1. GEOMETRY")
                                                    .size(11.0)
                                                    .color(TEXT_SECONDARY)
                                                    .strong(),
                                            );
                                            ui.with_layout(
                                                egui::Layout::right_to_left(egui::Align::Center),
                                                |ui| {
                                                    if muted_button(ui, "Reset")
                                                        .hover_tip("Clear loaded cans and results.")
                                                        .clicked()
                                                    {
                                                        self.reset_all();
                                                    }
                                                },
                                            );
                                        });
                                        ui.add_space(8.0);
                                        field_label(
                                            ui,
                                            "Can A",
                                            "Primary suppressor. Load an STL, then confirm the breech is on the left.",
                                        );
                                        if accent_button(ui, "Browse A")
                                            .hover_tip("Load the primary suppressor STL. CanSim orients the breech to the left and the muzzle to the right.")
                                            .clicked()
                                        {
                                            self.browse(false);
                                        }
                                        filename_chip(ui, self.path_a.as_ref(), "No STL loaded");
                                        ui.add_space(4.0);
                                        ui.checkbox(&mut self.compare, "Compare A vs B")
                                            .hover_tip("Show Can A and Can B together. Use the same ammo, barrel, mic distance, and mic angle so the relative dB difference is meaningful.");
                                        if self.compare {
                                            ui.add_space(4.0);
                                            field_label(
                                                ui,
                                                "Can B",
                                                "Second suppressor for the side-by-side comparison.",
                                            );
                                            if ghost_button(ui, "Browse B")
                                                .hover_tip("Load a second suppressor STL so both cans can be screened side by side.")
                                                .clicked()
                                            {
                                                self.compare = true;
                                                self.browse(true);
                                            }
                                            filename_chip(ui, self.path_b.as_ref(), "No STL loaded");
                                        }
                                        ui.add_space(8.0);
                                        field_label(
                                            ui,
                                            "Orientation",
                                            "Fix a reversed or sideways STL before Run. The blast must enter at the breech and leave at the muzzle.",
                                        );
                                        ui.horizontal(|ui| {
                                            ui.label(RichText::new("Axis").color(TEXT_SECONDARY).size(12.0))
                                                .hover_tip("Choose which STL axis is the bore. Auto uses the longest bounding-box axis.");
                                            if ui
                                                .selectable_label(self.axis_override.is_none(), "Auto")
                                                .hover_tip("Detect the bore axis automatically from the longest STL dimension.")
                                                .clicked()
                                            {
                                                self.axis_override = None;
                                                self.thread_auto_a = true;
                                                self.thread_auto_b = true;
                                                self.invalidate_preview();
                                            }
                                            for (i, name) in [(0, "X"), (1, "Y"), (2, "Z")] {
                                                if ui
                                                    .selectable_label(self.axis_override == Some(i), name)
                                                    .hover_tip(format!(
                                                        "Force the suppressor bore to follow the STL {name} axis."
                                                    ))
                                                    .clicked()
                                                {
                                                    self.axis_override = Some(i);
                                                    self.thread_auto_a = true;
                                                    self.thread_auto_b = true;
                                                    self.invalidate_preview();
                                                }
                                            }
                                        });
                                        ui.add_space(4.0);
                                        if full_width_button(
                                            ui,
                                            egui::Button::new(
                                                RichText::new("Flip Breech / Muzzle").color(TEXT_PRIMARY),
                                            )
                                            .fill(BG_MEDIUM)
                                            .stroke(Stroke::new(1.0_f32, BORDER))
                                            .rounding(Rounding::same(6.0)),
                                        )
                                        .hover_tip("Swap the ends if the cutaway shows the muzzle on the left. The blast must enter at the breech and exit at the muzzle.")
                                        .clicked()
                                        {
                                            self.flip = !self.flip;
                                            self.thread_auto_a = true;
                                            self.thread_auto_b = true;
                                            self.invalidate_preview();
                                        }
                                    ui.add_space(4.0);
                                    ui.horizontal_wrapped(|ui| {
                                        ui.label(RichText::new("Bore").color(TEXT_SECONDARY).size(12.0))
                                            .hover_tip("Auto fits the baffle-hole axis. Outer center keeps the bounding-box center. Manual shifts by X and Y from that outer center.");
                                        if ui.selectable_label(matches!(self.bore_axis, cansim::mesh::BoreAxisMode::Auto), "Auto").clicked() {
                                            self.bore_axis = cansim::mesh::BoreAxisMode::Auto;
                                            self.invalidate_preview();
                                        }
                                        if ui.selectable_label(matches!(self.bore_axis, cansim::mesh::BoreAxisMode::OuterCenter), "Outer center").clicked() {
                                            self.bore_axis = cansim::mesh::BoreAxisMode::OuterCenter;
                                            self.invalidate_preview();
                                        }
                                        if ui.selectable_label(matches!(self.bore_axis, cansim::mesh::BoreAxisMode::Manual { .. }), "Manual").clicked() {
                                            self.bore_axis = cansim::mesh::BoreAxisMode::Manual {
                                                x_m: self.bore_manual_x_mm / 1000.0,
                                                y_m: self.bore_manual_y_mm / 1000.0,
                                            };
                                            self.invalidate_preview();
                                        }
                                    });
                                    if matches!(self.bore_axis, cansim::mesh::BoreAxisMode::Manual { .. }) {
                                        ui.horizontal(|ui| {
                                            ui.label("X mm");
                                            if ui.add(egui::DragValue::new(&mut self.bore_manual_x_mm).speed(0.05).range(-20.0..=20.0)).changed() {
                                                self.bore_axis = cansim::mesh::BoreAxisMode::Manual {
                                                    x_m: self.bore_manual_x_mm / 1000.0,
                                                    y_m: self.bore_manual_y_mm / 1000.0,
                                                };
                                                self.invalidate_preview();
                                            }
                                            ui.label("Y mm");
                                            if ui.add(egui::DragValue::new(&mut self.bore_manual_y_mm).speed(0.05).range(-20.0..=20.0)).changed() {
                                                self.bore_axis = cansim::mesh::BoreAxisMode::Manual {
                                                    x_m: self.bore_manual_x_mm / 1000.0,
                                                    y_m: self.bore_manual_y_mm / 1000.0,
                                                };
                                                self.invalidate_preview();
                                            }
                                        });
                                    }
                                    if let Some(can) = self.can_a.as_ref() {
                                        ui.label(
                                            RichText::new(format!(
                                                "Bore offset {:.2} mm",
                                                can.bore_offset_mm()
                                            ))
                                            .size(12.0)
                                            .color(TEXT_SECONDARY),
                                        )
                                        .hover_tip("Distance from the outer bounding-box center to the bore axis used for the slice, threads, and bullet.");
                                    }
                                    });
                                ui.add_space(8.0);

                                card(ui, "2. Ballistics", |ui| {
                                    field_label(
                                        ui,
                                        "Load / Caliber",
                                        "Sets a realistic muzzle uncorking pressure, propellant gas temperature, and blowdown decay for the selected cartridge.",
                                    );
                                    egui::ComboBox::from_id_salt("ammo")
                                        .selected_text(self.ammo.label())
                                        .width(ui.available_width())
                                        .show_ui(ui, |ui| {
                                            for a in AmmoPreset::ALL {
                                                ui.selectable_value(&mut self.ammo, a, a.label());
                                            }
                                        })
                                        .response
                                        .hover_tip("Sets a realistic muzzle uncorking pressure, propellant gas temperature, and blowdown decay for the selected cartridge.");
                                    ui.add_space(4.0);
                                    let barrel_txt = format!("{:.1} in", self.barrel_in);
                                    setting_slider(
                                        ui,
                                        "Barrel",
                                        &mut self.barrel_in,
                                        3.0..=20.0,
                                        &barrel_txt,
                                        "Shorter barrel: higher uncorking pressure and a sharper blast. Longer barrel: lower uncorking pressure as the gas has more time to expand.",
                                    );
                                    ui.add_space(4.0);
                                    let thread_label = if self.compare { "Thread A" } else { "Thread" };
                                    thread_depth_controls(
                                        ui,
                                        thread_label,
                                        &mut self.thread_mm_a,
                                        &mut self.thread_auto_a,
                                        &mut self.preview_key_a,
                                        "Barrel insertion: how far the cylindrical barrel seats into the rear threads. CanSim measures the thread shoulder from the STL. The muzzle, blast chamber, and bullet start sit at this depth. Type a millimetre value, drag the slider, or pick a preset. The cutaway preview updates before Run.",
                                    );
                                    if self.compare {
                                        ui.add_space(4.0);
                                        thread_depth_controls(
                                            ui,
                                            "Thread B",
                                            &mut self.thread_mm_b,
                                            &mut self.thread_auto_b,
                                            &mut self.preview_key_b,
                                            "Barrel insertion for Can B. Measured from that STL, and editable before Run.",
                                        );
                                    }
                                    ui.add_space(4.0);
                                    ui.checkbox(&mut self.simulate_bullet, "Simulate bullet")
                                        .hover_tip("On by default. The bullet plugs each baffle bore as it passes, so gas is driven sideways into the chamber, and the nose pushes a precursor wave ahead of it. Turn this off for a gas-only run that matches older versions.");
                                    if self.ammo == AmmoPreset::Custom {
                                        let p_txt = format!("{:.1} bar", self.custom_p_bar);
                                        setting_slider(
                                            ui,
                                            "Peak",
                                            &mut self.custom_p_bar,
                                            2.0..=600.0,
                                            &p_txt,
                                            "Custom muzzle uncorking pressure in bar.",
                                        );
                                        let t_txt = format!("{:.0} K", self.custom_t);
                                        setting_slider(
                                            ui,
                                            "Gas T",
                                            &mut self.custom_t,
                                            400.0..=3200.0,
                                            &t_txt,
                                            "Custom propellant gas temperature in kelvin.",
                                        );
                                        let tau_txt = format!("{:.2} ms", self.custom_tau_ms);
                                        setting_slider(
                                            ui,
                                            "Decay",
                                            &mut self.custom_tau_ms,
                                            0.4..=3.0,
                                            &tau_txt,
                                            "Custom blowdown decay time. Smaller tau makes the pressure drop faster.",
                                        );
                                        let bore_txt = format!("{:.2} mm", self.custom_bore_mm);
                                        setting_slider(
                                            ui,
                                            "Bore",
                                            &mut self.custom_bore_mm,
                                            4.0..=12.0,
                                            &bore_txt,
                                            "Custom bore diameter used for the barrel stub and preview.",
                                        );
                                    }
                                });

                                card(ui, "3. Solver", |ui| {
                                    ui.checkbox(&mut self.afterburn, "Afterburn")
                                        .hover_tip("Off by default. When on, the 2D axisymmetric solver burns CO and H2 with can oxygen. First shot fills the can with fresh air. Follow-up starts with the can oxygen depleted.");
                                    if self.afterburn {
                                        ui.horizontal_wrapped(|ui| {
                                            ui.selectable_value(
                                                &mut self.afterburn_mode,
                                                cansim::afterburn::AfterburnMode::First,
                                                "First shot",
                                            );
                                            ui.selectable_value(
                                                &mut self.afterburn_mode,
                                                cansim::afterburn::AfterburnMode::Follow,
                                                "Follow-up",
                                            );
                                            ui.selectable_value(
                                                &mut self.afterburn_mode,
                                                cansim::afterburn::AfterburnMode::Both,
                                                "Both",
                                            );
                                        });
                                    }
                                    ui.horizontal(|ui| {
                                        ui.add_sized(
                                            Vec2::new(72.0, 22.0),
                                            egui::Label::new(
                                                RichText::new("Mode").size(12.0).color(TEXT_SECONDARY),
                                            ),
                                        )
                                        .hover_tip("Choose the fast 2D slice or the full 3D voxel solver.");
                                        ui.selectable_value(&mut self.mode, SimMode::Axisymmetric, "2D Axi")
                                            .hover_tip("Fast high-resolution 2D axisymmetric slice. Best for screening baffle count, cone angle, spacing, and blast-chamber volume.");
                                        ui.selectable_value(&mut self.mode, SimMode::Full3D, "3D")
                                            .hover_tip("Full 3D voxel solver. Captures asymmetric single-side clips, round ports, and helical lattices at a coarser resolution.");
                                    });
                                    ui.horizontal_wrapped(|ui| {
                                        ui.spacing_mut().item_spacing.x = 3.0;
                                        ui.add_sized(
                                            Vec2::new(58.0, 22.0),
                                            egui::Label::new(
                                                RichText::new("Quality").size(12.0).color(TEXT_SECONDARY),
                                            ),
                                        )
                                        .hover_tip("Grid fineness. Fast is quickest; Max is the finest mesh.");
                                        ui.selectable_value(&mut self.quality, Quality::Fast, Quality::Fast.label())
                                            .hover_tip("2D grid cell size 0.50 mm. Fastest screening run. Crisp CAD walls still render.");
                                        ui.selectable_value(&mut self.quality, Quality::Standard, Quality::Standard.label())
                                            .hover_tip("2D grid cell size 0.35 mm. Default balance of speed and blast detail. Crisp CAD walls still render.");
                                        ui.selectable_value(&mut self.quality, Quality::High, Quality::High.label())
                                            .hover_tip("2D 0.25 mm. 3D GPU about 0.50 mm. Finer mesh for close comparisons. Crisp CAD walls still render.");
                                        ui.selectable_value(&mut self.quality, Quality::Ultra, Quality::Ultra.label())
                                            .hover_tip("2D 0.22 mm. 3D GPU about 0.40 mm. Uses the GPU when one is available, otherwise a capped CPU grid.");
                                        ui.selectable_value(&mut self.quality, Quality::Max, Quality::Max.label())
                                            .hover_tip("Finest mesh. 2D 0.20 mm. 3D GPU about 0.32 mm when the adapter can hold the grid; smaller GPUs clamp coarser.");
                                    });
                                    field_label(ui, "View slice", "How the cutaway draws the suppressor wall.");
                                    ui.horizontal_wrapped(|ui| {
                                        for s in [SliceMode::OpenClip, SliceMode::Angle0, SliceMode::Angle90] {
                                            let tip = match s {
                                                SliceMode::OpenClip => "Flat cut through the true axis center. Threads, baffles, and the bore stay sharp.",
                                                SliceMode::Angle0 => "Literal flat cut through the true axis center, X-Z.",
                                                SliceMode::Angle90 => "Literal flat cut through the true axis center, Y-Z.",
                                                SliceMode::AzimuthalAverage => "",
                                            };
                                            let selected = match s {
                                                SliceMode::OpenClip => self.slice == SliceMode::OpenClip,
                                                SliceMode::Angle0 => {
                                                    self.slice_is_plane()
                                                        && self.slice_angle_deg < 0.5
                                                }
                                                SliceMode::Angle90 => {
                                                    self.slice_is_plane()
                                                        && (self.slice_angle_deg - 90.0).abs() < 0.5
                                                }
                                                SliceMode::AzimuthalAverage => false,
                                            };
                                            if ui
                                                .selectable_label(selected, s.label())
                                                .hover_tip(tip)
                                                .clicked()
                                            {
                                                match s {
                                                    SliceMode::Angle0 => self.set_plane_angle(0.0),
                                                    SliceMode::Angle90 => self.set_plane_angle(90.0),
                                                    _ => {
                                                        self.slice = s;
                                                        self.slice_plain = s;
                                                        self.invalidate_preview();
                                                        self.apply_slice_to_results();
                                                    }
                                                }
                                            }
                                        }
                                    });
                                    let angle_tip = self.slice_angle_fine_print();
                                    let prev_angle = self.slice_angle_deg;
                                    let angle_txt = format!("{:.0}°", self.slice_angle_deg);
                                    ui.add_space(6.0);
                                    Frame::none()
                                        .fill(BG_INPUT)
                                        .stroke(Stroke::new(1.0_f32, BORDER))
                                        .rounding(Rounding::same(6.0))
                                        .inner_margin(Margin::same(8.0))
                                        .show(ui, |ui| {
                                            ui.horizontal(|ui| {
                                                ui.label(
                                                    RichText::new("Slice angle")
                                                        .size(12.0)
                                                        .color(TEXT_SECONDARY),
                                                )
                                                .hover_tip(angle_tip);
                                                ui.with_layout(
                                                    egui::Layout::right_to_left(
                                                        egui::Align::Center,
                                                    ),
                                                    |ui| {
                                                        ui.label(
                                                            RichText::new(&angle_txt)
                                                                .size(12.0)
                                                                .color(TEXT_PRIMARY),
                                                        );
                                                    },
                                                );
                                            });
                                            ui.spacing_mut().slider_width =
                                                ui.available_width().max(72.0);
                                            ui.add(
                                                egui::Slider::new(
                                                    &mut self.slice_angle_deg,
                                                    0.0..=359.0,
                                                )
                                                .step_by(1.0)
                                                .show_value(false),
                                            )
                                            .hover_tip(angle_tip);
                                            ui.horizontal_wrapped(|ui| {
                                                for preset in [0.0f32, 30.0, 45.0, 60.0, 90.0] {
                                                    let selected = self.slice_is_plane()
                                                        && (self.slice_angle_deg - preset).abs()
                                                            < 0.5;
                                                    let label = format!("{preset:.0}°");
                                                    if ui
                                                        .selectable_label(selected, label)
                                                        .hover_tip(angle_tip)
                                                        .clicked()
                                                    {
                                                        self.set_plane_angle(preset);
                                                    }
                                                }
                                            });
                                            ui.add_space(4.0);
                                            ui.label(
                                                RichText::new(angle_tip)
                                                    .size(10.5)
                                                    .color(TEXT_MUTED),
                                            );
                                        });
                                    if (self.slice_angle_deg - prev_angle).abs() > 0.1 {
                                        self.set_plane_angle(self.slice_angle_deg);
                                    }
                                    ui.add_space(4.0);
                                    let mut azimuthal = self.slice == SliceMode::AzimuthalAverage;
                                    let azi = ui.checkbox(&mut azimuthal, "Azimuthal avg");
                                    let azi = if self.mode == SimMode::Axisymmetric {
                                        azi.hover_tip("Average the solid wall all the way around the bore. Useful in 2D Axi when a single slice would hide clips on the far side.")
                                    } else {
                                        azi.hover_tip("In 3D the cutaway uses a midplane. Azimuthal avg mainly changes the 2D wall preview.")
                                    };
                                    if azi.changed() {
                                        if azimuthal {
                                            if self.slice != SliceMode::AzimuthalAverage {
                                                self.slice_plain = self.slice;
                                            }
                                            self.slice = SliceMode::AzimuthalAverage;
                                        } else {
                                            self.slice = self.slice_plain;
                                        }
                                        self.invalidate_preview();
                                    }
                                    if self.mode == SimMode::Axisymmetric {
                                        ui.label(
                                            RichText::new("2D Axi can use the 360° wall average.")
                                                .size(11.0)
                                                .color(TEXT_MUTED),
                                        );
                                    } else {
                                        ui.label(
                                            RichText::new(
                                                "3D cutaway uses a midplane slice. Drag Slice angle to line up ports.",
                                            )
                                            .size(11.0)
                                            .color(TEXT_MUTED),
                                        );
                                    }
                                    ui.add_space(4.0);
                                    ui.label(
                                        RichText::new(solver_hint(self.mode, self.quality, self.slice))
                                            .size(11.0)
                                            .color(TEXT_MUTED),
                                    )
                                    .hover_tip("Short summary of the current solver mode, quality, and cutaway.");
                                });

                                card(ui, "4. Virtual Mic", |ui| {
                                    let dist_txt = format!("{:.0} mm", self.mic_mm);
                                    setting_slider(
                                        ui,
                                        "Distance",
                                        &mut self.mic_mm,
                                        10.0..=400.0,
                                        &dist_txt,
                                        "Distance from the muzzle exit to the exterior probe. Keep this identical when comparing two cans.",
                                    );
                                    let ang_txt = format!("{:.0}°", self.mic_deg);
                                    setting_slider(
                                        ui,
                                        "Angle",
                                        &mut self.mic_deg,
                                        0.0..=90.0,
                                        &ang_txt,
                                        "0° is straight downrange in the jet. 90° is beside the muzzle and is the default. Angles past 90° would face back toward the shooter's ear.",
                                    );
                                    ui.label(
                                        RichText::new(mic_angle_note(self.mic_deg))
                                            .size(11.0)
                                            .color(TEXT_MUTED),
                                    )
                                    .hover_tip("Keep the same mic distance and angle for every can you compare.");
                                    ui.add_space(4.0);
                                    ui.checkbox(
                                        &mut self.recording_mic,
                                        "Recording mic: 1.83 m at 0°",
                                    )
                                    .hover_tip("Off by default. Adds a far-field station 1.83 m straight downrange, matching a phone recording about 6 ft in front of the muzzle. The bullet's passage is reported separately from the gas blast.");
                                    let mut remove = None;
                                    for (i, rx) in self.extra_receivers.iter_mut().enumerate() {
                                        ui.horizontal(|ui| {
                                            ui.add(
                                                egui::DragValue::new(&mut rx.distance_m)
                                                    .speed(0.01)
                                                    .range(0.2..=20.0)
                                                    .suffix(" m"),
                                            );
                                            ui.add(
                                                egui::DragValue::new(&mut rx.angle_deg)
                                                    .speed(1.0)
                                                    .range(-20.0..=180.0)
                                                    .suffix("°"),
                                            );
                                            ui.add(
                                                egui::DragValue::new(&mut rx.height_m)
                                                    .speed(0.01)
                                                    .range(-1.0..=1.0)
                                                    .suffix(" m h"),
                                            );
                                            if ui.small_button("Remove").clicked() {
                                                remove = Some(i);
                                            }
                                        });
                                    }
                                    if let Some(i) = remove {
                                        self.extra_receivers.remove(i);
                                    }
                                    if ui.button("Add receiver").clicked() {
                                        self.extra_receivers.push(cansim::farfield::ReceiverSpec {
                                            name: "Custom".into(),
                                            distance_m: 1.83,
                                            angle_deg: 0.0,
                                            height_m: 0.0,
                                        });
                                    }
                                    ui.label(
                                        RichText::new(
                                            "Receivers are off by default. 0° is straight downrange. Height is above bore height.",
                                        )
                                        .size(11.0)
                                        .color(TEXT_MUTED),
                                    );
                                    ui.add_space(4.0);
                                    ui.checkbox(&mut self.include_bare_baseline, "Bare-muzzle baseline")
                                        .hover_tip("On by default. After the can solve, CanSim runs or reuses a bare muzzle with the same load, barrel, mode, quality, and bullet setting, then reports how many dB quieter the can is at the near mic, at 1 m, and at the shooter's ear. The bare result is cached per load, barrel, quality, and mode.");
                                    ui.label(
                                        RichText::new(
                                            "Also reports 1 m and shooter's-ear levels from a Kirchhoff surface around the muzzle.",
                                        )
                                        .size(11.0)
                                        .color(TEXT_MUTED),
                                    );
                                });
                                ui.add_space(4.0);
                    });

                ui.separator();
                ui.add_space(6.0);
                if !self.running {
                    if full_width_button(
                        ui,
                        egui::Button::new(RichText::new("Run").color(Color32::WHITE).strong())
                            .fill(ACCENT)
                            .stroke(Stroke::NONE)
                            .rounding(Rounding::same(6.0)),
                    )
                    .hover_tip("Build the mesh and run the muzzle-blast solve for the loaded STL, ammo, and mic settings.")
                    .clicked()
                    {
                        self.start_run();
                    }
                } else {
                    let paused = self.pause.load(Ordering::Relaxed);
                    ui.horizontal(|ui| {
                        let half = ((ui.available_width() - 8.0) * 0.5).max(80.0);
                        let pause_label = if paused { "Continue" } else { "Pause" };
                        if ui
                            .add_sized(
                                Vec2::new(half, 30.0),
                                egui::Button::new(RichText::new(pause_label).color(Color32::WHITE).strong())
                                    .fill(ACCENT)
                                    .stroke(Stroke::NONE)
                                    .rounding(Rounding::same(6.0)),
                            )
                            .hover_tip(if paused {
                                "Resume the paused solve from the current step."
                            } else {
                                "Hold the solve at the current step. Continue resumes it."
                            })
                            .clicked()
                        {
                            self.pause.store(!paused, Ordering::Relaxed);
                            self.status = if paused {
                                "Continuing the solve...".into()
                            } else {
                                "Paused. Continue resumes this run, or End keeps the frames so far.".into()
                            };
                        }
                        if ui
                            .add_sized(
                                Vec2::new(half, 30.0),
                                egui::Button::new(RichText::new("End").color(Color32::WHITE).strong())
                                    .fill(STATUS_ERROR)
                                    .stroke(Stroke::NONE)
                                    .rounding(Rounding::same(6.0)),
                            )
                            .hover_tip("End the solve now and keep the frames collected so far.")
                            .clicked()
                        {
                            self.pause.store(false, Ordering::Relaxed);
                            self.stop.store(true, Ordering::Relaxed);
                        }
                    });
                }
                ui.add_space(6.0);
                ui.add(
                    egui::ProgressBar::new(self.progress)
                        .desired_width(ui.available_width())
                        .show_percentage()
                        .fill(ACCENT),
                );
                let timing = if let Some(t0) = self.started {
                    let elapsed = t0.elapsed().as_secs_f32();
                    let eta = if self.progress > 0.02 {
                        elapsed * (1.0 - self.progress) / self.progress
                    } else {
                        f32::NAN
                    };
                    let eta_txt = if eta.is_finite() {
                        format!("ETA {eta:.1}s")
                    } else {
                        "ETA --".into()
                    };
                    format!("elapsed {elapsed:.1}s    {eta_txt}")
                } else {
                    "elapsed --    ETA --".into()
                };
                ui.label(RichText::new(timing).size(11.0).color(TEXT_SECONDARY))
                    .hover_tip("Elapsed time and estimated time remaining for the current solve.");
            });
        let dragged = cansim::layout::clamp_sidebar_width(sidebar.response.rect.width());
        if (dragged - self.sidebar_width).abs() > 0.5 {
            self.sidebar_width = dragged;
            save_sidebar_width(dragged);
        }
        // Visible drag handle on the sidebar edge. The panel edge itself is the
        // resize target and shows the horizontal resize cursor.
        let edge = sidebar.response.rect;
        let handle = egui::Rect::from_center_size(
            egui::pos2(edge.right(), edge.center().y),
            egui::vec2(4.0, 36.0),
        );
        ctx.layer_painter(egui::LayerId::new(
            egui::Order::Foreground,
            egui::Id::new("sidebar-handle"),
        ))
        .rect_filled(handle, 2.0, BORDER);

        let dash_h = cansim::layout::dash_panel_height(
            ctx.screen_rect().height(),
            self.result_b.is_some(),
            self.result_a.is_some(),
        );
        egui::TopBottomPanel::bottom("dash")
            .exact_height(dash_h)
            .frame(
                Frame::none()
                    .fill(BG_MEDIUM)
                    .inner_margin(Margin::same(10.0)),
            )
            .show(ctx, |ui| {
                egui::ScrollArea::vertical()
                    .id_salt("dash-scroll")
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new("ACOUSTICS AND BACKPRESSURE")
                            .size(11.0)
                            .color(TEXT_SECONDARY)
                            .strong(),
                    );
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if self.result_a.is_some() {
                            if ghost_button(ui, "CSV")
                                .hover_tip("Save the virtual-mic overpressure waveform as a CSV.")
                                .clicked()
                            {
                                self.export_csv_dialog();
                            }
                            if ghost_button(ui, "MP4")
                                .hover_tip("Export the current view as an H.264 MP4 animation.")
                                .clicked()
                            {
                                self.begin_export_mp4();
                            }
                            if ghost_button(ui, "PNG")
                                .hover_tip("Save the current cutaway frame as a PNG.")
                                .clicked()
                            {
                                self.export_png_dialog();
                            }
                        }
                    });
                });
                // Size columns to their content. `ui.columns` fills the panel
                // height and clips waveforms instead of letting the dash scroll.
                let ncol = if self.result_b.is_some() { 3usize } else { 2usize };
                let gap = 10.0;
                let col_w = ((ui.available_width() - gap * (ncol as f32 - 1.0)) / ncol as f32)
                    .max(140.0);
                ui.horizontal_top(|ui| {
                    ui.spacing_mut().item_spacing.x = gap;
                    ui.vertical(|ui| {
                        ui.set_min_width(col_w);
                        ui.set_max_width(col_w);
                        if let Some(r) = &self.result_a {
                            let title = if self.result_b.is_some() {
                                if self.saved_a || self.baseline_locked {
                                    "Baseline"
                                } else {
                                    "Can A"
                                }
                            } else {
                                "Can A"
                            };
                            metrics_ui(ui, title, r);
                            if self.result_b.is_some() {
                                let play_t = self.current_play_t();
                                let op: Vec<f64> =
                                    r.trace.p_mic.iter().map(|p| *p - 101_325.0).collect();
                                waveform_ui(ui, &r.trace.t, &op, play_t, ACCENT_LIGHT);
                            }
                        }
                    });
                    ui.vertical(|ui| {
                        ui.set_min_width(col_w);
                        ui.set_max_width(col_w);
                        if let Some(r) = &self.result_b {
                            metrics_ui(ui, "Can B", r);
                            let play_t = self.current_play_t();
                            let op: Vec<f64> =
                                r.trace.p_mic.iter().map(|p| *p - 101_325.0).collect();
                            waveform_ui(ui, &r.trace.t, &op, play_t, ORANGE);
                        } else if self.result_a.is_some() {
                            ui.label(
                                RichText::new(
                                    "Keep Baseline and Run STL B, or Open 2nd Sim, to compare.",
                                )
                                .size(12.0)
                                .color(TEXT_SECONDARY),
                            );
                        }
                    });
                    if self.result_b.is_some() {
                        ui.vertical(|ui| {
                            ui.set_min_width(col_w);
                            ui.set_max_width(col_w);
                            if let (Some(a), Some(b)) = (&self.result_a, &self.result_b) {
                                let d = MetricDeltas::b_minus_a(&a.metrics, &b.metrics);
                                ui.label(
                                    RichText::new("COMPARE DELTA  B - A")
                                        .size(11.0)
                                        .color(TEXT_MUTED)
                                        .strong(),
                                );
                                delta_badge(ui, "Peak SPL", d.peak_spl_db, "dB");
                                delta_badge(ui, "Peak +OP", d.peak_overpressure_pa, "Pa");
                                delta_badge(ui, "A-SEL", d.a_sel_db, "dB");
                                if let (Some(da), Some(db)) = (
                                    a.bare_delta.as_ref(),
                                    b.bare_delta.as_ref(),
                                ) {
                                    delta_badge(ui, "1 m vs bare A", da.m1_a_db, "dB(A)");
                                    delta_badge(ui, "1 m vs bare B", db.m1_a_db, "dB(A)");
                                    delta_badge(ui, "Ear vs bare A", da.ear_a_db, "dB(A)");
                                    delta_badge(ui, "Ear vs bare B", db.ear_a_db, "dB(A)");
                                }
                                delta_badge(ui, "Breech impulse", d.breech_impulse_pa_s, "Pa.s");
                                delta_badge(ui, "Peak breech", d.peak_breech_pa, "Pa");
                                delta_badge(ui, "Exit jet", d.exit_jet_peak_mps, "m/s");
                                if let Some(badge) = mismatch_badge(&self.compare_mismatches()) {
                                    ui.add_space(4.0);
                                    status_pill(ui, &badge, STATUS_WARN);
                                }
                            }
                        });
                    }
                });
                    });
            });

        egui::CentralPanel::default()
            .frame(Frame::none().fill(BG_DARK).inner_margin(Margin::same(6.0)))
            .show(ctx, |ui| {
                Frame::none()
                    .fill(BG_CARD)
                    .stroke(Stroke::new(1.0_f32, BORDER))
                    .rounding(Rounding::same(8.0))
                    .inner_margin(Margin::same(6.0))
                    .show(ui, |ui| {
                        ui.set_min_width(ui.available_width());
                        ui.horizontal_wrapped(|ui| {
                            if accent_button(ui, if self.play { "Pause" } else { "Play" })
                                .hover_tip("Play or pause the saved blast frames after a run.")
                                .clicked()
                            {
                                self.play = !self.play;
                                self.last_tick = Instant::now();
                            }
                            if ghost_button(ui, "<")
                                .hover_tip("Step back one frame, keeping both cans on the same timestamp.")
                                .clicked()
                            {
                                self.play = false;
                                if self.comparing_results() {
                                    self.timeline_idx = self.timeline_idx.saturating_sub(1);
                                    let timeline = self.shared_timeline();
                                    if let Some(&t) = timeline.get(self.timeline_idx) {
                                        self.play_t = t;
                                    }
                                } else {
                                    self.frame_idx = self.frame_idx.saturating_sub(1);
                                }
                            }
                            if ghost_button(ui, ">")
                                .hover_tip("Step forward one frame, keeping both cans on the same timestamp.")
                                .clicked()
                            {
                                self.play = false;
                                if self.comparing_results() {
                                    let timeline = self.shared_timeline();
                                    if !timeline.is_empty() {
                                        self.timeline_idx = (self.timeline_idx + 1)
                                            .min(timeline.len().saturating_sub(1));
                                        self.play_t = timeline[self.timeline_idx];
                                    }
                                } else if let Some(r) = &self.result_a {
                                    self.frame_idx =
                                        (self.frame_idx + 1).min(r.frames.len().saturating_sub(1));
                                }
                            }
                            ui.checkbox(&mut self.loop_play, "Loop")
                                .hover_tip("Restart playback from the first frame when the timeline ends.");
                            ui.add(
                                egui::Slider::new(
                                    &mut self.play_speed,
                                    cansim::playback::PLAY_SPEED_MIN
                                        ..=cansim::playback::PLAY_SPEED_MAX,
                                )
                                .logarithmic(true)
                                .fixed_decimals(2)
                                .clamping(egui::SliderClamping::Always)
                                .text("Speed"),
                            )
                            .hover_tip("Playback speed from 0.02× slow motion to 4.00×. Type a value or drag the log slider.");
                            self.play_speed = cansim::playback::clamp_play_speed(self.play_speed);
                            egui::ComboBox::from_id_salt("cmap")
                                .selected_text(self.cmap.label())
                                .width(ui.available_width().min(360.0).max(160.0))
                                .show_ui(ui, |ui| {
                                    for c in ColorMap::ALL {
                                        ui.selectable_value(&mut self.cmap, c, c.label())
                                            .hover_tip(colormap_tip(c));
                                    }
                                })
                                .response
                                .hover_tip(colormap_tip(self.cmap));
                            if self.comparing_results() {
                                let timeline = self.shared_timeline();
                                let max = timeline.len().saturating_sub(1);
                                if ui
                                    .add(
                                        egui::Slider::new(&mut self.timeline_idx, 0..=max)
                                            .text("Timeline"),
                                    )
                                    .hover_tip("Scrub both cans by the same simulation time.")
                                    .changed()
                                {
                                    if let Some(&t) = timeline.get(self.timeline_idx) {
                                        self.play_t = t;
                                    }
                                }
                                ui.label(
                                    RichText::new(format!("t = {:.2} ms", self.current_play_t() * 1e3))
                                        .size(12.0)
                                        .color(TEXT_PRIMARY),
                                );
                                ui.selectable_value(
                                    &mut self.compare_layout,
                                    CompareLayout::Stacked,
                                    "Stacked",
                                )
                                .hover_tip("Stack Can A over Can B. Best for long suppressors.");
                                ui.selectable_value(
                                    &mut self.compare_layout,
                                    CompareLayout::SideBySide,
                                    "Side by side",
                                )
                                .hover_tip("Place the two cutaways next to each other.");
                            } else if let Some(r) = &self.result_a {
                                let max = r.frames.len().saturating_sub(1);
                                ui.add(egui::Slider::new(&mut self.frame_idx, 0..=max).text("Timeline"))
                                    .hover_tip("Scrub through the saved blast frames.");
                                let t0 = r.frames.first().map(|f| f.t).unwrap_or(0.0) * 1e3;
                                let t1 = r.frames.last().map(|f| f.t).unwrap_or(0.0) * 1e3;
                                ui.label(
                                    RichText::new(format!(
                                        "{} frames, {:.2}–{:.2} ms",
                                        r.frames.len(),
                                        t0,
                                        t1
                                    ))
                                    .size(12.0)
                                    .color(TEXT_SECONDARY),
                                );
                            }
                        });
                        ui.add_space(4.0);
                        ui.horizontal(|ui| {
                            ui.label(
                                RichText::new("Zoom")
                                    .size(12.0)
                                    .color(TEXT_SECONDARY)
                                    .strong(),
                            )
                            .hover_tip("Fit shows the whole cutaway. Zoom in to inspect baffles, then scroll or drag to pan. Ctrl+mouse wheel also zooms.");
                            if ghost_button(ui, "Fit")
                                .hover_tip("Fit the cutaway, or both Compare cans, in the viewport.")
                                .clicked()
                            {
                                self.view_zoom = 1.0;
                            }
                            if ghost_button(ui, "-")
                                .hover_tip("Zoom out.")
                                .clicked()
                            {
                                self.view_zoom = cansim::layout::step_view_zoom(self.view_zoom, false);
                            }
                            ui.label(
                                RichText::new(format!("{}%", cansim::layout::zoom_percent(self.view_zoom)))
                                    .size(12.0)
                                    .color(TEXT_PRIMARY)
                                    .monospace(),
                            )
                            .hover_tip("Zoom relative to Fit. 100% is Fit.");
                            if ghost_button(ui, "+")
                                .hover_tip("Zoom in.")
                                .clicked()
                            {
                                self.view_zoom = cansim::layout::step_view_zoom(self.view_zoom, true);
                            }
                        });
                        if let Some(badge) = mismatch_badge(&self.compare_mismatches()) {
                            ui.add_space(4.0);
                            status_pill(ui, &badge, STATUS_WARN);
                        }
                        if self.cmap == ColorMap::ThreePanel {
                            ui.add_space(4.0);
                            ui.horizontal_wrapped(|ui| {
                                ui.label(
                                    RichText::new("3-Panel")
                                        .size(12.0)
                                        .color(TEXT_SECONDARY)
                                        .strong(),
                                )
                                .hover_tip(
                                    "Choose the field shown in each stacked 3-Panel slot. Defaults stay Pressure, Velocity, and Schlieren.",
                                );
                                for i in 0..3 {
                                    ui.label(
                                        RichText::new(format!("Panel {}", i + 1))
                                            .size(12.0)
                                            .color(TEXT_MUTED),
                                    );
                                    let mut slot = self.three_panel.panels[i];
                                    egui::ComboBox::from_id_salt(("three-panel-slot", i))
                                        .selected_text(slot.label())
                                        .width(ui.available_width().min(280.0).max(120.0))
                                        .show_ui(ui, |ui| {
                                            for c in ColorMap::FIELD {
                                                ui.selectable_value(&mut slot, c, c.label())
                                                    .hover_tip(colormap_tip(c));
                                            }
                                        })
                                        .response
                                        .hover_tip(format!(
                                            "Field shown in 3-Panel slot {}.",
                                            i + 1
                                        ));
                                    if slot != self.three_panel.panels[i] {
                                        self.three_panel.panels[i] = slot;
                                        self.three_panel = self.three_panel.sanitize();
                                        self.view_stamp.clear();
                                        self.view_b_stamp.clear();
                                    }
                                }
                            });
                        }
                        ui.add_space(6.0);
                        ui.horizontal_wrapped(|ui| {
                            let ready = self.has_frames() && !self.exporting;
                            ui.add_enabled_ui(ready, |ui| {
                                if accent_button(ui, "Export MP4")
                                    .hover_tip("Export the current view as an H.264 MP4, including Compare and 3-Panel layouts.")
                                    .clicked()
                                {
                                    self.begin_export_mp4();
                                }
                                if ghost_button(ui, "Export Frame (PNG)")
                                    .hover_tip("Save the current cutaway frame as a PNG.")
                                    .clicked()
                                {
                                    self.export_png_dialog();
                                }
                                if ghost_button(ui, "Export CSV")
                                    .hover_tip("Save the near-mic waveform, 1 m and ear traces, A-weighted peaks, and quieter-than-bare deltas as a CSV.")
                                    .clicked()
                                {
                                    self.export_csv_dialog();
                                }
                            });
                            if self.exporting {
                                let label = if self.export_total > 0 {
                                    format!(
                                        "Exporting MP4...  {}/{}",
                                        self.export_done, self.export_total
                                    )
                                } else {
                                    "Exporting MP4...".into()
                                };
                                ui.label(RichText::new(label).color(ORANGE).strong());
                            } else if let Some(path) = &self.saved_path {
                                status_pill(ui, &format!("Saved to {path}"), STATUS_GOOD);
                            }
                        });
                    });
                ui.add_space(8.0);

                let viz = Frame::none()
                    .fill(BG_INPUT)
                    .stroke(Stroke::new(1.0_f32, BORDER))
                    .rounding(Rounding::same(8.0))
                    .inner_margin(Margin::same(4.0))
                    .show(ui, |ui| {
                        ui.set_min_width(ui.available_width());
                        ui.set_min_height(ui.available_height());
                        let pane_w = ui.available_width();
                        let pane_h = ui.available_height();
                        let view_w = pane_w;
                        let view_h = pane_h;
                        let zoomed = self.view_zoom > 1.001;
                        let scroll = if zoomed {
                            egui::ScrollArea::both()
                        } else {
                            egui::ScrollArea::vertical()
                        };
                        scroll
                            .id_salt("viz-scroll")
                            .auto_shrink([false, false])
                            .drag_to_scroll(zoomed)
                            .show(ui, |ui| {
                        ui.set_min_width(pane_w);
                        if self.compare && self.running && self.result_b.is_none() {
                            let live_t = self.current_play_t();
                            let a_t = if self.result_a.is_some() {
                                self.frame_a_now().map(|f| f.t).unwrap_or(live_t)
                            } else {
                                self.live_frame.as_ref().map(|f| f.t).unwrap_or(-1.0)
                            };
                            let b_t = self
                                .live_frame_b
                                .as_ref()
                                .map(|f| f.t)
                                .unwrap_or(-1.0);
                            let stamp = format!(
                                "compare-live|{}|{:.6}|{:.6}|{}|{}|{}|{:.6}|{}",
                                self.live_slot,
                                a_t,
                                b_t,
                                self.view_mode_key(),
                                self.wall_a.is_some(),
                                self.wall_b.is_some(),
                                live_t,
                                self.slice_angle_deg as i32
                            );
                            let frame_a = if self.result_a.is_some() {
                                self.frame_a_now().or_else(|| {
                                    self.wall_a.as_ref().map(|w| Self::queued_frame(w))
                                })
                            } else {
                                self.live_frame.clone().or_else(|| {
                                    self.wall_a.as_ref().map(|w| Self::queued_frame(w))
                                })
                            };
                            let frame_b = self.live_frame_b.clone().or_else(|| {
                                match (&self.wall_b, &frame_a) {
                                    (Some(wall), Some(like)) => {
                                        Some(frame_from_wall_like(wall, like))
                                    }
                                    (Some(wall), None) => Some(Self::queued_frame(wall)),
                                    _ => None,
                                }
                            });
                            if let (Some(frame_a), Some(frame_b)) = (frame_a, frame_b) {
                                if view_cache_needs_rebuild(
                                    &self.view_stamp,
                                    &stamp,
                                    self.view_tex.is_none(),
                                ) {
                                    let canvas = self.compare_canvas(&frame_a, &frame_b);
                                    let mut ov_a = self.overlay_for("Can A");
                                    ov_a.title = self.compare_slot_title('A');
                                    ov_a.wall = self.wall_a.clone();
                                    ov_a.canvas = Some(canvas);
                                    ov_a.hud = false;
                                    let img_a = render_scene(&frame_a, self.cmap, true, &ov_a);
                                    self.view_tex =
                                        Some(Self::texture_from_rgb(ctx, "view", &img_a));
                                    self.view_stamp = stamp.clone();
                                }
                                if view_cache_needs_rebuild(
                                    &self.view_b_stamp,
                                    &stamp,
                                    self.view_b_tex.is_none(),
                                ) {
                                    let mut ov_b = self.overlay_for("Can B");
                                    ov_b.title = self.compare_slot_title('B');
                                    ov_b.wall = self.wall_b.clone();
                                    ov_b.canvas = Some(self.compare_canvas(&frame_a, &frame_b));
                                    ov_b.hud = false;
                                    let img_b = render_scene(&frame_b, self.cmap, true, &ov_b);
                                    self.view_b_tex =
                                        Some(Self::texture_from_rgb(ctx, "viewb", &img_b));
                                    self.view_b_stamp = stamp;
                                }
                            }
                            // Draw each slot on its own so Can B stays full size
                            // and readable while it is queued behind Can A.
                            if self.view_tex.is_some() && self.view_b_tex.is_some() {
                                let scale = match (&self.view_tex, &self.view_b_tex) {
                                    (Some(a), Some(b)) => pair_fit_scale(
                                        a,
                                        b,
                                        pane_w,
                                        pane_h,
                                        CompareLayout::Stacked,
                                        108.0,
                                        self.view_zoom,
                                    ),
                                    _ => 1.0,
                                };
                                ui.label(
                                    RichText::new(self.compare_slot_title('A'))
                                    .size(14.0)
                                    .color(TEXT_PRIMARY)
                                    .strong(),
                                );
                                if let Some(tex) = &self.view_tex {
                                    show_scaled_image(ui, tex, scale);
                                }
                                if let Some(res) = &self.result_a {
                                    draw_panel_footer(
                                        ui,
                                        res,
                                        footer_index(res, self.current_play_t()),
                                        self.cmap,
                                    );
                                } else {
                                    ui.label(
                                        RichText::new("20 mm    MIC OVERPRESSURE")
                                            .size(11.0)
                                            .color(TEXT_MUTED),
                                    );
                                }
                                ui.label(
                                    RichText::new(self.compare_slot_title('B'))
                                    .size(14.0)
                                    .color(TEXT_PRIMARY)
                                    .strong(),
                                );
                                if let Some(tex) = &self.view_b_tex {
                                    show_scaled_image(ui, tex, scale);
                                }
                                if let Some(res) = &self.result_b {
                                    draw_panel_footer(
                                        ui,
                                        res,
                                        footer_index(res, self.current_play_t()),
                                        self.cmap,
                                    );
                                } else {
                                    ui.label(
                                        RichText::new("20 mm    MIC OVERPRESSURE")
                                            .size(11.0)
                                            .color(TEXT_MUTED),
                                    );
                                }
                            } else if let Some(tex) = &self.preview_tex {
                                if let Some(mm) = show_fitted_preview(
                                    ui,
                                    tex,
                                    self.wall_a.as_deref(),
                                    pane_h,
                                    self.view_zoom,
                                ) {
                                    self.thread_mm_a = mm;
                                    self.thread_auto_a = false;
                                    self.preview_key_a = None;
                                }
                                if let Some(tex_b) = &self.preview_b_tex {
                                    if let Some(mm) = show_fitted_preview(
                                        ui,
                                        tex_b,
                                        self.wall_b.as_deref(),
                                        pane_h,
                                        self.view_zoom,
                                    ) {
                                        self.thread_mm_b = mm;
                                        self.thread_auto_b = false;
                                        self.preview_key_b = None;
                                    }
                                }
                            }
                        } else if self.result_a.is_none() && self.live_frame.is_none() {
                            ui.label(
                                RichText::new(
                                    "Axial cutaway preview. Confirm breech and muzzle, then Run.",
                                )
                                .color(TEXT_SECONDARY),
                            );
                            if self.preview_job_running() {
                                ui.label(
                                    RichText::new("Building CAD wall overlay...")
                                        .color(TEXT_SECONDARY),
                                );
                            }
                            if self.compare {
                                if let (Some(a), Some(b)) = (&self.preview_tex, &self.preview_b_tex) {
                                    let scale = pair_fit_scale(
                                        a,
                                        b,
                                        pane_w,
                                        pane_h,
                                        CompareLayout::Stacked,
                                        28.0,
                                        self.view_zoom,
                                    );
                                    if let Some(mm) =
                                        show_scaled_preview(ui, a, scale, self.wall_a.as_deref())
                                    {
                                        self.thread_mm_a = mm;
                                        self.thread_auto_a = false;
                                        self.preview_key_a = None;
                                    }
                                    ui.add_space(6.0);
                                    if let Some(mm) =
                                        show_scaled_preview(ui, b, scale, self.wall_b.as_deref())
                                    {
                                        self.thread_mm_b = mm;
                                        self.thread_auto_b = false;
                                        self.preview_key_b = None;
                                    }
                                } else if let Some(tex) = &self.preview_tex {
                                    if let Some(mm) = show_fitted_preview(
                                        ui,
                                        tex,
                                        self.wall_a.as_deref(),
                                        pane_h,
                                        self.view_zoom,
                                    ) {
                                        self.thread_mm_a = mm;
                                        self.thread_auto_a = false;
                                        self.preview_key_a = None;
                                    }
                                }
                            } else if let Some(tex) = &self.preview_tex {
                                if let Some(mm) = show_fitted_preview(
                                    ui,
                                    tex,
                                    self.wall_a.as_deref(),
                                    pane_h,
                                    self.view_zoom,
                                ) {
                                    self.thread_mm_a = mm;
                                    self.thread_auto_a = false;
                                    self.preview_key_a = None;
                                }
                            }
                        } else if self.current_frame().is_some() {
                            let frame_t = self
                                .frame_a_now()
                                .or_else(|| self.current_frame().cloned())
                                .map(|f| f.t)
                                .unwrap_or(0.0);
                            let wall_ready = self
                                .result_a
                                .as_ref()
                                .and_then(|r| r.wall.as_ref())
                                .is_some()
                                || self.wall_a.is_some();
                            // Fit against the viewport captured before the scroll
                            // area. Inside the scroll area, available height can
                            // grow with the content and would scale by width only.
                            let pane_w = view_w;
                            let pane_h = if self.result_a.is_some() && self.result_b.is_none() {
                                (view_h - 78.0).max(90.0)
                            } else {
                                view_h
                            };
                            let mode_key = self.view_mode_key();
                            let mut stamp = view_cache_stamp(
                                if self.comparing_results() {
                                    self.timeline_idx
                                } else {
                                    self.frame_idx
                                },
                                &mode_key,
                                frame_t,
                                self.result_b.is_some(),
                                wall_ready,
                                self.slice_angle_deg,
                            );
                            stamp.push_str(&format!(
                                "|{pane_w:.0}x{pane_h:.0}|{:?}|{:.6}",
                                self.compare_layout,
                                self.current_play_t()
                            ));
                            if view_cache_needs_rebuild(
                                &self.view_stamp,
                                &stamp,
                                self.view_tex.is_none(),
                            ) {
                                if let Some(frame) = self.frame_a_now().or_else(|| self.current_frame().cloned()) {
                                    if self.cmap == ColorMap::ThreePanel {
                                        if let Some(rb) = &self.result_b {
                                            if let Some(fb) = self.frame_b_now() {
                                                let canvas = self.compare_canvas(&frame, &fb);
                                                let mut ov_a = self.overlay_for("Can A");
                                                ov_a.canvas = Some(canvas);
                                                let img_a = render_scene(
                                                    &frame,
                                                    self.cmap,
                                                    true,
                                                    &ov_a,
                                                );
                                                let mut ov = self.overlay_for("Can B");
                                                ov.wave_t = rb.trace.t.clone();
                                                ov.wave_p = rb.trace.p_mic.clone();
                                                ov.mic_z = rb.mic_z as f32;
                                                ov.mic_r = rb.mic_r as f32;
                                                ov.canvas = Some(canvas);
                                                let img_b =
                                                    render_scene(&fb, self.cmap, true, &ov);
                                                let both =
                                                    cansim::viz::stack_horizontal(&img_a, &img_b);
                                                self.view_tex = Some(Self::texture_from_rgb(
                                                    ctx, "view", &both,
                                                ));
                                            } else {
                                                let img = render_scene(
                                                    &frame,
                                                    self.cmap,
                                                    true,
                                                    &self.overlay_for("Can A"),
                                                );
                                                self.view_tex = Some(Self::texture_from_rgb(
                                                    ctx, "view", &img,
                                                ));
                                            }
                                        } else {
                                            let mut ov = self.overlay_for("CanSim");
                                            ov.canvas =
                                                Some(self.single_canvas(&frame, pane_w, pane_h));
                                            // The desktop draws the mic trace under the
                                            // image, edge to edge across the viewport.
                                            ov.wave_t.clear();
                                            ov.wave_p.clear();
                                            let img = render_scene(&frame, self.cmap, true, &ov);
                                            self.view_tex =
                                                Some(Self::texture_from_rgb(ctx, "view", &img));
                                        }
                                    } else {
                                        let mut ov = self.overlay_for(if self.result_b.is_some() {
                                            "Can A"
                                        } else {
                                            "CanSim"
                                        });
                                        if let Some(fb) = self.frame_b_now() {
                                            ov.canvas = Some(self.compare_canvas(&frame, &fb));
                                            ov.hud = false;
                                        } else if self.result_b.is_some() {
                                            ov.hud = false;
                                        } else {
                                            ov.canvas =
                                                Some(self.single_canvas(&frame, pane_w, pane_h));
                                            ov.wave_t.clear();
                                            ov.wave_p.clear();
                                        }
                                        let img = render_scene(&frame, self.cmap, true, &ov);
                                        self.view_tex =
                                            Some(Self::texture_from_rgb(ctx, "view", &img));
                                    }
                                    self.view_stamp = stamp;
                                }
                            }
                            if self.cmap != ColorMap::ThreePanel {
                                if let Some(rb) = &self.result_b {
                                    if let Some(fb) = self.frame_b_now() {
                                        let stamp_b = view_cache_stamp(
                                            self.timeline_idx,
                                            &self.view_mode_key(),
                                            fb.t,
                                            true,
                                            rb.wall.is_some() || self.wall_b.is_some(),
                                            self.slice_angle_deg,
                                        );
                                        if view_cache_needs_rebuild(
                                            &self.view_b_stamp,
                                            &stamp_b,
                                            self.view_b_tex.is_none(),
                                        ) {
                                            let mut ov = self.overlay_for("Can B");
                                            ov.wave_t = rb.trace.t.clone();
                                            ov.wave_p = rb.trace.p_mic.clone();
                                            ov.mic_z = rb.mic_z as f32;
                                            ov.mic_r = rb.mic_r as f32;
                                            if let Some(fa) = self.frame_a_now() {
                                                ov.canvas = Some(self.compare_canvas(&fa, &fb));
                                            }
                                            ov.hud = false;
                                            let img_b = render_scene(&fb, self.cmap, true, &ov);
                                            self.view_b_tex = Some(Self::texture_from_rgb(
                                                ctx, "viewb", &img_b,
                                            ));
                                            self.view_b_stamp = stamp_b;
                                        }
                                    }
                                }
                            }
                            let compare_pair = self.cmap != ColorMap::ThreePanel && self.result_b.is_some();
                            let single_done = self.result_a.is_some() && self.result_b.is_none();
                            let wave_slot = if single_done { 78.0 } else { 0.0 };
                            let panel_h = if compare_pair {
                                ((ui.available_height() - 108.0) * 0.5).max(90.0)
                            } else {
                                (ui.available_height() - wave_slot).max(90.0)
                            };
                            let pair_scale = if compare_pair {
                                match (&self.view_tex, &self.view_b_tex) {
                                    (Some(a), Some(b)) => pair_fit_scale(
                                        a,
                                        b,
                                        pane_w,
                                        pane_h,
                                        self.compare_layout,
                                        if self.compare_layout == CompareLayout::SideBySide {
                                            64.0
                                        } else {
                                            108.0
                                        },
                                        self.view_zoom,
                                    ),
                                    _ => 1.0,
                                }
                            } else {
                                1.0
                            };
                            if compare_pair && self.compare_layout != CompareLayout::SideBySide {
                                ui.label(
                                    RichText::new(self.compare_slot_title('A'))
                                        .size(14.0)
                                        .color(TEXT_PRIMARY)
                                        .strong(),
                                );
                            }
                            if compare_pair && self.compare_layout == CompareLayout::SideBySide {
                                let title_a = self.compare_slot_title('A');
                                let title_b = self.compare_slot_title('B');
                                let tex_a = self.view_tex.clone();
                                let tex_b = self.view_b_tex.clone();
                                let gap = 8.0;
                                let col_w = ((pane_w - gap) * 0.5).max(80.0);
                                let side_scale = match (&tex_a, &tex_b) {
                                    (Some(a), Some(b)) => pair_fit_scale(
                                        a,
                                        b,
                                        pane_w,
                                        pane_h,
                                        CompareLayout::SideBySide,
                                        64.0,
                                        self.view_zoom,
                                    ),
                                    _ => pair_scale,
                                };
                                ui.horizontal_top(|ui| {
                                    ui.spacing_mut().item_spacing.x = gap;
                                    ui.vertical(|ui| {
                                        ui.set_min_width(col_w);
                                        ui.set_max_width(col_w);
                                        // Keep both titles the same height so a
                                        // wrapped caption does not drop one can.
                                        side_by_side_title(ui, &title_a);
                                        if let Some(tex) = &tex_a {
                                            show_scaled_image(ui, tex, side_scale);
                                        }
                                        if let Some(res) = &self.result_a {
                                            draw_panel_footer(
                                                ui,
                                                res,
                                                footer_index(res, self.current_play_t()),
                                                self.cmap,
                                            );
                                        }
                                    });
                                    ui.vertical(|ui| {
                                        ui.set_min_width(col_w);
                                        ui.set_max_width(col_w);
                                        side_by_side_title(ui, &title_b);
                                        if let Some(tex) = &tex_b {
                                            show_scaled_image(ui, tex, side_scale);
                                        }
                                        if let Some(res) = &self.result_b {
                                            draw_panel_footer(
                                                ui,
                                                res,
                                                footer_index(res, self.current_play_t()),
                                                self.cmap,
                                            );
                                        }
                                    });
                                });
                            } else if let Some(tex) = &self.view_tex {
                                if compare_pair {
                                    show_scaled_image(ui, tex, pair_scale);
                                    if let Some(res) = &self.result_a {
                                        draw_panel_footer(
                                            ui,
                                            res,
                                            footer_index(res, self.current_play_t()),
                                            self.cmap,
                                        );
                                    }
                                } else {
                                    show_fitted_image_in(ui, tex, panel_h.min(pane_h), self.view_zoom);
                                    if single_done {
                                        if let Some(res) = &self.result_a {
                                        ui.add_space(4.0);
                                        ui.label(
                                            RichText::new("MIC OVERPRESSURE")
                                                .size(11.0)
                                                .color(TEXT_MUTED),
                                        );
                                        let play_t = res
                                            .frames
                                            .get(self.frame_idx.min(res.frames.len().saturating_sub(1)))
                                            .map(|f| f.t)
                                            .unwrap_or(0.0);
                                        let op: Vec<f64> = res
                                            .trace
                                            .p_mic
                                            .iter()
                                            .map(|p| *p - 101_325.0)
                                            .collect();
                                        waveform_ui(ui, &res.trace.t, &op, play_t, ACCENT_LIGHT);
                                        }
                                    }
                                }
                            }
                            if self.cmap != ColorMap::ThreePanel
                                && self.compare_layout != CompareLayout::SideBySide
                            {
                                if let Some(rb) = &self.result_b {
                                    if self.frame_b_now().is_some() {
                                        ui.label(
                                            RichText::new(self.compare_slot_title('B'))
                                            .size(14.0)
                                            .color(TEXT_PRIMARY)
                                            .strong(),
                                        );
                                        if let Some(tex_b) = &self.view_b_tex {
                                            show_scaled_image(ui, tex_b, pair_scale);
                                            draw_panel_footer(
                                                ui,
                                                rb,
                                                footer_index(rb, self.current_play_t()),
                                                self.cmap,
                                            );
                                        }
                                    }
                                }
                            }
                        }
                            });
                    });
                if viz.response.contains_pointer() {
                    let factor = ui.input(|i| i.zoom_delta());
                    if (factor - 1.0).abs() > 0.001 {
                        self.view_zoom = cansim::layout::apply_zoom_factor(self.view_zoom, factor);
                    }
                }
            });

        if self.help_open {
            let mut open = self.help_open;
            egui::Window::new("CanSim Help & Settings Guide")
                .open(&mut open)
                .collapsible(false)
                .resizable(true)
                .default_width(640.0)
                .default_height(560.0)
                .frame(
                    Frame::none()
                        .fill(BG_MEDIUM)
                        .stroke(Stroke::new(1.0_f32, BORDER))
                        .rounding(Rounding::same(8.0))
                        .inner_margin(Margin::same(14.0)),
                )
                .show(ctx, |ui| {
                    egui::ScrollArea::vertical()
                        .auto_shrink([false, false])
                        .show(ui, |ui| {
                            help_guide(ui);
                            ui.add_space(8.0);
                            if ghost_button(ui, "Close")
                                .hover_tip("Close this guide. Esc also closes it.")
                                .clicked()
                            {
                                self.help_open = false;
                            }
                        });
                });
            if !open {
                self.help_open = false;
            }
        }

        // Path, slice, flip, and compare can change after the first refresh.
        // Start the background job in this same frame so a file dialog does not
        // leave the preview stale until the next mouse move.
        self.refresh_preview();

        let activity = RepaintActivity {
            simulation_running: self.running,
            playback_running: self.play && self.has_frames(),
            mp4_export_running: self.exporting,
            background_preview_running: self.preview_job_running(),
        };
        if should_request_repaint(activity) {
            ctx.request_repaint();
        } else if self.preview_needs_rebuild() {
            // A file dialog can return without another input event. Wake again so
            // the background preview starts and the idle cache can settle.
            ctx.request_repaint();
            ctx.request_repaint_after(std::time::Duration::from_millis(40));
        }
    }
}

fn colormap_tip(cmap: ColorMap) -> &'static str {
    match cmap {
        ColorMap::OpenFoamPro => {
            "OpenFOAM Pro: gas speed in m/s with a Turbo colormap and light Schlieren edge contrast."
        }
        ColorMap::ThreePanel => {
            "3-Panel: three synced field views stacked together. Each slot starts as Pressure, Velocity, or Schlieren and can be switched to any field mode."
        }
        ColorMap::LogOverpressure | ColorMap::Pressure => {
            "Pressure: blast overpressure on a log scale so the muzzle pulse and the weaker far field both stay visible."
        }
        ColorMap::Velocity => "Velocity: local gas speed in m/s.",
        ColorMap::Schlieren => {
            "Numerical Schlieren: density-gradient magnitude, the same kind of picture a shadowgraph records."
        }
        ColorMap::Mach => "Mach: local gas speed divided by the local sound speed.",
        ColorMap::Temperature => "Temperature: gas temperature in kelvin.",
        ColorMap::Overpressure => "Overpressure: signed pressure change from ambient, in bar.",
    }
}

fn help_heading(ui: &mut egui::Ui, title: &str) {
    ui.add_space(8.0);
    ui.label(RichText::new(title).size(15.0).color(TEXT_PRIMARY).strong());
    ui.add_space(4.0);
}

fn help_body(ui: &mut egui::Ui, text: &str) {
    ui.label(RichText::new(text).size(13.0).color(TEXT_SECONDARY));
}

fn help_guide(ui: &mut egui::Ui) {
    ui.label(
        RichText::new("CanSim Help & Settings Guide")
            .size(18.0)
            .color(TEXT_PRIMARY)
            .strong(),
    );
    help_body(
        ui,
        "Hover any control for a short explanation. This guide covers the same settings in shooter language.",
    );

    help_heading(ui, "Quick Start");
    help_body(
        ui,
        "1. In 1. Geometry, load a suppressor STL with Browse A. Confirm the breech is on the left and the muzzle is on the right. Use Flip Breech / Muzzle or Axis if the cutaway is reversed.",
    );
    help_body(
        ui,
        "2. In 2. Ballistics, pick Load / Caliber and barrel length. Those set the muzzle uncorking pressure, gas temperature, and blowdown. Thread depth seats a cylindrical barrel inside the rear threads so the blast chamber starts at the barrel muzzle. Drag the slider, type millimetres, pick 1/2×28 or 5/8×24, or click the cutaway. The preview updates before Run. Simulate bullet is on by default: the bullet plugs each baffle bore and pushes a precursor wave. Turn it off for a gas-only run that matches older versions.",
    );
    help_body(
        ui,
        "3. Leave the virtual mic at the same distance and angle for every can you want to compare, then click Run at the bottom of the left sidebar. After the run, Speed plays the saved frames from 0.02× slow motion up to 4.00×.",
    );
    help_body(
        ui,
        "4. After the solve, play the frames, switch views, and export an MP4, PNG, or CSV. Load STL B and enable Compare A vs B to screen two designs together. Compare Fit keeps both cans on screen. Use Fit, -, +, or Ctrl+mouse wheel to zoom, then scroll or drag to pan.",
    );
    help_body(
        ui,
        "Save Sim writes the finished single or Compare run to a .cansim file. Open Sim reloads that file with the same frames, waveforms, metrics, and crisp walls, even if the original STL was moved. Keep Baseline holds that saved can, then Browse B and Run to simulate only the new design. Open 2nd Sim or Open Two Sims compares two saved runs without solving again. Close Compare returns to the single-can view. Reset stops any run and clears both cans so a new STL can be loaded.",
    );

    help_heading(ui, "Moving Bullet");
    help_body(
        ui,
        "Simulate bullet is on by default. A rigid bullet of the selected caliber travels down the bore at muzzle velocity, plugs each baffle hole as it passes, and pushes a small precursor pressure wave ahead of the nose. High-pressure gas starts trailing the bullet once its base clears the barrel stub. Uncheck Simulate bullet for a gas-only solve when you want to compare with older CanSim runs.",
    );

    help_heading(ui, "Solver Modes");
    help_body(
        ui,
        "2D Axi is a fast high-resolution axisymmetric slice. Use it to screen baffle count, cone angle, spacing, and blast-chamber volume.",
    );
    help_body(
        ui,
        "3D is the default full voxel solver. It captures asymmetric single-side clips, round ports, and helical lattices. Exterior air along the tube is skipped so the grid can stay finer around the baffles and muzzle blast.",
    );
    help_body(
        ui,
        "Fast, Standard, High, Ultra, and Max set the grid fineness. 2D cells are 0.50 mm, 0.35 mm, 0.25 mm, 0.22 mm, and 0.20 mm. 3D uses a GPU when one is available and falls back to the CPU automatically. GPU High, Ultra, and Max can reach about 0.50 mm, 0.40 mm, and 0.32 mm. A smaller GPU clamps the 3D grid coarser so the run still starts. The header shows GPU: adapter or CPU.",
    );
    help_body(
        ui,
        "Open clips, Slice 0 deg, and Slice 90 deg draw one flat cut through the true axis center, so threads and baffle throats stay sharp. Slice angle rotates the can to show different view angles from 0 deg to 359 deg. After a 3D run, drag Slice angle during playback to re-cut the stored volume without solving again. 2D Axi solves one cut, so a new 2D angle needs another Run. Azimuthal average is a 360 degree circumferential average of the solid wall.",
    );

    help_heading(ui, "Virtual Mic Placement");
    help_body(
        ui,
        "Distance mm is the range from the muzzle exit to the exterior probe. Keep it identical between cans.",
    );
    help_body(
        ui,
        "Angle deg: 0 deg is straight downrange in the jet, 90 deg is beside the muzzle and is the default, and angles past 90 deg face back toward the shooter's ear. The control currently runs from 0 to 90 deg, so 90 deg is the side-of-muzzle reading.",
    );
    help_body(
        ui,
        "Bare-muzzle baseline is on by default. It uses the same load, barrel, mode, quality, and bullet setting with no can, and the result is cached. 1 m and the shooter's ear are far-field meters: 1 m beside the blast exit, and the SAAMI ear 152 mm off the bore and 305 mm behind the breech.",
    );

    help_heading(ui, "Reading the Views");
    help_body(
        ui,
        "OpenFOAM Pro shows gas speed in m/s with a Turbo colormap and light Schlieren edge contrast.",
    );
    help_body(
        ui,
        "3-Panel stacks three synced field views in one view, with the mic waveform underneath. The slots start as Pressure, Velocity, and Numerical Schlieren. Use the Panel 1 / 2 / 3 menus to put any field mode in any slot.",
    );
    help_body(
        ui,
        "Pressure views show blast overpressure. Log Pressure keeps both the sharp muzzle pulse and the weaker far field readable. Velocity is gas speed. Numerical Schlieren is the density-gradient picture, similar to a shadowgraph. Mach and Temperature show local Mach number and gas temperature.",
    );

    help_heading(ui, "Reading the Metrics");
    help_body(
        ui,
        "Positive Peak Overpressure +OP is the highest pressure above ambient at the mic, reported in pascals and dB SPL.",
    );
    help_body(
        ui,
        "A-weighted peak is the instantaneous peak of the A-weighted waveform, in dB(A). It is not Fast or Impulse time-weighted RMS. A-weighted SEL is the exposure of that same filtered waveform.",
    );
    help_body(
        ui,
        "1 m is the MIL-STD-1474E / SAAMI muzzle meter: 1 m from the blast exit, 90 degrees beside the bore, at bore height. The shooter's ear follows SAAMI Z299.6 for a long gun: 152 mm off the bore and 305 mm behind the breech, so the station moves with barrel length. A seated can moves the blast exit forward by the can length minus the thread depth. Both far-field traces are carried out from a closed Kirchhoff surface around the muzzle because the CFD mesh cannot reach 1 m.",
    );
    help_body(
        ui,
        "Bare-muzzle baseline solves the same load, barrel, mode, quality, and bullet setting with no can. Quieter-than-bare is bare minus can, so a positive number means the can is quieter. The bare result is cached for that load, barrel, quality, and mode.",
    );
    help_body(
        ui,
        "Total Swing is the full pressure excursion, the largest absolute change from ambient, including the negative phase.",
    );
    help_body(
        ui,
        "Exit Jet m/s is the peak gas speed leaving the muzzle. Breech Backpressure Impulse is the pressure-time load at the breech, in Pa.s, with the peak breech pressure beside it.",
    );
    help_body(
        ui,
        "Absolute dB numbers move with ammo, barrel, mic distance, and mic angle. The relative delta dB between two cans, run with the same settings, is the most reliable comparison.",
    );
}

fn footer_index(res: &SimResult, t: f64) -> usize {
    cansim::compare::frame_index_at_time(&cansim::compare::frame_times(res), t)
}

fn draw_panel_footer(ui: &mut egui::Ui, res: &SimResult, frame_idx: usize, cmap: ColorMap) {
    let frame = res
        .frames
        .get(frame_idx.min(res.frames.len().saturating_sub(1)));
    let z_mm = frame
        .map(|f| (f.z0 + f.nz as f32 * f.dz) * 1e3)
        .unwrap_or(0.0);
    let scale_txt = frame
        .map(|f| {
            let (lo, hi) = cansim::viz::colorbar_range(f, cmap);
            format!("{lo:.0}–{hi:.0} {}", cmap.unit())
        })
        .unwrap_or_default();
    ui.horizontal(|ui| {
        let (bar, _) = ui.allocate_exact_size(Vec2::new(46.0, 14.0), egui::Sense::hover());
        let painter = ui.painter_at(bar);
        let y = bar.center().y;
        painter.line_segment(
            [egui::pos2(bar.left(), y), egui::pos2(bar.right(), y)],
            Stroke::new(2.0_f32, TEXT_PRIMARY),
        );
        painter.line_segment(
            [
                egui::pos2(bar.left(), y - 4.0),
                egui::pos2(bar.left(), y + 4.0),
            ],
            Stroke::new(1.5_f32, TEXT_PRIMARY),
        );
        painter.line_segment(
            [
                egui::pos2(bar.right(), y - 4.0),
                egui::pos2(bar.right(), y + 4.0),
            ],
            Stroke::new(1.5_f32, TEXT_PRIMARY),
        );
        ui.label(
            RichText::new(format!(
                "20 mm    Z {z_mm:.0} mm    {scale_txt}    MIC OVERPRESSURE"
            ))
            .size(11.0)
            .color(TEXT_MUTED),
        );
        let (rect, _) = ui.allocate_exact_size(Vec2::new(120.0, 16.0), egui::Sense::hover());
        let painter = ui.painter_at(rect);
        painter.rect_filled(rect, 2.0, Color32::from_rgb(12, 16, 22));
        let n = res.trace.p_mic.len().min(res.trace.t.len());
        if n >= 2 {
            let mut lo = f64::INFINITY;
            let mut hi = f64::NEG_INFINITY;
            for p in res.trace.p_mic.iter().take(n) {
                lo = lo.min(*p);
                hi = hi.max(*p);
            }
            let span = (hi - lo).max(1.0);
            let mut pts = Vec::with_capacity(n);
            for i in 0..n {
                let x = rect.left() + rect.width() * (i as f32 / (n - 1) as f32);
                let frac = ((res.trace.p_mic[i] - lo) / span) as f32;
                let y = rect.bottom() - 2.0 - (rect.height() - 4.0) * frac;
                pts.push(egui::pos2(x, y));
            }
            painter.add(egui::Shape::line(pts, Stroke::new(1.2_f32, ACCENT)));
        }
    });
}

fn pair_fit_scale(
    a: &TextureHandle,
    b: &TextureHandle,
    pane_w: f32,
    pane_h: f32,
    layout: CompareLayout,
    chrome_h: f32,
    zoom: f32,
) -> f32 {
    let img_w = a.size_vec2().x.max(b.size_vec2().x).max(1.0);
    let img_h = a.size_vec2().y.max(b.size_vec2().y).max(1.0);
    let layout = match layout {
        CompareLayout::Stacked => cansim::layout::PairLayout::Stacked,
        CompareLayout::SideBySide => cansim::layout::PairLayout::SideBySide,
    };
    let fit = cansim::layout::pair_fit(pane_w, pane_h, img_w, img_h, layout, chrome_h);
    fit.scale * cansim::layout::clamp_view_zoom(zoom)
}

fn insert_mm_from_preview_click(
    tex: &TextureHandle,
    wall: Option<&WallOverlay>,
    img_rect: egui::Rect,
    click: egui::Pos2,
) -> Option<f32> {
    let wall = wall?;
    if !img_rect.contains(click) {
        return None;
    }
    let size = tex.size_vec2();
    let u = ((click.x - img_rect.left()) / img_rect.width().max(1.0)).clamp(0.0, 1.0);
    let v = ((click.y - img_rect.top()) / img_rect.height().max(1.0)).clamp(0.0, 1.0);
    let z = cansim::viz::preview_click_z(
        size.x as u32,
        size.y as u32,
        wall,
        u * size.x,
        v * size.y,
    )?;
    let insert_mm = ((z - wall.breech_z) * 1000.0).clamp(0.0, 35.0);
    Some(insert_mm)
}

fn show_fitted_preview(
    ui: &mut egui::Ui,
    tex: &TextureHandle,
    wall: Option<&WallOverlay>,
    max_height: f32,
    zoom: f32,
) -> Option<f32> {
    let avail = ui.available_size();
    let size = tex.size_vec2();
    let scale = (avail.x / size.x.max(1.0))
        .min(max_height.max(1.0) / size.y.max(1.0))
        .clamp(0.05, 4.0)
        * cansim::layout::clamp_view_zoom(zoom);
    let mut drawn = size * scale;
    if drawn.x > avail.x && avail.x > 1.0 {
        drawn *= avail.x / drawn.x;
    }
    let (rect, response) = ui.allocate_exact_size(
        egui::vec2(avail.x.max(1.0), drawn.y),
        egui::Sense::click(),
    );
    let x = rect.left() + ((rect.width() - drawn.x) * 0.5).max(0.0);
    let img_rect = egui::Rect::from_min_size(egui::pos2(x, rect.top()), drawn);
    ui.put(
        img_rect,
        egui::Image::new(tex)
            .fit_to_exact_size(drawn)
            .maintain_aspect_ratio(true),
    );
    let response = response.hover_tip(
        "Click the cutaway to set barrel insertion. The gold muzzle mark shows where the barrel ends.",
    );
    if response.clicked() {
        if let Some(pos) = response.interact_pointer_pos() {
            return insert_mm_from_preview_click(tex, wall, img_rect, pos);
        }
    }
    None
}

fn show_scaled_preview(
    ui: &mut egui::Ui,
    tex: &TextureHandle,
    scale: f32,
    wall: Option<&WallOverlay>,
) -> Option<f32> {
    let size = tex.size_vec2();
    let drawn = size * scale;
    let (rect, response) = ui.allocate_exact_size(drawn, egui::Sense::click());
    ui.put(
        rect,
        egui::Image::new(tex)
            .fit_to_exact_size(drawn)
            .maintain_aspect_ratio(true),
    );
    let response = response.hover_tip(
        "Click the cutaway to set barrel insertion. The gold muzzle mark shows where the barrel ends.",
    );
    if response.clicked() {
        if let Some(pos) = response.interact_pointer_pos() {
            return insert_mm_from_preview_click(tex, wall, rect, pos);
        }
    }
    None
}

fn show_fitted_image_in(ui: &mut egui::Ui, tex: &TextureHandle, max_height: f32, zoom: f32) {
    let avail = ui.available_size();
    let size = tex.size_vec2();
    let scale = (avail.x / size.x.max(1.0))
        .min(max_height.max(1.0) / size.y.max(1.0))
        .clamp(0.05, 4.0)
        * cansim::layout::clamp_view_zoom(zoom);
    let drawn = size * scale;
    let (rect, _) = ui.allocate_exact_size(
        egui::vec2(avail.x.max(drawn.x), drawn.y),
        egui::Sense::hover(),
    );
    let x = rect.left() + ((rect.width() - drawn.x) * 0.5).max(0.0);
    let img_rect = egui::Rect::from_min_size(egui::pos2(x, rect.top()), drawn);
    ui.put(
        img_rect,
        egui::Image::new(tex)
            .fit_to_exact_size(drawn)
            .maintain_aspect_ratio(true),
    );
}

fn side_by_side_title(ui: &mut egui::Ui, title: &str) {
    let top = ui.cursor().top();
    ui.add(
        egui::Label::new(
            RichText::new(title)
                .size(13.0)
                .color(TEXT_PRIMARY)
                .strong(),
        )
        .wrap(),
    );
    let used = ui.cursor().top() - top;
    let want = 36.0;
    if used < want {
        ui.add_space(want - used);
    }
}

fn show_scaled_image(ui: &mut egui::Ui, tex: &TextureHandle, scale: f32) {
    let size = tex.size_vec2();
    ui.add(
        egui::Image::new(tex)
            .fit_to_exact_size(size * scale)
            .maintain_aspect_ratio(true),
    );
}

fn metrics_ui(ui: &mut egui::Ui, title: &str, result: &cansim::sim::SimResult) {
    let m = &result.metrics;
    ui.label(RichText::new(title).color(TEXT_PRIMARY).strong());
    ui.label(
        RichText::new(format!(
            "Peak +OP  {:.0} Pa    {:.1} dB SPL",
            m.peak_overpressure_pa, m.peak_spl_db
        ))
        .size(12.0)
        .color(TEXT_SECONDARY),
    );
    ui.label(
        RichText::new(format!(
            "Max swing |dp|  {:.0} Pa    {:.1} dB",
            m.peak_swing_pa, m.peak_swing_db
        ))
        .size(12.0)
        .color(TEXT_SECONDARY),
    );
    ui.label(
        RichText::new(format!("A-weighted SEL  {:.1} dB", m.a_sel_db))
            .size(12.0)
            .color(TEXT_SECONDARY),
    );
    ui.label(
        RichText::new(format!("A-weighted peak  {:.1} dB(A)", m.peak_a_db))
            .size(12.0)
            .color(TEXT_SECONDARY),
    )
    .hover_tip("Instantaneous peak of the A-weighted near-mic waveform, not Fast or Impulse RMS.");
    let f = &result.farfield;
    ui.label(
        RichText::new(format!(
            "1 m 90°  {:.1} dB SPL   {:.1} dB(A)",
            f.mic_1m.peak_spl_db, f.mic_1m.peak_a_db
        ))
        .size(12.0)
        .color(TEXT_SECONDARY),
    )
    .hover_tip("MIL-STD-1474E / SAAMI Z299.6: 1 m from the blast exit, 90° to the bore, at bore height. Propagated from a Kirchhoff surface.");
    ui.label(
        RichText::new(format!(
            "Shooter's ear  {:.1} dB SPL   {:.1} dB(A)",
            f.mic_ear.peak_spl_db, f.mic_ear.peak_a_db
        ))
        .size(12.0)
        .color(TEXT_SECONDARY),
    )
    .hover_tip("SAAMI Z299.6 long-gun ear: 152 mm off the bore, 305 mm behind the breech, at bore height.");
    if f.too_short {
        ui.label(
            RichText::new(&f.warning)
                .size(11.0)
                .color(STATUS_WARN),
        );
    }
    for (i, rx) in f.receivers.iter().enumerate() {
        ui.label(
            RichText::new(format!(
                "{}  {:.1} dB SPL   {:.1} dB(A)   SEL {:.1} dB",
                rx.spec.name, rx.mic.peak_spl_db, rx.mic.peak_a_db, rx.mic.a_sel_db
            ))
            .size(12.0)
            .color(TEXT_SECONDARY),
        );
        if let Some(db) = rx.bullet_peak_db {
            let note = if rx.passage_overlaps_blast {
                format!("  bullet passage {db:.1} dB, overlaps the blast peak")
            } else {
                format!("  bullet passage {db:.1} dB, kept out of the gas-blast level")
            };
            ui.label(RichText::new(note).size(11.0).color(TEXT_MUTED));
        }
        if let Some(d) = &result.bare_delta {
            if let Some((_, quieter)) = d.receivers_a_db.get(i) {
                ui.label(
                    RichText::new(format!("  {quieter:.1} dB(A) quieter than bare"))
                        .size(12.0)
                        .color(STATUS_GOOD),
                );
            }
        }
    }
    if let Some(d) = &result.bare_delta {
        ui.label(
            RichText::new(format!(
                "{:.1} dB quieter than bare at 1 m   {:.1} dB(A)",
                d.m1_spl_db, d.m1_a_db
            ))
            .size(12.0)
            .color(STATUS_GOOD),
        );
        ui.label(
            RichText::new(format!(
                "{:.1} dB quieter than bare at the ear   {:.1} dB(A)",
                d.ear_spl_db, d.ear_a_db
            ))
            .size(12.0)
            .color(STATUS_GOOD),
        );
        if result.bare.as_ref().is_some_and(|b| b.from_cache) {
            ui.label(
                RichText::new("Bare baseline reused from cache.")
                    .size(11.0)
                    .color(TEXT_MUTED),
            );
        }
    }
    ui.label(
        RichText::new(format!("Exit jet peak  {:.0} m/s", m.exit_jet_peak_mps))
            .size(12.0)
            .color(TEXT_SECONDARY),
    );
    ui.label(
        RichText::new(format!(
            "Breech impulse  {:.3} Pa.s    peak {:.0} Pa",
            m.breech_impulse_pa_s, m.peak_breech_pa
        ))
        .size(12.0)
        .color(TEXT_SECONDARY),
    );
}

fn delta_badge(ui: &mut egui::Ui, label: &str, value: f64, unit: &str) {
    let color = if value.abs() < 0.05 {
        TEXT_SECONDARY
    } else if value < 0.0 {
        STATUS_GOOD
    } else {
        ORANGE
    };
    ui.horizontal(|ui| {
        ui.label(RichText::new(label).size(12.0).color(TEXT_SECONDARY));
        status_pill(ui, &format!("{value:+.2} {unit}"), color);
    });
}

fn waveform_ui(ui: &mut egui::Ui, t: &[f64], p: &[f64], play_t: f64, color: Color32) {
    if t.len() < 2 {
        return;
    }
    let (rect, _) =
        ui.allocate_exact_size(egui::vec2(ui.available_width(), 62.0), egui::Sense::hover());
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, 4.0, BG_INPUT);
    painter.rect_stroke(rect, 4.0, Stroke::new(1.0_f32, BORDER));
    let t0 = t[0];
    let t1 = *t.last().unwrap();
    let mut pmin = f64::INFINITY;
    let mut pmax = f64::NEG_INFINITY;
    for &v in p {
        pmin = pmin.min(v);
        pmax = pmax.max(v);
    }
    if (pmax - pmin).abs() < 1.0 {
        pmax = pmin + 1.0;
    }
    // Light grid, matching the trend-plot look.
    for i in 1..4 {
        let y = rect.top() + rect.height() * (i as f32) / 4.0;
        painter.line_segment(
            [egui::pos2(rect.left(), y), egui::pos2(rect.right(), y)],
            Stroke::new(
                1.0_f32,
                Color32::from_rgba_unmultiplied(0x44, 0x44, 0x44, 90),
            ),
        );
    }
    let mut pts = Vec::with_capacity(t.len());
    for i in 0..t.len() {
        let x = rect.left() + ((t[i] - t0) / (t1 - t0).max(1e-12)) as f32 * rect.width();
        let yn = ((p[i] - pmin) / (pmax - pmin)) as f32;
        let y = rect.bottom() - yn * rect.height();
        pts.push(egui::pos2(x, y));
    }
    painter.add(egui::Shape::line(pts, Stroke::new(1.6_f32, color)));
    let xn = ((play_t - t0) / (t1 - t0).max(1e-12)).clamp(0.0, 1.0) as f32;
    let x = rect.left() + xn * rect.width();
    painter.line_segment(
        [egui::pos2(x, rect.top()), egui::pos2(x, rect.bottom())],
        Stroke::new(1.2_f32, ORANGE),
    );
}

fn app_icon() -> egui::IconData {
    let bytes = include_bytes!("../assets/cansim_256.png");
    let img = image::load_from_memory(bytes)
        .expect("CanSim icon")
        .into_rgba8();
    let (width, height) = img.dimensions();
    egui::IconData {
        rgba: img.into_raw(),
        width,
        height,
    }
}

fn settings_path() -> PathBuf {
    if let Some(appdata) = std::env::var_os("APPDATA") {
        return PathBuf::from(appdata).join("CanSim").join("settings.txt");
    }
    let home = std::env::var_os("HOME")
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("."));
    home.join(".config").join("cansim").join("settings.txt")
}

fn load_sidebar_width() -> f32 {
    let Ok(text) = std::fs::read_to_string(settings_path()) else {
        return SIDEBAR_WIDTH;
    };
    for line in text.lines() {
        if let Some(value) = line.strip_prefix("sidebar_width=") {
            if let Ok(width) = value.trim().parse::<f32>() {
                return cansim::layout::clamp_sidebar_width(width);
            }
        }
    }
    SIDEBAR_WIDTH
}

fn save_sidebar_width(width: f32) {
    let path = settings_path();
    if let Some(dir) = path.parent() {
        let _ = std::fs::create_dir_all(dir);
    }
    let _ = std::fs::write(path, format!("sidebar_width={:.1}\n", cansim::layout::clamp_sidebar_width(width)));
}

pub fn run_gui() -> eframe::Result<()> {
    let opts = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1440.0, 920.0])
            .with_title(cansim::app_title())
            .with_icon(app_icon()),
        ..Default::default()
    };
    let title = cansim::app_title();
    eframe::run_native(
        &title,
        opts,
        Box::new(|cc| {
            apply_theme(&cc.egui_ctx);
            Ok(Box::new(CanSimApp::default()))
        }),
    )
}

#[allow(dead_code)]
fn _accent_dark() {
    let _ = ACCENT_DARK;
}
