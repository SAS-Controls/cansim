//! Native egui desktop interface.

use cansim::ammo::{AmmoPreset, BlastDrive};
use cansim::export::{save_csv, save_gif, save_png, save_png_sequence};
use cansim::mesh::{LoadedCan, OrientOptions, SliceMode};
use cansim::metrics::{CompareDelta, Metrics};
use cansim::sim::{
    load_can, preview_can, run_compare, run_simulation, Progress, Quality, SimConfig, SimMode,
    SimResult,
};
use cansim::viz::{render_cutaway, render_mask_preview, ColorMap, CutawayFrame};
use eframe::egui::{self, ColorImage, TextureHandle, TextureOptions};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver};
use std::sync::Arc;
use std::thread;
use std::time::Instant;

enum WorkerMsg {
    Progress { #[allow(dead_code)] slot: char, p: Progress },
    DoneA(Result<SimResult, String>),
    DoneCompare(Result<(SimResult, SimResult, CompareDelta), String>),
}

pub struct CanSimApp {
    path_a: Option<PathBuf>,
    path_b: Option<PathBuf>,
    can_a: Option<LoadedCan>,
    can_b: Option<LoadedCan>,
    compare: bool,
    flip: bool,
    axis_override: Option<usize>,
    mode: SimMode,
    quality: Quality,
    slice: SliceMode,
    ammo: AmmoPreset,
    barrel_in: f32,
    custom_p_bar: f32,
    custom_t: f32,
    custom_tau_ms: f32,
    custom_bore_mm: f32,
    mic_mm: f32,
    mic_deg: f32,
    cmap: ColorMap,
    running: bool,
    stop: Arc<AtomicBool>,
    rx: Option<Receiver<WorkerMsg>>,
    started: Option<Instant>,
    progress: f32,
    status: String,
    live_frame: Option<CutawayFrame>,
    result_a: Option<SimResult>,
    result_b: Option<SimResult>,
    delta: Option<CompareDelta>,
    play: bool,
    loop_play: bool,
    play_speed: f32,
    frame_idx: usize,
    last_tick: Instant,
    preview_tex: Option<TextureHandle>,
    view_tex: Option<TextureHandle>,
    preview_dirty: bool,
}

impl Default for CanSimApp {
    fn default() -> Self {
        Self {
            path_a: None,
            path_b: None,
            can_a: None,
            can_b: None,
            compare: false,
            flip: false,
            axis_override: None,
            mode: SimMode::Axisymmetric,
            quality: Quality::Fast,
            slice: SliceMode::AzimuthalAverage,
            ammo: AmmoPreset::Lr22Standard,
            barrel_in: 16.0,
            custom_p_bar: 48.0,
            custom_t: 1850.0,
            custom_tau_ms: 0.30,
            custom_bore_mm: 5.70,
            mic_mm: 150.0,
            mic_deg: 90.0,
            cmap: ColorMap::LogPressure,
            running: false,
            stop: Arc::new(AtomicBool::new(false)),
            rx: None,
            started: None,
            progress: 0.0,
            status: "Drop an STL or click Browse.".into(),
            live_frame: None,
            result_a: None,
            result_b: None,
            delta: None,
            play: false,
            loop_play: true,
            play_speed: 1.0,
            frame_idx: 0,
            last_tick: Instant::now(),
            preview_tex: None,
            view_tex: None,
            preview_dirty: true,
        }
    }
}

impl CanSimApp {
    fn orient(&self) -> OrientOptions {
        OrientOptions {
            flip_breech: self.flip,
            axis_override: self.axis_override,
        }
    }

    fn config(&self) -> SimConfig {
        let mut cfg = SimConfig::default();
        cfg.mode = self.mode;
        cfg.quality = self.quality;
        cfg.slice = self.slice;
        cfg.ammo = self.ammo;
        cfg.barrel_in = self.barrel_in as f64;
        cfg.mic_distance_m = self.mic_mm as f64 / 1000.0;
        cfg.mic_angle_deg = self.mic_deg as f64;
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
            });
        }
        cfg
    }

    fn reload_cans(&mut self) {
        let opt = self.orient();
        if let Some(p) = &self.path_a {
            match load_can(p, &opt) {
                Ok(c) => {
                    self.status = format!(
                        "Loaded {}  ·  {:.0} mm OAL  ·  {:.1} mm OD  ·  breech at inlet",
                        c.name,
                        c.length * 1000.0,
                        c.od * 1000.0
                    );
                    self.can_a = Some(c);
                }
                Err(e) => self.status = e,
            }
        }
        if let Some(p) = &self.path_b {
            self.can_b = load_can(p, &opt).ok();
        }
        self.preview_dirty = true;
    }

    fn browse(&mut self, slot_b: bool) {
        if let Some(path) = rfd::FileDialog::new()
            .add_filter("STL", &["stl"])
            .pick_file()
        {
            if slot_b {
                self.path_b = Some(path);
            } else {
                self.path_a = Some(path);
            }
            self.reload_cans();
        }
    }

    fn start_run(&mut self) {
        let Some(path_a) = self.path_a.clone() else {
            self.status = "Load a suppressor STL first.".into();
            return;
        };
        self.running = true;
        self.stop = Arc::new(AtomicBool::new(false));
        self.started = Some(Instant::now());
        self.progress = 0.0;
        self.result_a = None;
        self.result_b = None;
        self.delta = None;
        self.live_frame = None;
        self.frame_idx = 0;
        self.status = "Running…".into();
        let (tx, rx) = mpsc::channel();
        self.rx = Some(rx);
        let cfg = self.config();
        let stop = self.stop.clone();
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
                let res = run_simulation(&path_a, &cfg, stop, |p| {
                    let _ = tx2.send(WorkerMsg::Progress { slot: 'A', p });
                });
                let _ = tx.send(WorkerMsg::DoneA(res));
            }
        });
    }

    fn poll_worker(&mut self, ctx: &egui::Context) {
        let Some(rx) = &self.rx else { return };
        let mut done = false;
        while let Ok(msg) = rx.try_recv() {
            match msg {
                WorkerMsg::Progress { p, .. } => {
                    self.progress = (p.t / p.t_end.max(1e-9)) as f32;
                    if let Some(f) = p.frame {
                        self.live_frame = Some(f);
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
                            self.status = format!("Done in {:.1} s. {}", r.wall_s, r.notes);
                            self.frame_idx = r.frames.len().saturating_sub(1);
                            self.result_a = Some(r);
                            self.play = true;
                        }
                        Err(e) => self.status = e,
                    }
                    done = true;
                }
                WorkerMsg::DoneCompare(res) => {
                    match res {
                        Ok((a, b, d)) => {
                            self.status = format!(
                                "Compare done. Δ peak SPL (B−A) {:+.2} dB",
                                d.peak_spl_db
                            );
                            self.frame_idx = a.frames.len().saturating_sub(1);
                            self.result_a = Some(a);
                            self.result_b = Some(b);
                            self.delta = Some(d);
                            self.play = true;
                        }
                        Err(e) => self.status = e,
                    }
                    done = true;
                }
            }
        }
        if done {
            self.running = false;
            self.rx = None;
            self.progress = 1.0;
        }
        if self.running {
            ctx.request_repaint();
        }
    }

    fn current_frame(&self) -> Option<&CutawayFrame> {
        if let Some(r) = &self.result_a {
            r.frames.get(self.frame_idx.min(r.frames.len().saturating_sub(1)))
        } else {
            self.live_frame.as_ref()
        }
    }

    fn texture_from_rgb(ctx: &egui::Context, name: &str, img: &image::RgbImage) -> TextureHandle {
        let size = [img.width() as usize, img.height() as usize];
        let mut pixels = Vec::with_capacity(size[0] * size[1]);
        for p in img.pixels() {
            pixels.push(egui::Color32::from_rgb(p[0], p[1], p[2]));
        }
        ctx.load_texture(name, ColorImage { size, pixels }, TextureOptions::NEAREST)
    }
}

impl eframe::App for CanSimApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        self.poll_worker(ctx);

        // Drag-and-drop STL.
        ctx.input(|i| {
            if let Some(f) = i.raw.dropped_files.first() {
                if let Some(path) = &f.path {
                    if path.extension().and_then(|e| e.to_str()).unwrap_or("").eq_ignore_ascii_case("stl")
                    {
                        if self.path_a.is_none() || !self.compare {
                            self.path_a = Some(path.clone());
                        } else if self.path_b.is_none() {
                            self.path_b = Some(path.clone());
                        } else {
                            self.path_a = Some(path.clone());
                        }
                    }
                }
            }
        });
        if ctx.input(|i| !i.raw.dropped_files.is_empty()) {
            self.reload_cans();
        }

        if self.play {
            if let Some(r) = &self.result_a {
                if !r.frames.is_empty() {
                    let dt = self.last_tick.elapsed().as_secs_f32();
                    if dt > 0.06 / self.play_speed.max(0.1) {
                        self.frame_idx += 1;
                        if self.frame_idx >= r.frames.len() {
                            if self.loop_play {
                                self.frame_idx = 0;
                            } else {
                                self.frame_idx = r.frames.len() - 1;
                                self.play = false;
                            }
                        }
                        self.last_tick = Instant::now();
                    }
                    ctx.request_repaint();
                }
            }
        }

        egui::SidePanel::left("controls")
            .resizable(false)
            .exact_width(320.0)
            .show(ctx, |ui| {
                ui.heading("CanSim");
                ui.label("Drop a suppressor STL, pick ammo, hit Run.");
                ui.separator();
                ui.horizontal(|ui| {
                    if ui.button("Browse STL A").clicked() {
                        self.browse(false);
                    }
                    if ui.button("Browse STL B").clicked() {
                        self.compare = true;
                        self.browse(true);
                    }
                });
                if let Some(p) = &self.path_a {
                    ui.small(p.display().to_string());
                }
                ui.checkbox(&mut self.compare, "Compare mode: Slot A vs Slot B");
                if self.compare {
                    if let Some(p) = &self.path_b {
                        ui.small(format!("B: {}", p.display()));
                    }
                }
                ui.separator();
                if ui.button("Flip Breech ↔ Muzzle").clicked() {
                    self.flip = !self.flip;
                    self.reload_cans();
                }
                ui.horizontal(|ui| {
                    ui.label("Rotate axis");
                    if ui.selectable_label(self.axis_override.is_none(), "Auto").clicked() {
                        self.axis_override = None;
                        self.reload_cans();
                    }
                    for (i, name) in [(0, "X"), (1, "Y"), (2, "Z")] {
                        if ui
                            .selectable_label(self.axis_override == Some(i), name)
                            .clicked()
                        {
                            self.axis_override = Some(i);
                            self.reload_cans();
                        }
                    }
                });
                ui.separator();
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut self.mode, SimMode::Axisymmetric, "2D Axisymmetric");
                    ui.selectable_value(&mut self.mode, SimMode::Full3D, "3D");
                });
                ui.horizontal(|ui| {
                    for q in [Quality::Fast, Quality::Standard, Quality::High] {
                        ui.selectable_value(&mut self.quality, q, q.label());
                    }
                });
                ui.horizontal(|ui| {
                    for s in [
                        SliceMode::Angle0,
                        SliceMode::Angle90,
                        SliceMode::AzimuthalAverage,
                    ] {
                        if ui
                            .selectable_label(self.slice == s, s.label())
                            .clicked()
                        {
                            self.slice = s;
                            self.preview_dirty = true;
                        }
                    }
                });
                egui::ComboBox::from_label("Ammo")
                    .selected_text(self.ammo.label())
                    .show_ui(ui, |ui| {
                        for a in AmmoPreset::ALL {
                            ui.selectable_value(&mut self.ammo, a, a.label());
                        }
                    });
                ui.add(egui::Slider::new(&mut self.barrel_in, 3.0..=20.0).text("Barrel (in)"));
                if self.ammo == AmmoPreset::Custom {
                    ui.add(egui::Slider::new(&mut self.custom_p_bar, 5.0..=500.0).text("Peak bar"));
                    ui.add(egui::Slider::new(&mut self.custom_t, 400.0..=3200.0).text("Gas T (K)"));
                    ui.add(egui::Slider::new(&mut self.custom_tau_ms, 0.05..=1.5).text("tau (ms)"));
                    ui.add(egui::Slider::new(&mut self.custom_bore_mm, 4.0..=12.0).text("Bore mm"));
                }
                ui.add(egui::Slider::new(&mut self.mic_mm, 40.0..=300.0).text("Mic distance mm"));
                ui.add(egui::Slider::new(&mut self.mic_deg, 0.0..=90.0).text("Mic angle deg"));
                ui.separator();
                ui.horizontal(|ui| {
                    if !self.running {
                        if ui.button("Run").clicked() {
                            self.start_run();
                        }
                    } else if ui.button("Stop").clicked() {
                        self.stop.store(true, Ordering::Relaxed);
                    }
                });
                ui.add(egui::ProgressBar::new(self.progress).show_percentage());
                if let Some(t0) = self.started {
                    let elapsed = t0.elapsed().as_secs_f32();
                    let eta = if self.progress > 0.02 {
                        elapsed * (1.0 - self.progress) / self.progress
                    } else {
                        0.0
                    };
                    ui.small(format!("elapsed {elapsed:.1}s   ETA {eta:.1}s"));
                }
                ui.label(&self.status);
            });

        egui::TopBottomPanel::bottom("dash").exact_height(168.0).show(ctx, |ui| {
            ui.horizontal(|ui| {
                ui.heading("Acoustics & backpressure");
                egui::ComboBox::from_label("Colormap")
                    .selected_text(self.cmap.label())
                    .show_ui(ui, |ui| {
                        for c in ColorMap::ALL {
                            ui.selectable_value(&mut self.cmap, c, c.label());
                        }
                    });
            });
            ui.columns(if self.result_b.is_some() { 3 } else { 2 }, |cols| {
                if let Some(r) = &self.result_a {
                    metrics_ui(&mut cols[0], "Can A", &r.metrics);
                    waveform_ui(&mut cols[0], &r.trace.t, &r.trace.p_mic);
                }
                if let Some(r) = &self.result_b {
                    metrics_ui(&mut cols[1], "Can B", &r.metrics);
                    waveform_ui(&mut cols[1], &r.trace.t, &r.trace.p_mic);
                    if let Some(d) = &self.delta {
                        cols[2].label(format!("Δ peak SPL (B−A): {:+.2} dB", d.peak_spl_db));
                        cols[2].label(format!("Δ A-SEL: {:+.2} dB", d.a_sel_db));
                        cols[2].label(format!("Δ breech impulse: {:+.3} Pa·s", d.breech_impulse_pa_s));
                        cols[2].label(format!("Δ exit jet: {:+.1} m/s", d.exit_jet_peak_mps));
                    }
                } else if let Some(r) = &self.result_a {
                    cols[1].label("Export");
                    if cols[1].button("Export GIF").clicked() {
                        let _ = save_gif(&r.frames, self.cmap, &PathBuf::from("cansim_blast.gif"));
                    }
                    if cols[1].button("Export PNG sequence").clicked() {
                        let _ = save_png_sequence(&r.frames, self.cmap, &PathBuf::from("cansim_frames"));
                    }
                    if cols[1].button("Export CSV waveform").clicked() {
                        let _ = save_csv(&r.trace, &PathBuf::from("cansim_waveform.csv"));
                    }
                    if cols[1].button("Export current PNG").clicked() {
                        if let Some(f) = r.frames.get(self.frame_idx) {
                            let img = render_cutaway(f, self.cmap, 3, true);
                            let _ = save_png(&img, &PathBuf::from("cansim_cutaway.png"));
                        }
                    }
                }
            });
        });

        egui::CentralPanel::default().show(ctx, |ui| {
            ui.horizontal(|ui| {
                if ui.button(if self.play { "Pause" } else { "Play" }).clicked() {
                    self.play = !self.play;
                    self.last_tick = Instant::now();
                }
                ui.checkbox(&mut self.loop_play, "Loop");
                ui.add(egui::Slider::new(&mut self.play_speed, 0.25..=4.0).text("Speed"));
                if let Some(r) = &self.result_a {
                    let max = r.frames.len().saturating_sub(1);
                    ui.add(egui::Slider::new(&mut self.frame_idx, 0..=max).text("Timeline"));
                }
            });

            if self.preview_dirty {
                if let Some(can) = &self.can_a {
                    let mask = preview_can(can, &self.config());
                    let img = render_mask_preview(&mask, 2);
                    self.preview_tex = Some(Self::texture_from_rgb(ctx, "preview", &img));
                }
                self.preview_dirty = false;
            }

            if self.result_a.is_none() && self.live_frame.is_none() {
                ui.label("2D axial cutaway preview — solid wall vs air cavity. Confirm breech / muzzle before Run.");
                if let Some(tex) = &self.preview_tex {
                    ui.image((tex.id(), tex.size_vec2()));
                }
            } else if let Some(frame) = self.current_frame().cloned() {
                let img = render_cutaway(&frame, self.cmap, 2, true);
                self.view_tex = Some(Self::texture_from_rgb(ctx, "view", &img));
                if let Some(tex) = &self.view_tex {
                    ui.image((tex.id(), tex.size_vec2()));
                }
                if let Some(rb) = &self.result_b {
                    if let Some(fb) = rb.frames.get(self.frame_idx.min(rb.frames.len().saturating_sub(1)))
                    {
                        let img_b = render_cutaway(fb, self.cmap, 2, true);
                        let tex_b = Self::texture_from_rgb(ctx, "viewb", &img_b);
                        ui.image((tex_b.id(), tex_b.size_vec2()));
                    }
                }
            }
        });
    }
}

fn metrics_ui(ui: &mut egui::Ui, title: &str, m: &Metrics) {
    ui.strong(title);
    ui.label(format!(
        "Peak OP  {:.0} Pa   {:.1} dB SPL",
        m.peak_overpressure_pa, m.peak_spl_db
    ));
    ui.label(format!("A-weighted SEL  {:.1} dB", m.a_sel_db));
    ui.label(format!("Exit jet peak  {:.0} m/s", m.exit_jet_peak_mps));
    ui.label(format!(
        "Breech impulse  {:.3} Pa·s   peak {:.0} Pa",
        m.breech_impulse_pa_s, m.peak_breech_pa
    ));
}

fn waveform_ui(ui: &mut egui::Ui, t: &[f64], p: &[f64]) {
    if t.len() < 2 {
        return;
    }
    let (rect, _) = ui.allocate_exact_size(egui::vec2(ui.available_width(), 54.0), egui::Sense::hover());
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, 2.0, egui::Color32::from_rgb(16, 18, 24));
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
    let mut pts = Vec::with_capacity(t.len());
    for i in 0..t.len() {
        let x = rect.left() + ((t[i] - t0) / (t1 - t0).max(1e-12)) as f32 * rect.width();
        let yn = ((p[i] - pmin) / (pmax - pmin)) as f32;
        let y = rect.bottom() - yn * rect.height();
        pts.push(egui::pos2(x, y));
    }
    painter.add(egui::Shape::line(pts, egui::Stroke::new(1.4_f32, egui::Color32::from_rgb(90, 200, 255))));
}

pub fn run_gui() -> eframe::Result<()> {
    let opts = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1380.0, 900.0])
            .with_title("CanSim"),
        ..Default::default()
    };
    eframe::run_native(
        "CanSim",
        opts,
        Box::new(|_cc| Ok(Box::new(CanSimApp::default()))),
    )
}
