impl CanSimApp {
    fn ensure_design_loaded(&mut self) {
        let Some(path) = self.path_a.clone() else {
            return;
        };
        let key = format!(
            "{}|{}|{:?}",
            path.display(),
            self.flip,
            self.axis_override
        );
        if self.mesh_key == key && self.can_a.is_some() {
            self.refresh_clearance();
            return;
        }
        match cansim::sim::load_can(&path, &self.orient()) {
            Ok(can) => {
                self.camera = cansim::view3d::OrbitCamera::fit(&can);
                self.mesh_preview = Some(cansim::view3d::MeshPreview::from_can(&can));
                self.section_cut = cansim::baffles::cut_section(&can);
                self.profile = cansim::baffles::bore_profile(&can);
                self.baffles = cansim::baffles::detect_from_profile(&can, &self.profile);
                if self.thread_auto_a {
                    self.thread_mm_a = cansim::mesh::detect_barrel_insert_m(&can) * 1000.0;
                }
                let name = can.name.clone();
                self.can_a = Some(can);
                self.mesh_key = key;
                self.view3d_stamp.clear();
                self.refresh_clearance();
                if self.result_a.is_none() {
                    self.status = format!("Loaded {name}");
                }
                self.settings.remember(
                    &name,
                    &path.display().to_string(),
                    "STL preview",
                );
            }
            Err(e) => self.status = e,
        }
    }

    fn refresh_clearance(&mut self) {
        let dia = self.config().drive().bore_diameter_m as f32 * 0.98;
        self.clearance = cansim::baffles::check_clearance(
            &self.baffles,
            dia,
            cansim::baffles::CLEARANCE_MARGIN_M,
        );
    }

    fn draw_help_window(&mut self, ctx: &egui::Context) {
        let mut open = self.help_open;
        egui::Window::new("CanSim Help")
            .open(&mut open)
            .default_width(620.0)
            .show(ctx, |ui| {
                help_guide(ui);
            });
        self.help_open = open;
    }

    fn draw_bench_shell(&mut self, ctx: &egui::Context) {
        self.handle_gcsim_drop(ctx);
        egui::TopBottomPanel::top("bench-top")
            .exact_height(46.0)
            .frame(Frame::none().fill(Color32::from_rgb(0x10, 0x10, 0x12)).inner_margin(Margin::symmetric(14.0, 8.0)))
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    ui.label(RichText::new("CanSim").size(16.0).color(TEXT_PRIMARY).strong());
                    ui.add_space(16.0);
                    for (tab, label) in [
                        (BenchTab::Design, "DESIGN"),
                        (BenchTab::Simulate, "SIMULATE"),
                        (BenchTab::Results, "RESULTS"),
                    ] {
                        let selected = self.tab == tab;
                        let text = RichText::new(label)
                            .size(12.0)
                            .color(if selected { Color32::WHITE } else { TEXT_SECONDARY })
                            .strong();
                        let button = egui::Button::new(text)
                            .fill(if selected { ACCENT } else { Color32::TRANSPARENT })
                            .stroke(Stroke::NONE)
                            .rounding(Rounding::same(4.0))
                            .min_size(Vec2::new(78.0, 26.0));
                        if ui.add(button).clicked() {
                            self.tab = tab;
                        }
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ghost_button(ui, "Settings").clicked() {
                            self.settings_open = !self.settings_open;
                        }
                        if ghost_button(ui, "Help").clicked() {
                            self.help_open = true;
                        }
                        ui.label(
                            RichText::new(format!("Version {}", cansim::APP_VERSION))
                                .size(11.0)
                                .color(TEXT_MUTED),
                        );
                        let status = if self.status.chars().count() > 42 {
                            let clipped: String = self.status.chars().take(40).collect();
                            format!("{clipped}…")
                        } else {
                            self.status.clone()
                        };
                        ui.label(RichText::new(status).size(11.0).color(TEXT_SECONDARY))
                            .on_hover_text(&self.status);
                    });
                });
            });

        egui::SidePanel::left("bench-left")
            .exact_width(228.0)
            .frame(Frame::none().fill(BG_MEDIUM).inner_margin(Margin::same(12.0)))
            .show(ctx, |ui| self.draw_left_sidebar(ui));

        egui::SidePanel::right("bench-right")
            .exact_width(268.0)
            .frame(Frame::none().fill(BG_MEDIUM).inner_margin(Margin::same(12.0)))
            .show(ctx, |ui| self.draw_right_settings(ui));

        egui::TopBottomPanel::bottom("bench-section")
            .exact_height(if self.tab == BenchTab::Results { 300.0 } else { 210.0 })
            .frame(Frame::none().fill(BG_DARK).inner_margin(Margin::same(8.0)))
            .show(ctx, |ui| {
                if self.tab == BenchTab::Results {
                    self.draw_results_dashboard(ui);
                } else {
                    self.draw_section_panel(ui);
                }
            });

        egui::CentralPanel::default()
            .frame(Frame::none().fill(BG_DARK).inner_margin(Margin::same(8.0)))
            .show(ctx, |ui| {
                if self.tab == BenchTab::Simulate || (self.tab == BenchTab::Results && self.result_a.is_some()) {
                    self.draw_results_view(ui, ctx);
                } else {
                    self.draw_3d_view(ui, ctx);
                }
            });

        if self.settings_open {
            self.draw_settings_window(ctx);
        }
    }

    fn handle_gcsim_drop(&mut self, ctx: &egui::Context) {
        let dropped = ctx.input(|i| {
            i.raw.dropped_files.iter().find_map(|f| {
                f.path.clone().filter(|p| {
                    p.extension()
                        .and_then(|e| e.to_str())
                        .map(|e| e.eq_ignore_ascii_case("gcsim"))
                        .unwrap_or(false)
                })
            })
        });
        if let Some(path) = dropped {
            self.open_gcsim(&path);
        }
    }

    fn open_gcsim(&mut self, path: &std::path::Path) {
        match cansim::gcsim::load_gcsim_path(path) {
            Ok(run) => {
                self.gcsim_metrics = Some(run.metrics.clone());
                self.gcsim_frames = run.frames;
                self.frame_idx = 0;
                self.play = false;
                self.result_a = None;
                if !run.stl_bytes.is_empty() {
                    let tmp = std::env::temp_dir().join("cansim-gcsim-can.stl");
                    if std::fs::write(&tmp, &run.stl_bytes).is_ok() {
                        self.path_a = Some(tmp);
                        self.mesh_key.clear();
                    }
                }
                self.status = format!("Opened {}", run.name);
                self.tab = BenchTab::Results;
                self.settings.remember(&run.name, &path.display().to_string(), "gcsim");
            }
            Err(e) => self.status = e,
        }
    }

    fn draw_left_sidebar(&mut self, ui: &mut egui::Ui) {
        let name = self
            .path_a
            .as_ref()
            .and_then(|p| p.file_stem())
            .map(|s| s.to_string_lossy().into_owned())
            .unwrap_or_else(|| "No design loaded".into());
        ui.label(RichText::new(name).size(13.0).color(TEXT_PRIMARY).strong());
        let status = if self.clearance.hits.is_empty() && self.can_a.is_some() {
            ("Checks passed", STATUS_GOOD)
        } else if self.can_a.is_some() {
            ("Clearance warning", STATUS_WARN)
        } else {
            ("Draft", TEXT_MUTED)
        };
        ui.label(RichText::new(status.0).size(11.0).color(status.1));
        ui.add_space(8.0);
        if accent_button(ui, "Load STL").clicked() {
            self.browse(false);
            self.mesh_key.clear();
        }
        if ghost_button(ui, "Open .gcsim").clicked() {
            if let Some(path) = rfd::FileDialog::new()
                .add_filter("gcsim", &["gcsim"])
                .pick_file()
            {
                self.open_gcsim(&path);
            }
        }
        ui.add_space(8.0);
        ui.label(RichText::new("CHECKS").size(10.0).color(TEXT_MUTED).strong());
        if let Some(warn) = &self.clearance.warning {
            ui.label(RichText::new(format!("×  {warn}")).size(12.0).color(STATUS_ERROR));
        } else if self.can_a.is_some() {
            ui.label(RichText::new("✓  Checks passed").size(12.0).color(STATUS_GOOD));
        } else {
            ui.label(RichText::new("Load an STL to check the bore.").size(11.0).color(TEXT_MUTED));
        }
        if let Some(can) = &self.can_a {
            ui.label(
                RichText::new(format!(
                    "{:.1} mm long  ·  {:.1} mm OD  ·  {} stations",
                    can.length * 1000.0,
                    can.od * 1000.0,
                    self.baffles.len()
                ))
                .size(11.0)
                .color(TEXT_SECONDARY),
            );
        }
        ui.add_space(10.0);
        ui.horizontal(|ui| {
            if ghost_button(ui, "Save").clicked() {
                self.save_sim_dialog();
            }
            if ghost_button(ui, "Open").clicked() {
                self.open_sim_dialog();
            }
            if ghost_button(ui, "Reset").clicked() {
                self.reset_all();
                self.mesh_key.clear();
                self.mesh_preview = None;
                self.baffles.clear();
                self.section_cut = cansim::baffles::SectionCut::default();
                self.gcsim_frames.clear();
                self.gcsim_metrics = None;
            }
        });
        ui.add_space(6.0);
        if ghost_button(ui, "Keep Baseline").clicked() {
            self.keep_as_baseline();
        }
        if ghost_button(ui, "Open 2nd Sim").clicked() {
            self.open_second_sim_dialog();
        }
        if ghost_button(ui, "Open Two Sims").clicked() {
            self.open_two_sims_dialog();
        }
        if self.compare && ghost_button(ui, "Close Compare").clicked() {
            self.close_compare();
        }
        ui.add_space(12.0);
        ui.label(RichText::new("RECENT RUNS").size(10.0).color(TEXT_MUTED).strong());
        let recent = self.settings.recent.clone();
        for run in recent {
            if ui
                .selectable_label(false, RichText::new(&run.name).size(12.0).color(TEXT_PRIMARY))
                .clicked()
            {
                let path = PathBuf::from(&run.path);
                if path.extension().and_then(|e| e.to_str()) == Some("gcsim") {
                    self.open_gcsim(&path);
                } else {
                    self.path_a = Some(path);
                    self.mesh_key.clear();
                    self.thread_auto_a = true;
                }
            }
            ui.label(RichText::new(&run.note).size(10.0).color(TEXT_MUTED));
        }
        if self.settings.recent.is_empty() {
            ui.label(
                RichText::new("Load a can to see it here.")
                    .size(11.0)
                    .color(TEXT_MUTED),
            );
        }
    }

    fn draw_right_settings(&mut self, ui: &mut egui::Ui) {
        egui::ScrollArea::vertical().show(ui, |ui| {
            ui.label(RichText::new("Suppressor").size(13.0).color(TEXT_PRIMARY).strong());
            ui.add_space(4.0);
            combo_row(ui, "Material", &mut self.material, &[
                "PA6-CF, printed",
                "Titanium",
                "Stainless",
                "Aluminum",
                "Inconel",
            ]);
            combo_row(ui, "Suppressor thread", &mut self.suppressor_thread, &[
                "1/2x28", "5/8x24", "M13.5x1LH", "M18x1",
            ]);
            combo_row(ui, "Adapter", &mut self.adapter, &[
                "Direct thread",
                "Piston booster",
                "3-lug",
            ]);
            combo_row(ui, "Barrel thread", &mut self.barrel_thread, &[
                "1/2x28", "5/8x24", ".578x28",
            ]);
            ui.add_space(6.0);
            let thread_label = "Thread depth";
            thread_depth_controls(
                ui,
                thread_label,
                &mut self.thread_mm_a,
                &mut self.thread_auto_a,
                &mut self.preview_key_a,
                "Barrel insertion into the rear threads.",
            );
            ui.add_space(10.0);
            ui.label(RichText::new("Shot").size(13.0).color(TEXT_PRIMARY).strong());
            ui.label(RichText::new("Caliber / Load").size(11.0).color(TEXT_SECONDARY));
            egui::ComboBox::from_id_salt("bench-ammo")
                .selected_text(self.ammo.label())
                .width(ui.available_width())
                .show_ui(ui, |ui| {
                    for a in AmmoPreset::ALL {
                        ui.selectable_value(&mut self.ammo, a, a.label());
                    }
                });
            let barrel_txt = format!("{:.1} in", self.barrel_in);
            setting_slider(
                ui,
                "Barrel length",
                &mut self.barrel_in,
                3.0..=20.0,
                &barrel_txt,
                "Barrel length in inches.",
            );
            ui.checkbox(&mut self.simulate_bullet, "Simulate bullet");
            if self.ammo == AmmoPreset::Custom {
                ui.add(egui::Slider::new(&mut self.custom_bore_mm, 4.0..=12.0).text("Bore mm"));
                ui.add(egui::Slider::new(&mut self.custom_p_bar, 4.0..=40.0).text("Peak bar"));
                ui.add(egui::Slider::new(&mut self.custom_t, 400.0..=2200.0).text("Gas K"));
                ui.add(egui::Slider::new(&mut self.custom_tau_ms, 0.3..=4.0).text("Decay ms"));
            }
            ui.add_space(8.0);
            ui.label(RichText::new("Solver").size(13.0).color(TEXT_PRIMARY).strong());
            ui.horizontal(|ui| {
                ui.selectable_value(&mut self.mode, SimMode::Axisymmetric, "2D Axi");
                ui.selectable_value(&mut self.mode, SimMode::Full3D, "3D");
            });
            ui.horizontal_wrapped(|ui| {
                for q in [Quality::Fast, Quality::Standard, Quality::High, Quality::Ultra, Quality::Max] {
                    ui.selectable_value(&mut self.quality, q, q.label());
                }
            });
            ui.horizontal_wrapped(|ui| {
                ui.selectable_value(&mut self.slice, SliceMode::OpenClip, "Open clips");
                ui.selectable_value(&mut self.slice, SliceMode::Angle0, "Slice 0°");
                ui.selectable_value(&mut self.slice, SliceMode::Angle90, "Slice 90°");
                ui.selectable_value(&mut self.slice, SliceMode::AzimuthalAverage, "Azimuthal");
            });
            ui.horizontal(|ui| {
                ui.label(RichText::new("Slice").size(11.0).color(TEXT_SECONDARY));
                if ui
                    .add(egui::Slider::new(&mut self.slice_angle_deg, 0.0..=359.0).suffix("°"))
                    .changed()
                {
                    self.apply_slice_to_results();
                }
            });
            ui.checkbox(&mut self.compare, "Compare A vs B");
            if self.compare {
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut self.compare_layout, CompareLayout::Stacked, "Stacked");
                    ui.selectable_value(&mut self.compare_layout, CompareLayout::SideBySide, "Side by side");
                });
            }
            if self.compare && ghost_button(ui, "Browse B").clicked() {
                self.browse(true);
            }
            ui.checkbox(&mut self.include_bare_baseline, "Bare-muzzle baseline");
            let dist = format!("{:.0} mm", self.mic_mm);
            setting_slider(ui, "Mic distance", &mut self.mic_mm, 30.0..=300.0, &dist, "Near mic distance.");
            let ang = format!("{:.0}°", self.mic_deg);
            setting_slider(ui, "Mic angle", &mut self.mic_deg, 0.0..=180.0, &ang, "0° is downrange, 90° is beside the muzzle.");
            ui.add_space(8.0);
            if !self.running {
                if accent_button(ui, "Run").clicked() {
                    self.start_run();
                    self.tab = BenchTab::Simulate;
                }
            } else if ui.button("Stop").clicked() {
                self.stop.store(true, Ordering::Relaxed);
            }
            ui.add(egui::ProgressBar::new(self.progress).show_percentage());
            if let Some(warn) = &self.clearance.warning {
                ui.label(RichText::new(format!("×  {warn}")).size(12.0).color(STATUS_ERROR));
            }
            ui.add_space(8.0);
            if ghost_button(ui, "Send to my GPU server").clicked() {
                self.send_remote_run();
            }
            if !self.remote_status.is_empty() {
                ui.label(RichText::new(&self.remote_status).size(11.0).color(TEXT_SECONDARY));
            }
        });
    }

    fn send_remote_run(&mut self) {
        let cfg = cansim::remote::RemoteConfig {
            base_url: self.settings.gpu_server_url.clone(),
            api_key: self.settings.gpu_server_key.clone(),
        };
        if !cfg.ready() {
            self.remote_status = "Enter the GPU server address and key in Settings.".into();
            self.settings_open = true;
            return;
        }
        let Some(path) = self.path_a.clone() else {
            self.remote_status = "Load an STL first.".into();
            return;
        };
        let Ok(stl) = std::fs::read(&path) else {
            self.remote_status = "Could not read the STL.".into();
            return;
        };
        let name = path
            .file_stem()
            .map(|s| s.to_string_lossy().into_owned())
            .unwrap_or_else(|| "can".into());
        let json = cansim::remote::run_request_json(
            &name,
            caliber_code(self.ammo),
            self.ammo.label(),
            self.barrel_in,
            &self.barrel_thread,
            self.thread_mm_a,
            &self.material,
        );
        self.remote_status = "Checking GPU server…".into();
        match cfg.version() {
            Ok(_) => match cfg.start_run(&json, &stl) {
                Ok(id) => self.remote_status = format!("Started remote run {id}"),
                Err(e) => self.remote_status = e,
            },
            Err(e) => self.remote_status = e,
        }
    }

    fn draw_settings_window(&mut self, ctx: &egui::Context) {
        let mut open = self.settings_open;
        egui::Window::new("Settings")
            .open(&mut open)
            .show(ctx, |ui| {
                ui.label("Optional GPU server. The local solver never needs this.");
                ui.label("Address");
                ui.text_edit_singleline(&mut self.settings.gpu_server_url);
                ui.label("Key");
                ui.add(egui::TextEdit::singleline(&mut self.settings.gpu_server_key).password(true));
                ui.label(
                    RichText::new("Saved only on this computer. The key is never shown in logs.")
                        .size(11.0)
                        .color(TEXT_MUTED),
                );
                if ghost_button(ui, "Save settings").clicked() {
                    self.settings.save();
                }
                ui.separator();
                ui.label("Axis");
                ui.horizontal(|ui| {
                    if ui.selectable_label(self.axis_override.is_none(), "Auto").clicked() {
                        self.axis_override = None;
                        self.mesh_key.clear();
                    }
                    for (i, name) in [(0, "X"), (1, "Y"), (2, "Z")] {
                        if ui.selectable_label(self.axis_override == Some(i), name).clicked() {
                            self.axis_override = Some(i);
                            self.mesh_key.clear();
                        }
                    }
                });
                if ghost_button(ui, "Flip Breech / Muzzle").clicked() {
                    self.flip = !self.flip;
                    self.mesh_key.clear();
                }
                ui.checkbox(&mut self.loop_play, "Loop playback");
            });
        if !open && self.settings_open {
            self.settings.save();
        }
        self.settings_open = open;
    }

    fn draw_3d_view(&mut self, ui: &mut egui::Ui, ctx: &egui::Context) {
        ui.horizontal(|ui| {
            ui.checkbox(&mut self.xray, "X-ray");
            ui.checkbox(&mut self.half_section, "Half section");
            egui::ComboBox::from_id_salt("host-gun")
                .selected_text(match self.host_gun {
                    HostGun::Off => "Host: Off",
                    HostGun::Pistol => "Pistol",
                    HostGun::Rifle => "Rifle",
                })
                .show_ui(ui, |ui| {
                    ui.selectable_value(&mut self.host_gun, HostGun::Off, "Off");
                    ui.selectable_value(&mut self.host_gun, HostGun::Pistol, "Pistol");
                    ui.selectable_value(&mut self.host_gun, HostGun::Rifle, "Rifle");
                });
            if ghost_button(ui, "Reset view").clicked() {
                if let Some(can) = &self.can_a {
                    self.camera.reset_fit(can);
                    self.view3d_stamp.clear();
                }
            }
        });
        let avail = ui.available_size();
        let (rect, response) = ui.allocate_exact_size(avail, egui::Sense::click_and_drag());
        if response.dragged_by(egui::PointerButton::Primary) {
            let d = response.drag_delta();
            self.camera.yaw += d.x * 0.01;
            self.camera.pitch = (self.camera.pitch + d.y * 0.01).clamp(-1.2, 1.2);
            self.view3d_stamp.clear();
        }
        if response.dragged_by(egui::PointerButton::Secondary)
            || response.dragged_by(egui::PointerButton::Middle)
        {
            let d = response.drag_delta();
            self.camera.pan_x += d.x * 0.0004 * self.camera.distance;
            self.camera.pan_y -= d.y * 0.0004 * self.camera.distance;
            self.view3d_stamp.clear();
        }
        if response.hovered() {
            let scroll = ui.input(|i| i.raw_scroll_delta.y);
            if scroll.abs() > 0.0 {
                self.camera.distance = (self.camera.distance * (1.0 - scroll * 0.0015)).clamp(0.04, 2.5);
                self.view3d_stamp.clear();
            }
        }
        self.paint_3d(ctx, rect);
        if let Some(tex) = &self.view3d_tex {
            ui.painter().image(
                tex.id(),
                rect,
                egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)),
                Color32::WHITE,
            );
        }
        self.paint_3d_overlays(ui, rect);
    }

    fn paint_3d(&mut self, ctx: &egui::Context, rect: egui::Rect) {
        let Some(mesh) = self.mesh_preview.as_ref() else {
            return;
        };
        let w = rect.width().max(64.0) as u32;
        let h = rect.height().max(64.0) as u32;
        let stamp = format!(
            "{:.3}|{:.3}|{:.3}|{:.3}|{:.3}|{}|{}|{}x{}",
            self.camera.yaw,
            self.camera.pitch,
            self.camera.distance,
            self.camera.pan_x,
            self.camera.pan_y,
            self.xray,
            self.half_section,
            w,
            h
        );
        if stamp == self.view3d_stamp && self.view3d_tex.is_some() {
            return;
        }
        let frame = cansim::view3d::render_mesh(
            mesh,
            &self.camera,
            cansim::view3d::ViewOptions {
                xray: self.xray,
                half_section: self.half_section,
                width: w.min(1100),
                height: h.min(720),
            },
        );
        let image = egui::ColorImage::from_rgba_unmultiplied(
            [frame.width as usize, frame.height as usize],
            &frame.pixels,
        );
        self.view3d_tex = Some(ctx.load_texture("can-3d", image, TextureOptions::LINEAR));
        self.view3d_stamp = stamp;
    }

    fn paint_3d_overlays(&self, ui: &mut egui::Ui, rect: egui::Rect) {
        let painter = ui.painter_at(rect);
        let w = rect.width();
        let h = rect.height();
        let project = |p: [f32; 3]| -> Option<egui::Pos2> {
            cansim::view3d::project(&self.camera, p, w, h).map(|(x, y, _)| {
                egui::pos2(rect.left() + x * rect.width() / w.max(1.0), rect.top() + y * rect.height() / h.max(1.0))
            })
        };
        // The render may be smaller than the widget; project() used the widget size
        // only if we rendered at widget size. We cap render size, so scale overlay
        // with the same camera against the widget size. Good enough.

        if self.host_gun != HostGun::Off {
            if let Some(can) = &self.can_a {
                draw_host_silhouette(&painter, &project, can, self.host_gun);
            }
        }
        if let Some(can) = &self.can_a {
            let z0 = can.bbox.min[2] - 0.02;
            let z1 = can.bbox.max[2] + 0.03;
            if let (Some(a), Some(b)) = (project([0.0, 0.0, z0]), project([0.0, 0.0, z1])) {
                dashed_line(&painter, a, b, Color32::from_rgb(0xC8, 0xC8, 0xC8));
            }
            let insert = self.thread_mm_a / 1000.0;
            let mount_z = can.bbox.min[2];
            if let Some(p) = project([0.0, can.od * 0.55, mount_z]) {
                painter.circle_stroke(p, 7.0, Stroke::new(1.6_f32, STATUS_GOOD));
                painter.text(
                    p + egui::vec2(10.0, -16.0),
                    egui::Align2::LEFT_BOTTOM,
                    format!("Mount\n{}", self.adapter),
                    FontId::proportional(11.0),
                    TEXT_PRIMARY,
                );
            }
            let inside = cansim::baffles::muzzle_inside_mm(can, insert);
            if let Some(p) = project([0.0, -can.od * 0.85, can.bbox.min[2] + insert]) {
                painter.text(
                    p + egui::vec2(8.0, 18.0),
                    egui::Align2::LEFT_TOP,
                    format!("Muzzle\n{inside:.1} mm inside the suppressor"),
                    FontId::proportional(11.0),
                    TEXT_SECONDARY,
                );
            }
            for station in &self.baffles {
                let color = if station.label == "B1" || station.is_cap {
                    Color32::from_rgb(0xE0, 0x4A, 0x4A)
                } else {
                    Color32::from_rgb(0xE0, 0x4A, 0x4A)
                };
                let color = if station.z_m < can.bbox.min[2] + insert + 0.002 {
                    STATUS_GOOD
                } else {
                    color
                };
                draw_ring(&painter, &project, station.z_m, station.bore_r_m.max(0.0024), color);
                if let Some(p) = project([0.0, station.bore_r_m + 0.006, station.z_m]) {
                    let lift = if station.label.bytes().last().map(|b| b % 2 == 0).unwrap_or(false) {
                        -16.0
                    } else {
                        -4.0
                    };
                    painter.text(
                        p + egui::vec2(0.0, lift),
                        egui::Align2::CENTER_BOTTOM,
                        &station.label,
                        FontId::proportional(11.0),
                        TEXT_PRIMARY,
                    );
                }
            }
            // Screen-space scale bar, sized from the projected 20 mm bore span.
            if let (Some(a), Some(b)) = (
                project([0.0, 0.0, can.bbox.min[2]]),
                project([0.0, 0.0, can.bbox.min[2] + 0.020]),
            ) {
                let px = (b - a).length().max(18.0);
                let origin = egui::pos2(rect.left() + 16.0, rect.bottom() - 22.0);
                painter.line_segment(
                    [origin, origin + egui::vec2(px, 0.0)],
                    Stroke::new(1.6_f32, TEXT_SECONDARY),
                );
                painter.line_segment(
                    [origin + egui::vec2(0.0, -4.0), origin + egui::vec2(0.0, 4.0)],
                    Stroke::new(1.4_f32, TEXT_SECONDARY),
                );
                painter.line_segment(
                    [origin + egui::vec2(px, -4.0), origin + egui::vec2(px, 4.0)],
                    Stroke::new(1.4_f32, TEXT_SECONDARY),
                );
                painter.text(
                    origin + egui::vec2(px + 6.0, 0.0),
                    egui::Align2::LEFT_CENTER,
                    "20 mm",
                    FontId::proportional(11.0),
                    TEXT_SECONDARY,
                );
            }
        }
        draw_gizmo(&painter, rect, &self.camera);
        if self.can_a.is_none() {
            painter.text(
                rect.center(),
                egui::Align2::CENTER_CENTER,
                "Drop an STL to inspect the can",
                FontId::proportional(16.0),
                TEXT_MUTED,
            );
        }
    }

    fn draw_section_panel(&mut self, ui: &mut egui::Ui) {
        let (rect, _) = ui.allocate_exact_size(ui.available_size(), egui::Sense::hover());
        let painter = ui.painter_at(rect);
        painter.rect_filled(rect, 4.0, Color32::from_rgb(0x10, 0x10, 0x12));
        let Some(can) = self.can_a.as_ref() else {
            painter.text(
                rect.center(),
                egui::Align2::CENTER_CENTER,
                "Half-section appears after an STL is loaded",
                FontId::proportional(13.0),
                TEXT_MUTED,
            );
            return;
        };
        let pad_x = 36.0;
        let pad_y = 22.0;
        let z0 = can.bbox.min[2];
        let z1 = can.bbox.max[2];
        let rmax = (can.od * 0.62).max(0.012);
        let span_z = (z1 - z0).max(1e-4);
        let scale = ((rect.width() - 2.0 * pad_x) / span_z)
            .min((rect.height() - 2.0 * pad_y) / (2.0 * rmax));
        let origin_x = rect.center().x - 0.5 * span_z * scale;
        let origin_y = rect.center().y + 4.0;
        let map = |z: f32, r: f32| {
            egui::pos2(origin_x + (z - z0) * scale, origin_y - r * scale)
        };
        let metal = Color32::from_rgb(0x8A, 0x90, 0x98);
        let edge = Color32::from_rgb(0xD0, 0xD4, 0xDA);
        if self.section_cut.segments.is_empty() {
            // Fall back to the sampled profile if the cut produced nothing.
        } else {
            let bins = ((rect.width() - 2.0 * pad_x).max(80.0) as usize).clamp(80, 520);
            let dz = span_z / bins as f32;
            for i in 0..bins {
                let z = z0 + (i as f32 + 0.5) * dz;
                let spans = cansim::baffles::metal_spans(&self.section_cut, z);
                let x0 = map(z - 0.5 * dz, 0.0).x;
                let x1 = map(z + 0.5 * dz, 0.0).x;
                for (a, b) in spans {
                    let y_top = map(z, b.max(a)).y;
                    let y_bot = map(z, b.min(a)).y;
                    painter.rect_filled(
                        egui::Rect::from_min_max(egui::pos2(x0, y_top), egui::pos2(x1 + 0.6, y_bot)),
                        0.0,
                        metal,
                    );
                }
            }
            for seg in &self.section_cut.segments {
                painter.line_segment(
                    [map(seg.z0, seg.x0), map(seg.z1, seg.x1)],
                    Stroke::new(1.0_f32, edge),
                );
            }
        }

        // Barrel stub and bullet seated at the thread shoulder.
        let insert = self.thread_mm_a / 1000.0;
        let bullet = cansim::bullet::spec_for(&self.config().drive());
        let nose = z0 + insert;
        let br = bullet.radius_m() as f32;
        let bl = bullet.length_m as f32;
        let barrel_r = br + 0.0016;
        painter.rect_filled(
            egui::Rect::from_min_max(map(z0 - 0.028, barrel_r), map(nose, -barrel_r)),
            0.0,
            Color32::from_rgb(0x5C, 0x62, 0x6A),
        );
        painter.add(egui::Shape::convex_polygon(
            vec![
                map(nose - bl, br),
                map(nose - bl * 0.38, br),
                map(nose, 0.0),
                map(nose - bl * 0.38, -br),
                map(nose - bl, -br),
            ],
            Color32::from_rgb(0xC4, 0x84, 0x3A),
            Stroke::NONE,
        ));

        for station in &self.baffles {
            let p = map(station.z_m, can.od * 0.52);
            painter.text(
                p,
                egui::Align2::CENTER_BOTTOM,
                &station.label,
                FontId::proportional(10.0),
                TEXT_SECONDARY,
            );
            let hit = self.clearance.hits.iter().any(|h| h.label == station.label);
            if hit {
                let hp = map(station.z_m, 0.0);
                painter.text(
                    hp,
                    egui::Align2::CENTER_CENTER,
                    "Hits here",
                    FontId::proportional(10.0),
                    STATUS_ERROR,
                );
            }
        }
        // Dimension lines.
        let od_a = map(z1 + 0.0, can.od * 0.5);
        let od_b = map(z1 + 0.0, -can.od * 0.5);
        painter.line_segment(
            [od_a + egui::vec2(10.0, 0.0), od_b + egui::vec2(10.0, 0.0)],
            Stroke::new(1.0_f32, TEXT_MUTED),
        );
        painter.text(
            od_a + egui::vec2(14.0, 8.0),
            egui::Align2::LEFT_CENTER,
            format!("{:.1} mm", can.od * 1000.0),
            FontId::proportional(10.0),
            TEXT_SECONDARY,
        );
        let len_a = map(z0, -can.od * 0.62);
        let len_b = map(z1, -can.od * 0.62);
        painter.line_segment([len_a, len_b], Stroke::new(1.0_f32, TEXT_MUTED));
        painter.text(
            egui::pos2((len_a.x + len_b.x) * 0.5, len_a.y + 10.0),
            egui::Align2::CENTER_TOP,
            format!("{:.1} mm", can.length * 1000.0),
            FontId::proportional(10.0),
            TEXT_SECONDARY,
        );
    }

    fn draw_results_view(&mut self, ui: &mut egui::Ui, ctx: &egui::Context) {
        // A wide toolbar must wrap. Otherwise egui grows the centre pane under the settings panel
        // and the colormap legend is clipped.
        ui.set_max_width(ui.available_width());
        ui.horizontal_wrapped(|ui| {
            for (view, label) in [
                (ResultView::Temperature, "Temperature"),
                (ResultView::Speed, "Speed"),
                (ResultView::Mach, "Mach"),
                (ResultView::Pressure, "Pressure"),
                (ResultView::Streamlines, "Streamlines"),
                (ResultView::Particles, "Particles"),
                (ResultView::Schlieren, "Schlieren"),
                (ResultView::ThreePanel, "3-Panel"),
            ] {
                if ui.selectable_label(self.result_view == view, label).clicked() {
                    self.result_view = view;
                    self.cmap = view.colormap();
                }
            }
            let classic_label = match self.result_view {
                ResultView::Classic(cmap) => cmap.label(),
                _ => "Classic",
            };
            egui::ComboBox::from_id_salt("classic-view")
                .selected_text(classic_label)
                .width(128.0)
                .show_ui(ui, |ui| {
                    for cmap in [
                        ColorMap::OpenFoamPro,
                        ColorMap::Velocity,
                        ColorMap::LogOverpressure,
                        ColorMap::Overpressure,
                    ] {
                        if ui
                            .selectable_label(
                                self.result_view == ResultView::Classic(cmap),
                                cmap.label(),
                            )
                            .clicked()
                        {
                            self.result_view = ResultView::Classic(cmap);
                            self.cmap = cmap;
                        }
                    }
                });
            ui.checkbox(&mut self.show_3d_results, "3D");
            if accent_button(ui, if self.play { "Pause" } else { "Play" }).clicked() {
                self.play = !self.play;
                self.last_tick = Instant::now();
            }
            ui.add(
                egui::Slider::new(&mut self.play_speed, 0.02..=4.0)
                    .logarithmic(true)
                    .text("Speed"),
            );
        });
        if self.result_view == ResultView::ThreePanel {
            ui.horizontal_wrapped(|ui| {
                ui.label(RichText::new("Panels").size(11.0).color(TEXT_SECONDARY));
                for i in 0..3 {
                    let mut slot = self.three_panel.panels[i];
                    egui::ComboBox::from_id_salt(format!("panel-slot-{i}"))
                        .selected_text(slot.label())
                        .width(128.0)
                        .show_ui(ui, |ui| {
                            for cmap in ColorMap::FIELD {
                                ui.selectable_value(&mut slot, cmap, cmap.label());
                            }
                        });
                    if slot != self.three_panel.panels[i] {
                        self.three_panel.panels[i] = slot;
                        self.three_panel = self.three_panel.sanitize();
                    }
                }
            });
        }
        let frame_count = self
            .result_a
            .as_ref()
            .map(|r| r.frames.len())
            .unwrap_or(self.gcsim_frames.len());
        if frame_count > 0 {
            // Position 0 is the ambient opening frame. Later positions are recorded frames.
            let mut pos = if self.show_ambient { 0 } else { self.frame_idx + 1 };
            ui.horizontal(|ui| {
                ui.label(RichText::new("Timeline").size(11.0).color(TEXT_SECONDARY));
                // Leave room for the millisecond readout inside the visible centre pane.
                let room = (ui.clip_rect().right() - ui.cursor().left() - 86.0).max(120.0);
                let slider_w = room.min((ui.available_width() - 78.0).max(120.0));
                ui.spacing_mut().slider_width = slider_w;
                if ui
                    .add(egui::Slider::new(&mut pos, 0..=frame_count).show_value(false))
                    .changed()
                {
                    self.play = false;
                    if pos == 0 {
                        self.show_ambient = true;
                        self.frame_idx = 0;
                        self.tracers.clear();
                        self.tracer_frame = usize::MAX;
                    } else {
                        self.show_ambient = false;
                        self.frame_idx = pos - 1;
                    }
                }
                let t_ms = if self.show_ambient {
                    0.0
                } else {
                    self.result_a
                        .as_ref()
                        .and_then(|r| r.frames.get(self.frame_idx))
                        .map(|f| f.t * 1000.0)
                        .or_else(|| {
                            self.gcsim_frames
                                .get(self.frame_idx)
                                .map(|f| f.t * 1000.0)
                        })
                        .unwrap_or(0.0)
                };
                ui.label(
                    RichText::new(format!("{t_ms:.2} ms"))
                        .size(11.0)
                        .color(TEXT_SECONDARY),
                );
            });
        }
        let frame = self.current_result_frame();
        let frame_b = self.current_result_frame_b();
        let (rect, _) = ui.allocate_exact_size(ui.available_size(), egui::Sense::hover());
        let comparing = self.comparing_results() && frame_b.is_some();
        if comparing {
            let (a_rect, b_rect) = if self.compare_layout == CompareLayout::SideBySide {
                let mid = rect.center().x;
                (
                    egui::Rect::from_min_max(rect.min, egui::pos2(mid - 3.0, rect.bottom())),
                    egui::Rect::from_min_max(egui::pos2(mid + 3.0, rect.top()), rect.max),
                )
            } else {
                let mid = rect.center().y;
                (
                    egui::Rect::from_min_max(rect.min, egui::pos2(rect.right(), mid - 3.0)),
                    egui::Rect::from_min_max(egui::pos2(rect.left(), mid + 3.0), rect.max),
                )
            };
            if let Some(frame) = frame.as_ref() {
                self.paint_flow_frame(ctx, ui, a_rect, frame);
            }
            if let Some(frame_b) = frame_b.as_ref() {
                self.paint_flow_frame(ctx, ui, b_rect, frame_b);
            }
            ui.painter().text(
                a_rect.left_top() + egui::vec2(8.0, 8.0),
                egui::Align2::LEFT_TOP,
                "A",
                FontId::proportional(13.0),
                TEXT_PRIMARY,
            );
            ui.painter().text(
                b_rect.left_top() + egui::vec2(8.0, 8.0),
                egui::Align2::LEFT_TOP,
                "B",
                FontId::proportional(13.0),
                TEXT_PRIMARY,
            );
        } else if self.show_3d_results && self.mesh_preview.is_some() {
            let mid = rect.center().x;
            let mesh_rect =
                egui::Rect::from_min_max(rect.min, egui::pos2(mid - 3.0, rect.bottom()));
            let flow_rect =
                egui::Rect::from_min_max(egui::pos2(mid + 3.0, rect.top()), rect.max);
            self.paint_3d(ctx, mesh_rect);
            if let Some(tex) = &self.view3d_tex {
                ui.painter().image(
                    tex.id(),
                    mesh_rect,
                    egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)),
                    Color32::WHITE,
                );
            }
            self.paint_3d_overlays(ui, mesh_rect);
            if let Some(frame) = frame.as_ref() {
                self.paint_flow_frame(ctx, ui, flow_rect, frame);
            }
            draw_legend(ui, flow_rect, self.result_view);
            return;
        } else if let Some(frame) = frame.as_ref() {
            self.paint_flow_frame(ctx, ui, rect, frame);
        } else {
            ui.painter_at(rect).text(
                rect.center(),
                egui::Align2::CENTER_CENTER,
                "Run a simulation to see temperature, speed, pressure, streamlines, and particles.",
                FontId::proportional(14.0),
                TEXT_MUTED,
            );
        }
        draw_legend(ui, rect, self.result_view);
    }

    fn current_result_frame(&self) -> Option<CutawayFrame> {
        if self.result_a.is_none() && !self.gcsim_frames.is_empty() {
            return self.gcsim_frames.get(self.frame_idx.min(self.gcsim_frames.len() - 1)).cloned();
        }
        let Some(result) = self.result_a.as_ref() else {
            return self.live_frame.clone();
        };
        if result.frames.is_empty() {
            return self.live_frame.clone();
        }
        // The opening view is ambient air, before the recorded blast frames.
        if self.show_ambient {
            return Some(ambient_frame(&result.frames[0]));
        }
        result.frames.get(self.frame_idx).cloned()
    }

    /// Keep tracers on the displayed frame. A jump replays from the ambient seed
    /// so the opening view is blue can air and later frames show that air moving.
    fn advance_tracers(&mut self, frame: &CutawayFrame, z0: f32, z1: f32, r1: f32) {
        let target = if self.show_ambient { 0 } else { self.frame_idx };
        if self.tracer_frame == target && !self.tracers.is_empty() && !self.show_ambient {
            return;
        }
        if self.show_ambient && self.tracer_frame == 0 && !self.tracers.is_empty() {
            return;
        }
        let can_z1 = self
            .can_a
            .as_ref()
            .map(|c| c.bbox.max[2])
            .unwrap_or(z1);
        let can_r = self
            .can_a
            .as_ref()
            .map(|c| c.od * 0.42)
            .unwrap_or(r1 * 0.45);
        let seed_frame = if self.show_ambient {
            frame.clone()
        } else {
            self.result_a
                .as_ref()
                .and_then(|r| r.frames.first().cloned())
                .or_else(|| self.gcsim_frames.first().cloned())
                .unwrap_or_else(|| frame.clone())
        };
        self.tracers = cansim::flowviz::seed_can_air(&seed_frame, z0.max(0.0), can_z1, can_r);
        if self.show_ambient {
            self.tracer_frame = 0;
            return;
        }
        let breech = self
            .can_a
            .as_ref()
            .map(|c| c.bbox.min[2] + self.thread_mm_a / 1000.0)
            .unwrap_or(z0);
        let frames: Vec<CutawayFrame> = if let Some(result) = self.result_a.as_ref() {
            result.frames.clone()
        } else {
            self.gcsim_frames.clone()
        };
        let last = target.min(frames.len().saturating_sub(1));
        for i in 0..=last {
            let Some(step_frame) = frames.get(i) else {
                break;
            };
            let dt = if i == 0 {
                step_frame.t.max(0.00002) as f32
            } else {
                ((step_frame.t - frames[i - 1].t).abs() as f32).max(0.00002)
            };
            // Split a long recorded gap so fast gas does not skip a baffle.
            let parts = ((dt / 0.00004).ceil() as usize).clamp(1, 6);
            let step_dt = dt / parts as f32;
            for _ in 0..parts {
                cansim::flowviz::advect_tracers(
                    &mut self.tracers,
                    step_frame,
                    step_dt,
                    breech,
                    0.0045,
                );
            }
        }
        self.tracer_frame = target;
    }

    fn current_result_frame_b(&self) -> Option<CutawayFrame> {
        let result = self.result_b.as_ref()?;
        if result.frames.is_empty() {
            return None;
        }
        if self.show_ambient {
            return Some(ambient_frame(&result.frames[0]));
        }
        let idx = if self.comparing_results() {
            cansim::compare::frame_index_at_time(
                &cansim::compare::frame_times(result),
                self.play_t,
            )
        } else {
            self.frame_idx
        };
        result.frames.get(idx.min(result.frames.len() - 1)).cloned()
    }

    fn paint_flow_frame(
        &mut self,
        ctx: &egui::Context,
        ui: &mut egui::Ui,
        rect: egui::Rect,
        frame: &CutawayFrame,
    ) {
        let z0 = frame.z0;
        let z1 = frame.z0 + frame.dz * frame.nz as f32;
        let r_full = frame.dr * frame.nr as f32;
        // Crop the radial window to the can so the cutaway fills the viewer.
        let r1 = self
            .can_a
            .as_ref()
            .map(|c| (c.od * 1.15).min(r_full).max(c.od * 0.62))
            .unwrap_or(r_full * 0.55)
            .max(0.012);
        let aspect = ((z1 - z0) / (2.0 * r1).max(1.0e-4)).clamp(1.6, 5.5);
        let mut draw = rect.shrink(6.0);
        if draw.width() / draw.height().max(1.0) > aspect {
            let w = draw.height() * aspect;
            let pad = (draw.width() - w) * 0.5;
            draw = egui::Rect::from_min_max(
                egui::pos2(draw.left() + pad, draw.top()),
                egui::pos2(draw.right() - pad, draw.bottom()),
            );
        } else {
            let h = draw.width() / aspect;
            let pad = (draw.height() - h) * 0.5;
            draw = egui::Rect::from_min_max(
                egui::pos2(draw.left(), draw.top() + pad),
                egui::pos2(draw.right(), draw.bottom() - pad),
            );
        }
        ui.painter().rect_filled(rect, 0.0, Color32::from_rgb(0x08, 0x08, 0x0A));
        if self.result_view.uses_classic_render() {
            let mut overlay = SceneOverlay::default();
            overlay.hud = false;
            overlay.three_panel = self.three_panel.sanitize();
            overlay.wall = self
                .result_a
                .as_ref()
                .and_then(|r| r.wall.clone())
                .or_else(|| self.wall_a.clone());
            let img = render_scene(frame, self.result_view.colormap(), true, &overlay);
            let size = [img.width() as usize, img.height() as usize];
            let color = egui::ColorImage::from_rgb(size, img.as_raw());
            let tex = ctx.load_texture("flow-classic", color, TextureOptions::LINEAR);
            ui.painter().image(
                tex.id(),
                draw,
                egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)),
                Color32::WHITE,
            );
            return;
        }
        let w = 900usize;
        let h = ((w as f32) / aspect).round().clamp(120.0, 420.0) as usize;
        let mut img = vec![0u8; w * h * 3];
        for y in 0..h {
            for x in 0..w {
                let z = z0 + (x as f32 + 0.5) / w as f32 * (z1 - z0);
                let r = ((y as f32 + 0.5) / h as f32 - 0.5) * 2.0 * r1;
                let iz = (((z - frame.z0) / frame.dz).floor() as isize).clamp(0, frame.nz as isize - 1) as usize;
                let ir = ((r.abs() / frame.dr).floor() as isize).clamp(0, frame.nr as isize - 1) as usize;
                if r.abs() > r_full {
                    continue;
                }
                let i = iz * frame.nr + ir;
                let rgb = if i >= frame.solid.len() || frame.solid[i] {
                    [46, 50, 56]
                } else {
                    match self.result_view {
                        ResultView::Temperature | ResultView::Particles => {
                            cansim::flowviz::temperature_rgb(frame.temp[i])
                        }
                        ResultView::Speed | ResultView::Streamlines => {
                            cansim::flowviz::speed_rgb(frame.speed[i], 900.0)
                        }
                        ResultView::Mach => cansim::flowviz::mach_rgb(frame.mach[i]),
                        ResultView::Pressure => cansim::flowviz::pressure_rgb(frame.p[i]),
                        ResultView::Schlieren
                        | ResultView::ThreePanel
                        | ResultView::Classic(_) => cansim::flowviz::temperature_rgb(frame.temp[i]),
                    }
                };
                let o = (y * w + x) * 3;
                img[o..o + 3].copy_from_slice(&rgb);
            }
        }
        let color = egui::ColorImage::from_rgb([w, h], &img);
        let tex = ctx.load_texture("flow", color, TextureOptions::LINEAR);
        ui.painter().image(
            tex.id(),
            draw,
            egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)),
            Color32::WHITE,
        );

        let map = |z: f32, r: f32| {
            let x = draw.left() + (z - z0) / (z1 - z0).max(1e-4) * draw.width();
            let y = draw.center().y - r / r1.max(1e-4) * draw.height() * 0.5;
            egui::pos2(x, y)
        };
        let painter = ui.painter_at(draw);
        if self.result_view == ResultView::Streamlines {
            for seg in cansim::flowviz::streamlines(frame, 22) {
                let c = cansim::flowviz::speed_rgb(seg.speed, 900.0);
                let color = Color32::from_rgb(
                    c[0].saturating_add(40),
                    c[1].saturating_add(40),
                    c[2].saturating_add(30),
                );
                let a = map(seg.z0, seg.r0);
                let b = map(seg.z1, seg.r1);
                painter.line_segment([a, b], Stroke::new(2.4_f32, Color32::from_rgb(8, 10, 16)));
                painter.line_segment([a, b], Stroke::new(1.5_f32, color));
            }
        }
        if self.result_view == ResultView::Particles {
            self.advance_tracers(frame, z0, z1, r1);
            for p in &self.tracers {
                let color = match p.kind {
                    cansim::flowviz::ParticleKind::Propellant => Color32::from_rgb(0xF0, 0x96, 0x32),
                    cansim::flowviz::ParticleKind::CanAir => Color32::from_rgb(0x6E, 0xB6, 0xF0),
                };
                let at = map(p.z, p.r);
                painter.circle_filled(at, 2.3, Color32::from_rgb(6, 8, 12));
                painter.circle_filled(at, 1.6, color);
            }
        }
        if let Some((base, tip)) = frame.drawn_bullet_z_span() {
            let r = frame.bullet_radius_m;
            painter.add(egui::Shape::convex_polygon(
                vec![
                    map(base, r),
                    map(tip - (tip - base) * 0.35, r),
                    map(tip, 0.0),
                    map(tip - (tip - base) * 0.35, -r),
                    map(base, -r),
                ],
                Color32::from_rgb(0xC4, 0x84, 0x3A),
                Stroke::NONE,
            ));
        }
    }

    fn draw_results_dashboard(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            ui.label(RichText::new("RESULTS").size(12.0).color(TEXT_SECONDARY).strong());
            if ghost_button(ui, "PNG").clicked() {
                self.export_png_dialog();
            }
            if ghost_button(ui, "MP4").clicked() {
                self.begin_export_mp4();
            }
            if ghost_button(ui, "GIF").clicked() {
                self.export_gif_dialog();
            }
            if ghost_button(ui, "CSV").clicked() {
                self.export_csv_dialog();
            }
        });
        if let Some(g) = &self.gcsim_metrics {
            metric_line(ui, "Quieter than bare", g.quieter_db, "dB");
            metric_pair(ui, "1 m can / bare", g.can_1m_dba, g.bare_1m_dba);
            metric_pair(ui, "Ear can / bare", g.can_ear_dba, g.bare_ear_dba);
            return;
        }
        let Some(result) = self.result_a.as_ref() else {
            ui.label("Run a can, or open a .gcsim file, to fill this dashboard.");
            return;
        };
        if let Some(delta) = &result.bare_delta {
            ui.label(
                RichText::new(format!(
                    "{:.1} dB quieter than bare    {:.1} dB(A) at the ear",
                    delta.ear_spl_db, delta.ear_a_db
                ))
                .size(18.0)
                .color(TEXT_PRIMARY)
                .strong(),
            );
        } else {
            ui.label(
                RichText::new("Bare-muzzle baseline was off for this run.")
                    .size(12.0)
                    .color(TEXT_MUTED),
            );
        }
        ui.horizontal(|ui| {
            ui.label(format!(
                "Can   1 m {:.1} dB / {:.1} dB(A)    ear {:.1} dB / {:.1} dB(A)",
                result.farfield.mic_1m.peak_spl_db,
                result.farfield.mic_1m.peak_a_db,
                result.farfield.mic_ear.peak_spl_db,
                result.farfield.mic_ear.peak_a_db
            ));
        });
        if let Some(bare) = &result.bare {
            ui.label(format!(
                "Bare  1 m {:.1} dB / {:.1} dB(A)    ear {:.1} dB / {:.1} dB(A)",
                bare.farfield.mic_1m.peak_spl_db,
                bare.farfield.mic_1m.peak_a_db,
                bare.farfield.mic_ear.peak_spl_db,
                bare.farfield.mic_ear.peak_a_db
            ));
        }
        ui.label(format!(
            "Near mic  {:.1} dB SPL    {:.1} dB(A)    peak +OP {:.0} Pa    jet {:.0} m/s",
            result.metrics.peak_spl_db,
            result.metrics.peak_a_db,
            result.metrics.peak_overpressure_pa,
            result.metrics.exit_jet_peak_mps
        ));
        ui.label(RichText::new("Pressure").size(10.0).color(TEXT_MUTED));
        if let (Some(b), Some(delta)) = (self.result_b.as_ref(), self.delta.as_ref()) {
            ui.label(format!(
                "Compare B  {:.1} dB SPL    B − A {:+.2} dB",
                b.metrics.peak_spl_db, delta.peak_spl_db
            ));
        }
        let play_t = result
            .frames
            .get(self.frame_idx)
            .map(|f| f.t)
            .unwrap_or(0.0);
        let op: Vec<f64> = result.trace.p_mic.iter().map(|p| *p - 101_325.0).collect();
        waveform_ui(ui, &result.trace.t, &op, play_t, ACCENT_LIGHT);
        ui.label(RichText::new("Sound").size(10.0).color(TEXT_MUTED));
        let spl = sound_envelope_db(&result.trace.p_mic);
        waveform_ui(ui, &result.trace.t, &spl, play_t, Color32::from_rgb(0xE0, 0x8A, 0x32));
    }

    fn export_gif_dialog(&mut self) {
        let Some(result) = self.result_a.as_ref() else {
            self.status = "Run a simulation before exporting a GIF.".into();
            return;
        };
        if result.frames.is_empty() {
            self.status = "This run has no frames to export.".into();
            return;
        }
        let default = format!("{}_playback.gif", self.export_stem());
        let Some(path) = rfd::FileDialog::new()
            .add_filter("GIF", &["gif"])
            .set_file_name(&default)
            .save_file()
        else {
            return;
        };
        let radial = self
            .can_a
            .as_ref()
            .map(|c| c.od * 1.15)
            .unwrap_or(0.03);
        match write_temperature_gif(&path, &result.frames, radial) {
            Ok(()) => self.status = format!("Saved GIF to {}", path.display()),
            Err(e) => self.status = format!("GIF export failed: {e}"),
        }
    }
}

/// Short peak-hold of the mic overpressure, in dB, so the sound chart reads as a blast envelope.
fn sound_envelope_db(p_mic: &[f64]) -> Vec<f64> {
    let n = p_mic.len();
    let mut out = vec![0.0; n];
    let win = 12usize;
    for i in 0..n {
        let a = i.saturating_sub(win);
        let b = (i + win + 1).min(n);
        let mut peak = 0.0f64;
        for p in &p_mic[a..b] {
            peak = peak.max((*p - 101_325.0).abs());
        }
        out[i] = cansim::gas::spl_db(peak);
    }
    out
}

fn ambient_frame(frame: &CutawayFrame) -> CutawayFrame {
    let mut ambient = frame.clone();
    for i in 0..ambient.temp.len() {
        if !ambient.solid[i] {
            ambient.temp[i] = 288.15;
            ambient.speed[i] = 0.0;
            ambient.u[i] = 0.0;
            ambient.v[i] = 0.0;
            ambient.p[i] = 101_325.0;
            ambient.mach[i] = 0.0;
        }
    }
    ambient.t = 0.0;
    ambient
}

fn write_temperature_gif(
    path: &std::path::Path,
    frames: &[CutawayFrame],
    radial: f32,
) -> Result<(), String> {
    let file = std::fs::File::create(path).map_err(|e| e.to_string())?;
    let mut encoder = image::codecs::gif::GifEncoder::new(file);
    encoder
        .set_repeat(image::codecs::gif::Repeat::Infinite)
        .map_err(|e| e.to_string())?;
    let width = 640u32;
    let height = 220u32;
    let mut ambient = frames[0].clone();
    for i in 0..ambient.temp.len() {
        if !ambient.solid[i] {
            ambient.temp[i] = 288.15;
        }
    }
    let mut sequence = Vec::with_capacity(frames.len() + 1);
    sequence.push(ambient);
    sequence.extend(frames.iter().cloned());
    for frame in &sequence {
        let rgb = cansim::flowviz::temperature_image(frame, width, height, radial);
        let mut rgba = Vec::with_capacity((width * height * 4) as usize);
        for px in rgb.chunks_exact(3) {
            rgba.extend_from_slice(&[px[0], px[1], px[2], 255]);
        }
        let image = image::RgbaImage::from_raw(width, height, rgba).ok_or("GIF frame was the wrong size")?;
        let gif_frame = image::Frame::from_parts(
            image,
            0,
            0,
            image::Delay::from_numer_denom_ms(40, 1),
        );
        encoder.encode_frame(gif_frame).map_err(|e| e.to_string())?;
    }
    Ok(())
}

fn combo_row(ui: &mut egui::Ui, label: &str, value: &mut String, options: &[&str]) {
    ui.horizontal(|ui| {
        ui.label(RichText::new(label).size(11.0).color(TEXT_SECONDARY));
        egui::ComboBox::from_id_salt(label)
            .selected_text(value.as_str())
            .show_ui(ui, |ui| {
                for opt in options {
                    ui.selectable_value(value, (*opt).to_string(), *opt);
                }
            });
    });
}

fn caliber_code(ammo: AmmoPreset) -> &'static str {
    match ammo {
        AmmoPreset::Lr22Quiet | AmmoPreset::Lr22Standard | AmmoPreset::Lr22HighVel => "22lr",
        AmmoPreset::Mm9Sub147 | AmmoPreset::Mm9Super115 => "9mm",
        AmmoPreset::Blk300Sub => "300blk",
        AmmoPreset::Nato556 => "556",
        AmmoPreset::Custom => "9mm",
    }
}

fn metric_line(ui: &mut egui::Ui, label: &str, value: Option<f32>, unit: &str) {
    if let Some(v) = value {
        ui.label(format!("{label}: {v:.1} {unit}"));
    }
}

fn metric_pair(ui: &mut egui::Ui, label: &str, a: Option<f32>, b: Option<f32>) {
    ui.label(format!(
        "{label}: {} / {} dB(A)",
        a.map(|v| format!("{v:.1}")).unwrap_or_else(|| "—".into()),
        b.map(|v| format!("{v:.1}")).unwrap_or_else(|| "—".into())
    ));
}

fn dashed_line(painter: &egui::Painter, a: egui::Pos2, b: egui::Pos2, color: Color32) {
    let d = b - a;
    let len = d.length().max(1.0);
    let dir = d / len;
    let mut t = 0.0;
    while t < len {
        let t1 = (t + 7.0).min(len);
        painter.line_segment([a + dir * t, a + dir * t1], Stroke::new(1.0_f32, color));
        t += 12.0;
    }
}

fn draw_ring(
    painter: &egui::Painter,
    project: &dyn Fn([f32; 3]) -> Option<egui::Pos2>,
    z: f32,
    r: f32,
    color: Color32,
) {
    let mut pts = Vec::new();
    for i in 0..=28 {
        let a = i as f32 / 28.0 * std::f32::consts::TAU;
        if let Some(p) = project([r * a.cos(), r * a.sin(), z]) {
            pts.push(p);
        }
    }
    if pts.len() > 2 {
        painter.add(egui::Shape::line(pts, Stroke::new(1.25_f32, color)));
    }
}

fn draw_gizmo(painter: &egui::Painter, rect: egui::Rect, cam: &cansim::view3d::OrbitCamera) {
    let o = egui::pos2(rect.right() - 42.0, rect.top() + 42.0);
    painter.circle_stroke(o, 22.0, Stroke::new(1.0_f32, Color32::from_rgb(0x3A, 0x3A, 0x40)));
    let axis = |dir: [f32; 3]| -> egui::Vec2 {
        let tip = [
            cam.target[0] + dir[0],
            cam.target[1] + dir[1],
            cam.target[2] + dir[2],
        ];
        match (
            cansim::view3d::project(cam, cam.target, 200.0, 200.0),
            cansim::view3d::project(cam, tip, 200.0, 200.0),
        ) {
            (Some(a), Some(b)) => {
                let v = egui::vec2(b.0 - a.0, b.1 - a.1);
                let len = v.length().max(1.0);
                v / len * 16.0
            }
            _ => egui::vec2(12.0, 0.0),
        }
    };
    let axes = [
        ([1.0, 0.0, 0.0], Color32::from_rgb(0xE0, 0x60, 0x60), "X"),
        ([0.0, 1.0, 0.0], Color32::from_rgb(0x60, 0xC0, 0x70), "Y"),
        ([0.0, 0.0, 1.0], Color32::from_rgb(0x60, 0x90, 0xE0), "Z"),
    ];
    for (dir, color, name) in axes {
        let d = axis(dir);
        painter.line_segment([o, o + d], Stroke::new(1.8_f32, color));
        painter.text(o + d * 1.35, egui::Align2::CENTER_CENTER, name, FontId::proportional(9.0), color);
    }
}

fn draw_host_silhouette(
    painter: &egui::Painter,
    project: &dyn Fn([f32; 3]) -> Option<egui::Pos2>,
    can: &LoadedCan,
    gun: HostGun,
) {
    let z_rear = can.bbox.min[2];
    let color = Color32::from_rgba_unmultiplied(168, 174, 182, 150);
    let stroke = Stroke::new(1.4_f32, Color32::from_rgba_unmultiplied(210, 214, 220, 180));
    let poly = |pts: &[[f32; 3]]| {
        let mut screen = Vec::new();
        for p in pts {
            if let Some(s) = project(*p) {
                screen.push(s);
            }
        }
        if screen.len() >= 3 {
            painter.add(egui::Shape::convex_polygon(screen, color, stroke));
        }
    };
    let _ = poly;
    let outline = |pts: &[[f32; 3]]| {
        let mut screen = Vec::new();
        for p in pts {
            if let Some(s) = project(*p) {
                screen.push(s);
            }
        }
        if screen.len() >= 2 {
            painter.add(egui::Shape::line(screen, Stroke::new(2.0_f32, color)));
        }
    };
    match gun {
        HostGun::Pistol => {
            // Slide and grip are separate convex pieces so the projection stays solid.
            let fill = Color32::from_rgba_unmultiplied(150, 156, 164, 180);
            let edge = Stroke::new(1.2_f32, Color32::from_rgb(0xD0, 0xD4, 0xDA));
            let piece = |pts: &[[f32; 3]]| {
                let mut screen = Vec::new();
                for p in pts {
                    if let Some(s) = project(*p) {
                        screen.push(s);
                    }
                }
                if screen.len() >= 3 {
                    painter.add(egui::Shape::convex_polygon(screen, fill, edge));
                }
            };
            piece(&[
                [0.0, 0.012, z_rear + 0.001],
                [0.0, 0.012, z_rear - 0.076],
                [0.0, -0.004, z_rear - 0.076],
                [0.0, -0.004, z_rear + 0.001],
            ]);
            piece(&[
                [0.0, -0.004, z_rear - 0.062],
                [0.0, -0.004, z_rear - 0.040],
                [0.0, -0.058, z_rear - 0.032],
                [0.0, -0.062, z_rear - 0.050],
            ]);
            outline(&[
                [0.0, -0.006, z_rear - 0.044],
                [0.0, -0.018, z_rear - 0.038],
                [0.0, -0.018, z_rear - 0.026],
                [0.0, -0.006, z_rear - 0.022],
            ]);
        }
        HostGun::Rifle => {
            outline(&[
                [0.0, 0.010, z_rear + 0.002],
                [0.0, 0.010, z_rear - 0.18],
                [0.0, -0.006, z_rear - 0.18],
                [0.0, -0.048, z_rear - 0.13],
                [0.0, -0.052, z_rear - 0.15],
                [0.0, -0.008, z_rear - 0.20],
                [0.0, 0.004, z_rear - 0.30],
                [0.0, -0.028, z_rear - 0.30],
                [0.0, -0.010, z_rear - 0.18],
            ]);
        }
        HostGun::Off => {}
    }
}

fn draw_legend(ui: &mut egui::Ui, rect: egui::Rect, view: ResultView) {
    let rect = rect.intersect(ui.clip_rect());
    let label = match view {
        ResultView::Temperature => "Temperature   ambient → hot",
        ResultView::Speed | ResultView::Streamlines => "Speed, m/s    0 → 900",
        ResultView::Mach => "Mach    0 → 2.4",
        ResultView::Pressure => "Pressure    ambient → peak",
        ResultView::Particles => "Orange propellant    blue can air",
        ResultView::Schlieren => "Schlieren    density gradient",
        ResultView::ThreePanel => "3-Panel    pressure, velocity, Schlieren",
        ResultView::Classic(cmap) => cmap.label(),
    };
    let painter = ui.painter_at(rect);
    painter.text(
        egui::pos2(rect.right() - 8.0, rect.top() + 8.0),
        egui::Align2::RIGHT_TOP,
        label,
        FontId::proportional(11.0),
        TEXT_SECONDARY,
    );
    if matches!(
        view,
        ResultView::Particles | ResultView::Schlieren | ResultView::ThreePanel | ResultView::Classic(_)
    ) {
        return;
    }
    let bar = egui::Rect::from_min_max(
        egui::pos2(rect.right() - 148.0, rect.top() + 26.0),
        egui::pos2(rect.right() - 16.0, rect.top() + 36.0),
    );
    let steps = 32;
    for i in 0..steps {
        let t = i as f32 / (steps - 1) as f32;
        let rgb = match view {
            ResultView::Temperature => cansim::flowviz::temperature_rgb(288.0 + t * (1600.0 - 288.0)),
            ResultView::Mach => cansim::flowviz::mach_rgb(t * 2.4),
            ResultView::Pressure => cansim::flowviz::pressure_rgb(101_325.0 + t * 2.5e6),
            ResultView::Speed | ResultView::Streamlines => {
                cansim::flowviz::speed_rgb(t * 900.0, 900.0)
            }
            ResultView::Particles
            | ResultView::Schlieren
            | ResultView::ThreePanel
            | ResultView::Classic(_) => cansim::flowviz::temperature_rgb(288.0 + t * (1600.0 - 288.0)),
        };
        let x0 = bar.left() + bar.width() * i as f32 / steps as f32;
        let x1 = bar.left() + bar.width() * (i + 1) as f32 / steps as f32;
        painter.rect_filled(
            egui::Rect::from_min_max(egui::pos2(x0, bar.top()), egui::pos2(x1 + 0.5, bar.bottom())),
            0.0,
            Color32::from_rgb(rgb[0], rgb[1], rgb[2]),
        );
    }
}
