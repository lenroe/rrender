use eframe::egui;
use rrender::ViewMode;
use rrender::sensor::{DepthNoise, DepthSensor, SensorResponse};

use crate::viewer::Viewer;

pub(crate) const PANEL_WIDTH: f32 = 340.0;
const SLIDER_WIDTH: f32 = 120.0;
const VALUE_WIDTH: f32 = 56.0;

fn section(ui: &mut egui::Ui, title: &str, open: bool, add: impl FnOnce(&mut egui::Ui)) {
    egui::CollapsingHeader::new(egui::RichText::new(title).strong()).default_open(open).show(ui, add);
}

fn rows(ui: &mut egui::Ui, add: impl FnOnce(&mut egui::Ui)) {
    ui.scope(|ui| {
        ui.spacing_mut().item_spacing.y = 6.0;
        add(ui);
    });
}

fn row<R>(ui: &mut egui::Ui, label: &str, add: impl FnOnce(&mut egui::Ui) -> R) -> R {
    let gap = ui.spacing().item_spacing.x;
    let width = (ui.available_width() - SLIDER_WIDTH - VALUE_WIDTH - 2.0 * gap).max(40.0);
    ui.horizontal(|ui| {
        let size = egui::vec2(width, ui.spacing().interact_size.y);
        ui.allocate_ui_with_layout(size, egui::Layout::left_to_right(egui::Align::Center), |ui| {
            ui.set_min_width(width);
            ui.add(egui::Label::new(label).truncate());
        });
        add(ui)
    })
    .inner
}

fn scaled(ui: &mut egui::Ui, value: &mut f32, scale: f32, range: std::ops::RangeInclusive<f32>) -> egui::Response {
    let mut shown = *value * scale;
    let response = ui.add(egui::Slider::new(&mut shown, range));
    *value = shown / scale;
    response
}

impl Viewer {
    pub(crate) fn controls(&mut self, ui: &mut egui::Ui) {
        ui.spacing_mut().slider_width = SLIDER_WIDTH;
        egui::ScrollArea::vertical().show(ui, |ui| {
            ui.add_space(4.0);
            self.scene_controls(ui);
            ui.separator();
            if self.playback.as_ref().is_some_and(|p| p.animation.is_animated()) {
                section(ui, "Animation", true, |ui| self.animation_controls(ui));
            }
            section(ui, "Selection", true, |ui| self.selection_controls(ui));
            section(ui, "View", true, |ui| self.view_controls(ui));
            section(ui, "Rendering", true, |ui| self.render_controls(ui));
            section(ui, "Bias and visibility", false, |ui| self.bias_controls(ui));
            section(ui, "Camera", false, |ui| self.camera_controls(ui));
            section(ui, "Depth sensor", self.sensor_enabled, |ui| self.sensor_controls(ui));
        });
    }

    fn scene_controls(&mut self, ui: &mut egui::Ui) {
        use crate::scenes::{DATASET, DEFAULT, display_name};
        let mut choice = None;
        let wanted = self.loading.as_ref().map_or(self.scene_name.as_str(), |(name, _)| name.as_str());
        let dataset = wanted == DATASET;
        rows(ui, |ui| {
            row(ui, "Scenes", |ui| {
                egui::ComboBox::from_id_salt("scene_group")
                    .selected_text(if dataset { "dataset scenes" } else { "demo scenes" })
                    .width(SLIDER_WIDTH)
                    .show_ui(ui, |ui| {
                        if ui.selectable_label(!dataset, "demo scenes").on_hover_text("Hand-built demo scenes").clicked() && dataset {
                            choice = Some(DEFAULT);
                        }
                        if ui
                            .selectable_label(dataset, "dataset scenes")
                            .on_hover_text("Randomized scenes, as cargo bop writes them")
                            .clicked()
                            && !dataset
                        {
                            choice = Some(DATASET);
                        }
                    });
            });
            if !dataset {
                row(ui, "Demo", |ui| {
                    let selected =
                        rrender_scenes::SCENES.iter().find(|s| s.name == wanted).map_or("(files)".to_string(), |s| display_name(s.name));
                    egui::ComboBox::from_id_salt("scene")
                        .selected_text(selected)
                        .width(SLIDER_WIDTH)
                        .show_ui(ui, |ui| {
                            for demo in rrender_scenes::SCENES {
                                if ui
                                    .selectable_label(demo.name == wanted, display_name(demo.name))
                                    .on_hover_text(demo.description)
                                    .clicked()
                                {
                                    choice = Some(demo.name);
                                }
                            }
                        })
                        .response
                        .on_hover_text("[ and ] switch to the previous and next scene");
                });
            }
            if self.randomizer.is_some() || self.staging.is_some() {
                row(ui, "Stage", |ui| {
                    let any = "any";
                    egui::ComboBox::from_id_salt("stage").selected_text(self.stage.map_or(any, |s| s.name)).width(SLIDER_WIDTH).show_ui(
                        ui,
                        |ui| {
                            if ui.selectable_label(self.stage.is_none(), any).on_hover_text("Every stage alike, as cargo bop").clicked() {
                                self.stage = None;
                            }
                            for kind in rrender_scenes::stages::STAGES {
                                let selected = self.stage.is_some_and(|s| std::ptr::eq(s, kind));
                                if ui.selectable_label(selected, kind.name).on_hover_text(kind.description).clicked() {
                                    self.stage = Some(kind);
                                }
                            }
                        },
                    );
                });
            }
        });
        if let Some(name) = choice {
            self.switch_scene(name);
        }
        if self.randomizer.is_some() || self.staging.is_some() {
            ui.horizontal(|ui| {
                let idle = self.staging.is_none();
                if ui
                    .add_enabled(idle, egui::Button::new("Randomize"))
                    .on_hover_text("New stage, layout, view, lights and materials")
                    .clicked()
                {
                    self.randomize();
                }
                if ui
                    .add_enabled(idle, egui::Button::new("Foreground"))
                    .on_hover_text("Objects floating in front of the support, for this view")
                    .clicked()
                {
                    self.randomize_foreground();
                }
            });
        }
    }

    fn animation_controls(&mut self, ui: &mut egui::Ui) {
        let Some(playback) = &self.playback else { return };
        let a = &playback.animation;
        let (start, end, rate) = (a.start, a.end, a.time_codes_per_second);
        let mut time = playback.time();
        let mut seek = None;
        rows(ui, |ui| {
            row(ui, "Frame", |ui| {
                if ui.add(egui::Slider::new(&mut time, start..=end).step_by(1.0).fixed_decimals(0)).changed() {
                    seek = Some(time);
                }
            });
            row(ui, "Time", |ui| ui.label(format!("{:.2} s of {:.2} s", (time - start) / rate, (end - start) / rate)));
        });
        ui.horizontal(|ui| {
            let playing = self.playing.is_some();
            if ui.button(if playing { "Pause" } else { "Play" }).clicked() {
                self.playing = if playing {
                    None
                } else {
                    let from = if time >= end { start } else { time };
                    seek = Some(from);
                    Some((std::time::Instant::now(), from))
                };
            }
            if ui.button("Start").on_hover_text("Go to the first frame").clicked() {
                seek = Some(start);
            }
            ui.checkbox(&mut self.looping, "Loop");
        });
        if let Some(t) = seek {
            self.seek(t);
        }
    }

    fn selection_controls(&mut self, ui: &mut egui::Ui) {
        let p = &mut self.picker;
        match &p.selected {
            Some(target) => {
                ui.label(egui::RichText::new(&target.name).strong());
                for line in target.details() {
                    ui.label(line);
                }
            }
            None => {
                ui.weak("Hover over an object to see what it is, click to select it");
            }
        }
        rows(ui, |ui| {
            row(ui, "Whole assemblies", |ui| {
                ui.checkbox(&mut p.whole_assemblies, "")
                    .on_hover_text("Pick an assembly rather than its member under the cursor; holding Alt (Option) picks the other")
            });
            row(ui, "Hidden parts", |ui| {
                ui.checkbox(&mut p.hidden_parts, "").on_hover_text(
                    "Also outline the parts of the selected object that others hide (its amodal mask: a pass over the image per selection)",
                )
            });
        });
        let costs: Vec<String> = [("IDs read", p.read_ms), ("hidden parts", p.mask_ms)]
            .into_iter()
            .filter_map(|(what, ms)| Some(format!("{what} in {:.1} ms", ms?)))
            .collect();
        if !costs.is_empty() {
            ui.weak(costs.join(" · "));
        }
        if let Some(e) = &p.error {
            ui.colored_label(ui.visuals().warn_fg_color, e);
        }
    }

    fn view_controls(&mut self, ui: &mut egui::Ui) {
        ui.horizontal_wrapped(|ui| {
            for (mode, name) in [
                (ViewMode::Beauty, "Beauty"),
                (ViewMode::Depth, "Depth"),
                (ViewMode::Normal, "Normal"),
                (ViewMode::Albedo, "Albedo"),
                (ViewMode::Instance, "IDs"),
            ] {
                ui.selectable_value(&mut self.view, mode, name);
            }
        });
        rows(ui, |ui| {
            row(ui, "Exposure", |ui| {
                ui.add(egui::Slider::new(&mut self.exposure, 0.01..=10_000.0).logarithmic(true).clamping(egui::SliderClamping::Never))
            });
            row(ui, "Denoise", |ui| {
                ui.add_enabled(crate::denoise::AVAILABLE, egui::Checkbox::without_text(&mut self.denoise))
                    .on_hover_text("OIDN on the still image at 4, 16, 64, ... spp, on a worker thread")
                    .on_disabled_hover_text("Build the viewer with --features oidn (run scripts/fetch-oidn.sh first)")
            });
        });
    }

    fn render_controls(&mut self, ui: &mut egui::Ui) {
        let s = &mut self.settings;
        rows(ui, |ui| {
            row(ui, "Max spp", |ui| ui.add(egui::Slider::new(&mut s.samples_per_pixel, 1..=16384).logarithmic(true)));
            row(ui, "spp / frame", |ui| ui.add(egui::Slider::new(&mut s.samples_per_pass, 1..=16)));
            row(ui, "Bounces", |ui| ui.add(egui::Slider::new(&mut s.max_bounces, 0..=32)));
            row(ui, "Resolution", |ui| ui.add(egui::Slider::new(&mut self.resolution_scale, 0.25..=1.0)));
        });
    }

    fn bias_controls(&mut self, ui: &mut egui::Ui) {
        let s = &mut self.settings;
        rows(ui, |ui| {
            row(ui, "Clamp", |ui| {
                ui.add(egui::Slider::new(&mut s.clamp_indirect, 0.0..=1000.0).logarithmic(true))
                    .on_hover_text("Largest indirect contribution of a sample; 0 = unclamped")
            });
            row(ui, "Regularize", |ui| {
                ui.add(egui::Slider::new(&mut s.regularize, 0.0..=1.0))
                    .on_hover_text("Blurs caustics into smooth light instead of fireflies; 0 = unbiased")
            });
            row(ui, "Environment", |ui| ui.checkbox(&mut s.show_environment, "").on_hover_text("Whether the camera sees the sky"));
            row(ui, "Lights", |ui| {
                ui.checkbox(&mut s.show_lights, "").on_hover_text("Whether the camera sees lights with a radius (reflections always do)")
            });
            row(ui, "Through glass", |ui| {
                ui.checkbox(&mut s.depth_through_transmissive, "")
                    .on_hover_text("Depth, normals and IDs of the first opaque surface behind glass")
            });
        });
    }

    fn camera_controls(&mut self, ui: &mut egui::Ui) {
        rows(ui, |ui| {
            row(ui, "Field of view (°)", |ui| scaled(ui, &mut self.orbit.vfov, 180.0 / std::f32::consts::PI, 5.0..=140.0))
                .on_hover_text("Vertical");
            row(ui, "Lens k1", |ui| {
                ui.add(egui::Slider::new(&mut self.lens_k1, -0.5..=0.5))
                    .on_hover_text("Radial lens distortion (OpenCV k1): negative = barrel, positive = pincushion")
            });
        });
    }

    fn sensor_controls(&mut self, ui: &mut egui::Ui) {
        if ui.checkbox(&mut self.sensor_enabled, "Simulate").changed() && self.sensor_enabled {
            self.view = ViewMode::Depth;
        }
        if !self.sensor_enabled {
            return;
        }
        if self.view != ViewMode::Depth {
            ui.weak("Shown in the Depth view");
        }
        ui.label(egui::RichText::new("Sensor").italics());
        let s = &mut self.depth_sensor;
        rows(ui, |ui| {
            row(ui, "Baseline (mm)", |ui| {
                scaled(ui, &mut s.emitter_offset.x, 1000.0, 0.0..=200.0)
                    .on_hover_text("Offset of the projector or second camera: occlusion shadows")
            });
            let response = |ui: &mut egui::Ui, id: &str, r: &mut SensorResponse| {
                egui::ComboBox::from_id_salt(id).selected_text(format!("{r:?}")).width(SLIDER_WIDTH).show_ui(ui, |ui| {
                    for option in [SensorResponse::Surface, SensorResponse::Follow, SensorResponse::Invalid] {
                        ui.selectable_value(r, option, format!("{option:?}"));
                    }
                });
            };
            row(ui, "Glass", |ui| response(ui, "glass", &mut s.transparent));
            row(ui, "Mirrors", |ui| response(ui, "mirrors", &mut s.mirror));
            row(ui, "Min reflectance", |ui| ui.add(egui::Slider::new(&mut s.min_reflectance, 0.0..=0.3)));
        });
        ui.label(egui::RichText::new("Noise (training-time augmentation)").italics());
        let n = &mut self.depth_noise;
        rows(ui, |ui| {
            row(ui, "Noise at 1 m (mm)", |ui| scaled(ui, &mut n.sigma_at_1m, 1000.0, 0.0..=20.0));
            row(ui, "Max range (m)", |ui| ui.add(egui::Slider::new(&mut n.max_depth, 0.5..=50.0).logarithmic(true)));
            row(ui, "Max incidence (°)", |ui| scaled(ui, &mut n.max_incidence, 180.0 / std::f32::consts::PI, 30.0..=90.0));
            row(ui, "Edge holes (px)", |ui| ui.add(egui::Slider::new(&mut n.edge_dropout, 0..=8)));
            row(ui, "Dropout (%)", |ui| scaled(ui, &mut n.dropout, 100.0, 0.0..=5.0));
        });
        if ui.button("Reset to active stereo").clicked() {
            (self.depth_sensor, self.depth_noise) = (DepthSensor::active_stereo(), DepthNoise::active_stereo());
        }
    }

    pub(crate) fn status_bar(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            ui.label(format!("{} spp · {:.1} ms/frame", self.renderer.samples(), self.frame_ms));
            if self.denoise && self.view == ViewMode::Beauty {
                ui.separator();
                ui.label(self.denoiser.status().unwrap_or_else(|| "not denoised yet".into()));
            }
            let activity = if self.staging.is_some() {
                "building the stage…"
            } else if self.falling.is_some() {
                "objects falling…"
            } else {
                ""
            };
            if !activity.is_empty() {
                ui.separator();
                ui.label(activity);
            }
            if !self.status.is_empty() {
                ui.separator();
                ui.weak(&self.status);
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui.button("Save frame").on_hover_text("Color as shown, depth and EXR to out/viewer/").clicked() {
                    self.status = match self.save() {
                        Ok(files) => format!("saved {files}"),
                        Err(e) => format!("save failed: {e}"),
                    };
                }
            });
        });
    }
}
