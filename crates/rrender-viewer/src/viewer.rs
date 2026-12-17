use std::time::{Duration, Instant};

use eframe::egui;
use rrender::sensor::{DepthNoise, DepthSensor};
use rrender::{Camera, Context, Distortion, Frame, Outputs, RenderSettings, Renderer, Scene, ViewMode};
use rrender_scenes::stages::Objects;

use crate::denoise::{self, PreviewDenoiser};
use crate::orbit::Orbit;
use crate::pick::Picker;
use crate::scenes::{self, Loaded};

const FRAME_MS: f32 = 30.0;
pub(crate) const SETTLE: Duration = Duration::from_millis(150);

#[derive(Debug, PartialEq, Eq)]
enum Binding {
    Bound,
    LastImage,
    Rebind,
    Register,
}

fn display_binding<T: PartialEq>(bound: Option<&T>, target: &T, has_samples: bool) -> Binding {
    match bound {
        Some(bound) if bound == target => Binding::Bound,
        Some(_) if !has_samples => Binding::LastImage,
        Some(_) => Binding::Rebind,
        None => Binding::Register,
    }
}

fn next_scene(current: Option<usize>, step: isize, scenes: usize) -> usize {
    match current {
        Some(current) => (current as isize + step).rem_euclid(scenes as isize) as usize,
        None if step < 0 => scenes - 1,
        None => 0,
    }
}

struct SensorView {
    generation: u64,
    noise: DepthNoise,
    frame: Frame,
    texture: egui::TextureHandle,
}

pub(crate) struct Viewer {
    pub(crate) renderer: Renderer,
    pub(crate) scene: Scene,
    pub(crate) scene_name: String,
    pub(crate) loading: Option<(String, std::sync::mpsc::Receiver<Result<Loaded, String>>)>,
    pub(crate) orbit: Orbit,
    pub(crate) settings: RenderSettings,
    pub(crate) view: ViewMode,
    pub(crate) exposure: f32,
    pub(crate) resolution_scale: f32,
    texture: Option<(egui::TextureId, wgpu::Texture)>,
    pub(crate) denoise: bool,
    pub(crate) denoiser: PreviewDenoiser,
    pub(crate) sensor_enabled: bool,
    pub(crate) randomizer: Option<(rrender_scenes::random_scene::RandomScene, rrender_model::Rng)>,
    pub(crate) playback: Option<rrender_scenes::usd::Playback>,
    pub(crate) playing: Option<(Instant, f64)>,
    pub(crate) looping: bool,
    objects: Objects,
    scans: bool,
    pub(crate) stage: Option<&'static rrender_scenes::stages::StageKind>,
    pub(crate) staging: Option<std::sync::mpsc::Receiver<Staged>>,
    last_image: Option<egui::TextureId>,
    pub(crate) last_camera: Option<Camera>,
    pub(crate) falling: Option<std::sync::mpsc::Receiver<rrender_scenes::physics::Snapshot>>,
    pub(crate) depth_sensor: DepthSensor,
    pub(crate) depth_noise: DepthNoise,
    pub(crate) lens_k1: f32,
    sensor_view: Option<SensorView>,
    pub(crate) picker: Picker,
    paths_per_frame: f32,
    moving_scale: Option<f32>,
    last_change: Instant,
    shown: (u64, [u32; 2]),
    traced: bool,
    pub(crate) last_frame: Instant,
    pub(crate) frame_ms: f32,
    pub(crate) status: String,
}

impl Viewer {
    pub(crate) fn new(cc: &eframe::CreationContext, name: String, loaded: Loaded) -> Self {
        let rs = cc.wgpu_render_state.as_ref().expect("wgpu backend");
        let ctx = Context::from_device(rs.device.clone(), rs.queue.clone());
        let mut viewer = Self {
            renderer: Renderer::new(&ctx),
            scene: Scene::new(),
            scene_name: String::new(),
            loading: None,
            orbit: Orbit::from_camera(&loaded.camera, loaded.target),
            settings: RenderSettings { samples_per_pass: 1, samples_per_pixel: 4096, ..rrender_scenes::stage::dataset_settings() },
            view: ViewMode::Beauty,
            exposure: 1.0,
            resolution_scale: 1.0,
            texture: None,
            denoise: denoise::AVAILABLE,
            denoiser: PreviewDenoiser::new(),
            sensor_enabled: false,
            randomizer: None,
            playback: None,
            playing: None,
            looping: true,
            objects: Objects::Scanned,
            scans: false,
            stage: None,
            staging: None,
            last_image: None,
            falling: None,
            last_camera: None,
            depth_sensor: DepthSensor::active_stereo(),
            depth_noise: DepthNoise::active_stereo(),
            lens_k1: 0.0,
            sensor_view: None,
            picker: Picker::new(),
            paths_per_frame: 250_000.0,
            moving_scale: None,
            last_change: Instant::now(),
            shown: (0, [0, 0]),
            traced: false,
            last_frame: Instant::now(),
            frame_ms: 0.0,
            status: String::new(),
        };
        viewer.show(name, loaded);
        viewer
    }

    fn show(&mut self, name: String, loaded: Loaded) {
        self.scene = loaded.scene;
        self.orbit = Orbit::from_camera(&loaded.camera, loaded.target);
        self.scene_name = name;
        self.falling = None;
        self.picker.clear();
        self.staging = None;
        self.exposure = 1.0;
        self.randomizer = loaded.randomizer;
        self.playing = loaded.playback.as_ref().filter(|p| p.animation.is_animated()).map(|p| (Instant::now(), p.animation.start));
        self.playback = loaded.playback;
        (self.objects, self.scans) = (loaded.objects, loaded.scans);
        if self.randomizer.is_some() {
            self.randomize();
        }
    }

    pub(crate) fn switch_scene(&mut self, name: &str) {
        let (tx, rx) = std::sync::mpsc::channel();
        let owned = name.to_string();
        std::thread::spawn(move || {
            let _ = tx.send(scenes::named(&owned).map_err(|e| e.to_string()));
        });
        self.loading = Some((name.to_string(), rx));
        self.status = format!("loading {name}…");
    }

    pub(crate) fn cycle_scene(&mut self, step: isize) {
        let names = scenes::names();
        let current = names.iter().position(|n| n.0 == self.scene_name);
        self.switch_scene(names[next_scene(current, step, names.len())].0);
    }

    fn poll_loading(&mut self) -> bool {
        let Some((name, rx)) = &self.loading else { return false };
        let name = name.clone();
        let result = match rx.try_recv() {
            Ok(result) => result,
            Err(std::sync::mpsc::TryRecvError::Empty) => return true,
            Err(std::sync::mpsc::TryRecvError::Disconnected) => Err("loading failed".into()),
        };
        self.loading = None;
        match result {
            Ok(loaded) => {
                self.status.clear();
                self.show(name, loaded);
            }
            Err(e) => self.status = format!("{name}: {e}"),
        }
        false
    }

    pub(crate) fn save(&mut self) -> rrender::Result<String> {
        let dir = std::path::Path::new("out/viewer");
        std::fs::create_dir_all(dir)?;
        let prefix = (0..).map(|i| dir.join(format!("{i:04}"))).find(|p| !p.with_extension("exr").exists()).expect("unbounded");
        let path = |suffix: &str| format!("{}{suffix}", prefix.display());
        let frame = self.renderer.read_frame()?;
        let shown_denoised = self.denoise && self.view == ViewMode::Beauty;
        let denoised = self.denoiser.frame(self.renderer.generation()).filter(|_| shown_denoised);
        denoised.unwrap_or(&frame).save_png_with_exposure(path("_beauty.png"), self.exposure)?;
        frame.save_depth_png16(path("_depth_mm.png"), 1000.0)?;
        if self.sensor_enabled
            && let Some(view) = &self.sensor_view
        {
            view.frame.save_depth_png16(path("_depth_sensor_mm.png"), 1000.0)?;
        }
        frame.save_exr(prefix.with_extension("exr"))?;
        Ok(path("_*"))
    }

    fn sensor_texture(&mut self, ctx: &egui::Context, camera: &Camera) -> rrender::Result<egui::TextureId> {
        let generation = self.renderer.generation();
        if let Some(view) = &self.sensor_view
            && view.generation == generation
            && view.noise == self.depth_noise
        {
            return Ok(view.texture.id());
        }
        let mut frame = self.renderer.read_outputs(Outputs::DEPTH | Outputs::NORMAL | Outputs::SENSOR_DEPTH)?;
        frame.depth = self.depth_noise.apply(&frame, camera)?;
        frame.sensor_depth.clear();
        let r = self.renderer.depth_reference();
        let rgba: Vec<u8> = frame
            .depth
            .iter()
            .flat_map(|&z| {
                let v = if z > 0.0 { (255.0 * r / (r + z)) as u8 } else { 0 };
                [v, v, v, 255]
            })
            .collect();
        let size = [frame.width as usize, frame.height as usize];
        let image = egui::ColorImage::from_rgba_unmultiplied(size, &rgba);
        let texture = match self.sensor_view.take() {
            Some(mut view) => {
                view.texture.set(image, egui::TextureOptions::LINEAR);
                view.texture
            }
            None => ctx.load_texture("depth sensor", image, egui::TextureOptions::LINEAR),
        };
        let id = texture.id();
        self.sensor_view = Some(SensorView { generation, noise: self.depth_noise.clone(), frame, texture });
        Ok(id)
    }

    pub(crate) fn randomize(&mut self) {
        if self.staging.is_some() {
            return;
        }
        let Some((_, rng)) = &mut self.randomizer else { return };
        let scans = self.scans;
        let kind = match self.stage {
            Some(kind) => kind,
            None => {
                let kinds: Vec<_> = rrender_scenes::stages::STAGES.iter().filter(|kind| scenes::fillable(kind, scans)).collect();
                *rng.choose(&kinds)
            }
        };
        let Some(&objects) =
            kind.objects.iter().find(|&&o| o == self.objects).or(kind.objects.iter().find(|&&o| scans || o != Objects::Scanned))
        else {
            self.status = format!("the {} stage needs scanned objects: run scripts/setup.sh", kind.name);
            return;
        };
        let Some((mut table, mut rng)) = self.randomizer.take() else { return };
        let new_set = objects != self.objects;
        let mut scene = std::mem::take(&mut self.scene);
        self.falling = None;
        self.picker.clear();
        self.status = format!("stage: {}", kind.name);
        let (tx, rx) = std::sync::mpsc::channel();
        let previous = self.objects;
        std::thread::spawn(move || {
            let mut objects = objects;
            if new_set {
                let mut fresh = Scene::new();
                match scenes::object_set(&mut fresh, objects, &mut rng) {
                    Ok(set) => (scene, table) = (fresh, set),
                    Err(e) => {
                        eprintln!("new object set: {e}");
                        objects = previous;
                    }
                }
            }
            let drop = table
                .set_stage(&mut scene, kind.build, &mut rng)
                .and_then(|()| table.randomize_with_drop(&mut scene, &mut rng))
                .map_err(|e| e.to_string());
            let _ = tx.send(Staged { scene, randomizer: (table, rng), objects, drop });
        });
        self.staging = Some(rx);
    }

    fn poll_staging(&mut self) -> bool {
        let Some(rx) = &self.staging else { return false };
        let staged = match rx.try_recv() {
            Ok(staged) => staged,
            Err(std::sync::mpsc::TryRecvError::Empty) => return true,
            Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                self.staging = None;
                self.status = "building the stage failed".into();
                return false;
            }
        };
        self.staging = None;
        self.scene = staged.scene;
        self.objects = staged.objects;
        let (table, rng) = self.randomizer.insert(staged.randomizer);
        let mut drop = match staged.drop {
            Ok(drop) => drop,
            Err(e) => {
                self.status = format!("randomize failed: {e}");
                return false;
            }
        };
        let (width, height) = self.last_camera.map_or(scenes::START_SIZE, |c| (c.width, c.height));
        let intrinsics =
            Camera::look_at(rrender::glam::Vec3::ZERO, rrender::glam::Vec3::NEG_Z, rrender::glam::Vec3::Y, self.orbit.vfov, width, height);
        if let Some(camera) = table.sample_camera(&intrinsics, rng) {
            self.orbit = Orbit::from_camera(&camera, table.support().center);
        }
        self.exposure = match table.exposure {
            Some(e) => e,
            None => rrender_scenes::stage::metered_exposure(&mut self.renderer, &self.scene, &self.orbit.camera(width, height))
                .unwrap_or(self.exposure),
        };
        let (tx, rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            loop {
                let done = drop.step(4);
                if tx.send(drop.snapshot()).is_err() || done {
                    break;
                }
            }
        });
        self.falling = Some(rx);
        false
    }

    pub(crate) fn randomize_foreground(&mut self) {
        let (Some((table, rng)), Some(camera)) = (&mut self.randomizer, &self.last_camera) else { return };
        table.float_objects(&mut self.scene, camera, rng);
    }

    fn update_drop(&mut self) -> bool {
        let Some(rx) = &self.falling else { return false };
        let (mut latest, mut finished) = (None, false);
        loop {
            match rx.try_recv() {
                Ok(s) => latest = Some(s),
                Err(std::sync::mpsc::TryRecvError::Empty) => break,
                Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                    finished = true;
                    break;
                }
            }
        }
        if let Some(s) = latest {
            finished |= s.done;
            s.apply(&mut self.scene);
        }
        if finished {
            self.falling = None;
            if let Some((table, rng)) = &mut self.randomizer
                && let Err(e) = table.lay_cables(&mut self.scene, rng)
            {
                self.status = format!("laying cables failed: {e}");
            }
        }
        true
    }

    fn advance_playback(&mut self) -> bool {
        let (Some(playback), Some((started, from))) = (&mut self.playback, self.playing) else { return false };
        let a = &playback.animation;
        let (start, end) = (a.start, a.end);
        let mut time = from + started.elapsed().as_secs_f64() * a.time_codes_per_second;
        if time > end {
            if self.looping && end > start {
                time = start + (time - start).rem_euclid(end - start);
            } else {
                time = end;
                self.playing = None;
            }
        }
        let time = time.floor();
        if time != playback.time()
            && let Err(e) = playback.set_time(&mut self.scene, time)
        {
            self.status = format!("playback failed: {e}");
            self.playing = None;
        }
        self.playing.is_some()
    }

    pub(crate) fn seek(&mut self, time: f64) {
        let Some(playback) = &mut self.playback else { return };
        if let Err(e) = playback.set_time(&mut self.scene, time) {
            self.status = format!("playback failed: {e}");
        }
        if self.playing.is_some() {
            self.playing = Some((Instant::now(), time));
        }
    }

    fn viewport(&mut self, ui: &mut egui::Ui, frame: &eframe::Frame) {
        let rect = ui.available_rect_before_wrap();
        let response = ui.allocate_rect(rect, egui::Sense::click_and_drag());
        self.handle_input(ui, &response, rect);

        let ppp = ui.ctx().pixels_per_point() * self.resolution_scale;
        let full = [rect.width(), rect.height()].map(|v| ((v * ppp) as u32).max(8));
        let pixels = self.paths_per_frame / self.settings.samples_per_pass.max(1) as f32;
        let moving = self.last_change.elapsed() < SETTLE;
        let scale = if moving {
            *self.moving_scale.get_or_insert_with(|| (pixels / (full[0] * full[1]) as f32).sqrt().clamp(0.25, 1.0))
        } else {
            self.moving_scale = None;
            1.0
        };
        let [w, h] = full.map(|v| ((v as f32 * scale) as u32).max(8));
        self.renderer.set_rows_per_step((!moving).then_some((pixels / w as f32) as u32));
        let mut camera = self.orbit.camera(w, h);
        if self.lens_k1 != 0.0 {
            camera.distortion = Distortion::BrownConrady { k1: self.lens_k1, k2: 0.0, p1: 0.0, p2: 0.0, k3: 0.0 };
        }
        self.settings.depth_sensor = self.sensor_enabled.then(|| self.depth_sensor.clone());
        self.last_camera = Some(camera);
        self.traced = false;
        if self.staging.is_some() {
            if let Some(id) = self.last_image {
                ui.painter().image(id, rect, egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)), egui::Color32::WHITE);
            }
            return;
        }

        if self.update_drop() | self.advance_playback() {
            ui.ctx().request_repaint();
        }
        self.renderer.prepare(&self.scene, &camera, &self.settings);
        let generation = self.renderer.generation();
        if generation != self.shown.0 && [w, h] == self.shown.1 {
            self.last_change = Instant::now();
        }
        if generation == self.shown.0 && !moving && !response.dragged() {
            let annotations = self.randomizer.as_ref().map(|(table, _)| table);
            self.picker.refresh(&response, &mut self.renderer, &self.scene, annotations, &camera);
        }
        self.shown = (generation, [w, h]);
        let busy = self.renderer.step();
        self.renderer.resolve(self.view, self.exposure);
        self.traced = busy;

        let id = self.displayed_texture(ui.ctx(), frame, &camera);
        self.last_image = Some(id);
        ui.painter().image(id, rect, egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)), egui::Color32::WHITE);
        self.picker.update(ui, &response, rect, &mut self.renderer, &self.scene);
        if busy || moving || response.dragged() {
            ui.ctx().request_repaint();
        }
    }

    fn adapt_budget(&mut self, frame_ms: f32) {
        let k = if frame_ms > 1.3 * FRAME_MS {
            (FRAME_MS / frame_ms).max(0.5)
        } else if frame_ms < 0.8 * FRAME_MS {
            1.25
        } else {
            1.0
        };
        self.paths_per_frame = (self.paths_per_frame * k).clamp(2e4, 1e8);
    }

    fn handle_input(&mut self, ui: &egui::Ui, response: &egui::Response, rect: egui::Rect) {
        if response.dragged_by(egui::PointerButton::Primary) {
            let d = response.drag_delta();
            self.orbit.yaw -= d.x * 0.008;
            self.orbit.pitch = (self.orbit.pitch + d.y * 0.008).clamp(-1.55, 1.55);
        }
        if response.dragged_by(egui::PointerButton::Secondary) || response.dragged_by(egui::PointerButton::Middle) {
            let d = response.drag_delta();
            self.orbit.pan(d.x, d.y, rect.height());
        }
        if response.hovered() {
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            self.orbit.distance *= (-scroll * 0.002).exp();
        }
    }

    fn displayed_texture(&mut self, ctx: &egui::Context, frame: &eframe::Frame, camera: &Camera) -> egui::TextureId {
        let rs = frame.wgpu_render_state().expect("wgpu backend");
        let (target, view) = self.renderer.display_texture().expect("rendered");
        let mut egui_renderer = rs.renderer.write();
        let binding = display_binding(self.texture.as_ref().map(|(_, bound)| bound), target, self.renderer.samples() > 0);
        let live = match (binding, self.texture.as_ref().map(|(id, _)| *id)) {
            (Binding::LastImage, Some(id)) => return id,
            (Binding::Bound, Some(id)) => id,
            (Binding::Rebind, Some(id)) => {
                egui_renderer.update_egui_texture_from_wgpu_texture(&rs.device, view, wgpu::FilterMode::Linear, id);
                id
            }
            _ => egui_renderer.register_native_texture(&rs.device, view, wgpu::FilterMode::Linear),
        };
        drop(egui_renderer);
        self.texture = Some((live, target.clone()));

        if self.denoise
            && self.view == ViewMode::Beauty
            && let Some(denoised) = self.denoiser.update(ctx, &mut self.renderer, self.exposure)
        {
            return denoised;
        }
        if self.sensor_enabled && self.view == ViewMode::Depth {
            match self.sensor_texture(ctx, camera) {
                Ok(sensor) => return sensor,
                Err(e) => self.status = format!("depth sensor: {e}"),
            }
        }
        live
    }
}

pub(crate) struct Staged {
    scene: Scene,
    randomizer: (rrender_scenes::random_scene::RandomScene, rrender_model::Rng),
    objects: Objects,
    drop: Result<rrender_scenes::physics::Drop, String>,
}

impl eframe::App for Viewer {
    fn ui(&mut self, ui: &mut egui::Ui, frame: &mut eframe::Frame) {
        let now = Instant::now();
        let frame_ms = (now - self.last_frame).as_secs_f32() * 1e3;
        self.frame_ms = 0.9 * self.frame_ms + 0.1 * frame_ms;
        self.last_frame = now;
        if self.traced {
            self.adapt_budget(frame_ms);
        }

        if self.poll_loading() | self.poll_staging() {
            ui.ctx().request_repaint_after(std::time::Duration::from_millis(50));
        }
        let (prev, next) = ui.input(|i| (i.key_pressed(egui::Key::OpenBracket), i.key_pressed(egui::Key::CloseBracket)));
        if prev || next {
            self.cycle_scene(if next { 1 } else { -1 });
        }
        egui::Panel::bottom("status").show(ui, |ui| self.status_bar(ui));
        egui::Panel::right("controls").resizable(false).exact_size(crate::panel::PANEL_WIDTH).show(ui, |ui| self.controls(ui));
        egui::CentralPanel::default().frame(egui::Frame::NONE).show(ui, |ui| self.viewport(ui, frame));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_recreated_target_is_bound_again_even_at_the_size_shown_before() {
        assert_eq!(display_binding(None, &1, true), Binding::Register);
        assert_eq!(display_binding(Some(&1), &1, true), Binding::Bound);
        assert_eq!(display_binding(Some(&1), &2, false), Binding::LastImage, "nothing to show yet");
        assert_eq!(display_binding(Some(&1), &3, true), Binding::Rebind, "the third target has the first one's size, but is another");
    }

    #[test]
    fn stepping_from_a_file_reaches_the_first_or_the_last_scene() {
        assert_eq!((next_scene(None, 1, 9), next_scene(None, -1, 9)), (0, 8));
        assert_eq!((next_scene(Some(8), 1, 9), next_scene(Some(0), -1, 9), next_scene(Some(3), 1, 9)), (0, 8, 4));
    }
}
