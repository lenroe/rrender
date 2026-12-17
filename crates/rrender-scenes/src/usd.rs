//! USD stages as rrender scenes, with playback of their time samples.

use std::collections::HashMap;
use std::path::Path;
use std::sync::Arc;

use glam::{Affine3A, Vec3};
use rrender::{Camera, Environment, HdrImage, InstanceId, Light, MeshId, Scene};
use rrender_model::Aabb;
use rrender_model::import::LightKind;
use rrender_model::usd::{self, Animation, NamedCamera};

const FRAMING_FOV: f32 = 0.7;
const FRAMING_MARGIN: f32 = 1.08;

pub struct Playback {
    pub animation: Animation,
    pub cameras: Vec<NamedCamera>,
    pub warnings: Vec<String>,
    pieces: Vec<InstanceId>,
    meshes: HashMap<usize, MeshId>,
    time: f64,
}

pub struct Loaded {
    pub scene: Scene,
    pub camera: Camera,
    pub target: Vec3,
    pub playback: Playback,
}

pub fn is_usd(path: impl AsRef<Path>) -> bool {
    path.as_ref()
        .extension()
        .and_then(|e| e.to_str())
        .is_some_and(|e| ["usd", "usda", "usdc", "usdz"].contains(&e.to_ascii_lowercase().as_str()))
}

pub fn open(path: impl AsRef<Path>, width: u32, height: u32) -> rrender::Result<Loaded> {
    let file = usd::load(path.as_ref())?;
    let mut scene = Scene::new();
    let model = scene.add_model(&file.model)?;
    let pieces = scene.instantiate(model, Affine3A::IDENTITY, 0, "");
    for (k, (&id, name)) in pieces.iter().zip(&file.names).enumerate() {
        let instance = scene.instance_mut(id);
        instance.name.clone_from(name);
        instance.label = k as u32 + 1;
        instance.local = Affine3A::IDENTITY;
    }
    for light in &file.lights {
        scene.add_light(to_light(light));
    }
    match &file.dome {
        Some(dome) => {
            let environment = match &dome.texture {
                Some(path) => match HdrImage::load(path) {
                    Ok(image) => Environment::Hdri { image: Arc::new(image), intensity: dome.intensity, rotation: 0.0 },
                    Err(_) => Environment::Color(dome.color * dome.intensity),
                },
                None => Environment::Color(dome.color * dome.intensity),
            };
            scene.set_environment(environment);
        }
        None if file.lights.is_empty() => scene.set_environment(rrender::demo::default_sky()),
        None => {}
    }
    let mut playback = Playback {
        animation: file.animation,
        cameras: file.cameras,
        warnings: file.warnings,
        pieces,
        meshes: HashMap::new(),
        time: f64::NAN,
    };
    let start = playback.animation.start;
    playback.set_time(&mut scene, start)?;
    let (camera, target) = match playback.camera(0, start, width, height) {
        Some(c) => (c, c.position() + c.transform.transform_vector3(Vec3::NEG_Z)),
        None => framing(&mut scene, &mut playback, width, height)?,
    };
    playback.set_time(&mut scene, start)?;
    Ok(Loaded { scene, camera, target, playback })
}

fn to_light(l: &rrender_model::import::Light) -> Light {
    let (position, direction, color, intensity, radius) = (l.position, l.direction, l.color, l.intensity, l.radius);
    match l.kind {
        LightKind::Directional => Light::Directional { direction, color, irradiance: intensity, angular_radius: radius },
        LightKind::Point => Light::Point { position, color, intensity, radius },
        LightKind::Spot { inner_angle, outer_angle } => {
            Light::Spot { position, direction, color, intensity, inner_angle, outer_angle, radius }
        }
    }
}

fn framing(scene: &mut Scene, playback: &mut Playback, width: u32, height: u32) -> rrender::Result<(Camera, Vec3)> {
    let a = &playback.animation;
    let times = [a.start, 0.5 * (a.start + a.end), a.end];
    let mut bounds = Aabb::EMPTY;
    for t in times {
        playback.set_time(scene, t)?;
        bounds = bounds.union(subject_bounds(scene, &playback.pieces));
    }
    if bounds.is_empty() {
        bounds = scene.bounds();
    }
    let extent = bounds.max - bounds.min;
    let toward = if extent.z > extent.x { Vec3::new(1.0, 0.42, 0.3) } else { Vec3::new(0.3, 0.42, 1.0) }.normalize();
    Ok((crate::tools::framed(bounds, toward, Vec3::Y, FRAMING_FOV, (width, height), FRAMING_MARGIN), bounds.center()))
}

fn subject_bounds(scene: &Scene, pieces: &[InstanceId]) -> Aabb {
    pieces
        .iter()
        .filter(|&&id| scene.instance(id).visible)
        .map(|&id| scene.world_bounds(id))
        .filter(|b| {
            let e = b.max - b.min;
            !(e.max_element() > 20.0 && e.min_element() < 1e-3)
        })
        .fold(Aabb::EMPTY, |acc, b| acc.union(b))
}

impl Playback {
    pub fn time(&self) -> f64 {
        self.time
    }

    pub fn set_time(&mut self, scene: &mut Scene, time: f64) -> rrender::Result<()> {
        let time = time.clamp(self.animation.start, self.animation.end);
        let pose = self.animation.pose(time, true);
        for ((&id, &transform), &visible) in self.pieces.iter().zip(&pose.transforms).zip(&pose.visible) {
            let current = scene.instance(id);
            if current.transform != transform || current.visible != visible {
                let instance = scene.instance_mut(id);
                instance.transform = transform;
                instance.visible = visible;
            }
        }
        for (pieces, mesh) in pose.meshes {
            let Some(&first) = pieces.first() else { continue };
            let id = *self.meshes.entry(first).or_insert_with(|| scene.instance(self.pieces[first]).mesh);
            scene.replace_mesh(id, mesh)?;
        }
        self.time = time;
        Ok(())
    }

    pub fn camera(&self, index: usize, time: f64, width: u32, height: u32) -> Option<Camera> {
        let named = self.cameras.get(index)?;
        let transform = self.animation.camera_poses(time).get(index).copied().unwrap_or(named.camera.pose);
        Some(Camera { transform, ..Camera::perspective(named.camera.yfov, width, height) })
    }
}
