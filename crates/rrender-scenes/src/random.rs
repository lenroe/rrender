use glam::{Affine3A, Quat, Vec2, Vec3};
use std::f32::consts::TAU;
use std::ops::Range;

use crate::assets::FinishLibrary;
use rrender::Result;
use rrender::scene::{Camera, InstanceId, Light, MaterialId, Scene};
use rrender::sensor::{DepthSensor, SensorResponse};
use rrender_model::color::{luminance, srgb_to_linear};
use rrender_model::{Aabb, FinishLayer, Material, Rng};

#[derive(Clone, Debug)]
pub struct OrbitCamera {
    pub target: Vec3,
    pub target_jitter: f32,
    pub distance: Range<f32>,
    pub elevation: Range<f32>,
    pub azimuth: Range<f32>,
    pub vfov: Range<f32>,
    pub width: u32,
    pub height: u32,
}

impl OrbitCamera {
    pub fn new(target: Vec3, width: u32, height: u32) -> Self {
        Self { target, target_jitter: 0.0, distance: 3.0..6.0, elevation: 0.15..0.8, azimuth: 0.0..TAU, vfov: 0.7..0.7, width, height }
    }

    pub fn sample(&self, rng: &mut Rng) -> Camera {
        let jitter = Vec3::new(rng.f32(), rng.f32(), rng.f32()) * 2.0 - 1.0;
        let target = self.target + jitter * self.target_jitter;
        let (elevation, azimuth) = (rng.range(&self.elevation), rng.range(&self.azimuth));
        let dir = direction(elevation, azimuth);
        let eye = target + dir * rng.range(&self.distance);
        Camera::look_at(eye, target, Vec3::Y, rng.range(&self.vfov), self.width, self.height)
    }
}

#[derive(Clone, Debug)]
pub struct MaterialRandomizer {
    pub hue: Range<f32>,
    pub saturation: Range<f32>,
    pub value: Range<f32>,
    pub roughness: Range<f32>,
    pub metallic_probability: f32,
    pub glass_probability: f32,
    pub sheen_probability: f32,
    pub brushed_probability: f32,
    pub subsurface_probability: f32,
}

impl Default for MaterialRandomizer {
    fn default() -> Self {
        Self {
            hue: 0.0..1.0,
            saturation: 0.0..0.9,
            value: 0.2..0.95,
            roughness: 0.05..1.0,
            metallic_probability: 0.2,
            glass_probability: 0.1,
            sheen_probability: 0.1,
            brushed_probability: 0.3,
            subsurface_probability: 0.1,
        }
    }
}

impl MaterialRandomizer {
    pub fn sample(&self, rng: &mut Rng) -> Material {
        let color = hsv_to_linear(rng.range(&self.hue), rng.range(&self.saturation), rng.range(&self.value));
        let roughness = rng.range(&self.roughness);
        if rng.chance(self.glass_probability) {
            return Material::glass(1.45 + 0.1 * rng.f32()).tint(color.lerp(Vec3::ONE, 0.6)).roughness(roughness * 0.3);
        }
        if rng.chance(self.metallic_probability) {
            let metal = Material::metal(color, roughness);
            if rng.chance(self.brushed_probability) {
                return metal.anisotropic(rng.range(&(0.3..1.0)), rng.f32());
            }
            return metal;
        }
        let mut plastic = Material::plastic(color, roughness);
        if rng.chance(self.sheen_probability) {
            plastic = plastic.sheen(Vec3::splat(rng.range(&(0.3..1.0))), rng.range(&(0.3..1.0)));
        }
        if rng.chance(self.subsurface_probability) {
            let radius = Vec3::new(1.0, 0.5, 0.25) * rng.log_range(&(0.002..0.05));
            plastic = plastic.subsurface(rng.range(&(0.5..1.0)), radius);
        }
        plastic
    }
}

#[derive(Clone, Debug)]
pub struct LightRandomizer {
    pub count: Range<u32>,
    pub center: Vec3,
    pub distance: Range<f32>,
    pub elevation: Range<f32>,
    pub irradiance: Range<f32>,
    pub radius: Range<f32>,
    pub temperature: Range<f32>,
    pub colored_probability: f32,
    pub spot_probability: f32,
    pub spot_angle: Range<f32>,
    pub sun_probability: f32,
    pub sun_irradiance: Range<f32>,
    pub key_probability: f32,
    pub key_ratio: Range<f32>,
}

impl LightRandomizer {
    pub fn new(center: Vec3) -> Self {
        Self {
            count: 0..6,
            center,
            distance: 0.8..2.5,
            elevation: 0.3..1.4,
            irradiance: 0.2..8.0,
            radius: 0.01..0.15,
            temperature: 2700.0..7500.0,
            colored_probability: 0.15,
            spot_probability: 0.3,
            spot_angle: 0.15..0.6,
            sun_probability: 0.25,
            sun_irradiance: 2.0..20.0,
            key_probability: 0.35,
            key_ratio: 8.0..60.0,
        }
    }

    pub fn apply(&self, scene: &mut Scene, background: f32, rng: &mut Rng) -> f32 {
        let key = rng.chance(self.key_probability).then(|| background.max(0.05) * rng.log_range(&self.key_ratio));
        let n = rng.count(&self.count);
        let mut upward = 0.0;
        let mut lights = Vec::new();
        if let Some(e) = key {
            lights.push(if rng.chance(0.4) {
                self.sun(e, rng, &mut upward)
            } else {
                let outer = rng.range(&(0.15..0.45));
                self.light(e, Some(outer), rng.log_range(&(0.005..0.03)), rng, &mut upward)
            });
        }
        for _ in 0..if key.is_some() { n.min(2) } else { n } {
            let irradiance = match key {
                Some(e) => e * rng.range(&(0.05..0.2)),
                None => rng.log_range(&self.irradiance),
            };
            let spot = rng.chance(self.spot_probability).then(|| rng.range(&self.spot_angle));
            let radius = rng.log_range(&self.radius);
            lights.push(self.light(irradiance, spot, radius, rng, &mut upward));
        }
        if key.is_none() && rng.chance(self.sun_probability) {
            let e = rng.log_range(&self.sun_irradiance);
            lights.push(self.sun(e, rng, &mut upward));
        }
        *scene.lights_mut() = lights;
        upward
    }

    fn light(&self, irradiance: f32, spot: Option<f32>, radius: f32, rng: &mut Rng, upward: &mut f32) -> Light {
        let dir = direction(rng.range(&self.elevation), rng.f32() * TAU);
        let distance = rng.range(&self.distance);
        let position = self.center + dir * distance;
        *upward += irradiance * dir.y.max(0.0);
        let color = self.color(rng);
        let intensity = irradiance * distance * distance;
        match spot {
            Some(outer) => {
                let offset = Vec3::new(rng.f32() - 0.5, 0.0, rng.f32() - 0.5) * (distance * (0.5 * outer).tan());
                let direction = (self.center + offset - position).normalize();
                Light::Spot { position, direction, color, intensity, inner_angle: 0.6 * outer, outer_angle: outer, radius }
            }
            None => Light::Point { position, color, intensity, radius },
        }
    }

    fn sun(&self, irradiance: f32, rng: &mut Rng, upward: &mut f32) -> Light {
        let dir = direction(rng.range(&(0.15..1.3)), rng.f32() * TAU);
        *upward += irradiance * dir.y;
        let color = color_temperature(rng.range(&(4500.0..6500.0)));
        Light::Directional { direction: -dir, color, irradiance, angular_radius: rng.range(&(0.0047..0.02)) }
    }

    fn color(&self, rng: &mut Rng) -> Vec3 {
        if rng.chance(self.colored_probability) {
            let c = hsv_to_linear(rng.f32(), rng.range(&(0.6..1.0)), 1.0);
            c / luminance(c).max(1e-3)
        } else {
            color_temperature(rng.range(&self.temperature))
        }
    }
}

fn direction(elevation: f32, azimuth: f32) -> Vec3 {
    Vec3::new(elevation.cos() * azimuth.sin(), elevation.sin(), elevation.cos() * azimuth.cos())
}

pub fn color_temperature(kelvin: f32) -> Vec3 {
    let t = kelvin.clamp(1000.0, 40000.0) / 100.0;
    let r = if t <= 66.0 { 255.0 } else { 329.699 * (t - 60.0).powf(-0.133_205) };
    let g = if t <= 66.0 { 99.470_8 * t.ln() - 161.119_57 } else { 288.122_17 * (t - 60.0).powf(-0.075_514_85) };
    let b = if t >= 66.0 {
        255.0
    } else if t <= 19.0 {
        0.0
    } else {
        138.517_73 * (t - 10.0).ln() - 305.044_8
    };
    let linear = Vec3::new(r, g, b).map(|c| srgb_to_linear((c / 255.0).clamp(0.0, 1.0)));
    linear / luminance(linear).max(1e-6)
}

pub(crate) fn hsv_to_linear(h: f32, s: f32, v: f32) -> Vec3 {
    let h6 = (h.rem_euclid(1.0)) * 6.0;
    let c = v * s;
    let x = c * (1.0 - (h6 % 2.0 - 1.0).abs());
    let rgb = match h6 as u32 {
        0 => Vec3::new(c, x, 0.0),
        1 => Vec3::new(x, c, 0.0),
        2 => Vec3::new(0.0, c, x),
        3 => Vec3::new(0.0, x, c),
        4 => Vec3::new(x, 0.0, c),
        _ => Vec3::new(c, 0.0, x),
    } + Vec3::splat(v - c);
    rgb.map(srgb_to_linear)
}

#[derive(Clone, Debug)]
pub struct WearRandomizer {
    pub clearcoat_probability: f32,
    pub clearcoat_roughness: Range<f32>,
    pub scratch_probability: f32,
    pub smudge_probability: f32,
    pub fingerprint_probability: f32,
    pub dust_probability: f32,
    pub grime_probability: f32,
    pub amount: Range<f32>,
    pub library: Option<FinishLibrary>,
}

impl Default for WearRandomizer {
    fn default() -> Self {
        Self {
            clearcoat_probability: 0.3,
            clearcoat_roughness: 0.01..0.2,
            scratch_probability: 0.3,
            smudge_probability: 0.35,
            fingerprint_probability: 0.25,
            dust_probability: 0.2,
            grime_probability: 0.15,
            amount: 0.2..1.0,
            library: None,
        }
    }
}

impl WearRandomizer {
    pub fn apply(&mut self, scene: &mut Scene, material: MaterialId, rng: &mut Rng) -> Result<()> {
        let (layers, coat, coat_roughness) = self.draw(scene, rng)?;
        let m = scene.material_mut(material);
        (m.clearcoat, m.clearcoat_roughness, m.finish) = (coat, coat_roughness, layers);
        Ok(())
    }

    pub fn apply_over(&mut self, scene: &mut Scene, material: MaterialId, base: &Material, rng: &mut Rng) -> Result<()> {
        let (layers, coat, coat_roughness) = self.draw(scene, rng)?;
        let mut m = base.clone();
        m.finish.extend(layers);
        m.finish.truncate(rrender_model::MAX_FINISH_LAYERS);
        if m.clearcoat == 0.0 {
            (m.clearcoat, m.clearcoat_roughness) = (coat, coat_roughness);
        }
        *scene.material_mut(material) = m;
        Ok(())
    }

    fn draw(&mut self, scene: &mut Scene, rng: &mut Rng) -> Result<(Vec<FinishLayer>, f32, f32)> {
        let mut layers = Vec::new();
        if rng.chance(self.scratch_probability) {
            layers.push(FinishLayer::scratches(rng.range(&self.amount)).scale(rng.log_range(&(0.01..0.04))));
        }
        if rng.chance(self.smudge_probability) {
            let amount = rng.range(&self.amount);
            let scanned = match &mut self.library {
                Some(lib) if rng.chance(0.5) => lib.prints(scene, amount, rng)?,
                _ => None,
            };
            layers.push(scanned.unwrap_or_else(|| FinishLayer::smudges(amount).scale(rng.log_range(&(0.06..0.2)))));
        }
        let amount = rng.range(&self.amount);
        if rng.chance(self.fingerprint_probability)
            && let Some(lib) = &mut self.library
            && let Some(l) = lib.prints(scene, amount, rng)?
        {
            layers.push(l);
        }
        if rng.chance(self.dust_probability) {
            layers.push(FinishLayer::dust(rng.range(&self.amount)).scale(rng.log_range(&(0.02..0.08))));
        }
        let amount = rng.range(&self.amount);
        if rng.chance(self.grime_probability)
            && let Some(lib) = &mut self.library
            && let Some(l) = lib.grime(scene, amount, rng)?
        {
            layers.push(l);
        }
        layers.truncate(rrender_model::MAX_FINISH_LAYERS);
        let coat = if rng.chance(self.clearcoat_probability) { rng.range(&self.amount) } else { 0.0 };
        let coat_roughness = rng.range(&self.clearcoat_roughness);
        Ok((layers, coat, coat_roughness))
    }
}

pub fn scatter_on_ground(
    scene: &mut Scene,
    objects: &[Vec<InstanceId>],
    area: (Vec2, Vec2),
    ground: f32,
    max_tries: u32,
    rng: &mut Rng,
) -> usize {
    let mut placed: Vec<(Vec2, f32)> = Vec::new();
    for parts in objects.iter().filter(|p| !p.is_empty()) {
        let bounds = parts.iter().fold(Aabb::EMPTY, |b, &p| b.union(scene.instance_bounds(p)));
        let (scale, _, _) = scene.instance(parts[0]).transform.to_scale_rotation_translation();
        let yaw = Quat::from_rotation_y(rng.f32() * TAU);
        let local = Affine3A::from_scale_rotation_translation(scale, yaw, Vec3::ZERO);
        let b = bounds.transform(&local);
        let radius = Vec2::new(b.max.x - b.min.x, b.max.z - b.min.z).length() * 0.5;
        let center_offset = Vec2::new(b.center().x, b.center().z);

        let spot = (0..max_tries).find_map(|_| {
            let p = Vec2::new(rng.range(&(area.0.x + radius..area.1.x - radius)), rng.range(&(area.0.y + radius..area.1.y - radius)));
            placed.iter().all(|(q, r)| (p - *q).length() >= r + radius).then_some(p)
        });
        let transform = spot.map(|p| {
            placed.push((p, radius));
            Affine3A::from_scale_rotation_translation(scale, yaw, Vec3::new(p.x - center_offset.x, ground - b.min.y, p.y - center_offset.y))
        });
        for &id in parts {
            let inst = scene.instance_mut(id);
            match transform {
                Some(t) => (inst.transform, inst.visible) = (t, true),
                None => inst.visible = false,
            }
        }
    }
    placed.len()
}

#[derive(Clone, Debug)]
pub struct CameraRandomizer {
    pub width: u32,
    pub height: u32,
    pub fov: Range<f32>,
    pub center: f32,
    pub aspect: f32,
}

impl Default for CameraRandomizer {
    fn default() -> Self {
        Self { width: 640, height: 480, fov: 22.0..72.0, center: 0.03, aspect: 0.005 }
    }
}

impl CameraRandomizer {
    pub fn sample(&self, rng: &mut Rng) -> Camera {
        let (w, h) = (self.width as f32, self.height as f32);
        let fx = 0.5 * w / (0.5 * rng.range(&self.fov).to_radians()).tan();
        let fy = fx * (1.0 + rng.range(&(-self.aspect..self.aspect + 1e-9)));
        let off = |size: f32, rng: &mut Rng| size * (0.5 + rng.range(&(-self.center..self.center + 1e-9)));
        Camera::from_intrinsics(fx, fy, off(w, rng), off(h, rng), self.width, self.height)
    }
}

#[derive(Clone, Debug)]
pub struct SensorRandomizer {
    pub baseline: Range<f32>,
    pub transparent: [f32; 3],
    pub mirror: [f32; 3],
    pub min_reflectance: Range<f32>,
}

impl Default for SensorRandomizer {
    fn default() -> Self {
        Self { baseline: 0.03..0.1, transparent: [0.2, 0.5, 0.3], mirror: [0.2, 0.5, 0.3], min_reflectance: 0.0..0.05 }
    }
}

impl SensorRandomizer {
    pub fn sample(&self, rng: &mut Rng) -> DepthSensor {
        let response = |p: [f32; 3], rng: &mut Rng| {
            let u = rng.f32() * (p[0] + p[1] + p[2]).max(1e-6);
            if u < p[0] {
                SensorResponse::Surface
            } else if u < p[0] + p[1] {
                SensorResponse::Follow
            } else {
                SensorResponse::Invalid
            }
        };
        DepthSensor {
            emitter_offset: Vec3::new(rng.range(&self.baseline), 0.0, 0.0),
            transparent: response(self.transparent, rng),
            mirror: response(self.mirror, rng),
            min_reflectance: rng.range(&self.min_reflectance),
            ..DepthSensor::active_stereo()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rrender_model::Mesh;

    #[test]
    fn color_temperature_runs_from_warm_to_cool_at_unit_luminance() {
        let (warm, white, cool) = (color_temperature(2700.0), color_temperature(6500.0), color_temperature(10000.0));
        assert!(warm.x > warm.z && cool.z > cool.x, "{warm} {cool}");
        assert!((white.x - white.z).abs() < 0.1, "6500 K is near white: {white}");
        for c in [warm, white, cool] {
            assert!((luminance(c) - 1.0).abs() < 1e-4);
        }
    }

    #[test]
    fn light_randomizer_replaces_lights() {
        let mut scene = Scene::new();
        scene.add_light(Light::Point { position: Vec3::ZERO, color: Vec3::ONE, intensity: 1.0, radius: 0.0 });
        let r = LightRandomizer {
            count: 3..4,
            spot_probability: 0.0,
            sun_probability: 0.0,
            key_probability: 0.0,
            ..LightRandomizer::new(Vec3::ZERO)
        };
        let upward = r.apply(&mut scene, 1.0, &mut Rng::new(1));
        assert_eq!(scene.lights().len(), 3);
        let mut expected = 0.0;
        for l in scene.lights() {
            let Light::Point { position, radius, intensity, .. } = *l else { panic!("point light") };
            assert!(position.y > 0.0 && radius > 0.0);
            expected += intensity / position.length_squared() * position.normalize().y;
        }
        assert!((upward - expected).abs() < 1e-4 * expected, "{upward} vs {expected}");
        let all = LightRandomizer {
            count: 40..41,
            spot_probability: 0.5,
            sun_probability: 1.0,
            key_probability: 0.0,
            ..LightRandomizer::new(Vec3::ZERO)
        };
        all.apply(&mut scene, 1.0, &mut Rng::new(2));
        let kinds = |f: fn(&Light) -> bool| scene.lights().iter().filter(|l| f(l)).count();
        assert!(kinds(|l| matches!(l, Light::Spot { .. })) > 5 && kinds(|l| matches!(l, Light::Directional { .. })) == 1);
    }

    #[test]
    fn a_key_light_outshines_the_background_and_the_other_lights() {
        let mut scene = Scene::new();
        let r = LightRandomizer { key_probability: 1.0, ..LightRandomizer::new(Vec3::ZERO) };
        let mut rng = Rng::new(3);
        for _ in 0..50 {
            let background = rng.log_range(&(0.1..6.0));
            r.apply(&mut scene, background, &mut rng);
            let delivered: Vec<f32> = scene
                .lights()
                .iter()
                .map(|l| match *l {
                    Light::Point { position, intensity, .. } | Light::Spot { position, intensity, .. } => {
                        intensity / position.length_squared()
                    }
                    Light::Directional { irradiance, .. } => irradiance,
                })
                .collect();
            assert!(!delivered.is_empty() && delivered.len() <= 3, "{} lights", delivered.len());
            let key = delivered[0];
            assert!(key >= 8.0 * background * 0.999, "key {key} over a background of {background}");
            assert!(delivered[1..].iter().all(|&e| e <= 0.2 * key * 1.001), "{delivered:?}");
        }
    }

    #[test]
    fn scattered_objects_rest_on_the_ground_without_overlap() {
        let mut scene = Scene::new();
        let cube = scene.add_mesh(Mesh::cuboid(Vec3::new(1.0, 2.0, 1.0))).unwrap();
        let mat = scene.add_material(Material::default());
        let objects: Vec<Vec<_>> = (0..12).map(|_| (0..2).map(|_| scene.add_instance(cube, mat, Affine3A::IDENTITY)).collect()).collect();
        let placed = scatter_on_ground(&mut scene, &objects, (Vec2::splat(-6.0), Vec2::splat(6.0)), 0.5, 200, &mut Rng::new(1));
        assert!(placed >= 8, "placed {placed}");
        let visible: Vec<_> = objects.iter().filter(|o| scene.instance(o[0]).visible).collect();
        assert_eq!(visible.len(), placed);
        for (k, a) in visible.iter().enumerate() {
            let (a0, a1) = (scene.instance(a[0]), scene.instance(a[1]));
            assert!(a1.visible && a0.transform == a1.transform, "parts move together");
            let ba = scene.mesh_bounds(a0.mesh).transform(&a0.transform);
            assert!((ba.min.y - 0.5).abs() < 1e-4, "rests on the ground");
            for b in &visible[k + 1..] {
                let b0 = scene.instance(b[0]);
                let bb = scene.mesh_bounds(b0.mesh).transform(&b0.transform);
                let d = Vec2::new(ba.center().x - bb.center().x, ba.center().z - bb.center().z).length();
                assert!(d >= 2.0f32.sqrt() - 1e-3, "overlap: {d}");
            }
        }
    }

    #[test]
    fn orbit_cameras_look_at_the_target_from_the_requested_shell() {
        let orbit = OrbitCamera { distance: 4.0..5.0, elevation: 0.2..0.6, ..OrbitCamera::new(Vec3::Y, 64, 48) };
        let mut rng = Rng::new(3);
        for _ in 0..50 {
            let cam = orbit.sample(&mut rng);
            let offset = cam.position() - Vec3::Y;
            assert!((4.0..=5.0).contains(&offset.length()));
            let elevation = (offset.y / offset.length()).asin();
            assert!((0.2 - 1e-4..=0.6 + 1e-4).contains(&elevation));
            let center = cam.project(Vec3::Y).unwrap();
            assert!((center - Vec2::new(32.0, 24.0)).length() < 1e-3);
        }
    }

    #[test]
    fn sensor_randomizer_stays_in_range() {
        let r = SensorRandomizer::default();
        let mut rng = Rng::new(4);
        let mut follows = 0;
        for _ in 0..200 {
            let sensor = r.sample(&mut rng);
            assert!(r.baseline.contains(&sensor.emitter_offset.x) && r.min_reflectance.contains(&sensor.min_reflectance));
            follows += (sensor.transparent == SensorResponse::Follow) as u32;
        }
        assert!((60..140).contains(&follows), "glass seen through about half the time: {follows}");
    }
}
