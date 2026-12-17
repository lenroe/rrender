use std::f32::consts::TAU;
use std::ops::Range;
use std::path::{Path, PathBuf};

use glam::{Affine3A, Quat, Vec2, Vec3};

use crate::assets::{FinishLibrary, HdriLibrary, TextureLibrary};
use crate::random::{MaterialRandomizer, OrbitCamera};
use rrender::scene::{Camera, InstanceId, MaterialId, Scene};
use rrender::{Checkpoint, Result};
use rrender_model::{Aabb, Rng};

#[derive(Clone, Debug)]
pub struct Support {
    pub center: Vec3,
    pub yaw: f32,
    pub half: Vec2,
    pub surface: Vec2,
    pub clearance: f32,
    pub obstacles: Vec<(Affine3A, Vec3)>,
    pub views: Views,
}

impl Support {
    pub fn flat(area: (Vec2, Vec2), ground: f32) -> Self {
        let (center, half) = ((area.0 + area.1) * 0.5, (area.1 - area.0) * 0.5);
        Self {
            center: Vec3::new(center.x, ground, center.y),
            yaw: 0.0,
            half,
            surface: half * 4.0 + Vec2::splat(1.0),
            clearance: f32::INFINITY,
            obstacles: Vec::new(),
            views: Views::default(),
        }
    }

    pub fn frame(&self) -> Affine3A {
        Affine3A::from_rotation_translation(Quat::from_rotation_y(self.yaw), self.center)
    }

    pub fn area(&self) -> f32 {
        4.0 * self.half.x * self.half.y
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Packing {
    Poured,
    Sorted,
    Shelf,
}

#[derive(Clone, Copy, Debug)]
pub struct Fill {
    pub pose: Affine3A,
    pub half: Vec2,
    pub height: f32,
    pub clearance: f32,
    pub support: Option<usize>,
    pub packing: Packing,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Household {
    Mug,
    Plate,
    Bowl,
    Jar,
    Bottle,
    Vase,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum RackDevice {
    Server,
    Serviced,
    Blank,
    Network,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Fit {
    pub kind: FitKind,
    pub spec: [u16; 4],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum FitKind {
    FixturePlate,
    LocatingPin,
    RestButton,
    TSlotPallet,
    ZeroPointPallet,
    BlisterTray,
    FoamInsert,
    PartsBin,
    LevellingFoot,
    Castor,
    Profile,
    CornerBracket,
    ControlCabinet,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Role {
    Robot,
    Cobot,
    Vise,
    StackLight,
    Gearmotor,
    Cylinder,
    PhotoSensor,
    ServiceUnit,
    ControlBox,
    OperatorStation,
    Tray { size: [u16; 3] },
    Fitted(Fit),
    Scanned { obj_id: u32, size: [u16; 3] },
    Household(Household),
    Large,
    Cabinet { spec: [u16; 4] },
    Racked { units: u8, device: RackDevice },
}

impl Role {
    pub fn load_bearing(self) -> bool {
        matches!(self, Role::Tray { .. } | Role::Fitted(_) | Role::Cabinet { .. })
    }

    pub fn at_origin(self) -> bool {
        matches!(self, Role::Cabinet { .. } | Role::Racked { .. })
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Mount {
    pub pose: Affine3A,
    pub role: Role,
    pub half: Vec2,
    pub height: f32,
    pub yaw: Option<f32>,
    pub support: Option<usize>,
    pub joint_ranges: &'static [(&'static str, f32, f32)],
    pub fallback: Option<Role>,
}

impl Mount {
    pub fn new(pose: Affine3A, role: Role, half: Vec2, height: f32, yaw: Option<f32>) -> Self {
        Self { pose, role, half, height, yaw, support: None, joint_ranges: &[], fallback: None }
    }

    pub fn envelope(&self) -> Aabb {
        Aabb { min: Vec3::new(-self.half.x, 0.0, -self.half.y), max: Vec3::new(self.half.x, self.height, self.half.y) }
            .transform(&self.pose)
    }
}

#[derive(Clone, Debug)]
pub struct Views {
    pub azimuth: Range<f32>,
    pub elevation: Range<f32>,
    pub distance: Range<f32>,
    pub target_jitter: f32,
}

impl Default for Views {
    fn default() -> Self {
        Self { azimuth: 0.0..TAU, elevation: 0.3..1.2, distance: 0.6..1.6, target_jitter: 0.2 }
    }
}

#[derive(Clone, Debug)]
pub struct Sight {
    pub center: Vec3,
    pub yaw: f32,
    pub views: Views,
    pub share: f32,
}

#[derive(Clone, Debug)]
pub struct CameraSpace {
    pub bounds: Aabb,
    pub blockers: Vec<Aabb>,
}

impl Default for CameraSpace {
    fn default() -> Self {
        Self { bounds: Aabb { min: Vec3::splat(f32::MIN), max: Vec3::splat(f32::MAX) }, blockers: Vec::new() }
    }
}

impl CameraSpace {
    pub fn allows(&self, eye: Vec3, target: Vec3) -> bool {
        let inside = eye.cmpge(self.bounds.min).all() && eye.cmple(self.bounds.max).all();
        inside && self.blockers.iter().all(|b| !segment_hits_box(eye, target, b))
    }
}

pub(crate) fn segment_hits_box(a: Vec3, b: Vec3, aabb: &Aabb) -> bool {
    let d = b - a;
    let (mut t0, mut t1) = (0.0f32, 1.0f32);
    for k in 0..3 {
        if d[k].abs() < 1e-9 {
            if a[k] < aabb.min[k] || a[k] > aabb.max[k] {
                return false;
            }
            continue;
        }
        let (mut near, mut far) = ((aabb.min[k] - a[k]) / d[k], (aabb.max[k] - a[k]) / d[k]);
        if near > far {
            std::mem::swap(&mut near, &mut far);
        }
        (t0, t1) = (t0.max(near), t1.min(far));
        if t0 > t1 {
            return false;
        }
    }
    true
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PortKind {
    Cabinet,
    Duct,
    Tray,
}

#[derive(Clone, Copy, Debug)]
pub struct CablePort {
    pub kind: PortKind,
    pub from: Vec3,
    pub to: Vec3,
    pub into: Vec3,
}

impl CablePort {
    pub fn new(kind: PortKind, from: Vec3, to: Vec3, into: Vec3) -> Self {
        Self { kind, from, to, into: into.normalize_or(Vec3::Y) }
    }

    pub fn nearest(&self, p: Vec3) -> Vec3 {
        let d = self.to - self.from;
        let t = if d.length_squared() > 1e-12 { ((p - self.from).dot(d) / d.length_squared()).clamp(0.0, 1.0) } else { 0.0 };
        self.from + d * t
    }
}

#[derive(Clone, Debug, Default)]
pub struct Cabling {
    pub floor: f32,
    pub ports: Vec<CablePort>,
    pub obstacles: Vec<Aabb>,
}

#[derive(Clone, Copy, Debug)]
pub struct Lighting {
    pub exposure: Option<f32>,
}

pub trait Stage: Send {
    fn name(&self) -> &str;
    fn supports(&self) -> &[Support];
    fn camera_space(&self) -> &CameraSpace;
    fn randomize(&mut self, scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng) -> Result<Lighting>;
    fn bright_spots(&self) -> &[Vec3] {
        &[]
    }
    fn fills(&self) -> &[Fill] {
        &[]
    }
    fn mounts(&self) -> &[Mount] {
        &[]
    }
    fn sights(&self) -> &[Sight] {
        &[]
    }
    fn focus(&self) -> Option<Vec3> {
        None
    }
    fn cabling(&self) -> Option<&Cabling> {
        None
    }
}

pub type StageBuilder = fn(scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng) -> Result<Box<dyn Stage>>;

pub struct StageAssets {
    pub dir: PathBuf,
    pub hdris: Option<HdriLibrary>,
    pub textures: Option<TextureLibrary>,
    pub finishes: Option<FinishLibrary>,
    pub mounts: Vec<Role>,
}

impl StageAssets {
    pub fn open(dir: impl AsRef<Path>) -> Self {
        let dir = dir.as_ref();
        Self {
            dir: dir.to_path_buf(),
            hdris: HdriLibrary::open(dir.join("polyhaven/hdris")).ok(),
            textures: TextureLibrary::open(dir.join("polyhaven/textures")).ok(),
            finishes: FinishLibrary::open(dir.join("ambientcg")).ok(),
            mounts: Vec::new(),
        }
    }

    pub fn can_mount(&self, role: Role) -> bool {
        self.mounts.contains(&role)
    }

    pub fn scanned(&self, obj_id: u32) -> Option<Vec3> {
        self.mounts.iter().find_map(|r| match *r {
            Role::Scanned { obj_id: id, size } if id == obj_id => Some(Vec3::new(size[0] as f32, size[1] as f32, size[2] as f32) * 0.001),
            _ => None,
        })
    }

    pub fn cabinets(&self) -> Vec<[u16; 4]> {
        self.mounts
            .iter()
            .filter_map(|r| match r {
                Role::Cabinet { spec } => Some(*spec),
                _ => None,
            })
            .collect()
    }

    pub fn racked(&self, device: RackDevice) -> Vec<u8> {
        let mut units: Vec<u8> = self
            .mounts
            .iter()
            .filter_map(|r| match *r {
                Role::Racked { units, device: d } if d == device => Some(units),
                _ => None,
            })
            .collect();
        units.sort_unstable();
        units.dedup();
        units
    }

    pub fn fits(&self, kind: FitKind) -> Vec<[u16; 4]> {
        self.mounts
            .iter()
            .filter_map(|r| match r {
                Role::Fitted(f) if f.kind == kind => Some(f.spec),
                _ => None,
            })
            .collect()
    }

    pub fn forget(&mut self, checkpoint: Checkpoint) {
        if let Some(t) = &mut self.textures {
            t.forget(checkpoint);
        }
        if let Some(f) = &mut self.finishes {
            f.forget(checkpoint);
        }
    }

    pub fn named_material(&mut self, scene: &mut Scene, names: &[&str], rng: &mut Rng) -> Result<Option<MaterialId>> {
        let Some(lib) = &mut self.textures else { return Ok(None) };
        let Some((m, width)) = lib.sample_named(scene, names, rng)? else { return Ok(None) };
        let mut material = scene.material(m).clone();
        material.uv_scale = Vec2::splat(1.0 / width);
        Ok(Some(scene.add_material(material)))
    }

    pub fn surface_material(&mut self, scene: &mut Scene, size: Vec2, rng: &mut Rng) -> Result<MaterialId> {
        Ok(match &mut self.textures {
            Some(lib) => {
                let (m, width) = lib.sample(scene, rng)?;
                scene.material_mut(m).uv_scale = size / width;
                m
            }
            None => scene.add_material(MaterialRandomizer { glass_probability: 0.0, ..Default::default() }.sample(rng)),
        })
    }
}

pub const DATASET_BOUNCES: u32 = 8;

pub fn dataset_settings() -> rrender::RenderSettings {
    rrender::RenderSettings::final_quality().bounces(DATASET_BOUNCES)
}

pub fn denoised_settings(spp: u32) -> rrender::RenderSettings {
    rrender::RenderSettings { denoise: cfg!(feature = "oidn"), ..dataset_settings().spp(spp).outputs(rrender::Outputs::COLOR) }
}

#[derive(Clone, Copy, Debug)]
pub struct Metering {
    pub exposure: f32,
    pub sample_variance: f32,
}

pub fn meter(renderer: &mut rrender::Renderer, scene: &Scene, camera: &Camera, exposure: Option<f32>) -> Result<Metering> {
    let k = 96.0 / camera.width as f32;
    let small = Camera {
        fx: camera.fx * k,
        fy: camera.fy * k,
        cx: camera.cx * k,
        cy: camera.cy * k,
        width: 96,
        height: ((camera.height as f32 * k).round() as u32).max(1),
        ..*camera
    };
    let mut half = |seed| {
        let settings = rrender::RenderSettings { denoise: false, seed, ..dataset_settings().spp(32) }.outputs(rrender::Outputs::COLOR);
        renderer.render(scene, &small, &settings).map(|f| f.color)
    };
    let (a, b) = (half(0x5eed_0001)?, half(0x5eed_0002)?);
    let exposure = match exposure {
        Some(e) => e,
        None => {
            let lit: Vec<f64> = a
                .iter()
                .zip(&b)
                .map(|(a, b)| rrender_model::color::luminance(Vec3::new(a[0] + b[0], a[1] + b[1], a[2] + b[2]) * 0.5) as f64)
                .filter(|&l| l > 0.0)
                .collect();
            if lit.is_empty() {
                1.0
            } else {
                let log_mean = lit.iter().map(|l| (l + 1e-9).ln()).sum::<f64>() / lit.len() as f64;
                (0.18 / log_mean.exp()) as f32
            }
        }
    };
    let shown = |c: &[f32; 4]| rrender::camera_encode([c[0] * exposure, c[1] * exposure, c[2] * exposure]);
    let squares: f64 = a.iter().zip(&b).flat_map(|(a, b)| (0..3).map(move |i| (shown(a)[i] - shown(b)[i]) as f64)).map(|d| d * d).sum();
    let sample_variance = (16.0 * squares / (3 * a.len()).max(1) as f64) as f32;
    Ok(Metering { exposure, sample_variance })
}

pub fn metered_exposure(renderer: &mut rrender::Renderer, scene: &Scene, camera: &Camera) -> Result<f32> {
    meter(renderer, scene, camera, None).map(|m| m.exposure)
}

pub(crate) fn parts_radius(scene: &Scene, parts: &[InstanceId]) -> f32 {
    parts
        .iter()
        .map(|&p| {
            let b = scene.instance_bounds(p);
            b.min.abs().max(b.max.abs()).length()
        })
        .fold(0.0, f32::max)
}

pub fn sample_view(support: &Support, space: &CameraSpace, intrinsics: &Camera, rng: &mut Rng) -> Option<Camera> {
    orbit_view(support.center, support.yaw, &support.views, space, intrinsics, rng)
}

pub fn sample_sight(sight: &Sight, space: &CameraSpace, intrinsics: &Camera, rng: &mut Rng) -> Option<Camera> {
    orbit_view(sight.center, sight.yaw, &sight.views, space, intrinsics, rng)
}

fn orbit_view(center: Vec3, yaw: f32, v: &Views, space: &CameraSpace, intrinsics: &Camera, rng: &mut Rng) -> Option<Camera> {
    let half_width = v.distance.start * 0.5 * intrinsics.width as f32 / intrinsics.fx;
    let orbit = OrbitCamera {
        target_jitter: v.target_jitter.min(half_width / 3.0),
        distance: v.distance.clone(),
        elevation: v.elevation.clone(),
        azimuth: v.azimuth.start + yaw..v.azimuth.end + yaw,
        ..OrbitCamera::new(center, intrinsics.width, intrinsics.height)
    };
    (0..100).find_map(|_| {
        let pose = orbit.sample(rng);
        let eye = pose.position();
        let target = eye + pose.transform.transform_vector3(Vec3::NEG_Z) * eye.distance(center);
        space.allows(eye, target).then_some(Camera { transform: pose.transform, ..*intrinsics })
    })
}

pub fn sample_view_toward(support: &Support, space: &CameraSpace, intrinsics: &Camera, bright: Vec3, rng: &mut Rng) -> Option<Camera> {
    let v = &support.views;
    let away = support.center - bright;
    let (lo, hi) = (v.azimuth.start + support.yaw, v.azimuth.end + support.yaw);
    let az = lo + (away.x.atan2(away.z) - lo).rem_euclid(TAU);
    let (a0, a1) = ((az - 0.35).max(lo), (az + 0.35).min(hi));
    if a0 >= a1 {
        return None;
    }
    let orbit = OrbitCamera {
        target_jitter: v.target_jitter,
        distance: v.distance.clone(),
        elevation: v.elevation.start..(v.elevation.start + 0.2).min(v.elevation.end),
        azimuth: a0..a1,
        ..OrbitCamera::new(support.center, intrinsics.width, intrinsics.height)
    };
    let half = (0.5 * intrinsics.height as f32 / intrinsics.fy).atan();
    let (w, h) = (intrinsics.width as f32, intrinsics.height as f32);
    (0..40).find_map(|_| {
        let eye = orbit.sample(rng).position();
        let (to_support, to_bright) = ((support.center - eye).normalize(), (bright - eye).normalize());
        if !space.allows(eye, support.center) || to_support.angle_between(to_bright) > 1.6 * half {
            return None;
        }
        let mut camera = *intrinsics;
        camera.set_look_at(eye, eye + to_support.lerp(to_bright, 0.45), Vec3::Y);
        let inside = |p: Vec3, margin: f32| {
            camera.project(p).is_some_and(|q| q.x > margin * w && q.x < (1.0 - margin) * w && q.y > margin * h && q.y < (1.0 - margin) * h)
        };
        (inside(support.center, 0.15) && inside(bright, 0.03)).then_some(camera)
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn camera_space_rejects_views_through_blockers() {
        let wall = Aabb { min: Vec3::new(-1.0, 0.0, 0.9), max: Vec3::new(1.0, 2.0, 1.0) };
        let space = CameraSpace { bounds: Aabb { min: Vec3::splat(-3.0), max: Vec3::splat(3.0) }, blockers: vec![wall] };
        assert!(space.allows(Vec3::new(0.0, 1.0, 0.5), Vec3::ZERO), "in front of the wall");
        assert!(!space.allows(Vec3::new(0.0, 1.0, 2.0), Vec3::ZERO), "behind the wall");
        assert!(!space.allows(Vec3::new(0.0, 1.0, 5.0), Vec3::ZERO), "outside the bounds");
        assert!(space.allows(Vec3::new(0.0, 2.5, 2.0), Vec3::new(0.0, 2.2, 0.0)), "over the wall");
    }

    #[test]
    fn views_follow_the_support_and_the_camera_space() {
        let support = Support {
            yaw: std::f32::consts::FRAC_PI_2,
            views: Views { azimuth: -0.5..0.5, elevation: 0.2..0.6, distance: 0.8..1.2, target_jitter: 0.0 },
            ..Support::flat((Vec2::splat(-0.2), Vec2::splat(0.2)), 0.9)
        };
        let wall = Aabb { min: Vec3::new(-0.6, 0.0, -2.0), max: Vec3::new(-0.5, 3.0, 2.0) };
        let space = CameraSpace { blockers: vec![wall], ..CameraSpace::default() };
        let intrinsics = Camera::look_at(Vec3::Z, Vec3::ZERO, Vec3::Y, 0.8, 64, 48);
        let mut rng = Rng::new(4);
        for _ in 0..50 {
            let c = sample_view(&support, &space, &intrinsics, &mut rng).expect("a view");
            let eye = c.position();
            assert!(eye.x > 0.3, "from the front (+X): {eye}");
            assert!(eye.y > 0.9, "from above the surface: {eye}");
            assert_eq!((c.width, c.height), (64, 48));
        }
    }
}
