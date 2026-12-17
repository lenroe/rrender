use std::f32::consts::{PI, TAU};
use std::ops::Range;

use glam::{Affine3A, Quat, Vec2, Vec3};
use rrender::Result;
use rrender::scene::{InstanceId, Light, MaterialId, Scene};
use rrender_model::{Aabb, Material, Mesh, Rng};

use crate::random::{LightRandomizer, MaterialRandomizer, WearRandomizer};
use crate::stage::{CameraSpace, Lighting, Stage, StageAssets, Support};

pub struct Table {
    pub platforms: [InstanceId; 2],
    pub lights: LightRandomizer,
    lamps: Vec<Lamp>,
    pub wear: WearRandomizer,
    pub environment_irradiance: Range<f32>,
    pub half: Range<f32>,
    supports: Vec<Support>,
    space: CameraSpace,
}

struct Lamp {
    shade: InstanceId,
    cord: InstanceId,
    material: MaterialId,
}

impl Table {
    pub fn build(scene: &mut Scene, assets: &mut StageAssets, _: &mut Rng) -> Result<Box<dyn Stage>> {
        let material = scene.add_material(Material::plastic(Vec3::splat(0.6), 0.6));
        let slab = scene.add_mesh(Mesh::cuboid(Vec3::ONE))?;
        let disc = scene.add_mesh(Mesh::cylinder(0.5, 1.0, 128))?;
        let platforms = [scene.add_instance(slab, material, Affine3A::IDENTITY), scene.add_instance(disc, material, Affine3A::IDENTITY)];
        scene.set_environment(rrender::demo::default_sky());
        let lights = LightRandomizer { distance: 0.6..2.0, ..LightRandomizer::new(Vec3::ZERO) };
        let (shade, cord) = (scene.add_mesh(lamp_shade(32))?, scene.add_mesh(Mesh::cylinder(0.004, 1.0, 8))?);
        let black = scene.add_material(Material::plastic(Vec3::splat(0.03), 0.5));
        let lamps = (0..lights.count.end.max(3))
            .map(|_| {
                let material = scene.add_material(Material::default());
                let (shade, cord) =
                    (scene.add_instance(shade, material, Affine3A::IDENTITY), scene.add_instance(cord, black, Affine3A::IDENTITY));
                Lamp { shade, cord, material }
            })
            .collect();
        Ok(Box::new(Self {
            platforms,
            lights,
            lamps,
            wear: WearRandomizer { clearcoat_probability: 0.15, library: assets.finishes.clone(), ..Default::default() },
            environment_irradiance: 0.1..6.0,
            half: 0.25..0.65,
            supports: vec![Support::flat((Vec2::splat(-0.5), Vec2::splat(0.5)), 0.0)],
            space: CameraSpace::default(),
        }))
    }

    fn randomize_top(&mut self, scene: &mut Scene, assets: &mut StageAssets, a: f32, rng: &mut Rng) -> Result<(f32, Vec2)> {
        let thickness = rng.range(&(0.02..0.06));
        let kind = rng.f32();
        let (shape, size) = if kind < 0.5 {
            (0, Vec3::new(2.0 * a * rng.range(&(1.35..2.6)), thickness, 2.0 * a * rng.range(&(1.35..1.8))))
        } else if kind < 0.8 {
            let d = 2.0 * a * rng.range(&(1.9..2.5));
            (1, Vec3::new(d, thickness, d))
        } else {
            let s = rng.range(&(6.0..12.0));
            (0, Vec3::new(s, thickness, s))
        };
        let yaw = rng.f32() * TAU;
        let (top, other) = (self.platforms[shape], self.platforms[1 - shape]);
        let pose = Affine3A::from_scale_rotation_translation(size, Quat::from_rotation_y(yaw), Vec3::new(0.0, -0.5 * thickness, 0.0));
        scene.instance_mut(top).transform = pose;
        scene.instance_mut(top).visible = true;
        scene.instance_mut(other).visible = false;
        let material = match assets.textures {
            Some(_) => assets.surface_material(scene, Vec2::new(size.x, size.z), rng)?,
            None => {
                let m = scene.instance(top).material;
                *scene.material_mut(m) = MaterialRandomizer { glass_probability: 0.0, ..Default::default() }.sample(rng);
                m
            }
        };
        scene.instance_mut(top).material = material;
        self.wear.apply(scene, material, rng)?;
        Ok((yaw, Vec2::new(size.x, size.z) * 0.5))
    }

    fn place_lamps(&mut self, scene: &mut Scene, rng: &mut Rng) {
        let center = self.lights.center;
        let lights: Vec<(Vec3, Vec3, f32)> = scene
            .lights()
            .iter()
            .filter_map(|l| match *l {
                Light::Point { position, radius, .. } => Some((position, (center - position).normalize_or(Vec3::NEG_Y), radius)),
                Light::Spot { position, direction, radius, .. } => Some((position, direction, radius)),
                Light::Directional { .. } => None,
            })
            .collect();
        self.space.blockers.clear();
        for (k, lamp) in self.lamps.iter().enumerate() {
            let Some(&(p, aim, r)) = lights.get(k) else {
                scene.instance_mut(lamp.shade).visible = false;
                scene.instance_mut(lamp.cord).visible = false;
                continue;
            };
            let globe = r > 0.06;
            let size = (1.6 * r).max(0.06);
            let shade = Affine3A::from_scale_rotation_translation(Vec3::splat(size), Quat::from_rotation_arc(Vec3::NEG_Y, aim), p);
            let (top, extent) = if globe {
                (p + Vec3::Y * r, Aabb { min: p - r, max: p + r })
            } else {
                (
                    shade.transform_point3(Vec3::Y * 0.9),
                    Aabb { min: Vec3::new(-1.0, 0.0, -1.0), max: Vec3::new(1.0, 0.9, 1.0) }.transform(&shade),
                )
            };
            const CORD: f32 = 4.0;
            scene.instance_mut(lamp.shade).transform = shade;
            scene.instance_mut(lamp.shade).visible = !globe;
            scene.instance_mut(lamp.cord).transform =
                Affine3A::from_scale_rotation_translation(Vec3::new(1.0, CORD, 1.0), Quat::IDENTITY, top + Vec3::Y * CORD * 0.5);
            scene.instance_mut(lamp.cord).visible = true;
            *scene.material_mut(lamp.material) = match rng.below(4) {
                0 => Material::plastic(Vec3::splat(rng.range(&(0.02..0.08))), rng.range(&(0.3..0.7))),
                1 => Material::plastic(Vec3::splat(rng.range(&(0.7..0.9))), rng.range(&(0.3..0.6))),
                2 => Material::metal(Vec3::splat(rng.range(&(0.6..0.9))), rng.range(&(0.15..0.4))),
                _ => Material::plastic(crate::random::hsv_to_linear(rng.f32(), rng.range(&(0.4..0.8)), rng.range(&(0.3..0.7))), 0.4),
            };
            self.space.blockers.push(extent);
        }
    }
}

fn lamp_shade(segments: u32) -> Mesh {
    let (n, t) = (segments.max(3), 0.04);
    let profile = [
        Vec2::new(1.0, 0.0),
        Vec2::new(0.35, 0.9),
        Vec2::new(0.0, 0.9),
        Vec2::new(0.0, 0.9 - t),
        Vec2::new(0.35 - t, 0.9 - t),
        Vec2::new(1.0 - t, 0.0),
        Vec2::new(1.0, 0.0),
    ];
    let (mut positions, mut indices) = (Vec::new(), Vec::new());
    for band in profile.windows(2) {
        let base = positions.len() as u32;
        for i in 0..=n {
            let a = TAU * i as f32 / n as f32;
            for q in band {
                positions.push(Vec3::new(q.x * a.cos(), q.y, q.x * a.sin()));
            }
        }
        for i in 0..n {
            let (a, b, c, d) = (base + 2 * i, base + 2 * i + 1, base + 2 * i + 2, base + 2 * i + 3);
            indices.extend([a, b, c, c, b, d]);
        }
    }
    Mesh::new(positions, indices)
}

impl Stage for Table {
    fn name(&self) -> &str {
        "table"
    }

    fn supports(&self) -> &[Support] {
        &self.supports
    }

    fn camera_space(&self) -> &CameraSpace {
        &self.space
    }

    fn randomize(&mut self, scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng) -> Result<Lighting> {
        let a = rng.range(&self.half);
        let (yaw, top) = self.randomize_top(scene, assets, a, rng)?;
        let environment = match &mut assets.hdris {
            Some(lib) => lib.apply(scene, &self.environment_irradiance, rng)?,
            None => scene.environment().upward_irradiance(),
        };
        let lights = self.lights.apply(scene, environment, rng);
        self.place_lamps(scene, rng);
        self.supports = vec![Support { yaw, surface: top, ..Support::flat((Vec2::splat(-a), Vec2::splat(a)), 0.0) }];
        Ok(Lighting { exposure: Some(PI / (environment + lights).max(1e-4)) })
    }
}
