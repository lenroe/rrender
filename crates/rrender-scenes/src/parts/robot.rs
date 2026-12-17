use std::f32::consts::FRAC_PI_2;

use glam::{Affine3A, Vec2, Vec3};
use rrender::Result;
use rrender::scene::{MaterialId, Scene};
use rrender_model::{Material, Rng};

use super::containers::Supplies;
use super::place::at;
use super::shapes::At;

const COLORS: &[Vec3] = &[
    Vec3::new(0.8, 0.22, 0.01),
    Vec3::new(0.72, 0.5, 0.0),
    Vec3::new(0.75, 0.75, 0.72),
    Vec3::new(0.5, 0.52, 0.53),
    Vec3::new(0.03, 0.12, 0.4),
];

#[derive(Clone, Copy, Debug)]
pub struct RobotLook {
    pub shell: MaterialId,
    pub dark: MaterialId,
}

impl RobotLook {
    pub fn new(scene: &mut Scene, kit: &mut Supplies, rng: &mut Rng) -> Result<Self> {
        let shell = scene.add_material(Material::plastic(*rng.choose(COLORS) * rng.range(&(0.9..1.1)), rng.range(&(0.25..0.45))));
        kit.worn(scene, shell, rng)?;
        let dark = scene.add_material(Material::plastic(Vec3::splat(rng.range(&(0.03..0.12))), 0.4));
        kit.worn(scene, dark, rng)?;
        Ok(Self { shell, dark })
    }
}

pub fn vision_sensor(a: &mut At, look: &RobotLook, glass: MaterialId, width: f32) {
    a.rounded(look.dark, Vec3::new(0.0, -0.04, 0.0), Vec3::new(width, 0.08, 0.09), 0.01);
    a.block(look.shell, Vec3::new(-width * 0.5, -0.004, -0.045), Vec3::new(width * 0.5, 0.0, 0.045));
    for x in [-width * 0.36, width * 0.36] {
        a.lathe(
            look.dark,
            &[Vec2::new(0.0, 0.0), Vec2::new(0.022, 0.0), Vec2::new(0.022, 0.015), Vec2::new(0.0, 0.015)],
            18,
            Vec3::new(x, -0.095, 0.0),
        );
        a.mesh(glass, &super::shapes::disc(0.016, 18), at(Vec3::new(x, -0.0955, 0.0)) * Affine3A::from_rotation_x(FRAC_PI_2));
    }
}
