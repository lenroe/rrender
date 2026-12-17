use std::f32::consts::PI;

use crate::stage::FitKind;
use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;

use super::containers::Supplies;
use super::place::at;
use crate::stages::fits;

fn hanging(face: Affine3A) -> Affine3A {
    face * Affine3A::from_rotation_x(PI)
}

#[derive(Clone, Copy, Debug)]
pub struct Foot {
    spec: [u16; 4],
    top: f32,
    collar: f32,
    radius: f32,
    length: f32,
}

impl Foot {
    pub fn pick(supplies: &Supplies, section: f32) -> Option<Self> {
        let mut feet = supplies.fits(FitKind::LevellingFoot);
        feet.sort_by_key(|s| s[0]);
        let spec = if section <= 0.045 { feet.first() } else { feet.last() }.copied()?;
        let foot = fits::levelling_foot(spec, &mut Rng::new(0));
        let (_, collar) = foot.collar();
        Some(Self { spec, top: foot.top(), collar, radius: 0.0005 * foot.base_diameter, length: foot.length * 0.001 })
    }

    pub fn leg_end(&self) -> f32 {
        self.collar + (0.3 * self.length).min(0.012)
    }

    pub fn place(&self, supplies: &Supplies, floor: Affine3A) {
        let half = Vec2::splat(self.radius + 0.003);
        supplies.place(FitKind::LevellingFoot, self.spec, hanging(floor * at(Vec3::Y * self.top)), half, self.top + 0.002, None);
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Castors {
    spec: [u16; 4],
    pub height: f32,
    reach: f32,
}

impl Castors {
    pub fn pick(supplies: &Supplies, rng: &mut Rng) -> Option<Self> {
        let all: Vec<[u16; 4]> = supplies.fits(FitKind::Castor).into_iter().filter(|s| s[1] == 1).collect();
        let spec = *all.get(rng.below(all.len().max(1)))?;
        Some(Self { spec, height: fits::castor_height(spec), reach: 0.0015 * f32::from(spec[0]) + 0.012 })
    }

    pub fn place(&self, supplies: &Supplies, floor: Affine3A) {
        let face = hanging(floor * at(Vec3::Y * self.height));
        supplies.place(FitKind::Castor, self.spec, face, Vec2::splat(self.reach), self.height + 0.003, None);
    }
}
