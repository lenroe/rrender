use glam::{Affine3A, Vec2, Vec3};
use rrender_model::{Material, Rng};

use super::hardware::{knob_ball, knob_hull, knob_loop, knob_mushroom, screw_head};
use crate::finish::{self, GlassTint};
use crate::metric::MM;
use crate::{Part, hull, mesh};

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LidStyle {
    PressedSteel,
    Glass,
    Cast,
    Clay,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum KnobStyle {
    Mushroom,
    Ball,
    Loop,
}

#[derive(Clone, Copy)]
pub struct LidSlots {
    pub shell: usize,
    pub metal: usize,
    pub knob: usize,
}

#[derive(Clone, Debug)]
pub struct Lid {
    pub style: LidStyle,
    pub dome: f32,
    pub thick: f32,
    pub seat: f32,
    pub overhang: f32,
    pub knob: KnobStyle,
    pub knob_radius: f32,
    pub knob_height: f32,
    pub vent: bool,
}

impl Lid {
    pub fn sample(rng: &mut Rng, style: LidStyle, knob: KnobStyle, diameter: f32) -> Self {
        let (dome, thick, seat) = match style {
            LidStyle::PressedSteel => (rng.range(&(0.08..0.16)), rng.range(&(0.7..1.2)), rng.range(&(5.0..11.0))),
            LidStyle::Glass => (rng.range(&(0.1..0.17)), rng.range(&(3.5..5.0)), rng.range(&(2.0..4.0))),
            LidStyle::Cast => (rng.range(&(0.04..0.1)), rng.range(&(4.0..6.5)), rng.range(&(5.0..9.0))),
            LidStyle::Clay => (rng.range(&(0.08..0.17)), rng.range(&(6.0..9.0)), rng.range(&(6.0..12.0))),
        };
        Self {
            style,
            dome: dome * diameter,
            thick: thick * MM,
            seat: seat * MM,
            overhang: rng.range(&(0.8..3.5)) * MM,
            knob,
            knob_radius: rng.range(&(0.08..0.12)) * diameter.min(0.26) + rng.range(&(0.0..4.0)) * MM,
            knob_height: rng.range(&(18.0..30.0)) * MM,
            vent: rng.chance(0.5),
        }
    }

    fn section(&self, r: f32, y: f32) -> Vec<Vec2> {
        let t = self.thick;
        let edge = r + self.overhang;
        let top = |x: f32| y + t + self.dome * (1.0 - (x / edge).powi(2)).max(0.0).powf(0.8);
        let mut s = vec![Vec2::new(r - 0.8 * MM - self.seat * 0.15, y - self.seat), Vec2::new(r - 0.8 * MM, y - 0.2 * self.seat)];
        s.push(Vec2::new(edge, y + 0.2 * t));
        let n = 18;
        let foot = (edge - 1.5 * MM).max(0.0);
        s.extend((0..=n).map(|k| {
            let x = foot * (1.0 - k as f32 / n as f32);
            Vec2::new(x, top(x))
        }));
        s.extend((1..=n).map(|k| {
            let x = (r - 1.0 * MM) * k as f32 / n as f32;
            Vec2::new(x, top(x) - t)
        }));
        s
    }

    pub fn top_y(&self, y: f32) -> f32 {
        y + self.thick + self.dome
    }

    pub fn add(&self, part: &mut Part, rng: &mut Rng, r: f32, y: f32, slots: LidSlots) -> f32 {
        let LidSlots { shell, metal, knob } = slots;
        let section = self.section(r, y);
        part.add(shell, &mesh::revolve_closed(&section, 96));
        let top = self.top_y(y);
        if self.style == LidStyle::Glass {
            let band = mesh::torus(r + self.overhang + 0.5 * MM, 2.4 * MM, 96, 12);
            part.add(metal, &band.transformed(Affine3A::from_translation(Vec3::new(0.0, y + 1.8 * MM, 0.0))));
        }
        if self.vent {
            self.add_vent(part, rng, r, y, metal);
        }
        self.add_knob(part, rng, top, metal, knob);
        part.hull(hull::frustum(r + self.overhang, y - self.seat, 0.3 * r, top));
        top + self.knob_height
    }

    fn add_vent(&self, part: &mut Part, rng: &mut Rng, r: f32, y: f32, metal: usize) {
        let ring = rng.range(&(0.55..0.72)) * r;
        let edge = r + self.overhang;
        let surface = y + self.thick + self.dome * (1.0 - (ring / edge).powi(2)).max(0.0).powf(0.8);
        let radius = rng.range(&(2.0..3.5)) * MM;
        let dark = part.material(Material::plastic(Vec3::splat(0.01), 0.8));
        let at = Vec3::new(ring, surface + 0.3 * MM, 0.0);
        part.add(metal, &mesh::torus(radius + 0.9 * MM, 0.7 * MM, 18, 8).transformed(Affine3A::from_translation(at)));
        part.add(
            dark,
            &mesh::cylinder(radius, surface - 0.5 * MM, surface + 0.4 * MM, 0.0, 16)
                .transformed(Affine3A::from_translation(Vec3::new(ring, 0.0, 0.0))),
        );
    }

    fn add_knob(&self, part: &mut Part, rng: &mut Rng, top: f32, metal: usize, knob: usize) {
        match self.knob {
            KnobStyle::Mushroom => {
                part.add(knob, &knob_mushroom(self.knob_radius, self.knob_height, top - 2.0 * MM));
                part.hull(knob_hull(self.knob_radius, top - 2.0 * MM, top + self.knob_height));
            }
            KnobStyle::Ball => {
                part.add(knob, &knob_ball(self.knob_radius, self.knob_height, top - 2.0 * MM));
                part.add(metal, &screw_head(0.32 * self.knob_radius, Vec3::new(0.0, top + self.knob_height - 2.0 * MM, 0.0), Vec3::Y));
                part.hull(knob_hull(self.knob_radius, top - 2.0 * MM, top + self.knob_height));
            }
            KnobStyle::Loop => {
                let span = rng.range(&(2.6..4.0)) * self.knob_radius;
                let (shape, hulls) =
                    knob_loop(span, self.knob_height, rng.range(&(10.0..16.0)) * MM, rng.range(&(2.5..4.0)) * MM, top - 1.5 * MM);
                part.add(knob, &shape);
                for x in [-0.45 * span, 0.45 * span] {
                    part.add(metal, &screw_head(3.2 * MM, Vec3::new(x, top + 1.0 * MM, 0.0), Vec3::Y));
                }
                for h in hulls {
                    part.hull(h);
                }
            }
        }
    }
}

pub fn lid_glass(rng: &mut Rng) -> Material {
    finish::glass(rng, GlassTint::Clear, false)
}
