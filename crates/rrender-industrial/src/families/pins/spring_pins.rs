use std::f32::consts::TAU;

use glam::{Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::tools::{extrude_tapered, fillet};
use super::{Coating, MM, at_height};
use crate::finish::Grain;
use crate::mesh::smoothstep;
use crate::mesh::{arc, segments_for};
use crate::metric::{self, decimal};
use crate::{Part, hull};

fn spring_pin_finish(rng: &mut Rng) -> Coating {
    match rng.below(20) {
        0..=8 => Coating::Plain,
        9..=15 => Coating::BlackOxide,
        _ => Coating::Stainless,
    }
}

fn spring_pin_material(coating: Coating, rng: &mut Rng) -> (&'static str, Material) {
    let name = match coating {
        Coating::Plain => "spring steel",
        Coating::BlackOxide => "spring steel, black",
        other => other.name(),
    };
    (name, coating.material(rng, Grain::V))
}

const SLOTTED: [(f32, f32); 10] =
    [(3.0, 1.0), (4.0, 2.0), (5.0, 2.0), (6.0, 3.0), (8.0, 3.0), (10.0, 3.0), (12.0, 2.0), (13.0, 1.0), (16.0, 2.0), (20.0, 1.0)];

#[derive(Clone, Debug)]
pub struct SlottedSpringPin {
    pub d: f32,
    pub length: f32,
    pub heavy: bool,
    pub coating: Coating,
}

impl SlottedSpringPin {
    pub fn sample(rng: &mut Rng) -> Self {
        let heavy = rng.chance(0.7);
        let d: f32 = rng.weighted(&SLOTTED);
        let length = *rng.choose(&metric::lengths((2.0 * d).max(8.0), (8.0 * d).clamp(30.0, 120.0)));
        Self { d, length, heavy, coating: spring_pin_finish(rng) }
    }

    pub fn free_diameter(&self) -> f32 {
        (1.03 * self.d + 0.15) * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        slotted(self, rng)
    }
}

#[derive(Clone, Debug)]
pub struct CoiledSpringPin {
    pub d: f32,
    pub length: f32,
    pub duty: Duty,
    pub coating: Coating,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Duty {
    Standard,
    Heavy,
    Light,
}

impl Duty {
    fn spec(self) -> (&'static str, f32) {
        match self {
            Duty::Standard => ("standard duty", 0.08),
            Duty::Heavy => ("heavy duty", 0.1),
            Duty::Light => ("light duty", 0.065),
        }
    }
}

impl CoiledSpringPin {
    pub fn sample(rng: &mut Rng) -> Self {
        let duty = rng.weighted(&[(Duty::Standard, 3.0), (Duty::Heavy, 2.0), (Duty::Light, 1.0)]);
        let d: f32 = rng.weighted(&[(3.0, 1.0), (4.0, 2.0), (5.0, 2.0), (6.0, 3.0), (8.0, 3.0), (10.0, 2.0), (12.0, 2.0), (16.0, 1.0)]);
        let length = *rng.choose(&metric::lengths((2.0 * d).max(8.0), (8.0 * d).clamp(30.0, 120.0)));
        Self { d, length, duty, coating: spring_pin_finish(rng) }
    }

    pub fn free_diameter(&self) -> f32 {
        (1.02 * self.d + 0.1) * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        coiled(self, rng)
    }
}

fn chamfered_rows(l: f32, lead: f32, end: f32) -> Vec<(f32, f32)> {
    let k = |t: f32| 1.0 - (1.0 - end) * t;
    vec![(0.0, k(1.0)), (0.6 * lead, k(0.3)), (lead, k(0.0)), (l - lead, k(0.0)), (l - 0.6 * lead, k(0.3)), (l, k(1.0))]
}

pub fn slotted_spring_pin(rng: &mut Rng) -> Part {
    SlottedSpringPin::sample(rng).build(rng)
}

fn slotted(spec: &SlottedSpringPin, rng: &mut Rng) -> Part {
    let &SlottedSpringPin { d, length, heavy, coating } = spec;
    let (finish_name, material) = spring_pin_material(coating, rng);
    let standard = if heavy { "ISO 8752" } else { "ISO 13337" };
    let mut part = Part::new("slotted_spring_pin", format!("{standard} {}×{}, {finish_name}", decimal(d, 2), decimal(length, 2)));
    let steel = part.material(material);

    let l = length * MM;
    let r = 0.5 * spec.free_diameter();
    let wall = d * MM * if heavy { 0.2 } else { 0.1 } * rng.range(&(0.95..1.05));
    let inner = r - wall;
    let gap = d * MM * rng.range(&(0.08..0.15));
    let (outer_end, inner_end) = ((0.5 * gap / r).asin(), (0.5 * gap / inner).asin());
    let n = segments_for(r) * 3 / 2;
    let mut outline = arc(Vec2::ZERO, r, outer_end, TAU - outer_end, n);
    outline.extend(arc(Vec2::ZERO, inner, TAU - inner_end, inner_end, n));
    let edge = 0.2 * wall;
    let m = outline.len();
    let outline = fillet(&outline, &[(0, edge), (n as usize, edge), (n as usize + 1, 0.5 * edge), (m - 1, 0.5 * edge)]);
    let lead = d * MM * rng.range(&(0.15..0.3));
    let end = 1.0 - d * MM * rng.range(&(0.06..0.1)) / r;
    part.add_creased(steel, &extrude_tapered(&outline, &chamfered_rows(l, lead, end)), 15.0);
    part.hulls(hull::ring(inner, r, 0.0, l, 8));
    part.symmetry(at_height(Symmetry::cyclic(Vec3::X, 2), 0.5 * l));
    part
}

pub fn coiled_spring_pin(rng: &mut Rng) -> Part {
    CoiledSpringPin::sample(rng).build(rng)
}

fn coiled(spec: &CoiledSpringPin, rng: &mut Rng) -> Part {
    let &CoiledSpringPin { d, length, duty, coating } = spec;
    let (duty, wall) = duty.spec();
    let (finish_name, material) = spring_pin_material(coating, rng);
    let mut part = Part::new("coiled_spring_pin", format!("ISO 8750 {}×{} {duty}, {finish_name}", decimal(d, 2), decimal(length, 2)));
    let steel = part.material(material);

    let l = length * MM;
    let r = 0.5 * spec.free_diameter();
    let s = wall * d * MM * rng.range(&(0.95..1.05));
    let turns = 2.25;
    let span = turns * TAU;
    let middle = |a: f32| r - 0.5 * s - s * (span - a) / TAU;
    let half = 0.47 * s;
    let thinning = 0.7 * 2.0 * half;
    let per_turn = 72;
    let steps = (turns * per_turn as f32) as u32;
    let angles: Vec<f32> = (0..=steps).map(|k| span * k as f32 / steps as f32).collect();
    let start = rng.f32() * TAU;
    let at = |a: f32, radius: f32| Vec2::from_angle(start + a) * radius;
    let mut outline: Vec<Vec2> = angles.iter().map(|&a| at(a, middle(a) + half - thinning * smoothstep(span - 0.7, span, a))).collect();
    outline.extend(angles.iter().rev().map(|&a| at(a, middle(a) - half + thinning * (1.0 - smoothstep(0.0, 0.7, a)))));
    let lead = d * MM * rng.range(&(0.12..0.25));
    let end = 1.0 - (d * MM * rng.range(&(0.05..0.08))).min(0.8 * s) / r;
    part.add_creased(steel, &extrude_tapered(&outline, &chamfered_rows(l, lead, end)), 15.0);
    part.hulls(hull::ring(middle(0.0) - half, r, 0.0, l, 8));
    part.symmetry(Symmetry::none());
    part
}
