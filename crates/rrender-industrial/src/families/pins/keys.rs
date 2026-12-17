use std::f32::consts::{FRAC_PI_2, PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::tools::{fillet, thin};
use super::{Coating, MM};
use crate::finish::Grain;
use crate::mesh::{Corner, LAY_FLAT, arc, prism, rounded};
use crate::metric::decimal;
use crate::{Part, hull};

fn key_steel(rng: &mut Rng) -> Coating {
    if rng.chance(0.85) { Coating::Plain } else { Coating::Stainless }
}

fn key_material(coating: Coating, rng: &mut Rng) -> (&'static str, Material) {
    let name = if coating == Coating::Plain { "bright steel" } else { coating.name() };
    (name, coating.material(rng, Grain::U))
}

type KeyRow = (f32, f32, (f32, f32), f32, f32);
const PARALLEL: [(KeyRow, f32); 12] = [
    ((4.0, 4.0, (10.0, 12.0), 2.5, 1.8), 1.0),
    ((5.0, 5.0, (12.0, 17.0), 3.0, 2.3), 2.0),
    ((6.0, 6.0, (17.0, 22.0), 3.5, 2.8), 3.0),
    ((8.0, 7.0, (22.0, 30.0), 4.0, 3.3), 3.0),
    ((10.0, 8.0, (30.0, 38.0), 5.0, 3.3), 3.0),
    ((12.0, 8.0, (38.0, 44.0), 5.0, 3.3), 3.0),
    ((14.0, 9.0, (44.0, 50.0), 5.5, 3.8), 2.0),
    ((16.0, 10.0, (50.0, 58.0), 6.0, 4.3), 2.0),
    ((18.0, 11.0, (58.0, 65.0), 7.0, 4.4), 1.0),
    ((20.0, 12.0, (65.0, 75.0), 7.5, 4.9), 1.0),
    ((22.0, 14.0, (75.0, 85.0), 9.0, 5.4), 0.5),
    ((25.0, 14.0, (85.0, 95.0), 9.0, 5.4), 0.5),
];

const KEY_LENGTHS: [f32; 22] =
    [10.0, 12.0, 14.0, 16.0, 18.0, 20.0, 22.0, 25.0, 28.0, 32.0, 36.0, 40.0, 45.0, 50.0, 56.0, 63.0, 70.0, 80.0, 90.0, 100.0, 110.0, 125.0];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum KeyForm {
    A,
    B,
    C,
}

#[derive(Clone, Debug)]
pub struct ParallelKey {
    pub b: f32,
    pub h: f32,
    pub length: f32,
    pub form: KeyForm,
    pub coating: Coating,
}

impl ParallelKey {
    pub fn sample(rng: &mut Rng) -> Self {
        let (b, h, ..) = rng.weighted(&PARALLEL);
        let lengths: Vec<f32> = KEY_LENGTHS.iter().copied().filter(|&l| l >= (2.0 * b).max(b + 6.0) && l <= (8.0 * b).min(125.0)).collect();
        let length = *rng.choose(&lengths);
        let form = rng.weighted(&[(KeyForm::A, 5.0), (KeyForm::B, 3.0), (KeyForm::C, 2.0)]);
        Self { b, h, length, form, coating: key_steel(rng) }
    }

    pub fn for_shaft(d: f32, length: f32) -> Self {
        let &((b, h, ..), _) = PARALLEL
            .iter()
            .find(|((_, _, (from, to), ..), _)| d > *from && d <= *to)
            .unwrap_or_else(|| panic!("ISO 773 keys are for shafts over 10 up to 95 mm, not {d} mm"));
        Self { b, h, length, form: KeyForm::A, coating: Coating::Plain }
    }

    pub fn keyway_depths(&self) -> (f32, f32) {
        let &((.., t1, t2), _) = PARALLEL
            .iter()
            .find(|((b, h, ..), _)| *b == self.b && *h == self.h)
            .unwrap_or_else(|| panic!("ISO 773 has no {}×{} key", self.b, self.h));
        (t1 * MM, t2 * MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        parallel(self, rng)
    }
}

fn key_chamfer(h: f32) -> f32 {
    if h <= 6.0 {
        0.2
    } else if h <= 8.0 {
        0.3
    } else if h <= 12.0 {
        0.45
    } else {
        0.6
    }
}

pub fn parallel_key(rng: &mut Rng) -> Part {
    ParallelKey::sample(rng).build(rng)
}

fn parallel(spec: &ParallelKey, rng: &mut Rng) -> Part {
    let &ParallelKey { b, h, length, form, coating } = spec;
    let form = match form {
        KeyForm::A => 'A',
        KeyForm::B => 'B',
        KeyForm::C => 'C',
    };
    let (material_name, material) = key_material(coating, rng);
    let mut part =
        Part::new("parallel_key", format!("ISO 773 {form} {}×{}×{}, {material_name}", decimal(b, 2), decimal(h, 2), decimal(length, 2)));
    let steel = part.material(material);

    let (b, h, l, c) = (b * MM, h * MM, length * MM, key_chamfer(h) * MM);
    let (x0, x1) = (-0.5 * l + 0.5 * b, 0.5 * l - 0.5 * b);
    let round_end = |x: f32, a0: f32| arc(Vec2::new(x, 0.0), 0.5 * b, a0, a0 + PI, 16);
    let square_end = |x: f32, s: f32| {
        let e = x + s * 0.5 * b;
        rounded(
            &[
                Vec2::new(e - s * 3.0 * c, -s * 0.5 * b),
                Vec2::new(e, -s * 0.5 * b),
                Vec2::new(e, s * 0.5 * b),
                Vec2::new(e - s * 3.0 * c, s * 0.5 * b),
            ],
            &[Corner::Sharp, Corner::Chamfer(c), Corner::Chamfer(c), Corner::Sharp],
            false,
        )
    };
    let mut outline = if form == 'B' { square_end(x1, 1.0) } else { round_end(x1, -FRAC_PI_2) };
    outline.extend(if form == 'A' { round_end(x0, FRAC_PI_2) } else { square_end(x0, -1.0) });
    let flat = LAY_FLAT * Affine3A::from_translation(Vec3::new(0.0, 0.0, -0.5 * h));
    part.add(steel, &prism(&outline, &[], 0.0, h, c).transformed(flat));
    part.hull(hull::transformed(&hull::prism(&outline, 0.0, h), flat));
    part.symmetry(if form == 'C' { Symmetry::cyclic(Vec3::X, 2) } else { Symmetry::dihedral(Vec3::Y, 2, Vec3::X) });
    part
}

pub fn woodruff_key(rng: &mut Rng) -> Part {
    WoodruffKey::sample(rng).build(rng)
}

const WOODRUFF: [((f32, f32, f32), f32); 11] = [
    ((3.0, 5.0, 13.0), 1.0),
    ((3.0, 6.5, 16.0), 1.0),
    ((4.0, 6.5, 16.0), 2.0),
    ((4.0, 7.5, 19.0), 2.0),
    ((5.0, 6.5, 16.0), 2.0),
    ((5.0, 7.5, 19.0), 2.0),
    ((5.0, 9.0, 22.0), 2.0),
    ((6.0, 9.0, 22.0), 2.0),
    ((6.0, 10.0, 25.0), 2.0),
    ((8.0, 11.0, 28.0), 1.0),
    ((10.0, 13.0, 32.0), 1.0),
];

#[derive(Clone, Debug)]
pub struct WoodruffKey {
    pub b: f32,
    pub h: f32,
    pub d: f32,
    pub coating: Coating,
}

impl WoodruffKey {
    pub fn sample(rng: &mut Rng) -> Self {
        let (b, h, d) = rng.weighted(&WOODRUFF);
        Self { b, h, d, coating: key_steel(rng) }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        woodruff(self, rng)
    }
}

fn woodruff(spec: &WoodruffKey, rng: &mut Rng) -> Part {
    let &WoodruffKey { b, h, d, coating } = spec;
    let (material_name, material) = key_material(coating, rng);
    let mut part = Part::new("woodruff_key", format!("ISO 3912 {}×{}, {material_name}", decimal(b, 2), decimal(h, 2)));
    let steel = part.material(material);

    let (b, h, radius, c) = (b * MM, h * MM, 0.5 * d * MM, key_chamfer(h) * MM);
    let center = Vec2::new(0.0, radius);
    let a = ((h - radius) / radius).asin();
    let outline = arc(center, radius, PI - a, TAU + a, 48);
    let outline = fillet(&outline, &[(0, c), (outline.len() - 1, c)]);
    part.add(steel, &prism(&outline, &[], -0.5 * b, 0.5 * b, c));
    part.hull(hull::prism(&thin(&outline, 40), -0.5 * b, 0.5 * b));
    part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
    part
}
