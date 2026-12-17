use std::f32::consts::{PI, TAU};

use glam::{Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::tools::{fillet, sector_hulls};
use super::{Coating, MM, at_height};
use crate::Part;
use crate::finish::Grain;
use crate::mesh::smoothstep;
use crate::mesh::{arc, circle_at, plate};
use crate::metric::decimal;

fn ring_finish(rng: &mut Rng) -> Coating {
    match rng.below(20) {
        0..=8 => Coating::Phosphated,
        9..=16 => Coating::BlackOxide,
        _ => Coating::Stainless,
    }
}

fn ring_material(coating: Coating, rng: &mut Rng) -> (&'static str, Material) {
    let name = if coating == Coating::BlackOxide { "black" } else { coating.name() };
    (name, coating.material(rng, Grain::None))
}

const CIRCLIPS: [f32; 28] = [
    15.0, 16.0, 17.0, 18.0, 19.0, 20.0, 22.0, 24.0, 25.0, 28.0, 30.0, 32.0, 35.0, 38.0, 40.0, 42.0, 45.0, 48.0, 50.0, 52.0, 55.0, 58.0,
    60.0, 62.0, 65.0, 70.0, 75.0, 80.0,
];

#[derive(Clone, Debug)]
pub struct Circlip {
    pub d1: f32,
    pub external: bool,
    pub coating: Coating,
}

impl Circlip {
    pub fn sample(external: bool, rng: &mut Rng) -> Self {
        let d1 = *rng.choose(&CIRCLIPS);
        Self { d1, external, coating: ring_finish(rng) }
    }

    pub fn thickness(&self) -> f32 {
        circlip_thickness(self.d1) * MM
    }

    pub fn groove_diameter(&self) -> f32 {
        self.d1 * MM * if self.external { 0.95 } else { 1.05 }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        circlip(self, rng)
    }
}

fn circlip_thickness(d1: f32) -> f32 {
    match d1 as u32 {
        0..=22 => 1.0,
        23..=26 => 1.2,
        27..=38 => 1.5,
        39..=48 => 1.75,
        49..=64 => 2.0,
        _ => 2.5,
    }
}

fn circlip(spec: &Circlip, rng: &mut Rng) -> Part {
    let &Circlip { d1, external, coating } = spec;
    let s = circlip_thickness(d1);
    let (finish_name, material) = ring_material(coating, rng);
    let (kind, standard) = if external { ("shaft_circlip", "DIN 471") } else { ("bore_circlip", "DIN 472") };
    let mut part = Part::new(kind, format!("{standard} {}×{}, spring steel, {finish_name}", decimal(d1, 2), decimal(s, 2)));
    let steel = part.material(material);

    let fixed = 0.5 * MM * if external { 0.915 * d1 + 0.2 } else { 1.085 * d1 + 0.2 } * rng.range(&(0.995..1.005));
    let lug = (2.3 + 0.09 * d1) * MM * rng.range(&(0.95..1.05));
    let back = (0.9 + 0.085 * d1) * MM * rng.range(&(0.95..1.05));
    let narrow = back * rng.range(&(0.55..0.68));
    let hole = MM
        * if d1 < 19.0 {
            1.7
        } else if d1 < 40.0 {
            2.0
        } else if d1 < 70.0 {
            2.5
        } else {
            3.0
        };
    let gap = d1 * MM * rng.range(&(0.15..0.25));
    let sign = if external { 1.0 } else { -1.0 };
    let tip = 0.3 * lug;
    let free_end = fixed + sign * (lug - 0.3 * tip);
    let (fixed_end, free_start) = ((0.5 * gap / fixed).asin(), (0.5 * gap / free_end).asin());
    let middle = fixed + sign * 0.5 * lug;
    let lug_len = 0.95 * lug;
    let width = |a: f32| {
        let along = (a - free_start).min(TAU - free_start - a) * middle;
        let band = 0.5 * (back + narrow) - 0.5 * (back - narrow) * a.cos();
        band + (lug - band) * (1.0 - smoothstep(lug_len, lug_len + 0.9 * lug, along))
    };
    let n = 200;
    let free: Vec<Vec2> = (0..=n)
        .map(|k| {
            let a = free_start + (TAU - 2.0 * free_start) * k as f32 / n as f32;
            Vec2::from_angle(a) * (fixed + sign * width(a))
        })
        .collect();
    let fixed_edge = arc(Vec2::ZERO, fixed, fixed_end, TAU - fixed_end, n);
    let (outer, inner) = if external { (free, fixed_edge) } else { (fixed_edge, free) };
    let mut outline = outer;
    outline.extend(inner.iter().rev());
    let m = outline.len();
    let (outer_corner, inner_corner) = if external { (tip, 0.1 * lug) } else { (0.1 * lug, tip) };
    let outline = fillet(&outline, &[(0, outer_corner), (n as usize, outer_corner), (n as usize + 1, inner_corner), (m - 1, inner_corner)]);
    let hole_at = (free_start + 0.5 * lug_len / middle, middle);
    let holes: Vec<Vec<Vec2>> =
        [hole_at.0, TAU - hole_at.0].iter().map(|&a| circle_at(Vec2::from_angle(a) * hole_at.1, 0.5 * hole, 24)).collect();
    let s = s * MM;
    part.add(steel, &plate(&outline, &holes, 0.0, s, 0.08 * s));
    part.hulls(sector_hulls(&outline, 12, 0.0, s));
    part.symmetry(at_height(Symmetry::cyclic(Vec3::X, 2), 0.5 * s));
    part
}

pub fn shaft_circlip(rng: &mut Rng) -> Part {
    Circlip::sample(true, rng).build(rng)
}

pub fn bore_circlip(rng: &mut Rng) -> Part {
    Circlip::sample(false, rng).build(rng)
}

const E_CLIPS: [((f32, f32, f32), f32); 12] = [
    ((3.2, 7.3, 0.6), 1.0),
    ((4.0, 9.3, 0.7), 2.0),
    ((5.0, 11.3, 0.7), 2.0),
    ((6.0, 12.3, 0.7), 3.0),
    ((7.0, 14.3, 0.9), 3.0),
    ((8.0, 16.3, 1.0), 3.0),
    ((9.0, 18.8, 1.1), 2.0),
    ((10.0, 20.4, 1.2), 3.0),
    ((12.0, 23.4, 1.3), 2.0),
    ((15.0, 29.4, 1.5), 2.0),
    ((19.0, 37.6, 1.75), 1.0),
    ((24.0, 44.6, 2.0), 1.0),
];

#[derive(Clone, Debug)]
pub struct EClip {
    pub groove: f32,
    pub coating: Coating,
}

impl EClip {
    pub fn sample(rng: &mut Rng) -> Self {
        let (groove, ..) = rng.weighted(&E_CLIPS);
        Self { groove, coating: ring_finish(rng) }
    }

    fn dims(&self) -> (f32, f32, f32) {
        E_CLIPS
            .iter()
            .map(|r| r.0)
            .find(|r| r.0 == self.groove)
            .unwrap_or_else(|| panic!("DIN 6799 has no clip for a {} mm groove", self.groove))
    }

    pub fn outer_diameter(&self) -> f32 {
        self.dims().1 * MM
    }

    pub fn thickness(&self) -> f32 {
        self.dims().2 * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        e(self, rng)
    }
}

pub fn e_clip(rng: &mut Rng) -> Part {
    EClip::sample(rng).build(rng)
}

fn e(spec: &EClip, rng: &mut Rng) -> Part {
    let (groove, outer, s) = spec.dims();
    let (finish_name, material) = ring_material(spec.coating, rng);
    let mut part = Part::new("e_clip", format!("DIN 6799 {}, spring steel, {finish_name}", decimal(groove, 2)));
    let steel = part.material(material);

    let (rg, ro) = (0.5 * groove * MM, 0.5 * outer * MM * rng.range(&(0.99..1.01)));
    let mouth = (0.5 * groove * MM * rng.range(&(1.05..1.2))).min(0.8 * ro);
    let jaw = rg * rng.range(&(0.8..0.88));
    let (outer_end, jaw_at) = ((mouth / ro).asin(), (jaw / rg).asin());
    let recess = (ro - rg) * rng.range(&(0.38..0.5));
    let n = 160;
    let mut outline = arc(Vec2::ZERO, ro, outer_end, TAU - outer_end, n);
    let (jaw_tip, back_tip) = (rng.range(&(0.08..0.14)), rng.range(&(0.1..0.16)));
    let span = PI - jaw_at - jaw_tip - back_tip;
    let inner = (0..=n).map(|k| {
        let a = TAU - jaw_at - (TAU - 2.0 * jaw_at) * k as f32 / n as f32;
        let t = ((a.min(TAU - a) - jaw_at - jaw_tip) / span).clamp(0.0, 1.0);
        Vec2::from_angle(a) * (rg + recess * smoothstep(0.0, 0.45, t) * smoothstep(0.0, 0.45, 1.0 - t))
    });
    outline.extend(inner);
    let m = outline.len();
    let corner = 0.12 * (ro - rg);
    let outline = fillet(&outline, &[(0, corner), (n as usize, corner), (n as usize + 1, 0.8 * corner), (m - 1, 0.8 * corner)]);
    let s = s * MM;
    part.add(steel, &plate(&outline, &[], 0.0, s, 0.08 * s));
    part.hulls(sector_hulls(&outline, 12, 0.0, s));
    part.symmetry(at_height(Symmetry::cyclic(Vec3::X, 2), 0.5 * s));
    part
}
