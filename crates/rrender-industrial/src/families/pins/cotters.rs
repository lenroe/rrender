use std::f32::consts::{FRAC_PI_2, PI};

use glam::{Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::tools::{planar_normals, skin};
use super::{Coating, MM};
use crate::Part;
use crate::finish::Grain;
use crate::mesh::smoothstep;
use crate::mesh::{Corner, arc, circle, rounded};
use crate::metric::{self, decimal};

fn arc_xy(center: Vec2, radius: f32, a0: f32, a1: f32, steps: u32) -> Vec<Vec3> {
    arc(center, radius, a0, a1, steps).into_iter().map(|p| p.extend(0.0)).collect()
}

pub fn split_pin(rng: &mut Rng) -> Part {
    SplitPin::sample(rng).build(rng)
}

const SPLIT: [((f32, f32, f32, f32), f32); 10] = [
    ((1.6, 1.4, 2.8, 2.5), 1.0),
    ((2.0, 1.8, 3.6, 2.5), 2.0),
    ((2.5, 2.3, 4.6, 2.5), 2.0),
    ((3.2, 2.9, 5.8, 3.2), 3.0),
    ((4.0, 3.7, 7.4, 4.0), 3.0),
    ((5.0, 4.6, 9.2, 4.0), 3.0),
    ((6.3, 5.9, 11.8, 4.0), 2.0),
    ((8.0, 7.5, 15.0, 4.0), 2.0),
    ((10.0, 9.5, 19.0, 6.3), 1.0),
    ((13.0, 12.4, 24.8, 6.3), 0.5),
];

#[derive(Clone, Debug)]
pub struct SplitPin {
    pub nominal: f32,
    pub length: f32,
    pub coating: Coating,
}

impl SplitPin {
    pub fn sample(rng: &mut Rng) -> Self {
        let (nominal, ..) = rng.weighted(&SPLIT);
        let length = *rng.choose(&metric::lengths((4.0 * nominal).max(10.0), (16.0 * nominal).min(160.0)));
        let coating = match rng.below(20) {
            0..=8 => Coating::Zinc,
            9..=14 => Coating::Stainless,
            15..=16 => Coating::Plain,
            17..=18 => Coating::YellowZinc,
            _ => Coating::Brass,
        };
        Self { nominal, length, coating }
    }

    fn dims(&self) -> (f32, f32, f32, f32) {
        SPLIT.iter().map(|r| r.0).find(|r| r.0 == self.nominal).unwrap_or_else(|| panic!("ISO 1234 has no {} mm split pin", self.nominal))
    }

    pub fn wire(&self) -> f32 {
        self.dims().1 * MM
    }

    pub fn eye(&self) -> f32 {
        self.dims().2 * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        split(self, rng)
    }
}

fn split(spec: &SplitPin, rng: &mut Rng) -> Part {
    let &SplitPin { nominal, length, coating } = spec;
    let (_, wire, eye, longer) = spec.dims();
    let finish_name = coating.name();
    let material = coating.material(rng, Grain::V);
    let mut part = Part::new("split_pin", format!("ISO 1234 {}×{}, {finish_name}", decimal(nominal, 2), decimal(length, 2)));
    let steel = part.material(material);

    let r = 0.5 * wire * MM * rng.range(&(0.97..1.0));
    let side = 0.01 * r;
    let rho = (0.5 * eye * MM - r) * rng.range(&(0.95..1.15));
    let bend = r * rng.range(&(0.5..0.8));
    let beta = ((side + bend) / (rho + bend)).acos();
    let eye_center = Vec2::new(0.0, (bend + rho) * beta.sin());
    let (short, long) = (length * MM, (length + longer * rng.range(&(0.6..1.0))) * MM);
    let leg = |x: f32, from: f32, to: f32| -> Vec<Vec3> {
        let n = ((to - from).abs() / (4.0 * r)).ceil().max(1.0) as u32;
        (0..=n).map(|k| Vec3::new(x, from + (to - from) * k as f32 / n as f32, 0.0)).collect()
    };
    let mut path = leg(side, -long, -long + 0.4 * r);
    path.extend(leg(side, -long + 0.8 * r, -0.4 * r));
    path.extend(arc_xy(Vec2::new(side + bend, 0.0), bend, PI, PI - beta, 6));
    path.extend(&arc_xy(eye_center, rho, -beta, PI + beta, 48)[1..]);
    path.extend(&arc_xy(Vec2::new(-side - bend, 0.0), bend, beta, 0.0, 6)[1..]);
    path.extend(leg(-side, -0.4 * r, -short + 0.8 * r));
    path.extend(leg(-side, -short + 0.4 * r, -short));
    let n = path.len();
    let mut scales = vec![1.0; n];
    scales[0] = 0.75;
    scales[n - 1] = 0.75;
    let mut section = vec![Vec2::new(0.0, r)];
    section.extend((1..12).map(|k| Vec2::from_angle(FRAC_PI_2 + PI * k as f32 / 12.0) * r));
    section.push(Vec2::new(0.0, -r));
    let mut corners = vec![Corner::Sharp; section.len()];
    corners[0] = Corner::Fillet(0.15 * r);
    corners[12] = Corner::Fillet(0.15 * r);
    let section = rounded(&section, &corners, true);
    part.add(steel, &skin(&path, &planar_normals(&path), &section, &scales));
    part.hulls(crate::cabling::path::hulls(&path, r, 6));
    part.symmetry(Symmetry::none());
    part
}

pub fn r_clip(rng: &mut Rng) -> Part {
    RClip::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct RClip {
    pub wire: f32,
    pub coating: Coating,
}

impl RClip {
    pub fn sample(rng: &mut Rng) -> Self {
        let wire = rng.weighted(&[(1.6, 1.0), (2.0, 2.0), (2.5, 2.0), (3.2, 3.0), (4.0, 3.0), (5.0, 2.0), (6.0, 1.0)]);
        let coating = match rng.below(20) {
            0..=9 => Coating::Zinc,
            10..=12 => Coating::YellowZinc,
            13..=17 => Coating::Stainless,
            _ => Coating::BlackOxide,
        };
        Self { wire, coating }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        r(self, rng)
    }
}

fn r(spec: &RClip, rng: &mut Rng) -> Part {
    let &RClip { wire, coating } = spec;
    let finish_name = coating.name();
    let material = coating.material(rng, Grain::V);
    let mut part = Part::new("r_clip", format!("DIN 11024 {}, {finish_name}", decimal(wire, 2)));
    let steel = part.material(material);

    let d = wire * MM;
    let r = 0.5 * d;
    let length = d * (17.0 + 3.0 * rng.f32()) + 4.0 * MM;
    let loop_r = d * rng.range(&(1.0..1.5));
    let belly = d * rng.range(&(2.4..3.4));
    let flare = d * rng.range(&(1.4..2.2));
    let touch = 1.03 * d;
    let bent_end = rng.range(&(0.88..0.94));
    let offset = |u: f32| {
        let base = 2.0 * loop_r + (touch - 2.0 * loop_r) * smoothstep(0.0, 0.74, u);
        let t = ((u - 0.1) / 0.62).clamp(0.0, 1.0);
        base + belly * (PI * t).sin().max(0.0).powf(1.3) + flare * smoothstep(0.77, bent_end, u).powf(1.5)
    };
    let mut path: Vec<Vec3> = (0..=8).map(|k| Vec3::new(0.0, -length + length * k as f32 / 8.0, 0.0)).collect();
    path.extend(&arc_xy(Vec2::new(loop_r, 0.0), loop_r, PI, 0.0, 24)[1..]);
    path.extend((1..=72).map(|k| {
        let u = bent_end * k as f32 / 72.0;
        Vec3::new(offset(u), -length * u, 0.0)
    }));
    let ends = 4;
    let mut scales = vec![1.0; path.len()];
    let (first, last) = ((path[0] - path[1]).normalize(), (path[path.len() - 1] - path[path.len() - 2]).normalize());
    let (start, finish) = (path[0], path[path.len() - 1]);
    for k in 1..=ends {
        let a = FRAC_PI_2 * k as f32 / ends as f32;
        path.insert(0, start + first * r * a.sin());
        scales.insert(0, a.cos().max(0.05));
        path.push(finish + last * r * a.sin());
        scales.push(a.cos().max(0.05));
    }
    part.add(steel, &skin(&path, &planar_normals(&path), &circle(r, 16), &scales));
    part.hulls(crate::cabling::path::hulls(&path, r, 8));
    part.symmetry(Symmetry::none());
    part
}
