use std::f32::consts::{FRAC_PI_2, PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::head::{dome_profile, head_angles, turned};
use super::hex::bolt_thread;
use super::{Body, BodyEnd, Coating, Drive, MM, pitch_suffix, revolved_hull, sample_d, sample_length, table_row, under_head};
use crate::detail::Detail;
use crate::families::handling::shapes;
use crate::finish::Grain;
use crate::mesh::{Corner, LAY_FLAT, cuboid, prism, revolve, rounded, rounded_rect, segments_for, torus};
use crate::metric::{self, Metric, decimal};
use crate::{Part, hull};

const CARRIAGE: &[(f32, (f32, f32, f32))] = &[
    (5.0, (13.5, 3.25, 4.1)),
    (6.0, (16.5, 3.9, 4.6)),
    (8.0, (20.6, 4.9, 5.6)),
    (10.0, (24.7, 5.9, 6.6)),
    (12.0, (30.7, 7.0, 8.8)),
    (16.0, (38.8, 9.0, 12.9)),
    (20.0, (46.8, 11.0, 15.9)),
];

pub fn carriage_bolt(rng: &mut Rng) -> Part {
    CarriageBolt::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct CarriageBolt {
    pub size: &'static Metric,
    pub length: f32,
    pub coating: Coating,
}

impl CarriageBolt {
    pub fn sample(rng: &mut Rng) -> Self {
        let nominal = sample_d(rng, CARRIAGE);
        let length = sample_length(rng, (3.0 * nominal).max(16.0), (12.0 * nominal).min(200.0));
        let coating = rng.weighted(&[
            (Coating::Zinc, 4.0),
            (Coating::Galvanized, 2.0),
            (Coating::Stainless, 2.0),
            (Coating::AcidProof, 0.5),
            (Coating::Plain, 0.5),
        ]);
        Self { size: Metric::of(nominal), length, coating }
    }

    fn dims(&self) -> (f32, f32, f32) {
        table_row(CARRIAGE, self.size.d, "DIN 603")
    }

    pub fn head_height(&self) -> f32 {
        self.dims().1 * MM
    }

    pub fn bearing_diameter(&self) -> f32 {
        self.dims().0 * MM
    }

    pub fn neck_depth(&self) -> f32 {
        self.dims().2 * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        carriage(self, Detail::ambient(), rng)
    }
}

fn carriage(spec: &CarriageBolt, detail: Detail, rng: &mut Rng) -> Part {
    let &CarriageBolt { size, length, coating } = spec;
    let nominal = size.d;
    let (dk, k, f) = spec.dims();
    let grade = coating.grade(rng, &["4.6", "4.6", "8.8"]);
    let b = bolt_thread(nominal, length);
    let mut part = Part::new("carriage_bolt", format!("DIN 603 M{}×{length}-{grade}, {}", metric::decimal(nominal, 2), coating.name()));
    let steel = part.material(coating.material(rng, Grain::None));

    let d = nominal * MM;
    let r = 0.5 * dk * MM * rng.range(&(0.97..1.0));
    let k = k * MM * rng.range(&(0.95..1.03));
    let rim = 0.14 * k;
    let start = under_head(0.4 * d, 0.05 * d, FRAC_PI_2);
    let (profile, top) = dome_profile(&start, r, 0.0, rim, k);
    part.add(steel, &turned(&profile, &head_angles(r, detail), |_, _, p| p, &Drive::None, &top));
    let side = d * rng.range(&(1.0..1.04));
    let f = f * MM;
    let neck = prism(&rounded_rect(Vec2::splat(side), 0.08 * side), &[], 0.0, f + rim, 0.05 * side);
    part.add(steel, &neck.transformed(Affine3A::from_translation(Vec3::new(0.0, rim, 0.0)) * Affine3A::from_rotation_x(FRAC_PI_2)));
    let body = Body::metric(d, size.pitch * MM, length * MM, b.min(length) * MM).at(detail);
    part.add(steel, &body.shape());

    part.hull(revolved_hull(&[Vec2::new(r, 0.0), Vec2::new(r, rim), Vec2::new(0.6 * r, top.at(0.6 * r)), Vec2::new(0.0, k)]));
    part.hull(hull::cuboid(Vec3::new(-0.5 * side, -f, -0.5 * side), Vec3::new(0.5 * side, 0.0, 0.5 * side)));
    part.hulls(body.hulls());
    part.symmetry(Symmetry::cyclic(Vec3::Y, 4));
    part
}

const ROD_FINISHES: &[(Coating, f32)] = &[
    (Coating::Zinc, 4.0),
    (Coating::Galvanized, 1.2),
    (Coating::Stainless, 2.0),
    (Coating::AcidProof, 0.6),
    (Coating::Plain, 0.8),
    (Coating::Brass, 0.3),
];

#[derive(Clone, Debug)]
pub struct Stud {
    pub size: &'static Metric,
    pub length: f32,
    pub metal_end: f32,
    pub coating: Coating,
}

impl Stud {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = metric::sample_size(rng, 5.0, 24.0);
        let metal_end = *rng.choose(&[1.0, 1.25, 2.0]);
        let length = sample_length(rng, (4.0 * size.d).max(20.0), (12.0 * size.d).min(200.0));
        let coating = rng.weighted(ROD_FINISHES);
        Self { size, length, metal_end, coating }
    }

    pub fn metal_end_length(&self) -> f32 {
        self.metal_end * self.size.d * MM
    }

    pub fn nut_end_length(&self) -> f32 {
        (2.0 * self.size.d + 6.0).min(self.length - self.size.d) * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let detail = Detail::ambient();
        let &Self { size, length, metal_end, coating } = self;
        let nominal = size.d;
        let standard = if metal_end >= 2.0 {
            "DIN 835"
        } else if metal_end > 1.0 {
            "DIN 939"
        } else {
            "DIN 938"
        };
        let grade = coating.grade(rng, &["5.6", "8.8", "8.8"]);
        let mut part = Part::new("stud", format!("{standard} M{}×{length}-{grade}, {}", metric::decimal(nominal, 2), coating.name()));
        let steel = part.material(coating.material(rng, Grain::None));

        let (d, p) = (nominal * MM, size.pitch * MM);
        let (nut_end, metal_end) = (self.nut_end_length(), self.metal_end_length());
        let plain = length * MM - nut_end;
        let nut = Body { top: -0.5 * plain, thread_top: -plain, tip: -length * MM, ..Body::metric(d, p, 1.0, 1.0) }.at(detail);
        let metal_body = Body { top: 0.5 * plain, thread_top: 0.0, tip: -metal_end, ..Body::metric(d, p, 1.0, 1.0) }.at(detail);
        part.add(steel, &nut.shape().transformed(Affine3A::from_rotation_x(PI)));
        part.add(steel, &metal_body.shape());
        part.hull(hull::cylinder(0.5 * d, -metal_end, length * MM));
        part.symmetry(Symmetry::revolution(Vec3::Y));
        part
    }
}

pub fn stud(rng: &mut Rng) -> Part {
    Stud::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct ThreadedRod {
    pub size: &'static Metric,
    pub pitch: f32,
    pub length: f32,
    pub coating: Coating,
}

impl ThreadedRod {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = metric::sample_size(rng, 4.0, 24.0);
        let length = sample_length(rng, (5.0 * size.d).max(30.0), (20.0 * size.d).min(250.0));
        let coating = rng.weighted(ROD_FINISHES);
        let pitch = size.sample_pitch(rng);
        Self { size, pitch, length, coating }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let &Self { size, pitch, length, coating } = self;
        let grade = coating.grade(rng, &["4.8", "4.8", "8.8"]);
        let mut part = Part::new(
            "threaded_rod",
            format!("DIN 976-1 M{}{}×{length}-{grade}, {}", metric::decimal(size.d, 2), pitch_suffix(size, pitch), coating.name()),
        );
        let steel = part.material(coating.material(rng, Grain::None));
        let (d, l) = (size.d * MM, length * MM);
        let rod =
            Body { top: l, thread_top: l, tip: 0.0, end: BodyEnd::Chamfer, ..Body::metric(d, pitch * MM, 1.0, 1.0) }.at(Detail::ambient());
        part.add(steel, &rod.shape());
        part.hull(hull::cylinder(0.5 * d, 0.0, l));
        part.symmetry(Symmetry::revolution_flip(Vec3::Y, Vec3::X).transformed(Affine3A::from_translation(Vec3::new(0.0, 0.5 * l, 0.0))));
        part
    }
}

pub fn threaded_rod(rng: &mut Rng) -> Part {
    ThreadedRod::sample(rng).build(rng)
}

type EyeRow = (f32, f32, f32, f32, f32, f32);
const EYE: &[(f32, EyeRow)] = &[
    (8.0, (20.0, 36.0, 20.0, 36.0, 6.0, 13.0)),
    (10.0, (25.0, 45.0, 25.0, 45.0, 8.0, 17.0)),
    (12.0, (30.0, 54.0, 30.0, 53.0, 10.0, 20.5)),
    (16.0, (35.0, 63.0, 35.0, 62.0, 12.0, 27.0)),
    (20.0, (40.0, 72.0, 40.0, 71.0, 14.0, 30.0)),
    (24.0, (50.0, 90.0, 50.0, 90.0, 18.0, 36.0)),
];

pub fn eye_bolt(rng: &mut Rng) -> Part {
    EyeBolt::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct EyeBolt {
    pub size: &'static Metric,
    pub coating: Coating,
}

impl EyeBolt {
    pub fn sample(rng: &mut Rng) -> Self {
        let nominal = sample_d(rng, EYE);
        let coating =
            rng.weighted(&[(Coating::Galvanized, 3.0), (Coating::Zinc, 3.0), (Coating::Phosphated, 1.5), (Coating::Stainless, 1.5)]);
        Self { size: Metric::of(nominal), coating }
    }

    fn dims(&self) -> EyeRow {
        table_row(EYE, self.size.d, "DIN 580")
    }

    pub fn thread_length(&self) -> f32 {
        self.dims().5 * MM
    }

    pub fn bearing_diameter(&self) -> f32 {
        self.dims().2 * MM
    }

    pub fn eye(&self) -> (Vec3, f32, f32) {
        let (d2, d3, _, h, _, _) = self.dims();
        (Vec3::new(0.0, (h - 0.5 * d3) * MM, 0.0), d2 * MM, d3 * MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        eye(self, Detail::ambient(), rng)
    }
}

fn eye(spec: &EyeBolt, detail: Detail, rng: &mut Rng) -> Part {
    let &EyeBolt { size, coating } = spec;
    let nominal = size.d;
    let (d2, d3, d4, h, k, l) = spec.dims();
    let material = if coating.stainless() { "A2" } else { "C15E" };
    let mut part = Part::new("eye_bolt", format!("DIN 580 M{}-{material}, {}", metric::decimal(nominal, 2), coating.name()));
    let steel = part.material(coating.material(rng, Grain::None));

    let section = 0.25 * (d3 - d2) * MM * rng.range(&(0.97..1.03));
    let ring = 0.25 * (d2 + d3) * MM;
    let center = (h - 0.5 * d3) * MM;
    let (collar, k) = (0.5 * d4 * MM, k * MM);
    let eye = torus(ring, section, 96, 24)
        .transformed(Affine3A::from_translation(Vec3::new(0.0, center, 0.0)) * Affine3A::from_rotation_x(FRAC_PI_2));
    part.add(steel, &eye);
    let r = 0.5 * nominal * MM;
    let mut profile = under_head(r, 0.08 * r, FRAC_PI_2);
    let edge = 0.12 * k;
    profile.extend([
        Vec2::new(collar - edge, 0.0),
        Vec2::new(collar, edge),
        Vec2::new(collar, k - edge),
        Vec2::new(collar - edge, k),
        Vec2::new(0.0, k),
    ]);
    part.add(steel, &revolve(&profile, segments_for(collar)));
    let top = (center - 0.5 * d2 * MM).min(k + 0.6 * section) - 0.05 * section;
    let boss = [
        Vec2::new(0.0, k - 0.2 * section),
        Vec2::new(1.4 * section, k - 0.2 * section),
        Vec2::new(1.35 * section, k),
        Vec2::new(0.95 * section, k + 0.3 * (top - k)),
        Vec2::new(0.55 * section, k + 0.75 * (top - k)),
        Vec2::new(0.0, top),
    ];
    part.add(steel, &revolve(&boss, 48).deform(|p| Vec3::new(p.x, p.y, 0.72 * p.z)));
    for radius in [ring + section, ring - section] {
        let flash = torus(radius, 0.05 * section, 96, 6).deform(|p| Vec3::new(p.x, 0.5 * p.y, p.z));
        part.add(steel, &flash.transformed(Affine3A::from_translation(Vec3::new(0.0, center, 0.0)) * Affine3A::from_rotation_x(FRAC_PI_2)));
    }
    let body = Body::metric(2.0 * r, size.pitch * MM, l * MM, l * MM).at(detail);
    part.add(steel, &body.shape());

    let pieces = 8;
    for s in 0..pieces {
        let (a0, a1) = (TAU * s as f32 / pieces as f32, TAU * (s + 1) as f32 / pieces as f32);
        let mut piece = Vec::new();
        for a in [a0, 0.5 * (a0 + a1), a1] {
            let c = Vec3::new(ring * a.cos(), center + ring * a.sin(), 0.0);
            let out = Vec3::new(a.cos(), a.sin(), 0.0);
            let reach = section / (TAU / 16.0).cos();
            for j in 0..8 {
                let b = TAU * j as f32 / 8.0;
                piece.push(c + (out * b.cos() + Vec3::Z * b.sin()) * reach);
            }
        }
        part.hull(piece);
    }
    part.hull(hull::cylinder(collar, 0.0, k));
    part.hulls(body.hulls());
    part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
    part
}

pub fn t_slot_bolt(rng: &mut Rng) -> Part {
    TSlotBolt::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug)]
pub struct TSlotBolt {
    pub d: f32,
    pub length: f32,
    pub coating: Coating,
}

impl TSlotBolt {
    pub fn sample(rng: &mut Rng) -> Self {
        let d = rng.weighted(&[(8.0, 1.0), (10.0, 2.0), (12.0, 3.0), (16.0, 3.0), (20.0, 1.0)]);
        let length = *rng.choose(&metric::lengths(3.0 * d, (12.0 * d).min(200.0)));
        let coating = if rng.chance(0.7) { Coating::BlackOxide } else { Coating::Zinc };
        Self { d, length, coating }
    }

    pub fn new(d: f32, length: f32) -> Self {
        Self { d, length, coating: Coating::BlackOxide }
    }

    pub fn head(&self) -> (f32, f32, f32) {
        let (a, b, c, _) = t_slot_profile(self.d);
        ((b - 1.0) * MM, (1.6 * a).min(b - 1.0) * MM, (c - 1.0) * MM)
    }

    pub fn neck(&self) -> f32 {
        let (_, _, c, h) = t_slot_profile(self.d);
        0.5 * (h - c) * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let m = Metric::of(self.d);
        let (a, _, _, _) = t_slot_profile(self.d);
        let (hl, hw, hk) = self.head();
        let neck = self.neck();
        let neck_w = (a - 0.6) * MM;
        let l = self.length * MM;
        let (dm, p) = (m.d * MM, m.pitch * MM);
        let mut part = Part::new(
            "t_slot_bolt",
            format!("DIN 787 {}×{} for {} slot, {}", m.name(), decimal(self.length, 2), decimal(a, 2), self.coating.name()),
        );
        let steel = part.material(self.coating.material(rng, Grain::None));
        let c = 0.12 * hk;
        let head = prism(
            &rounded(
                &[
                    Vec2::new(-0.5 * hl, -0.5 * hw),
                    Vec2::new(0.5 * hl, -0.5 * hw),
                    Vec2::new(0.5 * hl, 0.5 * hw),
                    Vec2::new(-0.5 * hl, 0.5 * hw),
                ],
                &[Corner::Fillet(0.25 * hw), Corner::Chamfer(0.1 * hw), Corner::Fillet(0.25 * hw), Corner::Chamfer(0.1 * hw)],
                true,
            ),
            &[],
            0.0,
            hk,
            c,
        );
        part.add(steel, &head.transformed(Affine3A::from_translation(Vec3::new(0.0, -hk, 0.0)) * LAY_FLAT));
        part.add(steel, &cuboid(Vec3::new(-0.5 * neck_w, -0.2 * MM, -0.5 * neck_w), Vec3::new(0.5 * neck_w, neck, 0.5 * neck_w)));
        part.add(steel, &shapes::stud(dm, p, l - neck, 0.3 * MM).transformed(Affine3A::from_translation(Vec3::new(0.0, l, 0.0))));
        part.hull(hull::cuboid(Vec3::new(-0.5 * hl, -hk, -0.5 * hw), Vec3::new(0.5 * hl, 0.0, 0.5 * hw)));
        part.hull(hull::cuboid(Vec3::new(-0.5 * neck_w, 0.0, -0.5 * neck_w), Vec3::new(0.5 * neck_w, neck, 0.5 * neck_w)));
        part.hull(hull::cylinder(0.5 * dm, neck, l));
        part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
        part
    }
}

pub fn t_slot_profile(d: f32) -> (f32, f32, f32, f32) {
    match d as u32 {
        0..=6 => (8.0, 14.5, 7.0, 15.0),
        7..=8 => (10.0, 16.0, 7.0, 17.0),
        9..=10 => (12.0, 19.0, 8.0, 20.0),
        11..=12 => (14.0, 23.0, 9.0, 23.0),
        13..=16 => (18.0, 30.0, 12.0, 30.0),
        17..=20 => (22.0, 37.0, 16.0, 38.0),
        _ => (28.0, 46.0, 20.0, 48.0),
    }
}
