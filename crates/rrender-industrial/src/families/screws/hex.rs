use std::f32::consts::FRAC_PI_2;

use glam::{Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::head::{Hex, surface};
use super::{Body, Coating, MM, Row4, angles, marking, pitch_suffix, sample_d, sample_length, table_row, under_head};
use crate::detail::Detail;
use crate::finish::Grain;
use crate::mesh::Shape;
use crate::metric::{self, Metric};
use crate::{Part, hull};

const BOLT_FINISHES: &[(Coating, f32)] = &[
    (Coating::Zinc, 4.0),
    (Coating::Stainless, 1.6),
    (Coating::AcidProof, 0.5),
    (Coating::Galvanized, 1.0),
    (Coating::Plain, 0.8),
    (Coating::Phosphated, 0.8),
    (Coating::BlackOxide, 0.5),
    (Coating::YellowZinc, 0.6),
    (Coating::ZincFlake, 0.6),
];

pub fn bolt_thread(d: f32, length: f32) -> f32 {
    if length <= 125.0 { 2.0 * d + 6.0 } else { 2.0 * d + 12.0 }
}

#[derive(Clone, Debug)]
pub struct HexBolt {
    pub size: &'static Metric,
    pub pitch: f32,
    pub length: f32,
    pub full_thread: bool,
    pub coating: Coating,
}

impl HexBolt {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = metric::sample_size(rng, 4.0, 24.0);
        let full_thread = rng.chance(0.55);
        let length = sample_length(rng, (2.0 * size.d).max(8.0), (if full_thread { 6.0 } else { 10.0 } * size.d).min(200.0));
        let pitch = size.sample_pitch(rng);
        let coating = rng.weighted(BOLT_FINISHES);
        Self { size, pitch, length, full_thread, coating }
    }

    pub fn head_height(&self) -> f32 {
        self.size.hex_head * MM
    }

    pub fn across_flats(&self) -> f32 {
        self.size.hex * MM
    }

    pub fn bearing_diameter(&self) -> f32 {
        0.92 * self.across_flats()
    }

    pub fn thread_length(&self) -> f32 {
        let b = bolt_thread(self.size.d, self.length);
        if self.full_thread || self.length <= b + 0.5 * self.size.d { self.length * MM } else { b * MM }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        self.build_with(Detail::ambient(), rng)
    }

    pub fn build_with(&self, detail: Detail, rng: &mut Rng) -> Part {
        let &Self { size, pitch, length, coating, .. } = self;
        let grade = coating.grade(rng, &["8.8", "8.8", "8.8", "10.9", "5.6", "4.6"]);
        let thread = self.thread_length();
        let standard = if thread >= length * MM { "ISO 4017" } else { "ISO 4014" };
        let mut part = Part::new(
            "hex_bolt",
            format!("{standard} M{}{}×{length}-{grade}, {}", metric::decimal(size.d, 2), pitch_suffix(size, pitch), coating.name()),
        );
        let steel = part.material(coating.material(rng, Grain::None));

        let (d, p) = (size.d * MM, pitch * MM);
        let hex = Hex::sample(size, rng);
        let angles = angles(96);
        part.add(steel, &surface(&angles, &hex.rings(&angles, &under_head(0.5 * d, fillet(size.d), FRAC_PI_2))));
        let body = Body::metric(d, p, length * MM, thread).at(detail);
        part.add(steel, &body.shape());
        let marked = mark_hex_top(&mut part, steel, rng, size, &hex, grade);

        part.hulls(hex.hulls());
        part.hulls(body.hulls());
        part.symmetry(if marked { Symmetry::none() } else { Symmetry::cyclic(Vec3::Y, 6) });
        part
    }
}

pub fn hex_bolt(rng: &mut Rng) -> Part {
    HexBolt::sample(rng).build(rng)
}

pub fn fillet(d: f32) -> f32 {
    (0.05 * d).clamp(0.1, 1.0) * MM
}

fn mark_hex_top(part: &mut Part, slot: usize, rng: &mut Rng, size: &Metric, hex: &Hex, grade: &str) -> bool {
    if size.d < 5.0 || !rng.chance(0.75) {
        return false;
    }
    let maker = marking::maker(rng);
    part.add(slot, &hex_top_text(hex.s, hex.top_r, hex.k, grade, maker, rng.f32() * std::f32::consts::TAU));
    true
}

pub fn hex_top_text(s: f32, top_r: f32, k: f32, grade: &str, maker: &str, angle: f32) -> Shape {
    let mut text = Shape::new();
    let offset = 0.2 * s;
    let chord = 2.0 * (top_r * top_r - (offset + 0.09 * s).powi(2)).max(0.0).sqrt();
    for (line, y) in [(grade, -offset), (maker, offset)] {
        let height = (0.17 * s).min(0.8 * chord / crate::text::stroke_width(line, 1.0).max(0.1));
        let center = Vec2::from_angle(angle).perp() * y;
        text.append(&marking::emboss(line, height, 0.05 * height, k, marking::line(center, angle)));
    }
    text
}

const FLANGE: &[(f32, Row4)] = &[
    (5.0, (8.0, 11.8, 5.4, 1.0)),
    (6.0, (10.0, 14.2, 6.6, 1.1)),
    (8.0, (13.0, 18.0, 8.1, 1.2)),
    (10.0, (15.0, 22.3, 9.2, 1.5)),
    (12.0, (18.0, 26.6, 11.5, 1.8)),
    (14.0, (21.0, 30.5, 12.8, 2.1)),
    (16.0, (24.0, 35.0, 14.3, 2.4)),
    (20.0, (30.0, 43.0, 17.5, 3.0)),
];

#[derive(Clone, Debug)]
pub struct HexFlangeBolt {
    pub size: &'static Metric,
    pub pitch: f32,
    pub length: f32,
    pub full_thread: bool,
    pub serrated: bool,
    pub coating: Coating,
}

impl HexFlangeBolt {
    pub fn sample(rng: &mut Rng) -> Self {
        let nominal = sample_d(rng, FLANGE);
        let size = Metric::of(nominal);
        let serrated = rng.chance(0.5);
        let full_thread = rng.chance(0.6);
        let length = sample_length(rng, (2.0 * nominal).max(10.0), (8.0 * nominal).min(120.0));
        let pitch = size.sample_pitch(rng);
        let coating = rng.weighted(&[
            (Coating::Zinc, 4.0),
            (Coating::ZincFlake, 1.5),
            (Coating::Phosphated, 1.0),
            (Coating::Stainless, 1.0),
            (Coating::BlackOxide, 0.5),
        ]);
        Self { size, pitch, length, full_thread, serrated, coating }
    }

    fn dims(&self) -> Row4 {
        table_row(FLANGE, self.size.d, "EN 1665")
    }

    pub fn head_height(&self) -> f32 {
        self.dims().2 * MM
    }

    pub fn across_flats(&self) -> f32 {
        self.dims().0 * MM
    }

    pub fn bearing_diameter(&self) -> f32 {
        self.dims().1 * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        flange_bolt(self, Detail::ambient(), rng)
    }
}

pub fn hex_flange_bolt(rng: &mut Rng) -> Part {
    HexFlangeBolt::sample(rng).build(rng)
}

fn flange_bolt(spec: &HexFlangeBolt, detail: Detail, rng: &mut Rng) -> Part {
    let &HexFlangeBolt { size, pitch, length, full_thread, serrated, coating } = spec;
    let nominal = size.d;
    let (s_mm, dc_mm, k_mm, c_mm) = spec.dims();
    let grade = coating.grade(rng, &["8.8", "8.8", "10.9"]);
    let b = bolt_thread(nominal, length);
    let full = full_thread || length <= b + 0.5 * nominal;
    let teeth = if serrated { " serrated" } else { "" };
    let mut part = Part::new(
        "hex_flange_bolt",
        format!("EN 1665 M{}{}×{length}-{grade}{teeth}, {}", metric::decimal(nominal, 2), pitch_suffix(size, pitch), coating.name()),
    );
    let steel = part.material(coating.material(rng, Grain::None));

    let (d, p) = (nominal * MM, pitch * MM);
    let flange = 0.5 * dc_mm * MM * rng.range(&(0.98..1.0));
    let c = c_mm * MM * rng.range(&(0.95..1.1));
    let hex =
        Hex { s: s_mm * MM * rng.range(&(0.985..1.0)), k: k_mm * MM * rng.range(&(0.96..1.03)), washer_face: None, top_r: 0.0, slope: 0.0 };
    let hex = Hex { top_r: 0.5 * hex.s * rng.range(&(0.9..0.97)), slope: rng.range(&(15f32..25.0)).to_radians().tan(), ..hex };

    let angles = angles(144);
    let ring = |f: &dyn Fn(f32) -> Vec2| -> Vec<Vec2> { angles.iter().map(|&t| f(t)).collect() };
    let mut rings: Vec<Vec<Vec2>> = under_head(0.5 * d, fillet(nominal), FRAC_PI_2).into_iter().map(|p| ring(&|_| p)).collect();
    let n_teeth = *rng.choose(&[24u32, 36, 72]);
    let depth = if serrated { 0.3 * c } else { 0.0 };
    let tooth = |t: f32| depth * (1.0 - (2.0 * (t / std::f32::consts::TAU * n_teeth as f32).rem_euclid(1.0) - 1.0).abs());
    let tooth_start = 0.5 * d + 0.4 * (flange - 0.5 * d);
    rings.push(ring(&|_| Vec2::new(tooth_start, 0.0)));
    rings.push(ring(&|t| Vec2::new(tooth_start + 0.05 * flange, tooth(t))));
    rings.push(ring(&|t| Vec2::new(flange - 0.4 * c, tooth(t))));
    for p in crate::mesh::arc(Vec2::new(flange - 0.4 * c, 0.4 * c), 0.4 * c, -FRAC_PI_2, 0.0, 4).into_iter().skip(1) {
        rings.push(ring(&|_| p));
    }
    let slope = rng.range(&(15f32..22.0)).to_radians().tan();
    let meet = |t: f32| Vec2::new(hex.flats(t), c + (flange - hex.flats(t)) * slope);
    for step in 0..6 {
        rings.push(ring(&|t| Vec2::new(flange, c).lerp(meet(t), step as f32 / 6.0)));
    }
    rings.extend(hex.upper_rings(&angles, meet));
    let hex_base = c + (flange - 0.5 * hex.s) * slope;
    let head = surface(&angles, &rings);
    part.add(steel, &head);
    let body = Body::metric(d, p, length * MM, if full { length * MM } else { b * MM }).at(detail);
    part.add(steel, &body.shape());
    let marked = nominal >= 5.0 && rng.chance(0.7);
    if marked {
        part.add(steel, &hex_top_text(hex.s, hex.top_r, hex.k, grade, marking::maker(rng), rng.f32() * std::f32::consts::TAU));
    }

    part.hull(hull::cylinder(flange, 0.0, c));
    part.hull(hull::frustum(flange, c, 0.5 * hex.s, hex_base));
    part.hulls(Hex { washer_face: Some((0.0, hex_base)), ..hex }.hulls().into_iter().take(1));
    part.hulls(body.hulls());
    part.symmetry(if marked { Symmetry::none() } else { Symmetry::cyclic(Vec3::Y, 6) });
    part
}
