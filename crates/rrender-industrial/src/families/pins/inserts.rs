use std::f32::consts::TAU;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::tools::{countersink, skin, tapped_hole};
use super::{Coating, MM, at_height};
use crate::families::nuts::polygon_ring;
use crate::finish::{self, Grain};
use crate::mesh::smoothstep;
use crate::mesh::{Corner, densify, helix, polygon_radius, radial, revolve, rounded, segments_for};
use crate::metric::{self, Metric, decimal};
use crate::{Part, hull};

pub fn coil_insert(rng: &mut Rng) -> Part {
    CoilInsert::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct CoilInsert {
    pub size: &'static Metric,
    pub nominal: f32,
    pub tanged: bool,
    pub coating: Coating,
}

impl CoilInsert {
    pub fn sample(rng: &mut Rng) -> Self {
        let d: f32 =
            rng.weighted(&[(3.0, 1.0), (4.0, 2.0), (5.0, 3.0), (6.0, 3.0), (8.0, 3.0), (10.0, 3.0), (12.0, 2.0), (14.0, 1.0), (16.0, 1.0)]);
        let nominal = rng.weighted(&[(1.0, 2.0), (1.5, 3.0), (2.0, 3.0), (2.5, 1.0), (3.0, 1.0)]);
        let tanged = rng.chance(0.8);
        let coating = if rng.chance(0.9) { Coating::Stainless } else { Coating::Bronze };
        Self { size: Metric::of(d), nominal, tanged, coating }
    }

    pub fn length(&self) -> f32 {
        self.nominal * self.size.d * MM
    }

    pub fn outer_diameter(&self) -> f32 {
        let (d, p) = (self.size.d * MM, self.size.pitch * MM);
        2.0 * (0.5 * d + 0.22 * p + 0.866 * p)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        coil(self, rng)
    }
}

fn coil(spec: &CoilInsert, rng: &mut Rng) -> Part {
    let &CoilInsert { size, nominal, tanged, coating } = spec;
    let material_name = coating.name();
    let material = coating.material(rng, Grain::U);
    let tang_name = if tanged { "" } else { ", tangless" };
    let mut part = Part::new("coil_insert", format!("DIN 8140 {}×{}D{tang_name}, {material_name}", size.name(), decimal(nominal, 2)));
    let wire = part.material(material);

    let (d, p) = (size.d * MM, size.pitch * MM);
    let length = nominal * d;
    let middle = (0.5 * d + 0.22 * p) * rng.range(&(1.0..1.03));
    let (radial_half, axial_half) = (0.866 * p, 0.48 * p);
    let diamond = [Vec2::new(radial_half, 0.0), Vec2::new(0.0, axial_half), Vec2::new(-radial_half, 0.0), Vec2::new(0.0, -axial_half)];
    let section = rounded(
        &diamond,
        &[Corner::Chamfer(0.14 * p), Corner::Fillet(0.08 * p), Corner::Chamfer(0.14 * p), Corner::Fillet(0.08 * p)],
        true,
    );
    let turns = (length - 2.0 * axial_half) / p;
    let coil = helix(middle, p, axial_half, turns, 48);
    let mut path = Vec::new();
    let mut scales = Vec::new();
    let bend = 0.3 * middle;
    if tanged {
        let (x0, x1) = (-0.85 * (middle - bend), middle - bend);
        let notch = x1 - 0.4 * p;
        for (x, k) in [(x0, 1.0), (0.5 * (x0 + notch), 1.0), (notch - 0.35 * p, 1.0), (notch, 0.6), (notch + 0.35 * p, 1.0)] {
            path.push(Vec3::new(x, axial_half, bend));
            scales.push(k);
        }
        for k in 0..8 {
            let a = 0.5 * std::f32::consts::PI * (1.0 - k as f32 / 8.0);
            path.push(Vec3::new(x1 + bend * a.cos(), axial_half, bend * a.sin()));
            scales.push(1.0);
        }
        part.hull(hull::cuboid(Vec3::new(x0, 0.0, bend - radial_half), Vec3::new(middle, 2.0 * axial_half, bend + radial_half)));
        part.symmetry(Symmetry::none());
    } else {
        let half_way = std::f32::consts::PI * turns;
        let across = Vec3::new(half_way.cos(), 0.0, -half_way.sin());
        part.symmetry(Symmetry::cyclic(across, 2).transformed(Affine3A::from_translation(Vec3::Y * 0.5 * length)));
    }
    scales.extend(std::iter::repeat_n(1.0, coil.len()));
    path.extend(coil);
    let n = path.len();
    let normals: Vec<Vec3> =
        (0..n).map(|i| (path[(i + 1).min(n - 1)] - path[i.saturating_sub(1)]).cross(Vec3::Y).normalize_or(Vec3::X)).collect();
    part.add(wire, &skin(&path, &normals, &section, &scales));
    part.hulls(hull::ring(middle - radial_half, middle + radial_half, 0.0, length, 8));
    part.translate(Vec3::new(0.0, -length, 0.0));
    part
}

#[derive(Clone, Copy)]
struct Knurl {
    teeth: u32,
    depth: f32,
    lead: f32,
    diamond: bool,
    from: f32,
    to: f32,
}

impl Knurl {
    fn radius(&self, tip: f32, theta: f32, y: f32) -> f32 {
        let tooth = |u: f32| 1.0 - (2.0 * u.rem_euclid(1.0) - 1.0).abs();
        let around = self.teeth as f32 * theta / TAU;
        let rise = if self.lead == 0.0 { 0.0 } else { self.teeth as f32 * y / self.lead };
        let crest = if self.diamond { tooth(around + rise).min(tooth(around - rise)) } else { tooth(around + rise) };
        let edge = 0.3 * if self.lead == 0.0 { self.depth * 3.0 } else { self.lead / self.teeth as f32 };
        let fade = smoothstep(self.from, self.from + edge, y) * (1.0 - smoothstep(self.to - edge, self.to, y));
        tip - self.depth + self.depth * crest * fade
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum InsertStyle {
    HeatSet,
    Diamond,
    Flanged,
    PressIn,
}

pub fn plastic_insert(rng: &mut Rng) -> Part {
    PlasticInsert::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct PlasticInsert {
    pub size: &'static Metric,
    pub style: InsertStyle,
    pub blind: bool,
    pub length: f32,
}

impl PlasticInsert {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = Metric::of(rng.weighted(&[(2.0, 0.5), (2.5, 1.0), (3.0, 3.0), (4.0, 3.0), (5.0, 2.0), (6.0, 2.0), (8.0, 1.0)]));
        let style = rng.weighted(&[
            (InsertStyle::HeatSet, 4.5),
            (InsertStyle::Diamond, 2.0),
            (InsertStyle::Flanged, 1.5),
            (InsertStyle::PressIn, 2.0),
        ]);
        let blind = rng.chance(0.2);
        let length = ((size.d * rng.range(&(1.4..2.4))).max(3.5) * 10.0).round() / 10.0;
        Self { size, style, blind, length }
    }

    pub fn diameter(&self) -> f32 {
        (1.4 * self.size.d + 1.2) * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let mut part = plastic(self, rng);
        part.translate(Vec3::new(0.0, -self.length * MM, 0.0));
        part
    }
}

fn plastic(spec: &PlasticInsert, rng: &mut Rng) -> Part {
    let &PlasticInsert { size, style, blind, length } = spec;
    let (d, p) = (size.d * MM, size.pitch * MM);
    let tip = 0.5 * spec.diameter() * rng.range(&(0.95..1.05));
    let length = length * MM;
    let kind = if style == InsertStyle::PressIn { "Press-in insert" } else { "Heat-set insert" };
    let flanged = if style == InsertStyle::Flanged { ", flanged" } else { "" };
    let closed = if blind { ", blind" } else { "" };
    let mut part = Part::new("plastic_insert", format!("{kind} {}×{}{flanged}{closed}, brass", size.name(), decimal(length / MM, 2)));
    let brass = part.material(finish::brass(rng, Grain::U));

    let l = length;
    let pitch = rng.range(&(0.5..0.8)) * MM * (tip / (2.5 * MM)).powf(0.3);
    let teeth = ((TAU * tip / pitch).round() as u32).clamp(16, 48);
    let depth = rng.range(&(0.3..0.45)) * TAU * tip / teeth as f32;
    let lead = TAU * tip * 30f32.to_radians().tan().recip();
    let root = tip - depth;
    let sink = 0.5 * d * rng.range(&(1.08..1.18));
    let edge = 0.04 * l;
    let mut rings: Vec<(Vec2, Option<Knurl>)> = Vec::new();
    let plain = |pts: &[Vec2], rings: &mut Vec<(Vec2, Option<Knurl>)>| rings.extend(pts.iter().map(|&p| (p, None)));
    let pilot = root * rng.range(&(0.9..0.96));
    if blind {
        plain(&[Vec2::new(0.0, 0.0)], &mut rings);
    } else {
        plain(&countersink(d, sink, 0.0, false), &mut rings);
    }
    let pilot_top = l * rng.range(&(0.12..0.2));
    plain(&[Vec2::new(pilot - edge, 0.0), Vec2::new(pilot, edge), Vec2::new(pilot, pilot_top)], &mut rings);
    let flange = (style == InsertStyle::Flanged).then(|| (tip * rng.range(&(1.25..1.4)), l * rng.range(&(0.08..0.12))));
    let band_top = l - flange.map_or(1.5 * edge, |f| f.1);
    let band = |from: f32, to: f32, knurl: Knurl, rings: &mut Vec<(Vec2, Option<Knurl>)>| {
        let k = Knurl { from, to, ..knurl };
        let step = if knurl.lead == 0.0 { 0.25 * (to - from) } else { knurl.lead / knurl.teeth as f32 / 8.0 };
        for p in densify(&[Vec2::new(tip, from), Vec2::new(tip, to)], step, false) {
            rings.push((p, Some(k)));
        }
    };
    let helical = Knurl { teeth, depth, lead, diamond: false, from: 0.0, to: 0.0 };
    match style {
        InsertStyle::PressIn => {
            let barbs = 3;
            let barb_top = pilot_top + 0.5 * (band_top - pilot_top);
            let w = (barb_top - pilot_top) / barbs as f32;
            for k in 0..barbs {
                let y = pilot_top + w * k as f32;
                plain(&[Vec2::new(root, y + 0.05 * w), Vec2::new(tip, y + 0.8 * w), Vec2::new(root, y + 0.95 * w)], &mut rings);
            }
            band(barb_top + 0.02 * l, band_top, Knurl { lead: 0.0, ..helical }, &mut rings);
        }
        _ => {
            let groove = (root - 0.3 * (root - 0.5 * d)).max(0.5 * d + 0.3 * (root - 0.5 * d));
            let middle = pilot_top + (band_top - pilot_top) * rng.range(&(0.45..0.55));
            let half = 0.5 * (band_top - pilot_top) * rng.range(&(0.12..0.18));
            let lower = Knurl { lead: -lead, diamond: style == InsertStyle::Diamond, ..helical };
            let upper = Knurl { lead, ..lower };
            band(pilot_top + 0.6 * depth, middle - half, lower, &mut rings);
            plain(
                &[Vec2::new(groove, middle - half + 0.5 * (root - groove)), Vec2::new(groove, middle + half - 0.5 * (root - groove))],
                &mut rings,
            );
            band(middle + half, band_top, upper, &mut rings);
        }
    }
    match flange {
        Some((r, h)) => plain(
            &[
                Vec2::new(root, l - h),
                Vec2::new(r - 0.3 * h, l - h),
                Vec2::new(r, l - 0.7 * h),
                Vec2::new(r, l - 0.3 * h),
                Vec2::new(r - 0.3 * h, l),
            ],
            &mut rings,
        ),
        None => plain(&[Vec2::new(tip - edge, l)], &mut rings),
    }
    plain(&countersink(d, sink, l, true), &mut rings);
    let segments = (teeth * 8).max(segments_for(tip));
    let shape = radial(rings.len(), segments, false, |theta, i| {
        let (p, knurl) = rings[i];
        knurl.map_or(p, |k| Vec2::new(k.radius(p.x, theta, p.y), p.y))
    });
    part.add(brass, &shape);
    if blind {
        let floor = 0.15 * l;
        part.add(brass, &tapped_hole(d, p, l, l - floor - 0.8 * d, sink, true, Some(0.3 * d)));
        part.hull(hull::cylinder(tip, 0.0, l));
    } else {
        part.add(brass, &metric::internal_thread(d, p, 0.0, l, |r, y| r.max(sink - y).max(sink - (l - y))));
        part.hulls(hull::ring(metric::internal_minor(d, p), tip, 0.0, l, 8));
    }
    if let Some((r, h)) = flange {
        part.hulls(hull::ring(0.5 * d, r, l - h, l, 8));
    }
    part.symmetry(Symmetry::revolution(Vec3::Y));
    part
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StandoffStyle {
    FemaleFemale,
    MaleFemale,
    Round,
}

#[derive(Clone, Debug)]
pub struct Standoff {
    pub size: &'static Metric,
    pub style: StandoffStyle,
    pub length: f32,
    pub across: f32,
    pub stud: f32,
    pub coating: Coating,
}

impl Standoff {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = match rng.weighted_index(&[1.0, 5.0, 3.0, 2.0, 2.0, 1.0, 1.0, 1.0]) {
            6 => Metric::unified("4-40"),
            7 => Metric::unified("6-32"),
            i => Metric::of([2.5, 3.0, 4.0, 5.0, 6.0, 8.0][i]),
        };
        let style = rng.weighted(&[(StandoffStyle::FemaleFemale, 4.5), (StandoffStyle::MaleFemale, 3.5), (StandoffStyle::Round, 1.0)]);
        let (min, max) = ((1.5 * size.d).max(5.0), (15.0 * size.d).min(60.0));
        let lengths = if size.unified_inch() {
            metric::inch_lengths(min, max)
        } else {
            [5.0f32, 6.0, 8.0, 10.0, 12.0, 15.0, 20.0, 25.0, 30.0, 35.0, 40.0, 45.0, 50.0, 60.0]
                .into_iter()
                .filter(|&l| l >= min && l <= max)
                .collect()
        };
        let length = *rng.choose(&lengths);
        let mut s = Self::hex(size, length, style == StandoffStyle::MaleFemale, rng);
        s.style = style;
        s
    }

    pub fn hex(size: &'static Metric, length: f32, male: bool, rng: &mut Rng) -> Self {
        let coating = match rng.below(20) {
            0..=5 => Coating::Brass,
            6..=10 => Coating::Nickel,
            11..=14 => Coating::Zinc,
            15 => Coating::Stainless,
            16..=18 => Coating::Polyamide,
            _ => Coating::Aluminium,
        };
        let across = match size.name() {
            "4-40 UNC" => *rng.choose(&[4.76, 6.35]),
            "6-32 UNC" => *rng.choose(&[6.35, 6.35, 7.94]),
            _ => match size.d as u32 {
                2 => 5.0,
                3 => rng.weighted(&[(5.0, 1.0), (5.5, 3.0), (6.0, 1.0)]),
                4 => *rng.choose(&[7.0, 7.0, 8.0]),
                5 => 8.0,
                6 => 10.0,
                _ => 13.0,
            },
        };
        let stud = (size.d * rng.range(&(1.7..2.3))).round();
        let style = if male { StandoffStyle::MaleFemale } else { StandoffStyle::FemaleFemale };
        Self { size, style, length, across, stud, coating }
    }

    fn length_name(&self, mm: f32) -> String {
        if self.size.unified_inch() { metric::inches(mm) } else { decimal(mm, 2) }
    }

    pub fn length(&self) -> f32 {
        self.length * MM
    }

    pub fn across_flats(&self) -> f32 {
        self.across * MM
    }

    pub fn stud_length(&self) -> Option<f32> {
        (self.style == StandoffStyle::MaleFemale).then_some(self.stud * MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        standoff_part(self, rng)
    }
}

pub fn standoff(rng: &mut Rng) -> Part {
    Standoff::sample(rng).build(rng)
}

fn standoff_part(spec: &Standoff, rng: &mut Rng) -> Part {
    let &Standoff { size, style, length, across, stud, coating } = spec;
    let material_name = coating.name();
    let material = coating.material(rng, Grain::U);
    let (d, p) = (size.d * MM, size.pitch * MM);
    let l = length * MM;
    let sink = 0.5 * d * rng.range(&(1.05..1.15));
    let minor = metric::internal_minor(d, p);
    let tap = (d * rng.range(&(1.5..2.5))).min(0.5 * l);
    let stud = stud * MM;
    let (l_name, af) = (spec.length_name(length), decimal(across, 2));
    let name = match style {
        StandoffStyle::FemaleFemale => format!("Hex standoff {}×{l_name} F-F, {af} AF", size.name()),
        StandoffStyle::MaleFemale => format!("Hex standoff {}×{l_name}+{} M-F, {af} AF", size.name(), spec.length_name(stud / MM)),
        StandoffStyle::Round => format!("Round standoff {}×{l_name} F-F", size.name()),
    };
    let mut part = Part::new("standoff", name);
    let metal = part.material(material);

    let segments = segments_for(0.5 * d);
    if style == StandoffStyle::Round {
        let outer = 0.5 * (across + 0.5 * rng.below(4) as f32) * MM;
        let edge = 0.06 * outer;
        part.name.push_str(&format!(", {material_name}"));
        let mut profile = countersink(d, sink, 0.0, false).to_vec();
        profile.extend(rounded(
            &[Vec2::new(sink, 0.0), Vec2::new(outer, 0.0), Vec2::new(outer, l), Vec2::new(sink, l)],
            &[Corner::Sharp, Corner::Chamfer(edge), Corner::Chamfer(edge), Corner::Sharp],
            false,
        ));
        profile.extend(countersink(d, sink, l, true));
        profile.dedup();
        part.add(metal, &revolve(&profile, segments_for(outer)));
        add_female_bores(&mut part, metal, d, p, l, tap, sink, minor, segments);
        part.hulls(hull::ring(minor, outer, 0.0, l, 8));
        part.symmetry(at_height(Symmetry::revolution_flip(Vec3::Y, Vec3::X), 0.5 * l));
        return part;
    }
    part.name.push_str(&format!(", {material_name}"));
    let s = across * MM;
    let wide = s / 3f32.sqrt() * 1.05;
    let face = 0.5 * s * rng.range(&(0.92..0.97));
    let low = (wide - face) * 30f32.to_radians().tan();
    let male = style == StandoffStyle::MaleFemale;
    let mut bottom = if male { vec![Vec2::new(minor, 0.0)] } else { countersink(d, sink, 0.0, false).to_vec() };
    bottom.extend([Vec2::new(face, 0.0), Vec2::new(wide, low)]);
    let mut profile = densify(&bottom, 0.04 * s, false);
    let mut top = vec![Vec2::new(wide, l - low), Vec2::new(face, l)];
    top.extend(countersink(d, sink, l, true));
    profile.extend(densify(&top, 0.04 * s, false));
    part.add(
        metal,
        &radial(profile.len(), 6 * 16, false, |theta, i| {
            let q = profile[i];
            Vec2::new(q.x.min(polygon_radius(6, 0.5 * s, 0.0, theta)), q.y)
        }),
    );
    if male {
        let depth = (d * rng.range(&(1.5..2.5))).min(0.6 * l);
        part.add(metal, &tapped_hole(d, p, l, depth, sink, true, Some(0.15 * l)));
        let major = 0.5 * d;
        let tip_r = metric::external_minor(d, p) - 0.1 * p;
        let run_out = 1.5 * p;
        let shaped = |r: f32, y: f32| (major - (major - r) * (-y / run_out).clamp(0.0, 1.0)).min(tip_r + (y + stud));
        part.add(metal, &metric::external_thread(d, p, -stud, 0.0, shaped));
        part.add(metal, &metric::annulus(0.0, tip_r, -stud, false, segments));
        part.hulls(polygon_ring(6, s / 3f32.sqrt(), 0.0, 0.0, 0.0, l));
        part.hull(hull::cylinder(major, -stud, 0.0));
        part.symmetry(Symmetry::cyclic(Vec3::Y, 6));
    } else {
        add_female_bores(&mut part, metal, d, p, l, tap, sink, minor, segments);
        part.hulls(polygon_ring(6, s / 3f32.sqrt(), 0.0, minor, 0.0, l));
        part.symmetry(at_height(Symmetry::dihedral(Vec3::Y, 6, Vec3::X), 0.5 * l));
    }
    part
}

#[allow(clippy::too_many_arguments)]
fn add_female_bores(part: &mut Part, slot: usize, d: f32, p: f32, l: f32, tap: f32, sink: f32, minor: f32, segments: u32) {
    if 2.0 * tap >= 0.9 * l {
        part.add(slot, &metric::internal_thread(d, p, 0.0, l, |r, y| r.max(sink - y).max(sink - (l - y))));
    } else {
        part.add(slot, &tapped_hole(d, p, l, tap, sink, true, None));
        part.add(slot, &tapped_hole(d, p, 0.0, tap, sink, false, None));
        part.add(slot, &revolve(&[Vec2::new(minor, l - tap), Vec2::new(minor, tap)], segments));
    }
}
