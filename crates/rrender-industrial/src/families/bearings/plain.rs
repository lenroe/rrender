use std::f32::consts::{PI, TAU};

use glam::{Affine3A, Mat3, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::rolling::{Ring, add_ring};
use super::toolkit::{grease_nipple, grease_nipple_height, revolve_arc, tapered_ring};
use super::{MM, nipple_finish};
use crate::finish::{self, Grain, f0};
use crate::mesh::{Corner, arc, radial, revolve_closed, rounded, segments_for};
use crate::metric;
use crate::{Joint, Part, hull};

fn flip_about_x(y: f32) -> Symmetry {
    Symmetry::cyclic(Vec3::X, 2).transformed(Affine3A::from_translation(Vec3::new(0.0, y, 0.0)))
}

fn sleeve_section(r0: f32, r1: f32, len: f32, outer: f32, inner: f32, flange: Option<(f32, f32)>) -> Vec<Vec2> {
    let (pts, corners): (Vec<Vec2>, Vec<Corner>) = match flange {
        None => (
            vec![Vec2::new(r0, 0.0), Vec2::new(r1, 0.0), Vec2::new(r1, len), Vec2::new(r0, len)],
            vec![Corner::Chamfer(inner), Corner::Chamfer(outer), Corner::Chamfer(outer), Corner::Chamfer(inner)],
        ),
        Some((rf, t)) => (
            vec![Vec2::new(r0, 0.0), Vec2::new(rf, 0.0), Vec2::new(rf, t), Vec2::new(r1, t), Vec2::new(r1, len), Vec2::new(r0, len)],
            vec![
                Corner::Chamfer(inner),
                Corner::Chamfer(0.6 * outer),
                Corner::Chamfer(0.6 * outer),
                Corner::Fillet(0.8 * outer),
                Corner::Chamfer(outer),
                Corner::Chamfer(inner),
            ],
        ),
    };
    rounded(&pts, &corners, true)
}

const BUSHINGS: [(f32, f32); 20] = [
    (3.0, 6.0),
    (4.0, 8.0),
    (5.0, 8.0),
    (6.0, 10.0),
    (6.0, 12.0),
    (8.0, 12.0),
    (8.0, 14.0),
    (10.0, 14.0),
    (10.0, 16.0),
    (12.0, 16.0),
    (12.0, 18.0),
    (14.0, 20.0),
    (15.0, 21.0),
    (16.0, 22.0),
    (18.0, 24.0),
    (20.0, 26.0),
    (22.0, 28.0),
    (25.0, 32.0),
    (30.0, 38.0),
    (35.0, 45.0),
];

fn bushing_length(rng: &mut Rng, d: f32) -> f32 {
    let steps = [4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 15.0, 16.0, 20.0, 25.0, 30.0, 35.0, 40.0, 50.0];
    let fits: Vec<f32> = steps.iter().copied().filter(|&l| l >= 0.5 * d && l <= 2.0 * d + 2.0).collect();
    *rng.choose(if fits.is_empty() { &steps[..3] } else { &fits })
}

pub fn sintered_bushing(rng: &mut Rng) -> Part {
    SinteredBushing::sample(rng).build(rng)
}

fn bushing_for(d: f32, rng: &mut Rng) -> Option<(f32, f32)> {
    let rows: Vec<_> = BUSHINGS.iter().filter(|b| b.0 == d).copied().collect();
    rows.get(rng.below(rows.len().max(1))).copied()
}

#[derive(Clone, Debug)]
pub struct SinteredBushing {
    pub d: f32,
    pub outer: f32,
    pub length: f32,
    pub flange: Option<(f32, f32)>,
    pub iron: bool,
}

impl SinteredBushing {
    pub fn sample(rng: &mut Rng) -> Self {
        let (d, outer) = *rng.choose(&BUSHINGS);
        Self::sample_rest(d, outer, rng)
    }

    pub fn with_bore(d: f32, rng: &mut Rng) -> Option<Self> {
        let (d, outer) = bushing_for(d, rng)?;
        Some(Self::sample_rest(d, outer, rng))
    }

    fn sample_rest(d: f32, outer: f32, rng: &mut Rng) -> Self {
        let length = bushing_length(rng, d);
        let flanged = rng.chance(0.4);
        let iron = rng.chance(0.15);
        let flange = flanged
            .then(|| ((outer + (outer - d) * rng.range(&(0.8..1.4))).round(), ((outer - d) * 0.5 * rng.range(&(0.7..1.0))).max(1.0)));
        Self { d, outer, length, flange, iron }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        build_sintered_bushing(self, rng)
    }
}

fn build_sintered_bushing(spec: &SinteredBushing, rng: &mut Rng) -> Part {
    let SinteredBushing { d, outer, length: len, flange, iron } = *spec;
    let name = match flange {
        Some((fd, ft)) => format!("ISO 2795 F {}×{}×{}×{}×{}", d, outer, fd, ft, len),
        None => format!("ISO 2795 C {}×{}×{}", d, outer, len),
    };
    let mut part = Part::new("sintered_bushing", format!("{name}, {}", if iron { "sintered iron" } else { "sintered bronze" }));
    let material =
        if iron { Material::metal(f0::IRON * rng.range(&(0.6..0.75)), rng.range(&(0.45..0.6))) } else { finish::bronze(rng, true) };
    let slot = part.material(material);
    let (r0, r1, l) = (0.5 * d * MM, 0.5 * outer * MM, len * MM);
    let c = (0.15 * (r1 - r0)).clamp(0.2 * MM, 0.6 * MM);
    let segments = segments_for(r1).max(48);
    let flange_m = flange.map(|(fd, ft)| (0.5 * fd * MM, ft * MM));
    part.add(slot, &revolve_closed(&sleeve_section(r0, r1, l, c, 0.6 * c, flange_m), segments));
    part.hulls(hull::ring(r0, r1, 0.0, l, 8));
    match flange_m {
        Some((rf, t)) => {
            part.hulls(hull::ring(r0, rf, 0.0, t, 8));
            part.symmetry(Symmetry::revolution(Vec3::Y));
        }
        None => {
            part.symmetry(Symmetry::revolution_flip(Vec3::Y, Vec3::X).transformed(Affine3A::from_translation(Vec3::new(0.0, 0.5 * l, 0.0))))
        }
    }
    part
}

pub fn wrapped_bushing(rng: &mut Rng) -> Part {
    WrappedBushing::sample(rng).build(rng)
}

const WRAPPED_SIZES: [(f32, f32); 17] = [
    (6.0, 1.0),
    (8.0, 1.0),
    (10.0, 1.0),
    (12.0, 1.0),
    (14.0, 1.0),
    (15.0, 1.0),
    (16.0, 1.0),
    (18.0, 1.5),
    (20.0, 1.5),
    (22.0, 1.5),
    (25.0, 1.5),
    (28.0, 2.0),
    (30.0, 2.0),
    (35.0, 2.0),
    (40.0, 2.0),
    (45.0, 2.5),
    (50.0, 2.5),
];

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Lining {
    P10,
    P14,
    P20,
}

#[derive(Clone, Debug)]
pub struct WrappedBushing {
    pub d: f32,
    pub wall: f32,
    pub length: f32,
    pub flanged: bool,
    pub lining: Lining,
}

impl WrappedBushing {
    pub fn sample(rng: &mut Rng) -> Self {
        let (d, wall) = *rng.choose(&WRAPPED_SIZES);
        Self::sample_rest(d, wall, rng)
    }

    pub fn with_bore(d: f32, rng: &mut Rng) -> Option<Self> {
        let &(d, wall) = WRAPPED_SIZES.iter().find(|s| s.0 == d)?;
        Some(Self::sample_rest(d, wall, rng))
    }

    fn sample_rest(d: f32, wall: f32, rng: &mut Rng) -> Self {
        let length = bushing_length(rng, d);
        let flanged = rng.chance(0.3);
        let lining = match rng.below(4) {
            0 | 1 => Lining::P10,
            2 => Lining::P14,
            _ => Lining::P20,
        };
        Self { d, wall, length, flanged, lining }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        build_wrapped_bushing(self, rng)
    }

    pub fn outer_diameter(&self) -> f32 {
        (self.d + 2.0 * self.wall) * MM
    }
}

fn build_wrapped_bushing(spec: &WrappedBushing, rng: &mut Rng) -> Part {
    let WrappedBushing { d, wall, length: len, flanged, lining } = *spec;
    let (lining_name, lining_color) = match lining {
        Lining::P10 => ("PTFE lining", Vec3::splat(rng.range(&(0.04..0.08)))),
        Lining::P14 => ("lead-free PTFE lining", Vec3::new(0.09, 0.085, 0.08)),
        Lining::P20 => ("POM lining", Vec3::new(0.62, 0.52, 0.3)),
    };
    let form = if flanged { "Flanged wrapped bush" } else { "Wrapped bush" };
    let name = format!("{form} ISO 3547 {}×{}×{}, {lining_name}", d as u32, metric::decimal(d + 2.0 * wall, 1), len as u32);
    let mut part = Part::new("wrapped_bushing", name);
    let back = if rng.chance(0.75) {
        Material::metal(Vec3::new(0.7, 0.7, 0.68) * rng.range(&(0.85..1.0)), rng.range(&(0.3..0.45)))
    } else {
        finish::copper(rng)
    };
    let back = part.material(back);
    let lining = part.material(Material::plastic(lining_color, rng.range(&(0.4..0.6))));
    let (r0, s, l) = (0.5 * d * MM, wall * MM, len * MM);
    let tl = 0.28 * s;
    let (r1, r2) = (r0 + tl, r0 + s);
    let c = 0.35 * s;
    let segments = segments_for(r2).max(64);
    let gap = (rng.range(&(0.15..0.4)) * MM) / r2;
    let (a0, a1) = (0.5 * gap, TAU - 0.5 * gap);
    if flanged {
        let rf = r2 + (2.5 + 0.12 * d) * MM;
        let pts = [Vec2::new(r1, tl), Vec2::new(rf, tl), Vec2::new(rf, s), Vec2::new(r2, s), Vec2::new(r2, l), Vec2::new(r1, l)];
        let corners =
            [Corner::Sharp, Corner::Chamfer(0.3 * s), Corner::Chamfer(0.3 * s), Corner::Fillet(0.5 * s), Corner::Chamfer(c), Corner::Sharp];
        part.add(back, &revolve_arc(&rounded(&pts, &corners, true), a0, a1, segments));
        let pts = [
            Vec2::new(r0, 0.0),
            Vec2::new(rf - 0.3 * s, 0.0),
            Vec2::new(rf - 0.3 * s, tl),
            Vec2::new(r1, tl),
            Vec2::new(r1, l),
            Vec2::new(r0, l),
        ];
        let corners =
            [Corner::Fillet(0.8 * s), Corner::Sharp, Corner::Sharp, Corner::Fillet(0.5 * s), Corner::Sharp, Corner::Chamfer(0.15 * s)];
        part.add(lining, &revolve_arc(&rounded(&pts, &corners, true), a0, a1, segments));
        part.hulls(hull::ring(r0, rf, 0.0, s, 8));
        part.hulls(hull::ring(r0, r2, 0.0, l, 8));
        part.symmetry(Symmetry::none());
    } else {
        let pts = [Vec2::new(r1, 0.0), Vec2::new(r2, 0.0), Vec2::new(r2, l), Vec2::new(r1, l)];
        let corners = [Corner::Sharp, Corner::Chamfer(c), Corner::Chamfer(c), Corner::Sharp];
        part.add(back, &revolve_arc(&rounded(&pts, &corners, true), a0, a1, segments));
        let pts = [Vec2::new(r0, 0.0), Vec2::new(r1, 0.0), Vec2::new(r1, l), Vec2::new(r0, l)];
        let corners = [Corner::Chamfer(0.15 * s), Corner::Sharp, Corner::Sharp, Corner::Chamfer(0.15 * s)];
        part.add(lining, &revolve_arc(&rounded(&pts, &corners, true), a0, a1, segments));
        part.hulls(hull::ring(r0, r2, 0.0, l, 8));
        part.symmetry(flip_about_x(0.5 * l));
    }
    part
}

pub fn polymer_bushing(rng: &mut Rng) -> Part {
    PolymerBushing::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PolymerGrade {
    G300,
    J,
    W300,
    A180,
    X,
    M250,
    P210,
}

#[derive(Clone, Debug)]
pub struct PolymerBushing {
    pub d: f32,
    pub wall: f32,
    pub length: f32,
    pub flange: Option<(f32, f32)>,
    pub grade: PolymerGrade,
}

impl PolymerBushing {
    pub fn sample(rng: &mut Rng) -> Self {
        let &(d, _) = rng.choose(&BUSHINGS);
        Self::sample_rest(d, rng)
    }

    pub fn with_bore(d: f32, rng: &mut Rng) -> Option<Self> {
        (2.0..=50.0).contains(&d).then(|| Self::sample_rest(d, rng))
    }

    fn sample_rest(d: f32, rng: &mut Rng) -> Self {
        let wall = match d {
            d if d < 5.0 => 0.5,
            d if d < 21.0 => 1.0,
            d if d < 31.0 => 1.5,
            _ => 2.0,
        } * if rng.chance(0.3) { 1.5 } else { 1.0 };
        let outer = d + 2.0 * wall;
        let length = bushing_length(rng, d);
        let flanged = rng.chance(0.45);
        let grade = match rng.below(8) {
            0 | 1 => PolymerGrade::G300,
            2 => PolymerGrade::J,
            3 => PolymerGrade::W300,
            4 => PolymerGrade::A180,
            5 => PolymerGrade::X,
            6 => PolymerGrade::M250,
            _ => PolymerGrade::P210,
        };
        let flange_d = (outer + 2.0 * (wall * rng.range(&(2.0..3.0)) + 1.0)).round();
        let flange = flanged.then(|| (flange_d, (wall * rng.range(&(0.8..1.2))).max(0.6)));
        Self { d, wall, length, flange, grade }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        build_polymer_bushing(self, rng)
    }

    pub fn outer_diameter(&self) -> f32 {
        (self.d + 2.0 * self.wall) * MM
    }
}

fn build_polymer_bushing(spec: &PolymerBushing, rng: &mut Rng) -> Part {
    let PolymerBushing { d, wall, length: len, flange, grade } = *spec;
    let outer = d + 2.0 * wall;
    let (grade, color) = match grade {
        PolymerGrade::G300 => ("dark grey", Vec3::splat(rng.range(&(0.05..0.09)))),
        PolymerGrade::J => ("amber", Vec3::new(0.75, 0.55, 0.12)),
        PolymerGrade::W300 => ("yellow", Vec3::new(0.7, 0.62, 0.15)),
        PolymerGrade::A180 => ("white", Vec3::new(0.85, 0.85, 0.82)),
        PolymerGrade::X => ("black", Vec3::splat(0.02)),
        PolymerGrade::M250 => ("grey", Vec3::new(0.55, 0.52, 0.45)),
        PolymerGrade::P210 => ("ochre", Vec3::new(0.78, 0.68, 0.18)),
    };
    let name = match flange {
        Some((flange_d, _)) => {
            format!("Flanged polymer bushing {}×{}×{}, flange Ø{}, {grade}", d as u32, outer.round() as u32, len as u32, flange_d as u32)
        }
        None => format!("Polymer bushing {}×{}×{}, {grade}", d as u32, outer.round() as u32, len as u32),
    };
    let mut part = Part::new("polymer_bushing", name);
    let slot = part.material(finish::molded(rng, color));
    let (r0, r1, l) = (0.5 * d * MM, 0.5 * outer * MM, len * MM);
    let s = r1 - r0;
    let segments = segments_for(r1).max(48);
    let flange = flange.map(|(fd, ft)| (0.5 * fd * MM, ft * MM));
    part.add(slot, &revolve_closed(&sleeve_section(r0, r1, l, 0.4 * s, 0.25 * s, flange), segments));
    part.hulls(hull::ring(r0, r1, 0.0, l, 8));
    match flange {
        Some((rf, t)) => {
            part.hulls(hull::ring(r0, rf, 0.0, t, 8));
            part.symmetry(Symmetry::revolution(Vec3::Y));
        }
        None => {
            part.symmetry(Symmetry::revolution_flip(Vec3::Y, Vec3::X).transformed(Affine3A::from_translation(Vec3::new(0.0, 0.5 * l, 0.0))))
        }
    }
    part
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SeriesE {
    pub d: f32,
    pub outer: f32,
    pub b: f32,
    pub c: f32,
    pub dk: f32,
    pub head: f32,
    pub head_width: f32,
    pub female: f32,
    pub male: f32,
    pub thread: (f32, f32),
}

impl SeriesE {
    pub fn with_bore(d: f32) -> Option<Self> {
        SERIES_E.iter().find(|e| e.d == d).copied()
    }
}

const SERIES_E: [SeriesE; 12] = [
    SeriesE { d: 5.0, outer: 13.0, b: 6.0, c: 4.0, dk: 9.5, head: 18.0, head_width: 4.5, female: 27.0, male: 33.0, thread: (5.0, 0.8) },
    SeriesE { d: 6.0, outer: 14.0, b: 6.0, c: 4.0, dk: 10.0, head: 20.0, head_width: 4.5, female: 30.0, male: 36.0, thread: (6.0, 1.0) },
    SeriesE { d: 8.0, outer: 16.0, b: 8.0, c: 5.0, dk: 13.0, head: 24.0, head_width: 6.5, female: 36.0, male: 42.0, thread: (8.0, 1.25) },
    SeriesE { d: 10.0, outer: 19.0, b: 9.0, c: 6.0, dk: 16.0, head: 28.0, head_width: 7.5, female: 43.0, male: 48.0, thread: (10.0, 1.5) },
    SeriesE {
        d: 12.0,
        outer: 22.0,
        b: 10.0,
        c: 7.0,
        dk: 18.0,
        head: 32.0,
        head_width: 8.5,
        female: 50.0,
        male: 54.0,
        thread: (12.0, 1.75),
    },
    SeriesE {
        d: 15.0,
        outer: 26.0,
        b: 12.0,
        c: 9.0,
        dk: 22.0,
        head: 40.0,
        head_width: 10.5,
        female: 61.0,
        male: 63.0,
        thread: (14.0, 2.0),
    },
    SeriesE {
        d: 17.0,
        outer: 30.0,
        b: 14.0,
        c: 10.0,
        dk: 25.0,
        head: 46.0,
        head_width: 11.5,
        female: 67.0,
        male: 69.0,
        thread: (16.0, 2.0),
    },
    SeriesE {
        d: 20.0,
        outer: 35.0,
        b: 16.0,
        c: 12.0,
        dk: 29.0,
        head: 53.0,
        head_width: 13.5,
        female: 77.0,
        male: 78.0,
        thread: (20.0, 1.5),
    },
    SeriesE {
        d: 25.0,
        outer: 42.0,
        b: 20.0,
        c: 16.0,
        dk: 35.5,
        head: 64.0,
        head_width: 18.0,
        female: 94.0,
        male: 94.0,
        thread: (24.0, 2.0),
    },
    SeriesE {
        d: 30.0,
        outer: 47.0,
        b: 22.0,
        c: 18.0,
        dk: 40.7,
        head: 73.0,
        head_width: 20.0,
        female: 110.0,
        male: 110.0,
        thread: (30.0, 2.0),
    },
    SeriesE {
        d: 35.0,
        outer: 55.0,
        b: 25.0,
        c: 20.0,
        dk: 47.0,
        head: 82.0,
        head_width: 22.0,
        female: 125.0,
        male: 140.0,
        thread: (36.0, 3.0),
    },
    SeriesE {
        d: 40.0,
        outer: 62.0,
        b: 28.0,
        c: 22.0,
        dk: 53.0,
        head: 92.0,
        head_width: 24.0,
        female: 142.0,
        male: 150.0,
        thread: (39.0, 3.0),
    },
];

fn ball_ring(ri: f32, rk: f32, hb: f32, chamfer: f32) -> Vec<Vec2> {
    let face = (rk * rk - hb * hb).sqrt();
    let a = (hb / rk).asin();
    let mut pts = vec![(Vec2::new(ri, -hb), Corner::Fillet(chamfer)), (Vec2::new(face, -hb), Corner::Chamfer(0.3 * chamfer))];
    let groove = 0.06 * hb;
    pts.extend(arc(Vec2::ZERO, rk, -a, a, 28).into_iter().skip(1).take(27).map(|p| {
        let dent = (0.04 * rk) * (1.0 - (p.y / groove).powi(2)).max(0.0).sqrt();
        (p.normalize() * (rk - dent), Corner::Sharp)
    }));
    pts.extend([(Vec2::new(face, hb), Corner::Chamfer(0.3 * chamfer)), (Vec2::new(ri, hb), Corner::Fillet(chamfer))]);
    let (points, corners): (Vec<Vec2>, Vec<Corner>) = pts.into_iter().unzip();
    rounded(&points, &corners, true)
}

pub fn spherical_plain(rng: &mut Rng) -> Part {
    SphericalPlain::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct SphericalPlain {
    pub size: SeriesE,
}

impl SphericalPlain {
    pub fn sample(rng: &mut Rng) -> Self {
        Self { size: SERIES_E[rng.below(SERIES_E.len())] }
    }

    pub fn with_bore(d: f32) -> Option<Self> {
        Some(Self { size: SeriesE::with_bore(d)? })
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        build_spherical_plain(self, rng)
    }
}

fn build_spherical_plain(spec: &SphericalPlain, rng: &mut Rng) -> Part {
    let e = spec.size;
    let es = e.d >= 15.0;
    let mut part = Part::new("spherical_plain_bearing", format!("GE {}{}", e.d, if es { " ES" } else { " E" }));
    let (ri, ro, hb, hc, rk) = (0.5 * e.d * MM, 0.5 * e.outer * MM, 0.5 * e.b * MM, 0.5 * e.c * MM, 0.5 * e.dk * MM);
    let tilt = (hb / rk).asin() - (hc / rk).asin();
    let inner = part.joint("inner_ring", Joint::revolute("tilt", 0, 0, Vec3::X, Vec3::ZERO, -tilt..tilt).held());
    let inner_m = part.material_on(inner, finish::chrome(rng));
    let bore_m = part.material_on(inner, finish::ground_steel(rng, Grain::U));
    let outer_m = part.material(if rng.chance(0.75) { finish::phosphated(rng) } else { finish::ground_steel(rng, Grain::U) });
    let chamfer = (0.08 * (ro - ri)).min(0.6 * MM);
    let segments = segments_for(ro).max(64);
    let face = ((rk * rk) - hc * hc).sqrt() + 0.01 * MM;
    let a = (hc / rk).asin();
    let mut pts = vec![(Vec2::new(face, -hc), Corner::Chamfer(0.3 * chamfer)), (Vec2::new(ro, -hc), Corner::Fillet(chamfer))];
    if es {
        let (w, depth) = (0.25 * hc, 0.05 * (ro - rk));
        pts.extend([
            (Vec2::new(ro, -w), Corner::Sharp),
            (Vec2::new(ro - depth, -0.6 * w), Corner::Sharp),
            (Vec2::new(ro - depth, 0.6 * w), Corner::Sharp),
            (Vec2::new(ro, w), Corner::Sharp),
        ]);
    }
    pts.extend([(Vec2::new(ro, hc), Corner::Fillet(chamfer)), (Vec2::new(face, hc), Corner::Chamfer(0.3 * chamfer))]);
    pts.extend(arc(Vec2::ZERO, rk + 0.01 * MM, a, -a, 20).into_iter().skip(1).take(19).map(|p| (p, Corner::Sharp)));
    let (points, corners): (Vec<Vec2>, Vec<Corner>) = pts.into_iter().unzip();
    let section = rounded(&points, &corners, true);
    let split = 0.04 * MM / ro;
    part.add(outer_m, &revolve_arc(&section, split, TAU - split, segments));

    let ring = Ring { profile: ball_ring(ri, rk, hb, chamfer), ground: Box::new(move |m: Vec2| m.x < ri + 1e-7 || m.y.abs() > hb - 1e-7) };
    add_ring(&mut part, &ring, (bore_m, inner_m), segments);

    part.hulls(hull::ring(face, ro, -hc, hc, 8));
    let face_b = (rk * rk - hb * hb).sqrt();
    for (y0, y1) in [(-hb, 0.0), (0.0, hb)] {
        let (r0, r1) = (if y0 < 0.0 { face_b } else { rk }, if y1 > 0.0 { face_b } else { rk });
        for h in tapered_ring(ri, r0, y0, ri, r1, y1, 8) {
            part.hull_on(inner, h);
        }
    }
    part.symmetry(flip_about_x(0.0));
    part
}

pub fn rod_end(rng: &mut Rng) -> Part {
    RodEnd::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RodEndFinish {
    Zinc,
    YellowZinc,
    Stainless,
}

#[derive(Clone, Debug)]
pub struct RodEnd {
    pub size: SeriesE,
    pub female: bool,
    pub left: bool,
    pub lube: bool,
    pub finish: RodEndFinish,
}

impl RodEnd {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::sample_rest(SERIES_E[rng.below(SERIES_E.len() - 2)], rng)
    }

    pub fn with_bore(d: f32, rng: &mut Rng) -> Option<Self> {
        Some(Self::sample_rest(SeriesE::with_bore(d).filter(|e| e.d <= 30.0)?, rng))
    }

    fn sample_rest(size: SeriesE, rng: &mut Rng) -> Self {
        let female = rng.chance(0.55);
        let left = rng.chance(0.2);
        let lube = size.d >= 8.0 && rng.chance(0.6);
        let finish = match rng.below(10) {
            0..=5 => RodEndFinish::Zinc,
            6 | 7 => RodEndFinish::YellowZinc,
            _ => RodEndFinish::Stainless,
        };
        Self { size, female, left, lube, finish }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        build_rod_end(self, rng)
    }

    pub fn length(&self) -> f32 {
        (if self.female { self.size.female } else { self.size.male }) * MM
    }

    pub fn thread(&self) -> (f32, f32) {
        let (d, p) = self.size.thread;
        (d * MM, if self.left { -p } else { p } * MM)
    }
}

fn build_rod_end(spec: &RodEnd, rng: &mut Rng) -> Part {
    let RodEnd { size: e, female, left, lube, finish: body_finish } = *spec;
    let (finish_name, body) = match body_finish {
        RodEndFinish::Zinc => ("zinc plated", finish::zinc_plated(rng)),
        RodEndFinish::YellowZinc => ("yellow zinc", finish::yellow_zinc(rng)),
        RodEndFinish::Stainless => ("stainless", finish::stainless(rng, Grain::U)),
    };
    let (td, tp) = e.thread;
    let thread_name = if metric::size(td).is_some_and(|m| m.pitch == tp) { format!("M{td}") } else { format!("M{td}×{tp}") };
    let name = format!(
        "{} {}{} E ({}{}), {finish_name}",
        if female { "SI" } else { "SA" },
        e.d,
        if left { "L" } else { "" },
        thread_name,
        if left { " LH" } else { "" }
    );
    let mut part = Part::new("rod_end", name);
    let (ri, rk, hb) = (0.5 * e.d * MM, 0.5 * e.dk * MM, 0.5 * e.b * MM);
    let (rh, hw) = (0.5 * e.head * MM, 0.5 * e.head_width * MM);
    let tilt = (hb / rk).asin() - (hw / rk).asin();
    let eye = part.joint("eye", Joint::revolute("swivel", 0, 0, Vec3::Y, Vec3::ZERO, -PI..PI).held());
    let ball = part.joint("ball", Joint::revolute("tilt", eye, 0, Vec3::Z, Vec3::ZERO, -tilt..tilt).held());
    let eye_m = part.material_on(eye, body.clone());
    let body = part.material(body);
    let ball_m = part.material_on(ball, finish::chrome(rng));
    let segments = segments_for(rh).max(64);

    let face = (rk * rk - hw * hw).sqrt();
    let a = (hw / rk).asin();
    let mut pts = vec![
        (Vec2::new(face, -hw), Corner::Chamfer(0.04 * rk)),
        (Vec2::new(rh, -hw), Corner::Fillet(0.7 * hw)),
        (Vec2::new(rh, hw), Corner::Fillet(0.7 * hw)),
        (Vec2::new(face, hw), Corner::Chamfer(0.04 * rk)),
    ];
    pts.extend(arc(Vec2::ZERO, rk, a, -a, 16).into_iter().skip(1).take(15).map(|p| (p, Corner::Sharp)));
    let (points, corners): (Vec<Vec2>, Vec<Corner>) = pts.into_iter().unzip();
    part.add(eye_m, &revolve_closed(&rounded(&points, &corners, true), segments));
    part.add(ball_m, &revolve_closed(&ball_ring(ri, rk - 0.01 * MM, hb, 0.08 * (rk - ri)), segments));

    let to_x = Affine3A::from_mat3(Mat3::from_cols(Vec3::Y, Vec3::X, Vec3::NEG_Z));
    let length = if female { e.female } else { e.male } * MM;
    let (d_t, p_t) = (td * MM, tp * MM);
    let shank_r = if female { 0.5 * (td * 1.45).max(td + 3.0) * MM } else { 0.5 * d_t * 1.15 };
    let neck_r = shank_r.max(hw * 1.1);
    let start = 0.5 * (rk + rh);
    let flats = female.then_some((0.86 * shank_r, rh + 0.15 * length, rh + 0.4 * length));
    let thread_start = if female { length } else { length - (e.male - e.female * 0.55).max(1.6 * td) * MM };
    let chamfer = 0.08 * d_t;
    let mut profile = vec![
        Vec2::new(0.0, start),
        Vec2::new(neck_r, start),
        Vec2::new(neck_r, rh + 0.05 * length),
        Vec2::new(shank_r, rh + 0.12 * length),
    ];
    if female {
        profile.extend([Vec2::new(shank_r, length - chamfer), Vec2::new(shank_r - chamfer, length), Vec2::new(0.55 * d_t * 1.1, length)]);
    } else {
        profile.extend([Vec2::new(shank_r, thread_start - 0.6 * shank_r), Vec2::new(0.5 * d_t, thread_start)]);
    }
    let profile = crate::mesh::densify(&profile, 0.02 * length, false);
    let flat = |theta: f32, r: f32, y: f32| {
        let blend = ((y - rh - 0.03 * length) / (0.14 * length)).clamp(0.0, 1.0);
        let half_width = hw + (1.05 * neck_r - hw) * blend * blend;
        let mut r = r.min(half_width / theta.cos().abs().max(1e-3));
        if let Some((s, y0, y1)) = flats {
            let ramp = ((y - y0).min(y1 - y) / (0.05 * length)).clamp(0.0, 1.0);
            if ramp > 0.0 {
                let half = shank_r + (s - shank_r) * ramp.sqrt();
                r = r.min(half / theta.sin().abs().max(1e-3));
            }
        }
        r
    };
    let shank = radial(profile.len(), 64, false, |theta, i| {
        let p = profile[i];
        if p.x == 0.0 { p } else { Vec2::new(flat(theta, p.x, p.y), p.y) }
    });
    part.add(body, &shank.transformed(to_x));
    let pitch = if left { -p_t } else { p_t };
    if female {
        let depth = (length - rh - 0.05 * length).min(2.0 * d_t);
        let sink_r = 0.55 * d_t * 1.1;
        let sink = move |y: f32| sink_r - (length - y);
        part.add(body, &metric::internal_thread(d_t, pitch, length - depth, length, |r, y| r.max(sink(y))).transformed(to_x));
        part.add(body, &metric::annulus(0.0, 0.5 * d_t, length - depth, true, 32).transformed(to_x));
    } else {
        let major = 0.5 * d_t;
        let tip_r = metric::external_minor(d_t, p_t) - 0.1 * p_t;
        let run_out = 2.0 * p_t;
        let shaped = move |r: f32, y: f32| (major - (major - r) * ((y - thread_start) / run_out).clamp(0.0, 1.0)).min(tip_r + (length - y));
        part.add(body, &metric::external_thread(d_t, pitch, thread_start, length, shaped).transformed(to_x));
        part.add(body, &metric::annulus(0.0, tip_r, length, true, 32).transformed(to_x));
    }
    if lube {
        let nipple = part.material(nipple_finish(rng));
        let scale = if e.d >= 20.0 { 1.33 } else { 1.0 };
        let at =
            Affine3A::from_mat3_translation(Mat3::from_cols(Vec3::NEG_Y, Vec3::NEG_X, Vec3::NEG_Z), Vec3::new(-rh + 0.1 * hw, 0.0, 0.0));
        part.add(nipple, &grease_nipple(scale).transformed(at));
        let reach = grease_nipple_height(scale);
        part.hull(hull::transformed(&hull::cylinder(3.5 * MM * scale, 0.0, reach), at));
    }

    for h in hull::ring(rk * 0.9, rh, -hw, hw, 8) {
        part.hull_on(eye, h);
    }
    let face_b = (rk * rk - hb * hb).sqrt();
    for h in tapered_ring(ri, face_b, -hb, ri, rk, 0.0, 6).into_iter().chain(tapered_ring(ri, rk, 0.0, ri, face_b, hb, 6)) {
        part.hull_on(ball, h);
    }
    part.hull(hull::cuboid(Vec3::new(0.8 * rh, -hw, -neck_r), Vec3::new(rh + 0.12 * length, hw, neck_r)));
    part.hull(hull::transformed(&hull::cylinder(shank_r, rh + 0.1 * length, length), to_x));
    part.symmetry(Symmetry::cyclic(Vec3::X, 2));
    part
}
