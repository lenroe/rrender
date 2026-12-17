use std::f32::consts::{FRAC_PI_2, PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::rolling::{Boundary, Ring, add_ring, bars, sample_02_03, series_for_bore, size_02_03, sphere_outer_ring};
use super::toolkit::{barrel, polar, polar_frame, roller, tapered_ring};
use super::{Cage, MM, ground, polished, turned};
use crate::finish::{self, Grain, f0};
use crate::mesh::{Corner, Shape, area2, circle, cuboid, cylinder, plate_xz, revolve, revolve_closed, rounded, segments_for, tube};
use crate::{Joint, Part, hull};

fn ring_segments(ro: f32) -> u32 {
    (segments_for(ro) * 5 / 4).min(192) / 4 * 4
}

fn ring(pts: Vec<(Vec2, Corner)>, ground: impl Fn(Vec2) -> bool + 'static) -> Ring {
    let (points, corners): (Vec<Vec2>, Vec<Corner>) = pts.into_iter().unzip();
    let mut profile = rounded(&points, &corners, true);
    if area2(&profile) < 0.0 {
        profile.reverse();
    }
    Ring { profile, ground: Box::new(ground) }
}

fn roller_bar(half_width: f32, y0: f32, y1: f32, z0: f32, z1: f32) -> Shape {
    cuboid(Vec3::new(-half_width, y0, z0), Vec3::new(half_width, y1, z1))
}

fn roller_cage(rng: &mut Rng) -> Cage {
    match rng.below(10) {
        0..=3 => Cage::Polyamide,
        4..=6 => Cage::Brass,
        _ => Cage::Steel,
    }
}

fn roller_cage_name(cage: Cage) -> &'static str {
    match cage {
        Cage::Polyamide => "P",
        Cage::Brass => "M",
        _ => "J",
    }
}

pub fn cylindrical(rng: &mut Rng) -> Part {
    Cylindrical::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct Cylindrical {
    pub series: &'static str,
    pub code: usize,
    pub size: Boundary,
    pub wide: bool,
    pub design: &'static str,
    pub cage: Cage,
    pub alone: bool,
}

impl Cylindrical {
    pub fn sample(rng: &mut Rng) -> Self {
        let (series, code, _) = sample_02_03(rng, 0.3);
        Self::sample_rest(series, code, rng)
    }

    pub fn with_bore(d: f32, rng: &mut Rng) -> Option<Self> {
        let (series, code) = series_for_bore(rng, d, 0.3)?;
        Some(Self::sample_rest(series, code, rng))
    }

    fn sample_rest(series: &'static str, code: usize, rng: &mut Rng) -> Self {
        let mut size = size_02_03(series, code);
        let wide = rng.chance(0.25);
        if wide {
            size.width = (size.width * rng.range(&(1.28..1.36)) / MM).round() * MM;
        }
        let design = *rng.choose(&["NU", "NU", "NU", "NJ", "NJ", "N", "NUP"]);
        let cage = roller_cage(rng);
        let alone = matches!(design, "NU" | "N") && rng.chance(0.15);
        Self { series, code, size, wide, design, cage, alone }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        build_cylindrical(self, rng)
    }
}

fn build_cylindrical(spec: &Cylindrical, rng: &mut Rng) -> Part {
    let Cylindrical { series, code, size, wide, design, cage, alone } = *spec;
    let alone = alone && matches!(design, "NU" | "N");
    let cage_name = roller_cage_name(cage);
    let name = format!(
        "{design} {}{series}{code:02} EC{cage_name}{}",
        if wide { "2" } else { "" },
        if alone { if design == "NU" { ", outer ring with rollers" } else { ", inner ring with rollers" } } else { "" }
    );
    let mut part = Part::new("cylindrical_roller_bearing", name);
    let rings = (part.material(ground(rng, false)), part.material(turned(rng, false)));
    let (ri, ro, h) = (0.5 * size.d, 0.5 * size.outer, 0.5 * size.width);
    let section = ro - ri;
    let rw = 0.5 * section * rng.range(&(0.46..0.52));
    let rm = 0.5 * (ri + ro);
    let lw = (2.0 * rw * rng.range(&(1.0..1.12))).min(2.0 * h * 0.7);
    let gap = 0.03 * lw;
    let rib = rw * rng.range(&(0.5..0.6));
    let c = (size.chamfer * 1.3).min(0.2 * (ro - rm - rw));
    let (race_o, race_i) = (rm + rw, rm - rw);
    let face = 0.5 * lw + gap;
    let segments = ring_segments(ro);
    let outer_ribs = matches!(design, "NU" | "NJ" | "NUP");
    let inner_ribs: (bool, bool) = match design {
        "N" | "NUP" => (true, true),
        "NJ" => (false, true),
        _ => (false, false),
    };

    if !(alone && design == "N") {
        let pts = if outer_ribs {
            vec![
                (Vec2::new(ro, -h), Corner::Fillet(c)),
                (Vec2::new(ro, h), Corner::Fillet(c)),
                (Vec2::new(race_o - rib, h), Corner::Chamfer(0.5 * c)),
                (Vec2::new(race_o - rib, face), Corner::Chamfer(0.08 * rw)),
                (Vec2::new(race_o, face), Corner::Fillet(0.05 * rw)),
                (Vec2::new(race_o, -face), Corner::Fillet(0.05 * rw)),
                (Vec2::new(race_o - rib, -face), Corner::Chamfer(0.08 * rw)),
                (Vec2::new(race_o - rib, -h), Corner::Chamfer(0.5 * c)),
            ]
        } else {
            vec![
                (Vec2::new(ro, -h), Corner::Fillet(c)),
                (Vec2::new(ro, h), Corner::Fillet(c)),
                (Vec2::new(race_o, h), Corner::Chamfer(c)),
                (Vec2::new(race_o, -h), Corner::Chamfer(c)),
            ]
        };
        let ground = move |m: Vec2| m.x > ro - 1e-7 || (m.y.abs() > h - 1e-7 && m.x < ro - c) || (m.x > race_o - 1e-7 && m.x < ro - c);
        add_ring(&mut part, &ring(pts, ground), rings, segments);
    }
    if !(alone && design == "NU") {
        let mut pts = vec![(Vec2::new(ri, -h), Corner::Fillet(c))];
        if inner_ribs.1 {
            pts.extend([
                (Vec2::new(race_i + rib, -h), Corner::Chamfer(0.5 * c)),
                (Vec2::new(race_i + rib, -face), Corner::Chamfer(0.08 * rw)),
                (Vec2::new(race_i, -face), Corner::Fillet(0.05 * rw)),
            ]);
        } else {
            pts.push((Vec2::new(race_i, -h), Corner::Chamfer(c)));
        }
        if inner_ribs.0 {
            pts.extend([
                (Vec2::new(race_i, face), Corner::Fillet(0.05 * rw)),
                (Vec2::new(race_i + rib, face), Corner::Chamfer(0.08 * rw)),
                (Vec2::new(race_i + rib, h), Corner::Chamfer(0.5 * c)),
            ]);
        } else {
            pts.push((Vec2::new(race_i, h), Corner::Chamfer(c)));
        }
        pts.push((Vec2::new(ri, h), Corner::Fillet(c)));
        let ground = move |m: Vec2| m.x < ri + 1e-7 || (m.y.abs() > h - 1e-7 && m.x > ri + c) || (m.x < race_i + 1e-7 && m.x > ri + c);
        add_ring(&mut part, &ring(pts, ground), rings, segments);
    }

    let n = ((TAU * rm / (2.0 * rw * rng.range(&(1.2..1.3)))) as u32).max(8);
    let pitch = TAU / n as f32;
    let rollers = part.material(polished(rng, false));
    let one = roller(rw, rw, -0.5 * lw, 0.5 * lw, 0.12 * rw, segments_for(rw).max(24));
    for k in 0..n {
        part.add(rollers, &one.clone().transformed(Affine3A::from_translation(super::toolkit::polar(rm, pitch * k as f32, 0.0))));
    }
    let cage_m = part.material(cage.material(rng));
    let band = if cage == Cage::Steel { 0.18 * rw } else { 0.34 * rw };
    let (c0, c1) = (rm - band, rm + band);
    let reach = (h - 0.04 * lw).min(face + if cage == Cage::Steel { 0.1 } else { 0.22 } * lw);
    let edge = 0.1 * (c1 - c0);
    part.add(cage_m, &tube(c0, c1, face, reach, edge, segments));
    part.add(cage_m, &tube(c0, c1, -reach, -face, edge, segments));
    let half_width = 0.5 * pitch * rm - 1.03 * rw;
    part.add(cage_m, &bars(&roller_bar(half_width, -face - 0.01 * lw, face + 0.01 * lw, c0, c1), n, 0.5 * pitch, polar_frame));

    let inner = if alone && design == "NU" { race_i } else { ri };
    let outer = if alone && design == "N" { race_o } else { ro };
    part.hulls(hull::ring(inner, outer, -h, h, 8));
    part.symmetry(if design == "NJ" { Symmetry::cyclic(Vec3::Y, n) } else { Symmetry::dihedral(Vec3::Y, n, Vec3::X) });
    part
}

pub fn tapered(rng: &mut Rng) -> Part {
    Tapered::sample(rng).build(rng)
}

const TAPERED_SIZES: [(&str, f32, f32, f32, f32, f32); 24] = [
    ("30203", 17.0, 40.0, 13.25, 12.0, 11.0),
    ("30204", 20.0, 47.0, 15.25, 14.0, 12.0),
    ("30205", 25.0, 52.0, 16.25, 15.0, 13.0),
    ("30206", 30.0, 62.0, 17.25, 16.0, 14.0),
    ("30207", 35.0, 72.0, 18.25, 17.0, 15.0),
    ("30208", 40.0, 80.0, 19.75, 18.0, 16.0),
    ("30209", 45.0, 85.0, 20.75, 19.0, 16.0),
    ("30210", 50.0, 90.0, 21.75, 20.0, 17.0),
    ("30211", 55.0, 100.0, 22.75, 21.0, 18.0),
    ("30212", 60.0, 110.0, 23.75, 22.0, 19.0),
    ("30304", 20.0, 52.0, 16.25, 15.0, 13.0),
    ("30305", 25.0, 62.0, 18.25, 17.0, 15.0),
    ("30306", 30.0, 72.0, 20.75, 19.0, 16.0),
    ("30307", 35.0, 80.0, 22.75, 21.0, 18.0),
    ("30308", 40.0, 90.0, 25.25, 23.0, 20.0),
    ("32005 X", 25.0, 47.0, 15.0, 15.0, 11.5),
    ("32006 X", 30.0, 55.0, 17.0, 17.0, 13.0),
    ("32008 X", 40.0, 68.0, 19.0, 19.0, 14.5),
    ("32010 X", 50.0, 80.0, 20.0, 20.0, 15.5),
    ("32205", 25.0, 52.0, 19.25, 18.0, 16.0),
    ("32206", 30.0, 62.0, 21.25, 20.0, 17.0),
    ("32208", 40.0, 80.0, 24.75, 23.0, 19.0),
    ("32210", 50.0, 90.0, 24.75, 23.0, 19.0),
    ("32305", 25.0, 62.0, 25.25, 24.0, 20.0),
];

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TaperedPiece {
    Complete,
    Cone,
    Cup,
}

#[derive(Clone, Debug)]
pub struct Tapered {
    pub designation: &'static str,
    pub d: f32,
    pub outer: f32,
    pub t: f32,
    pub b: f32,
    pub c: f32,
    pub piece: TaperedPiece,
}

impl Tapered {
    pub fn sample(rng: &mut Rng) -> Self {
        let row = *rng.choose(&TAPERED_SIZES);
        Self::from_row(row, rng)
    }

    pub fn with_bore(d: f32, rng: &mut Rng) -> Option<Self> {
        let rows: Vec<_> = TAPERED_SIZES.iter().filter(|r| r.1 == d).copied().collect();
        let row = *rows.get(rng.below(rows.len().max(1)))?;
        Some(Self { piece: TaperedPiece::Complete, ..Self::from_row(row, rng) })
    }

    pub fn designated(designation: &str, rng: &mut Rng) -> Option<Self> {
        let row = *TAPERED_SIZES.iter().find(|r| r.0 == designation)?;
        Some(Self { piece: TaperedPiece::Complete, ..Self::from_row(row, rng) })
    }

    fn from_row((designation, d, outer, t, b, c): (&'static str, f32, f32, f32, f32, f32), rng: &mut Rng) -> Self {
        let piece = match rng.below(20) {
            0..=12 => TaperedPiece::Complete,
            13..=16 => TaperedPiece::Cone,
            _ => TaperedPiece::Cup,
        };
        Self { designation, d, outer, t, b, c, piece }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        build_tapered(self, rng)
    }

    pub fn boundary(&self) -> Boundary {
        Boundary::mm(self.d, self.outer, self.t)
    }
}

fn build_tapered(spec: &Tapered, rng: &mut Rng) -> Part {
    let Tapered { designation, d, outer, t: t_total, b: b_cone, c: c_cup, piece } = *spec;
    let what = piece as usize;
    let suffix = *rng.choose(&[" J2/Q", " J2", "", " A"]);
    let name = format!("{designation}{suffix}{}", ["", ", cone (inner ring assembly)", ", cup (outer ring)"][what]);
    let mut part = Part::new("tapered_roller_bearing", name);
    let rings = (part.material(ground(rng, false)), part.material(turned(rng, false)));
    let (ri, ro) = (0.5 * d * MM, 0.5 * outer * MM);
    let (tt, bb, cc) = (t_total * MM, b_cone * MM, c_cup * MM);
    let section = ro - ri;
    let chamfer = Boundary::mm(d, outer, b_cone).chamfer * 1.2;
    let alpha = rng.range(&(11.0f32..16.0)).to_radians();
    let rw = 0.5 * section * rng.range(&(0.38..0.43));
    let rm = 0.5 * (ri + ro) + 0.03 * section;
    let mut gamma = 0.03f32;
    for _ in 0..5 {
        gamma = (rw * ((alpha - gamma).sin() / rm)).atan();
    }
    let phi = alpha - gamma;
    let sm = rm / phi.sin();
    let lw = 0.8 * cc / phi.cos();
    let ym = 0.53 * cc;
    let apex = Vec2::new(0.0, ym - sm * phi.cos());
    let (u, nrm) = (Vec2::new(phi.sin(), phi.cos()), Vec2::new(phi.cos(), -phi.sin()));
    let at = |s: f32, o: f32| apex + u * s + nrm * o;
    let radius = |s: f32| s * gamma.tan();
    let (s0, s1) = (sm - 0.5 * lw, sm + 0.5 * lw);
    let g = 0.025 * lw;
    let top = s1 + g + 0.2 * lw;
    let segments = ring_segments(ro);

    let race_r = move |y: f32| (y - apex.y) * alpha.tan();
    let (r_back, r_front) = (race_r(0.0), race_r(cc));
    if what != 1 {
        let cup = vec![
            (Vec2::new(r_back, 0.0), Corner::Chamfer(0.4 * chamfer)),
            (Vec2::new(ro, 0.0), Corner::Fillet(chamfer)),
            (Vec2::new(ro, cc), Corner::Fillet(chamfer)),
            (Vec2::new(r_front, cc), Corner::Chamfer(0.4 * chamfer)),
        ];
        let ground = move |m: Vec2| m.x > ro - 1e-7 || m.y < 1e-7 || m.y > cc - 1e-7 || (m.x - race_r(m.y)).abs() < 1e-6;
        add_ring(&mut part, &ring(cup, ground), rings, segments);
    }
    let yb = tt - bb;
    let q0 = at(s0 - g, -radius(s0 - g));
    let q0_top = q0 + nrm * (0.45 * rw);
    let q1 = at(s1 + g, -radius(s1 + g));
    let q1_top = q1 + nrm * (0.85 * rw);
    if what != 2 {
        let cone = vec![
            (Vec2::new(ri, yb), Corner::Fillet(chamfer)),
            (Vec2::new(q0_top.x, yb), Corner::Chamfer(0.3 * chamfer)),
            (q0_top, Corner::Chamfer(0.06 * rw)),
            (q0, Corner::Sharp),
            (q1, Corner::Sharp),
            (q1_top, Corner::Chamfer(0.06 * rw)),
            (Vec2::new(q1_top.x, tt), Corner::Chamfer(0.4 * chamfer)),
            (Vec2::new(ri, tt), Corner::Fillet(chamfer)),
        ];
        let (race0, race1) = (q0, q1);
        let ground = move |m: Vec2| {
            let along = (race1 - race0).normalize();
            let off = (m - race0).perp_dot(along).abs();
            m.x < ri + 1e-7 || (m.y - yb).abs() < 1e-7 || (m.y - tt).abs() < 1e-7 || off < 1e-6
        };
        add_ring(&mut part, &ring(cone, ground), rings, segments);

        let frame =
            |theta: f32| polar_frame(theta) * Affine3A::from_translation(Vec3::new(0.0, apex.y, 0.0)) * Affine3A::from_rotation_x(phi);
        let n = ((TAU * rm / (2.0 * rw * rng.range(&(1.12..1.2)))) as u32).max(10);
        let pitch = TAU / n as f32;
        let rollers = part.material(polished(rng, false));
        let one = roller(radius(s0), radius(s1), s0, s1, 0.14 * rw, segments_for(rw).max(24));
        for k in 0..n {
            part.add(rollers, &one.clone().transformed(frame(pitch * k as f32)));
        }
        let cage_m = part.material(Cage::Steel.material(rng));
        let (oc, t) = (0.72 * rw, 0.13 * rw);
        let r_small = radius(s0);
        let gap_half = 0.5 * pitch * at(s0, oc).x - (r_small * r_small - oc * oc).max(0.0).sqrt();
        part.add(cage_m, &bars(&roller_bar(0.75 * gap_half, s0 - g - t, top, oc - 0.5 * t, oc + 0.5 * t), n, 0.5 * pitch, frame));
        let band = |s: [f32; 2], o: [f32; 2]| -> Vec<Vec2> { vec![at(s[0], o[0]), at(s[1], o[0]), at(s[1], o[1]), at(s[0], o[1])] };
        let mut large = band([s1 + g, top], [oc - 0.5 * t, oc + 0.5 * t]);
        let mut small = band([s0 - g - t, s0 - g], [-0.2 * rw, oc + 0.5 * t]);
        for b in [&mut large, &mut small] {
            if area2(b) < 0.0 {
                b.reverse();
            }
        }
        part.add(cage_m, &revolve_closed(&large, segments));
        part.add(cage_m, &revolve_closed(&small, segments));
        part.symmetry(Symmetry::cyclic(Vec3::Y, n));
    } else {
        part.symmetry(Symmetry::revolution(Vec3::Y));
    }

    match what {
        0 => {
            part.hulls(tapered_ring(r_back, ro, 0.0, r_front, ro, cc, 8));
            part.hulls(tapered_ring(ri, q0_top.x.max(r_back), yb, ri, q1_top.x.max(r_front), tt, 8));
        }
        1 => {
            let outer_low = at(s0, 0.0).x + radius(s0) + 0.2 * rw;
            let outer_high = at(top, 0.72 * rw).x.max(q1_top.x);
            part.hulls(tapered_ring(ri, outer_low, yb, ri, outer_high, tt, 8));
        }
        _ => part.hulls(tapered_ring(r_back, ro, 0.0, r_front, ro, cc, 8)),
    }
    part
}

pub fn spherical_roller(rng: &mut Rng) -> Part {
    SphericalRoller::sample(rng).build(rng)
}

const SPHERICAL_SIZES: [(&str, f32, f32, f32); 20] = [
    ("22205", 25.0, 52.0, 18.0),
    ("22206", 30.0, 62.0, 20.0),
    ("22207", 35.0, 72.0, 23.0),
    ("22208", 40.0, 80.0, 23.0),
    ("22209", 45.0, 85.0, 23.0),
    ("22210", 50.0, 90.0, 23.0),
    ("22211", 55.0, 100.0, 25.0),
    ("22212", 60.0, 110.0, 28.0),
    ("22213", 65.0, 120.0, 31.0),
    ("22214", 70.0, 125.0, 31.0),
    ("22215", 75.0, 130.0, 31.0),
    ("22216", 80.0, 140.0, 33.0),
    ("22308", 40.0, 90.0, 33.0),
    ("22309", 45.0, 100.0, 36.0),
    ("22310", 50.0, 110.0, 40.0),
    ("22312", 60.0, 130.0, 46.0),
    ("21305", 25.0, 62.0, 17.0),
    ("21307", 35.0, 80.0, 21.0),
    ("21308", 40.0, 90.0, 23.0),
    ("21310", 50.0, 110.0, 27.0),
];

#[derive(Clone, Debug)]
pub struct SphericalRoller {
    pub designation: &'static str,
    pub size: Boundary,
    pub brass: bool,
    pub groove: bool,
}

impl SphericalRoller {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::from_row(*rng.choose(&SPHERICAL_SIZES), rng)
    }

    pub fn with_bore(d: f32, rng: &mut Rng) -> Option<Self> {
        let rows: Vec<_> = SPHERICAL_SIZES.iter().filter(|r| r.1 == d).copied().collect();
        let row = *rows.get(rng.below(rows.len().max(1)))?;
        Some(Self::from_row(row, rng))
    }

    fn from_row((designation, d, outer, width): (&'static str, f32, f32, f32), rng: &mut Rng) -> Self {
        let brass = rng.chance(0.35);
        Self { designation, size: Boundary::mm(d, outer, width), brass, groove: rng.chance(0.7) }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        build_spherical_roller(self, rng)
    }
}

fn build_spherical_roller(spec: &SphericalRoller, rng: &mut Rng) -> Part {
    let SphericalRoller { designation, size, brass, groove } = *spec;
    let name = format!("{designation} {}{}", if brass { "CA" } else { "E" }, if groove { " W33" } else { "" });
    let mut part = Part::new("spherical_roller_bearing", name);
    let rings = (part.material(ground(rng, false)), part.material(turned(rng, false)));
    let (ri, ro, h) = (0.5 * size.d, 0.5 * size.outer, 0.5 * size.width);
    let section = ro - ri;
    let rw = section * rng.range(&(0.23..0.26));
    let sphere = ro - section * rng.range(&(0.17..0.2));
    let rho_c = sphere - rw;
    let beta = (h * rng.range(&(0.46..0.5)) / rho_c).asin();
    let center = Vec2::new(rho_c * beta.cos(), rho_c * beta.sin());
    let (axis, out) = (Vec2::new(-beta.sin(), beta.cos()), Vec2::new(beta.cos(), beta.sin()));
    let half = h * rng.range(&(0.34..0.37));
    let radius = move |t: f32| (sphere * sphere - t * t).max(0.0).sqrt() - rho_c;
    let chamfer = (size.chamfer * 1.2).min(0.2 * (ro - sphere));
    let segments = ring_segments(ro);
    let groove_size = groove.then_some((0.4 * h, 0.035 * section));
    add_ring(&mut part, &sphere_outer_ring(ro, h, chamfer, sphere, groove_size), rings, segments);
    let swivel = ((h - 0.5 * rw) / rho_c).clamp(0.0, 1.0).asin() - beta;
    let inner_link = part.joint("inner_ring", Joint::revolute("swivel", 0, 0, Vec3::X, Vec3::ZERO, -swivel..swivel));
    let rings = (
        part.material_on(inner_link, part.pieces[rings.0].material.clone()),
        part.material_on(inner_link, part.pieces[rings.1].material.clone()),
    );

    let g = 0.04 * half;
    let inner_line = |t: f32| center + axis * t - out * radius(t.clamp(-half, half));
    let lip = 0.3 * rw;
    let upper: Vec<Vec2> = (0..=16).map(|k| inner_line(-half + 2.0 * half * k as f32 / 16.0)).collect();
    let lip_root = inner_line(half + g);
    let lip_top = lip_root + out * lip;
    let mid = upper[0];
    let mut pts = vec![(Vec2::new(ri, -h), Corner::Fillet(chamfer))];
    let mirror = |p: Vec2| Vec2::new(p.x, -p.y);
    pts.push((Vec2::new(lip_top.x, -h), Corner::Chamfer(0.3 * chamfer)));
    pts.push((mirror(lip_top), Corner::Chamfer(0.05 * rw)));
    pts.push((mirror(lip_root), Corner::Sharp));
    pts.extend(upper.iter().rev().map(|&p| (mirror(p), Corner::Sharp)));
    pts.extend([(Vec2::new(mid.x - 0.02 * rw, -0.5 * mid.y), Corner::Sharp), (Vec2::new(mid.x - 0.02 * rw, 0.5 * mid.y), Corner::Sharp)]);
    pts.extend(upper.iter().map(|&p| (p, Corner::Sharp)));
    pts.extend([
        (lip_root, Corner::Sharp),
        (lip_top, Corner::Chamfer(0.05 * rw)),
        (Vec2::new(lip_top.x, h), Corner::Chamfer(0.3 * chamfer)),
    ]);
    pts.push((Vec2::new(ri, h), Corner::Fillet(chamfer)));
    let lip_x = lip_top.x;
    let ground = move |m: Vec2| {
        m.x < ri + 1e-7
            || (m.y.abs() > h - 1e-7 && m.x < lip_x - chamfer)
            || (m.x > ri + chamfer && m.x < lip_x - 1e-7 && m.y.abs() < h - 1e-7)
    };
    add_ring(&mut part, &ring(pts, ground), rings, segments);
    let gr = (mid.x - 0.02 * rw, mid.x + 0.42 * rw);
    let guide = part.material_on(inner_link, turned(rng, false));
    part.add(guide, &tube(gr.0, gr.1, -0.8 * mid.y, 0.8 * mid.y, 0.06 * rw, segments));

    let n = ((TAU * center.x / (2.0 * rw * rng.range(&(1.14..1.22)))) as u32).max(10);
    let pitch = TAU / n as f32;
    let flip = Affine3A::from_scale(Vec3::new(1.0, -1.0, 1.0));
    let frame =
        |theta: f32| polar_frame(theta) * Affine3A::from_translation(Vec3::new(0.0, center.y, center.x)) * Affine3A::from_rotation_x(-beta);
    let rollers = part.material_on(inner_link, polished(rng, false));
    let one = barrel(half, 0.12 * rw, segments_for(rw).max(24), radius);
    for k in 0..n {
        let theta = pitch * k as f32;
        part.add(rollers, &one.clone().transformed(frame(theta)));
        part.add(rollers, &one.clone().transformed(flip * frame(theta)));
    }
    let cage = if brass { Cage::Brass } else { Cage::Steel };
    let cage_m = part.material_on(inner_link, cage.material(rng));
    let (oc, t) = (0.55 * rw, if brass { 0.3 * rw } else { 0.14 * rw });
    let reach_face = |s: f32, o: f32| center.y + s * beta.cos() + o * beta.sin();
    let mut wr = 0.35 * rw;
    while wr > 0.12 * rw && reach_face(half + g + wr, oc + 0.5 * t) > 0.97 * h {
        wr *= 0.85;
    }
    let ring_inner = if brass { -0.3 * rw } else { oc - 0.5 * t };
    let gap_half = 0.5 * pitch * (center + out * oc).x - (rw * rw - oc * oc).max(0.0).sqrt();
    let bar = roller_bar(0.75 * gap_half, -half - g, half + g + wr, oc - 0.5 * t, oc + 0.5 * t);
    let section_at = |s: f32, o: f32| center + axis * s + out * o;
    let mut band = vec![
        section_at(half + g, ring_inner),
        section_at(half + g + wr, ring_inner),
        section_at(half + g + wr, oc + 0.5 * t),
        section_at(half + g, oc + 0.5 * t),
    ];
    if area2(&band) < 0.0 {
        band.reverse();
    }
    let end_ring = revolve_closed(&band, segments);
    part.add(cage_m, &bars(&bar, n, 0.5 * pitch, frame));
    part.add(cage_m, &end_ring);
    part.add(cage_m, &bars(&bar, n, 0.5 * pitch, |a| flip * frame(a)));
    part.add(cage_m, &end_ring.transformed(flip));

    part.hulls(hull::ring((sphere * sphere - h * h).max(0.0).sqrt(), ro, -h, h, 8));
    for p in hull::ring(ri, center.x, -h, h, 8) {
        part.hull_on(inner_link, p);
    }
    part.symmetry(Symmetry::dihedral(Vec3::Y, n, Vec3::X));
    part
}

fn drawn_steel(rng: &mut Rng) -> Material {
    finish::grained(Material::metal(f0::STEEL * rng.range(&(0.78..0.9)), rng.range(&(0.22..0.36))), Grain::U, 0.4)
}

pub fn needle(rng: &mut Rng) -> Part {
    Needle::sample(rng).build(rng)
}

const NEEDLE_CUPS: [(f32, f32, f32); 21] = [
    (3.0, 6.5, 6.0),
    (4.0, 8.0, 8.0),
    (5.0, 9.0, 9.0),
    (6.0, 10.0, 8.0),
    (7.0, 11.0, 9.0),
    (8.0, 12.0, 10.0),
    (10.0, 14.0, 10.0),
    (10.0, 14.0, 12.0),
    (12.0, 18.0, 10.0),
    (14.0, 20.0, 12.0),
    (15.0, 21.0, 12.0),
    (16.0, 22.0, 12.0),
    (20.0, 26.0, 10.0),
    (20.0, 26.0, 16.0),
    (20.0, 26.0, 20.0),
    (25.0, 32.0, 16.0),
    (25.0, 32.0, 20.0),
    (30.0, 37.0, 16.0),
    (30.0, 37.0, 20.0),
    (35.0, 42.0, 20.0),
    (40.0, 47.0, 20.0),
];
const NEEDLE_MACHINED: [(f32, f32, f32); 16] = [
    (10.0, 17.0, 16.0),
    (12.0, 19.0, 16.0),
    (14.0, 22.0, 16.0),
    (15.0, 23.0, 16.0),
    (16.0, 24.0, 16.0),
    (18.0, 26.0, 16.0),
    (20.0, 28.0, 18.0),
    (22.0, 30.0, 20.0),
    (25.0, 33.0, 20.0),
    (28.0, 37.0, 20.0),
    (30.0, 40.0, 20.0),
    (35.0, 45.0, 20.0),
    (40.0, 50.0, 22.0),
    (45.0, 55.0, 22.0),
    (50.0, 62.0, 25.0),
    (32.0, 42.0, 20.0),
];
const NEEDLE_NA49: [(&str, f32, f32, f32); 11] = [
    ("NA4900", 10.0, 22.0, 13.0),
    ("NA4901", 12.0, 24.0, 13.0),
    ("NA4902", 15.0, 28.0, 13.0),
    ("NA4903", 17.0, 30.0, 13.0),
    ("NA4904", 20.0, 37.0, 17.0),
    ("NA4905", 25.0, 42.0, 17.0),
    ("NA4906", 30.0, 47.0, 17.0),
    ("NA4907", 35.0, 55.0, 20.0),
    ("NA4908", 40.0, 62.0, 22.0),
    ("NA4909", 45.0, 68.0, 22.0),
    ("NA4910", 50.0, 72.0, 22.0),
];
const NEEDLE_CAGES: [(f32, f32, f32); 14] = [
    (10.0, 13.0, 10.0),
    (12.0, 15.0, 10.0),
    (15.0, 19.0, 13.0),
    (16.0, 20.0, 10.0),
    (20.0, 24.0, 10.0),
    (20.0, 26.0, 13.0),
    (25.0, 29.0, 13.0),
    (25.0, 30.0, 17.0),
    (30.0, 35.0, 13.0),
    (30.0, 35.0, 20.0),
    (35.0, 40.0, 13.0),
    (40.0, 45.0, 17.0),
    (45.0, 50.0, 17.0),
    (50.0, 55.0, 20.0),
];

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum NeedleStyle {
    Hk,
    Bk,
    Nk,
    Na,
    K,
}

impl NeedleStyle {
    fn name(self) -> &'static str {
        match self {
            NeedleStyle::Hk => "HK",
            NeedleStyle::Bk => "BK",
            NeedleStyle::Nk => "NK",
            NeedleStyle::Na => "NA",
            NeedleStyle::K => "K",
        }
    }

    fn rows(self) -> Vec<(String, f32, f32, f32, Option<f32>)> {
        match self {
            NeedleStyle::Hk | NeedleStyle::Bk => NEEDLE_CUPS
                .iter()
                .map(|&(fw, outer, c)| (format!("{}{:02}{:02}", self.name(), fw as u32, c as u32), fw, outer, c, None))
                .collect(),
            NeedleStyle::Nk => {
                NEEDLE_MACHINED.iter().map(|&(fw, outer, c)| (format!("NK {}/{}", fw as u32, c as u32), fw, outer, c, None)).collect()
            }
            NeedleStyle::Na => NEEDLE_NA49
                .iter()
                .map(|&(name, d, outer, b)| (name.to_string(), (d + 0.29 * (outer - d)).round(), outer, b, Some(d)))
                .collect(),
            NeedleStyle::K => {
                NEEDLE_CAGES.iter().map(|&(fw, ew, b)| (format!("K {}×{}×{}", fw as u32, ew as u32, b as u32), fw, ew, b, None)).collect()
            }
        }
    }
}

#[derive(Clone, Debug)]
pub struct Needle {
    pub style: NeedleStyle,
    pub designation: String,
    pub fw: f32,
    pub outer: f32,
    pub width: f32,
    pub bore: Option<f32>,
    pub cage: Cage,
}

impl Needle {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = match rng.below(20) {
            0..=7 => NeedleStyle::Hk,
            8..=9 => NeedleStyle::Bk,
            10..=12 => NeedleStyle::Nk,
            13..=16 => NeedleStyle::Na,
            _ => NeedleStyle::K,
        };
        let rows = style.rows();
        let row = rows[rng.below(rows.len())].clone();
        Self::from_row(style, row, rng)
    }

    pub fn for_shaft(style: NeedleStyle, d: f32, rng: &mut Rng) -> Option<Self> {
        let rows: Vec<_> = style.rows().into_iter().filter(|r| r.4.unwrap_or(r.1) == d).collect();
        let row = rows.get(rng.below(rows.len().max(1)))?.clone();
        Some(Self::from_row(style, row, rng))
    }

    fn from_row(style: NeedleStyle, row: (String, f32, f32, f32, Option<f32>), rng: &mut Rng) -> Self {
        let (designation, fw, outer, width, bore) = row;
        let cage = if style == NeedleStyle::K || rng.chance(0.7) { Cage::Steel } else { Cage::Polyamide };
        Self { style, designation, fw, outer, width, bore, cage }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        build_needle(self, rng)
    }

    pub fn shaft_diameter(&self) -> f32 {
        self.bore.unwrap_or(self.fw) * MM
    }
}

fn build_needle(spec: &Needle, rng: &mut Rng) -> Part {
    let style = spec.style.name();
    let (fw, outer, width, bore, cage) = (spec.fw, spec.outer, spec.width, spec.bore, spec.cage);
    let mut part = Part::new("needle_roller_bearing", spec.designation.clone());
    let (rf, ro, h) = (0.5 * fw * MM, 0.5 * outer * MM, 0.5 * width * MM);
    let radial = ro - rf;
    let dn = match style {
        "HK" | "BK" => 0.64 * radial,
        "K" => radial,
        _ => 0.52 * radial,
    } * rng.range(&(0.97..1.0));
    let rn = rf + 0.5 * dn;
    let segments = ring_segments(ro);
    let shell = radial - dn - 0.02 * radial;
    let wall = match style {
        "HK" | "BK" => shell + 0.02 * h,
        "K" => 0.0,
        _ => 0.28 * h,
    };
    let avail = h - wall;
    let start = avail - if style == "K" { 0.2 } else { 0.14 } * h;
    let ln = 2.0 * (start - 0.02 * avail);
    match style {
        "HK" | "BK" => {
            let cup = part.material(drawn_steel(rng));
            let ts = shell;
            let lip = rf + 0.42 * dn;
            let closed = style == "BK";
            let mut pts = vec![(Vec2::new(ro, -h), Corner::Fillet(0.9 * ts)), (Vec2::new(ro, h), Corner::Fillet(0.9 * ts))];
            if closed {
                pts.insert(0, (Vec2::new(0.0, -h), Corner::Sharp));
            }
            pts.extend([
                (Vec2::new(lip, h), Corner::Fillet(0.2 * ts)),
                (Vec2::new(lip, h - ts), Corner::Fillet(0.2 * ts)),
                (Vec2::new(ro - ts, h - ts), Corner::Fillet(0.3 * ts)),
            ]);
            if closed {
                pts.extend([(Vec2::new(ro - ts, -h + ts), Corner::Fillet(0.3 * ts)), (Vec2::new(0.0, -h + ts), Corner::Sharp)]);
                let (points, corners): (Vec<Vec2>, Vec<Corner>) = pts.into_iter().unzip();
                part.add(cup, &revolve(&rounded(&points, &corners, false), segments));
            } else {
                pts.extend([
                    (Vec2::new(ro - ts, -h + ts), Corner::Fillet(0.3 * ts)),
                    (Vec2::new(lip, -h + ts), Corner::Fillet(0.2 * ts)),
                    (Vec2::new(lip, -h), Corner::Fillet(0.2 * ts)),
                ]);
                let (points, corners): (Vec<Vec2>, Vec<Corner>) = pts.into_iter().unzip();
                let mut profile = rounded(&points, &corners, true);
                if area2(&profile) < 0.0 {
                    profile.reverse();
                }
                part.add(cup, &revolve_closed(&profile, segments));
            }
            part.hulls(hull::ring(lip, ro, -h, h, 8));
            if closed {
                part.hull(hull::cylinder(ro, -h, -h + ts));
            }
        }
        "NK" | "NA" => {
            let rings = (part.material(ground(rng, false)), part.material(turned(rng, false)));
            let c = (Boundary::mm(fw, outer, width).chamfer).min(0.25 * (radial - dn));
            let race = rn + 0.5 * dn + 0.01 * dn;
            let rib = rf + 0.55 * dn;
            let face = avail;
            let (gw, gd) = (0.18 * 2.0 * h, 0.06 * (ro - race));
            let pts = vec![
                (Vec2::new(rib, -h), Corner::Chamfer(0.5 * c)),
                (Vec2::new(ro, -h), Corner::Fillet(c)),
                (Vec2::new(ro, -0.5 * gw), Corner::Chamfer(0.3 * gd)),
                (Vec2::new(ro - gd, -0.4 * gw), Corner::Fillet(0.3 * gd)),
                (Vec2::new(ro - gd, 0.4 * gw), Corner::Fillet(0.3 * gd)),
                (Vec2::new(ro, 0.5 * gw), Corner::Chamfer(0.3 * gd)),
                (Vec2::new(ro, h), Corner::Fillet(c)),
                (Vec2::new(rib, h), Corner::Chamfer(0.5 * c)),
                (Vec2::new(rib, face), Corner::Chamfer(0.1 * dn)),
                (Vec2::new(race, face), Corner::Sharp),
                (Vec2::new(race, -face), Corner::Sharp),
                (Vec2::new(rib, -face), Corner::Chamfer(0.1 * dn)),
            ];
            let ground = move |m: Vec2| m.x > ro - 1e-7 || (m.y.abs() > h - 1e-7 && m.x > rib + c);
            add_ring(&mut part, &ring(pts, ground), rings, segments);
            if let Some(d) = bore {
                let r_in = 0.5 * d * MM;
                let ci = 0.3 * c;
                let pts = vec![
                    (Vec2::new(r_in, -h), Corner::Fillet(c)),
                    (Vec2::new(rf, -h), Corner::Chamfer(ci)),
                    (Vec2::new(rf, h), Corner::Chamfer(ci)),
                    (Vec2::new(r_in, h), Corner::Fillet(c)),
                ];
                add_ring(
                    &mut part,
                    &ring(pts, move |m: Vec2| m.x < r_in + 1e-7 || (m.x > rf - 1e-7) || m.y.abs() > h - 1e-7),
                    rings,
                    segments,
                );
                part.hulls(hull::ring(r_in, ro, -h, h, 8));
            } else {
                part.hulls(hull::ring(rib, ro, -h, h, 8));
            }
        }
        _ => {
            part.hulls(hull::ring(rf, ro, -h, h, 8));
        }
    }

    let n = ((TAU * rn / (dn * rng.range(&(1.2..1.3)))) as u32).max(8);
    let pitch = TAU / n as f32;
    let needles = part.material(polished(rng, false));
    let one = roller(0.5 * dn, 0.5 * dn, -0.5 * ln, 0.5 * ln, 0.2 * dn, 16);
    for k in 0..n {
        part.add(needles, &one.clone().transformed(Affine3A::from_translation(super::toolkit::polar(rn, pitch * k as f32, 0.0))));
    }
    let cage_m = part.material(cage.material(rng));
    let reach = avail - 0.01 * avail;
    let (c0, c1) =
        if style == "K" { (rf + 0.1 * dn, ro - 0.1 * dn) } else { (rn - 0.3 * dn, (rn + 0.42 * dn).min(ro - shell - 0.04 * dn)) };
    let edge = 0.1 * (c1 - c0);
    part.add(cage_m, &tube(c0, c1, start, reach, edge, segments));
    part.add(cage_m, &tube(c0, c1, -reach, -start, edge, segments));
    let (z0, z1) = if style == "K" { (rn - 0.1 * dn, rn + 0.1 * dn) } else { (rn + 0.15 * dn, rn + 0.4 * dn) };
    let offset = 0.5 * (z0 + z1) - rn;
    let half_width = 0.75 * (0.5 * pitch * (rn + offset) - (0.25 * dn * dn - offset * offset).max(0.0).sqrt());
    part.add(cage_m, &bars(&roller_bar(half_width, -start - 0.01 * ln, start + 0.01 * ln, z0, z1), n, 0.5 * pitch, polar_frame));

    part.symmetry(if style == "BK" { Symmetry::cyclic(Vec3::Y, n) } else { Symmetry::dihedral(Vec3::Y, n, Vec3::X) });
    part
}

pub fn crossed_roller_bearing(rng: &mut Rng) -> Part {
    CrossedRollerBearing::sample(rng).build(rng)
}

const RB: [(f32, f32, f32); 9] = [
    (20.0, 36.0, 8.0),
    (30.0, 55.0, 10.0),
    (40.0, 65.0, 10.0),
    (50.0, 80.0, 13.0),
    (60.0, 90.0, 13.0),
    (70.0, 100.0, 13.0),
    (80.0, 120.0, 16.0),
    (100.0, 140.0, 16.0),
    (120.0, 150.0, 16.0),
];

const RU: [(f32, f32, f32, f32, f32, u32, f32); 5] = [
    (20.0, 70.0, 12.0, 28.0, 57.0, 6, 3.4),
    (35.0, 95.0, 15.0, 45.0, 83.0, 6, 4.5),
    (55.0, 120.0, 15.0, 65.0, 105.0, 6, 4.5),
    (80.0, 165.0, 22.0, 97.0, 148.0, 8, 5.5),
    (90.0, 210.0, 25.0, 112.0, 190.0, 12, 6.6),
];

const RU_NAMES: [u32; 5] = [42, 66, 85, 124, 148];

#[derive(Clone, Debug)]
pub struct CrossedRollerBearing {
    pub integral: bool,
    pub size: usize,
}

impl CrossedRollerBearing {
    pub fn sample(rng: &mut Rng) -> Self {
        let integral = rng.chance(0.5);
        Self { integral, size: rng.below(if integral { RU.len() } else { RB.len() }) }
    }

    pub fn for_outside(outside: f32, integral: bool) -> Self {
        let rows: Vec<f32> = if integral { RU.iter().map(|r| r.1).collect() } else { RB.iter().map(|r| r.1).collect() };
        let size = (0..rows.len()).min_by(|&a, &b| (rows[a] * MM - outside).abs().total_cmp(&(rows[b] * MM - outside).abs())).unwrap_or(0);
        Self { integral, size }
    }

    pub fn boundary(&self) -> (f32, f32, f32) {
        let (d, o, b) = if self.integral { (RU[self.size].0, RU[self.size].1, RU[self.size].2) } else { RB[self.size] };
        (d * MM, o * MM, b * MM)
    }

    pub fn holes(&self) -> Option<(f32, f32, u32, f32)> {
        self.integral.then(|| {
            let r = RU[self.size];
            (r.3 * MM, r.4 * MM, r.5, r.6 * MM)
        })
    }

    fn split(&self) -> (f32, f32) {
        let (d, o, _) = self.boundary();
        let pitch = 0.25 * (d + o);
        let gap = (0.012 * pitch).clamp(0.4 * MM, 1.2 * MM);
        (pitch - 0.5 * gap, pitch + 0.5 * gap)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (d, o, b) = self.boundary();
        let name = if self.integral {
            format!("Crossed roller bearing RU {}", RU_NAMES[self.size])
        } else {
            format!("Crossed roller bearing RB {:.0}{:02.0}", d / MM, b / MM)
        };
        let mut part = Part::new("crossed_roller_bearing", name);
        let ring_m = part.material(finish::ground_steel(rng, Grain::U));
        let (ri, ro) = self.split();
        let (rd, rout, hb) = (0.5 * d, 0.5 * o, 0.5 * b);
        let c = (0.05 * b).clamp(0.3 * MM, 1.0 * MM);
        let segments = crate::mesh::segments_for(rout).max(96);
        let inner_link =
            if self.integral { part.joint("inner_ring", Joint::revolute("inner_ring", 0, 0, Vec3::Y, Vec3::ZERO, -PI..PI)) } else { 0 };
        let inner_m = if inner_link == 0 { ring_m } else { part.material_on(inner_link, finish::ground_steel(rng, Grain::U)) };
        let dw = (0.42 * (ro - rd).min(rout - ri)).clamp(2.0 * MM, 0.7 * b);
        if let Some((pcd_in, pcd_out, n, hole)) = self.holes() {
            let holes_in: Vec<Vec<glam::Vec2>> = (0..n)
                .map(|k| {
                    circle(0.5 * hole, 20)
                        .into_iter()
                        .map(|p| p + glam::Vec2::from_angle(TAU * k as f32 / n as f32) * 0.5 * pcd_in)
                        .collect()
                })
                .collect();
            let mut inner_holes = vec![circle(rd, segments)];
            inner_holes.extend(holes_in);
            part.add(inner_m, &plate_xz(&circle(ri, segments), &inner_holes, -hb, hb, c));
            let holes_out: Vec<Vec<glam::Vec2>> = (0..n)
                .map(|k| {
                    circle(0.5 * hole, 20)
                        .into_iter()
                        .map(|p| p + glam::Vec2::from_angle(TAU * (k as f32 + 0.5) / n as f32) * 0.5 * pcd_out)
                        .collect()
                })
                .collect();
            let mut outer_holes = vec![circle(ro, segments)];
            outer_holes.extend(holes_out);
            part.add(ring_m, &plate_xz(&circle(rout, segments), &outer_holes, -hb, hb, c));
            let seal = part.material(finish::rubber(rng, Vec3::splat(0.02)));
            for s in [-1.0f32, 1.0] {
                let (y0, y1) = if s > 0.0 { (hb - 1.6 * MM, hb - 0.3 * MM) } else { (-hb + 0.3 * MM, -hb + 1.6 * MM) };
                part.add(seal, &crate::mesh::tube(ri - 0.6 * MM, ro + 0.6 * MM, y0, y1, 0.0, segments));
            }
        } else {
            let ring = |r0: f32, r1: f32, seam: bool| {
                let mut pts = vec![(Vec2::new(r0, -hb), Corner::Chamfer(c)), (Vec2::new(r1, -hb), Corner::Chamfer(c))];
                if seam {
                    let v = 0.25 * MM;
                    pts.extend([
                        (Vec2::new(r1, -v), Corner::Sharp),
                        (Vec2::new(r1 - v, 0.0), Corner::Sharp),
                        (Vec2::new(r1, v), Corner::Sharp),
                    ]);
                }
                pts.extend([(Vec2::new(r1, hb), Corner::Chamfer(c)), (Vec2::new(r0, hb), Corner::Chamfer(c))]);
                let (p, k): (Vec<Vec2>, Vec<Corner>) = pts.into_iter().unzip();
                rounded(&p, &k, true)
            };
            part.add(ring_m, &crate::mesh::revolve_closed(&ring(ro, rout, true), segments));
            part.add(inner_m, &crate::mesh::revolve_closed(&ring(rd, ri, false), segments));
            add_rollers(&mut part, rng, 0.5 * (ri + ro), dw);
        }
        part.hulls(hull::ring(ro, rout, -hb, hb, 8));
        if inner_link == 0 {
            part.hulls(hull::ring(rd, ri, -hb, hb, 8));
            part.symmetry(Symmetry::revolution_flip(Vec3::Y, Vec3::X));
        } else {
            for h in hull::ring(rd, ri, -hb, hb, 8) {
                part.hull_on(inner_link, h);
            }
            let (_, _, n, _) = self.holes().expect("RU holes");
            part.symmetry(Symmetry::dihedral(Vec3::Y, n, Vec3::X));
        }
        part
    }
}

fn add_rollers(part: &mut Part, rng: &mut Rng, pitch: f32, dw: f32) {
    let roller_m = part.material(finish::ground_steel(rng, Grain::U));
    let count = ((TAU * pitch) / (1.25 * dw)).floor().max(8.0) as u32 / 2 * 2;
    for k in 0..count {
        let theta = TAU * k as f32 / count as f32;
        let tilt = if k % 2 == 0 { 0.25 * PI } else { -0.25 * PI };
        let at = Affine3A::from_translation(polar(pitch, theta, 0.0))
            * Affine3A::from_rotation_y(theta)
            * Affine3A::from_rotation_z(tilt + FRAC_PI_2);
        part.add(roller_m, &cylinder(0.5 * dw, -0.5 * dw, 0.5 * dw, 0.1 * dw, 16).transformed(at));
    }
}
