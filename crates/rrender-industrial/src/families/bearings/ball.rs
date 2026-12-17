use std::f32::consts::{PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::rolling::{
    BallSection, Boundary, Ring, add_ring, ball_inner_ring, ball_outer_ring, bars, sample_02_03, series_for_bore, size_02_03,
    sphere_outer_ring,
};
use super::toolkit::{ball, polar, polar_frame};
use super::{Cage, MM, ground, polished, turned};
use crate::mesh::{Corner, Shape, arc, prism, rounded, segments_for};
use crate::{Joint, Part, hull};

fn ball_bar_outline(half: f32, pocket: f32) -> Vec<Vec2> {
    let rows = 12;
    let side = |y: f32| half - (pocket * pocket - y * y).max(0.0).sqrt();
    let ys = |k: u32| -pocket + 2.0 * pocket * k as f32 / rows as f32;
    let mut outline: Vec<Vec2> = (0..=rows).map(|k| Vec2::new(side(ys(k)), ys(k))).collect();
    outline.extend((0..=rows).rev().map(|k| Vec2::new(-side(ys(k)), ys(k))));
    outline
}

fn ball_window_cage(n: u32, rm: f32, ball: f32, r0: f32, r1: f32, reach: f32, segments: u32) -> Shape {
    let pocket = 1.03 * ball;
    let half = 0.5 * TAU / n as f32 * rm;
    let edge = 0.12 * (r1 - r0);
    let mut s = crate::mesh::tube(r0, r1, pocket * 0.98, reach, edge, segments);
    s.append(&crate::mesh::tube(r0, r1, -reach, -pocket * 0.98, edge, segments));
    let bar = prism(&ball_bar_outline(half, pocket), &[], r0, r1, 0.0);
    s.append(&bars(&bar, n, 0.5 * TAU / n as f32, polar_frame));
    s
}

pub fn angular_contact(rng: &mut Rng) -> Part {
    AngularContact::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct AngularContact {
    pub series: &'static str,
    pub code: usize,
    pub size: Boundary,
    pub cage: Cage,
    pub design: &'static str,
    pub stainless: bool,
}

impl AngularContact {
    pub fn sample(rng: &mut Rng) -> Self {
        let (series, code, size) = sample_02_03(rng, 0.3);
        Self::sample_rest(series, code, size, rng)
    }

    pub fn with_bore(d: f32, rng: &mut Rng) -> Option<Self> {
        let (series, code) = series_for_bore(rng, d, 0.3)?;
        Some(Self::sample_rest(series, code, size_02_03(series, code), rng))
    }

    fn sample_rest(series: &'static str, code: usize, size: Boundary, rng: &mut Rng) -> Self {
        let cage = *rng.choose(&[Cage::Polyamide, Cage::Polyamide, Cage::Brass, Cage::Steel, Cage::Phenolic]);
        let design = *rng.choose(&["B", "B", "BE", "AC", "C"]);
        Self { series, code, size, cage, design, stainless: rng.chance(0.04) }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        build_angular_contact(self, rng)
    }
}

fn build_angular_contact(spec: &AngularContact, rng: &mut Rng) -> Part {
    let AngularContact { series, code, size, cage, design, stainless } = *spec;
    let cage_name = if cage == Cage::Steel { "J" } else { cage.suffix() };
    let mut part = Part::new("angular_contact_ball_bearing", format!("7{series}{code:02} {design}{cage_name}"));
    let rings = (part.material(ground(rng, stainless)), part.material(turned(rng, stainless)));
    let mut s = BallSection::deep_groove(size, rng);
    s.ball *= rng.range(&(1.02..1.06));
    let dw = 2.0 * s.ball;
    let high_o = s.rm + s.ball - dw * rng.range(&(0.2..0.24));
    let low_o = s.rm + s.ball - dw * rng.range(&(0.06..0.09));
    let high_i = s.rm - s.ball + dw * rng.range(&(0.2..0.24));
    let low_i = s.rm - s.ball + dw * rng.range(&(0.06..0.09));
    s.land_o = high_o;
    s.land_i = high_i;
    let segments = (segments_for(s.ro) * 5 / 4).min(192) / 4 * 4;
    add_ring(&mut part, &ball_outer_ring(&s, false, (high_o, low_o)), rings, segments);
    add_ring(&mut part, &ball_inner_ring(&s, (low_i, high_i), (false, false)), rings, segments);

    let n = ((TAU * s.rm / (dw * rng.range(&(1.34..1.45)))) as u32).max(7);
    let balls = part.material(polished(rng, stainless));
    for k in 0..n {
        part.add(balls, &ball(s.ball, polar(s.rm, TAU * k as f32 / n as f32, 0.0)));
    }
    let cage_m = part.material(cage.material(rng));
    let (r0, r1) = (s.rm - 0.12 * s.ball, (s.rm + 0.45 * s.ball).min(high_o - 0.05 * s.ball));
    let reach = (1.38 * s.ball).min(0.92 * s.h);
    part.add(cage_m, &ball_window_cage(n, s.rm, s.ball, r0, r1, reach, segments));

    part.hulls(hull::ring(s.ri, s.ro, -s.h, s.h, 8));
    part.symmetry(Symmetry::cyclic(Vec3::Y, n));
    part
}

pub fn self_aligning(rng: &mut Rng) -> Part {
    SelfAligning::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct SelfAligning {
    pub series: &'static str,
    pub code: usize,
    pub size: Boundary,
    pub wide: bool,
    pub cage: Cage,
}

impl SelfAligning {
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
        let wide = rng.chance(0.3);
        if wide {
            size.width *= if series == "2" { rng.range(&(1.25..1.32)) } else { rng.range(&(1.4..1.5)) };
            size.width = (size.width / MM).round() * MM;
        }
        let cage = if rng.chance(0.6) { Cage::Polyamide } else { Cage::Steel };
        Self { series, code, size, wide, cage }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        build_self_aligning(self, rng)
    }
}

fn build_self_aligning(spec: &SelfAligning, rng: &mut Rng) -> Part {
    let SelfAligning { series, code, size, wide, cage } = *spec;
    let name = format!("{}{series}{code:02} E{}", if wide { "2" } else { "1" }, if cage == Cage::Polyamide { "TN9" } else { "" });
    let mut part = Part::new("self_aligning_ball_bearing", name);
    let rings = (part.material(ground(rng, false)), part.material(turned(rng, false)));
    let (ri, ro, h) = (0.5 * size.d, 0.5 * size.outer, 0.5 * size.width);
    let section = ro - ri;
    let radius = 0.5 * section * rng.range(&(0.42..0.48));
    let yr = (h - radius * rng.range(&(1.25..1.45))).max(radius * 1.08);
    let rr = 0.5 * (ri + ro) - 0.04 * section;
    let sphere = (rr * rr + yr * yr).sqrt() + radius;
    let chamfer = (size.chamfer * 1.3).min(0.2 * (ro - sphere));
    let segments = (segments_for(ro) * 5 / 4).min(192) / 4 * 4;
    add_ring(&mut part, &sphere_outer_ring(ro, h, chamfer, sphere, None), rings, segments);

    let n = ((TAU * rr / (2.0 * radius * rng.range(&(1.3..1.45)))) as u32).max(8);
    let pitch = TAU / n as f32;
    let flip_axis = polar(1.0, 0.25 * pitch, 0.0);
    let (reach, lean) = ((rr * rr + yr * yr).sqrt(), yr.atan2(rr));
    let swivel = ((h - 0.5 * radius) / reach).clamp(0.0, 1.0).asin() - lean;
    let inner_link = part.joint("inner_ring", Joint::revolute("swivel", 0, 0, flip_axis, Vec3::ZERO, -swivel..swivel));
    let rings = (
        part.material_on(inner_link, part.pieces[rings.0].material.clone()),
        part.material_on(inner_link, part.pieces[rings.1].material.clone()),
    );

    let rho = 1.04 * radius;
    let land = rr - 0.62 * radius;
    let cx = rr - radius + rho;
    let g = (rho * rho - (cx - land).powi(2)).sqrt();
    let a = g.atan2(cx - land);
    let mut pts = vec![(Vec2::new(ri, -h), Corner::Fillet(chamfer)), (Vec2::new(land, -h), Corner::Chamfer(0.3 * chamfer))];
    for y in [-yr, yr] {
        pts.extend(arc(Vec2::new(cx, y), rho, PI + a, PI - a, 14).into_iter().map(|p| (p, Corner::Sharp)));
    }
    pts.extend([(Vec2::new(land, h), Corner::Chamfer(0.3 * chamfer)), (Vec2::new(ri, h), Corner::Fillet(chamfer))]);
    let (points, corners): (Vec<Vec2>, Vec<Corner>) = pts.into_iter().unzip();
    let inner = Ring {
        profile: rounded(&points, &corners, true),
        ground: Box::new(move |m: Vec2| {
            m.x < ri + 1e-7 || (m.y.abs() > h - 1e-7 && m.x < land - chamfer) || (m.x < land - 1e-7 && m.x > ri + 1e-7)
        }),
    };
    add_ring(&mut part, &inner, rings, segments);

    let balls = part.material_on(inner_link, polished(rng, false));
    for k in 0..n {
        part.add(balls, &ball(radius, polar(rr, pitch * k as f32, yr)));
        part.add(balls, &ball(radius, polar(rr, pitch * (k as f32 + 0.5), -yr)));
    }
    let cage_m = part.material_on(inner_link, cage.material(rng));
    let pocket = 1.03 * radius;
    let half = 0.5 * pitch * rr;
    let (start, tip) = (-0.02 * radius, yr + 0.45 * radius);
    let side = |y: f32| half - (pocket * pocket - (y - yr).powi(2)).max(0.0).sqrt();
    let rows = 14;
    let ys = |k: u32| start + (tip - start) * k as f32 / rows as f32;
    let mut outline: Vec<Vec2> = (0..=rows).map(|k| Vec2::new(side(ys(k)), ys(k))).collect();
    outline.extend((0..=rows).rev().map(|k| Vec2::new(-side(ys(k)), ys(k))));
    let (r0, r1) = (rr - 0.3 * radius, rr + 0.25 * radius);
    let finger = prism(&outline, &[], r0, r1, 0.08 * (r1 - r0));
    part.add(cage_m, &bars(&finger, n, 0.5 * pitch, polar_frame));
    part.add(cage_m, &bars(&finger, n, 0.0, |t| polar_frame(t) * Affine3A::from_scale(Vec3::new(1.0, -1.0, 1.0))));

    part.hulls(hull::ring((sphere * sphere - h * h).max(0.0).sqrt(), ro, -h, h, 8));
    for p in hull::ring(ri, rr, -h, h, 8) {
        part.hull_on(inner_link, p);
    }
    part.symmetry(Symmetry::dihedral(Vec3::Y, n, flip_axis));
    part
}

pub fn thrust_ball(rng: &mut Rng) -> Part {
    ThrustBall::sample(rng).build(rng)
}

const THRUST_SIZES: [(&str, f32, f32, f32); 26] = [
    ("51100", 10.0, 24.0, 9.0),
    ("51101", 12.0, 26.0, 9.0),
    ("51102", 15.0, 28.0, 9.0),
    ("51103", 17.0, 30.0, 9.0),
    ("51104", 20.0, 35.0, 10.0),
    ("51105", 25.0, 42.0, 11.0),
    ("51106", 30.0, 47.0, 11.0),
    ("51107", 35.0, 52.0, 12.0),
    ("51108", 40.0, 60.0, 13.0),
    ("51109", 45.0, 65.0, 14.0),
    ("51110", 50.0, 70.0, 14.0),
    ("51112", 60.0, 85.0, 17.0),
    ("51200", 10.0, 26.0, 11.0),
    ("51201", 12.0, 28.0, 11.0),
    ("51202", 15.0, 32.0, 12.0),
    ("51203", 17.0, 35.0, 12.0),
    ("51204", 20.0, 40.0, 14.0),
    ("51205", 25.0, 47.0, 15.0),
    ("51206", 30.0, 52.0, 16.0),
    ("51207", 35.0, 62.0, 18.0),
    ("51208", 40.0, 68.0, 19.0),
    ("51210", 50.0, 78.0, 22.0),
    ("51305", 25.0, 52.0, 18.0),
    ("51306", 30.0, 60.0, 21.0),
    ("51308", 40.0, 78.0, 26.0),
    ("51408", 40.0, 90.0, 36.0),
];

#[derive(Clone, Debug)]
pub struct ThrustBall {
    pub designation: &'static str,
    pub d: f32,
    pub outer: f32,
    pub height: f32,
    pub cage: Cage,
}

impl ThrustBall {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::from_row(*rng.choose(&THRUST_SIZES), rng)
    }

    pub fn with_bore(d: f32, rng: &mut Rng) -> Option<Self> {
        let rows: Vec<_> = THRUST_SIZES.iter().filter(|r| r.1 == d).copied().collect();
        let row = if rows.len() > 1 && rng.chance(0.4) { rows[1 + rng.below(rows.len() - 1)] } else { *rows.first()? };
        Some(Self::from_row(row, rng))
    }

    pub fn designated(designation: &str, rng: &mut Rng) -> Option<Self> {
        Some(Self::from_row(*THRUST_SIZES.iter().find(|r| r.0 == designation)?, rng))
    }

    fn from_row((designation, d, outer, height): (&'static str, f32, f32, f32), rng: &mut Rng) -> Self {
        let cage = *rng.choose(&[Cage::Steel, Cage::Steel, Cage::Brass, Cage::Polyamide]);
        Self { designation, d, outer, height, cage }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        build_thrust_ball(self, rng)
    }

    pub fn boundary(&self) -> Boundary {
        Boundary::mm(self.d, self.outer, self.height)
    }
}

fn build_thrust_ball(spec: &ThrustBall, rng: &mut Rng) -> Part {
    let ThrustBall { designation, d, outer, height, cage } = *spec;
    let mut part = Part::new("thrust_ball_bearing", format!("{designation}{}", if cage == Cage::Steel { "" } else { cage.suffix() }));
    let rings = (part.material(ground(rng, false)), part.material(turned(rng, false)));
    let (ri, ro, hh) = (0.5 * d * MM, 0.5 * outer * MM, 0.5 * height * MM);
    let section = ro - ri;
    let tw = 2.0 * hh * rng.range(&(0.29..0.32));
    let gap = 2.0 * hh - 2.0 * tw;
    let dw = gap / rng.range(&(0.74..0.78));
    let b = 0.5 * dw;
    let rm = 0.5 * (ri + ro);
    let rho = 0.54 * dw;
    let chamfer = (Boundary::mm(d, outer, height).chamfer * 1.2).min(0.25 * tw);
    let segments = (segments_for(ro) * 5 / 4).min(192) / 4 * 4;
    let top = -hh + tw;
    let cy = -b + rho;
    let x = (rho * rho - (top - cy).powi(2)).max(0.0).sqrt();
    let washer = |r_in: f32, r_out: f32| -> Vec<Vec2> {
        let a = ((top - cy) / rho).asin();
        let mut pts = vec![
            (Vec2::new(r_in, -hh), Corner::Fillet(chamfer)),
            (Vec2::new(r_out, -hh), Corner::Fillet(chamfer)),
            (Vec2::new(r_out, top), Corner::Fillet(chamfer)),
            (Vec2::new(rm + x + 0.25 * (r_out - rm - x), top), Corner::Chamfer(0.2 * chamfer)),
        ];
        pts.extend(arc(Vec2::new(rm, cy), rho, a, -PI - a, 20).into_iter().map(|p| (p, Corner::Sharp)));
        pts.extend([
            (Vec2::new(rm - x - 0.25 * (rm - x - r_in), top), Corner::Chamfer(0.2 * chamfer)),
            (Vec2::new(r_in, top), Corner::Fillet(chamfer)),
        ]);
        let (points, corners): (Vec<Vec2>, Vec<Corner>) = pts.into_iter().unzip();
        rounded(&points, &corners, true)
    };
    let ground_at = move |m: Vec2| (m.y.abs() - hh).abs() < 1e-7 || (m.y.abs() - (hh - tw)).abs() < 1e-7 || (m.x - rm).abs() < x;
    let clearance = section * rng.range(&(0.02..0.05));
    add_ring(&mut part, &Ring { profile: washer(ri + clearance, ro), ground: Box::new(ground_at) }, rings, segments);
    let shaft: Vec<Vec2> = washer(ri, ro - clearance).iter().rev().map(|p| Vec2::new(p.x, -p.y)).collect();
    add_ring(&mut part, &Ring { profile: shaft, ground: Box::new(ground_at) }, rings, segments);

    let n = ((TAU * rm / (dw * rng.range(&(1.3..1.5)))) as u32).max(8);
    let balls = part.material(polished(rng, false));
    for k in 0..n {
        part.add(balls, &ball(b, polar(rm, TAU * k as f32 / n as f32, 0.0)));
    }
    let cage_m = part.material(cage.material(rng));
    let t = if cage == Cage::Steel { 0.12 * dw } else { 0.4 * dw };
    let (c0, c1) = (rm - 0.66 * dw, rm + 0.66 * dw);
    let pockets: Vec<Vec<Vec2>> = std::iter::once(crate::mesh::circle(c0, segments))
        .chain((0..n).map(|k| {
            let c = Vec2::from_angle(TAU * k as f32 / n as f32) * rm;
            crate::mesh::circle_at(c, 1.04 * b, 24)
        }))
        .collect();
    part.add(cage_m, &crate::mesh::plate(&crate::mesh::circle(c1, segments), &pockets, -0.5 * t, 0.5 * t, 0.15 * t));

    part.hulls(hull::ring(ri, ro, -hh, hh, 8));
    part.symmetry(Symmetry::cyclic(Vec3::Y, n));
    part
}
