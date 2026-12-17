use std::f32::consts::{FRAC_PI_2, FRAC_PI_4, PI, TAU};

use glam::{Vec2, Vec3};

use super::{MM, at};
use crate::mesh::{arc, polygon_radius};

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Cross {
    Phillips,
    Pozidriv,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Drive {
    None,
    Hex { s: f32, depth: f32 },
    Hexalobular { number: u32, depth: f32 },
    Cross { kind: Cross, number: u32, m: f32, depth: f32 },
    Slot { width: f32, depth: f32 },
}

const HEXALOBULAR: &[(u32, f32)] = &[
    (6, 1.75),
    (8, 2.4),
    (10, 2.8),
    (15, 3.35),
    (20, 3.95),
    (25, 4.5),
    (27, 5.1),
    (30, 5.6),
    (40, 6.75),
    (45, 7.93),
    (50, 8.95),
    (55, 11.35),
    (60, 13.45),
    (70, 15.7),
    (80, 17.75),
    (90, 20.2),
];

impl Drive {
    pub fn hexalobular(number: u32, depth: f32) -> Drive {
        Drive::Hexalobular { number, depth }
    }

    pub fn cross(kind: Cross, number: u32, m: f32) -> Drive {
        Drive::Cross { kind, number, m: m * MM, depth: 0.58 * m * MM }
    }

    pub fn name(&self) -> String {
        match *self {
            Drive::None => String::new(),
            Drive::Hex { s, .. } => format!("hex {}", crate::metric::mm(s, 1)),
            Drive::Hexalobular { number, .. } => format!("T{number}"),
            Drive::Cross { kind: Cross::Phillips, number, .. } => format!("PH{number}"),
            Drive::Cross { kind: Cross::Pozidriv, number, .. } => format!("PZ{number}"),
            Drive::Slot { .. } => "slot".into(),
        }
    }

    pub fn reach(&self) -> f32 {
        match *self {
            Drive::None => 0.0,
            Drive::Hex { s, .. } => hex_countersink(s),
            Drive::Hexalobular { number, .. } => lobular_countersink(lobular_a(number)),
            Drive::Cross { kind: Cross::Phillips, m, .. } => 0.5 * m * 1.01,
            Drive::Cross { kind: Cross::Pozidriv, m, .. } => 0.5 * m * TICK_END,
            Drive::Slot { width, .. } => 0.5 * width,
        }
    }

    pub fn bottom(&self, top: &dyn Fn(f32) -> f32) -> f32 {
        let drill = |inner: f32| 0.98 * inner / 59f32.to_radians().tan();
        match *self {
            Drive::None => f32::INFINITY,
            Drive::Hex { s, depth } => top(hex_countersink(s)) - depth - drill(0.5 * s),
            Drive::Hexalobular { number, depth } => {
                let a = lobular_a(number);
                top(lobular_countersink(a)) - depth - drill(0.5 * 0.716 * a)
            }
            Drive::Cross { depth, .. } | Drive::Slot { depth, .. } => top(0.0) - depth,
        }
    }

    pub fn rings(&self, angles: &[f32], top: &dyn Fn(f32) -> f32, from: f32) -> Vec<Vec<Vec3>> {
        let polar = |rings: Vec<Vec<Vec2>>| -> Vec<Vec<Vec3>> {
            rings.into_iter().map(|ring| ring.into_iter().zip(angles).map(|(p, &t)| at(t, p)).collect()).collect()
        };
        match *self {
            Drive::None | Drive::Slot { .. } => Vec::new(),
            Drive::Hex { s, depth } => {
                let hex = |t: f32| polygon_radius(6, 0.5 * s, 0.0, t);
                polar(socket_rings(angles, &hex, 0.5 * s, hex_countersink(s), 1.0, depth, top))
            }
            Drive::Hexalobular { number, depth } => {
                let a = lobular_a(number);
                let outline = hexalobular_outline(a, 6);
                let radii: Vec<f32> = angles.iter().map(|&t| star_radius(&outline, t)).collect();
                let lookup = |t: f32| {
                    let j = angles.iter().position(|&a| (a - t).abs() < 1e-6).unwrap_or(0);
                    radii[j]
                };
                polar(socket_rings(angles, &lookup, 0.5 * 0.716 * a, lobular_countersink(a), 3f32.sqrt(), depth, top))
            }
            Drive::Cross { kind, m, depth, .. } => cross_rings(kind, m, depth, angles, top, from),
        }
    }
}

const TICK_END: f32 = 1.06;

fn hex_countersink(s: f32) -> f32 {
    0.5 * s * 2.0 / 3f32.sqrt() * 1.05
}

fn lobular_countersink(a: f32) -> f32 {
    0.5 * a * 1.04
}

fn lobular_a(number: u32) -> f32 {
    HEXALOBULAR.iter().find(|h| h.0 == number).map_or(5.6, |h| h.1) * MM
}

fn socket_rings(
    angles: &[f32],
    wall: &dyn Fn(f32) -> f32,
    inner: f32,
    sink: f32,
    slope: f32,
    depth: f32,
    top: &dyn Fn(f32) -> f32,
) -> Vec<Vec<Vec2>> {
    let ring = |f: &dyn Fn(f32) -> Vec2| -> Vec<Vec2> { angles.iter().map(|&t| f(t)).collect() };
    let mouth = top(sink);
    let mut rings = vec![ring(&|_| Vec2::new(sink, mouth))];
    let steps = 5;
    for k in 1..=steps {
        let cone = sink - (sink - inner) * k as f32 / steps as f32;
        rings.push(ring(&|t| {
            let r = wall(t).max(cone);
            Vec2::new(r, mouth - (sink - cone) / slope)
        }));
    }
    let floor = mouth - depth;
    let drill = 0.98 * inner;
    rings.push(ring(&|t| Vec2::new(wall(t), floor)));
    rings.push(ring(&|_| Vec2::new(drill, floor)));
    rings.push(ring(&|_| Vec2::new(0.0, floor - drill / 59f32.to_radians().tan())));
    rings
}

fn cross_rings(kind: Cross, m: f32, depth: f32, angles: &[f32], top: &dyn Fn(f32) -> f32, from: f32) -> Vec<Vec<Vec3>> {
    let mouth = cross_polygon(kind, m, 0.0);
    let places: Vec<(f32, bool, usize, f32)> = angles
        .iter()
        .map(|&t| {
            let quadrant = (t / FRAC_PI_2).floor();
            let mut phi = t - quadrant * FRAC_PI_2;
            let mirrored = phi > FRAC_PI_4;
            if mirrored {
                phi = FRAC_PI_2 - phi;
            }
            let (edge, along) = ray_hit(&mouth, phi);
            (quadrant * FRAC_PI_2, mirrored, edge, along)
        })
        .collect();
    let point = |poly: &[Vec2; 6], (turn, mirrored, edge, along): (f32, bool, usize, f32)| {
        let q = poly[edge].lerp(poly[edge + 1], along);
        let q = if mirrored { Vec2::new(q.y, q.x) } else { q };
        Vec2::from_angle(turn).rotate(q)
    };
    let groove = |p: Vec2| match kind {
        Cross::Pozidriv => {
            let r = p.length();
            let off = (p.to_angle().rem_euclid(FRAC_PI_2) - FRAC_PI_4).abs() * r;
            let fade = if r > 0.25 * m { (1.0 - (r / (0.5 * m * TICK_END)).powi(6)).max(0.0) } else { 0.0 };
            0.025 * m * (1.0 - off / (0.022 * m)).max(0.0) * fade
        }
        Cross::Phillips => 0.0,
    };
    let lift = |q: Vec2, y: f32| Vec3::new(q.x, y, -q.y);
    let mut rings = Vec::new();
    for blend in [0.4, 0.75] {
        rings.push(
            places
                .iter()
                .zip(angles)
                .map(|(&place, &t)| {
                    let q = (Vec2::from_angle(t) * from).lerp(point(&mouth, place), blend);
                    lift(q, top(q.length()) - groove(q))
                })
                .collect(),
        );
    }
    for f in [0.0, 0.1, 0.22, 0.36, 0.5, 0.64, 0.78, 0.9, 1.0] {
        let poly = cross_polygon(kind, m, f);
        rings.push(
            places
                .iter()
                .map(|&place| {
                    let q = point(&poly, place);
                    lift(q, top(q.length()) - f * depth - if f == 0.0 { groove(q) } else { 0.0 })
                })
                .collect(),
        );
    }
    rings
}

fn cross_polygon(kind: Cross, m: f32, f: f32) -> [Vec2; 6] {
    let root2 = std::f32::consts::SQRT_2;
    let length = 0.5 * m * (1.0 - f);
    match kind {
        Cross::Phillips => {
            let width = (0.125 * m * (1.0 - 0.55 * f)).min(length);
            let core = 0.24 * m * (1.0 - f);
            let (side_end, diagonal) = if core > width * root2 {
                (Vec2::new((core * core - width * width).sqrt(), width), Vec2::splat(core / root2))
            } else {
                (Vec2::splat(width), Vec2::splat(width))
            };
            [Vec2::new(length, 0.0), Vec2::new(length, width), side_end, diagonal, diagonal, diagonal]
        }
        Cross::Pozidriv => {
            let width = (0.11 * m * (1.0 - f.powi(4))).min(length);
            let half = 0.045 * m * (1.0 - f);
            let junction = Vec2::new((width + half * root2).min(length), width);
            let reach = 0.11 * m * (1.0 - f / 0.5).max(0.0);
            let along = (junction.x + junction.y) / root2 + reach;
            let corner = Vec2::new(along + half, along - half) / root2;
            [Vec2::new(length, 0.0), Vec2::new(length, width), junction, junction, corner, Vec2::splat(along / root2)]
        }
    }
}

fn ray_hit(poly: &[Vec2; 6], phi: f32) -> (usize, f32) {
    let d = Vec2::from_angle(phi);
    let mut best = (0, 0.0, -1.0f32);
    for i in 0..5 {
        let (p, e) = (poly[i], poly[i + 1] - poly[i]);
        let denom = d.perp_dot(e);
        if e.length_squared() < 1e-16 || denom.abs() < 1e-12 {
            continue;
        }
        let t = p.perp_dot(e) / denom;
        let s = p.perp_dot(d) / denom;
        if (-1e-4..=1.0 + 1e-4).contains(&s) && t > best.2 {
            best = (i, s.clamp(0.0, 1.0), t);
        }
    }
    (best.0, best.1)
}

pub fn hexalobular_outline(a: f32, per_arc: u32) -> Vec<Vec2> {
    let b = 0.716 * a;
    let lobe = 0.072 * a;
    let lobe_center = 0.5 * a - lobe;
    let c = (PI / 6.0).cos();
    let flank = (lobe * lobe - lobe_center * lobe_center - 0.25 * b * b + lobe_center * c * b) / (b - 2.0 * lobe_center * c - 2.0 * lobe);
    let flank_center = 0.5 * b + flank;
    let dir = |t: f32| Vec2::from_angle(t);
    let around = |center: Vec2, p: Vec2, through: f32| {
        let a = (p - center).to_angle();
        through + (a - through + PI).rem_euclid(TAU) - PI
    };
    let mut out = Vec::new();
    for k in 0..6 {
        let t = TAU * k as f32 / 6.0;
        let co = dir(t) * lobe_center;
        let before = dir(t - PI / 6.0) * flank_center;
        let after = dir(t + PI / 6.0) * flank_center;
        let (p0, p1) = (co + (before - co).normalize() * lobe, co + (after - co).normalize() * lobe);
        let pts = arc(co, lobe, around(co, p0, t), around(co, p1, t), per_arc);
        out.extend_from_slice(&pts[..pts.len() - 1]);
        let next = dir(t + PI / 3.0) * lobe_center;
        let p2 = next + (after - next).normalize() * lobe;
        let mid = t + PI / 6.0 + PI;
        let pts = arc(after, flank, around(after, p1, mid), around(after, p2, mid), per_arc);
        out.extend_from_slice(&pts[..pts.len() - 1]);
    }
    out
}

pub fn star_radius(outline: &[Vec2], theta: f32) -> f32 {
    let d = Vec2::from_angle(theta);
    let mut reach = 0.0f32;
    for i in 0..outline.len() {
        let (p, q) = (outline[i], outline[(i + 1) % outline.len()]);
        let e = q - p;
        let denom = d.perp_dot(e);
        if denom.abs() < 1e-12 {
            continue;
        }
        let t = p.perp_dot(e) / denom;
        let s = p.perp_dot(d) / denom;
        if (-1e-5..=1.0 + 1e-5).contains(&s) && t > 0.0 {
            reach = reach.max(t);
        }
    }
    reach
}
