use std::f32::consts::{FRAC_PI_2, PI, TAU};

use glam::{Vec2, Vec3};
use rrender_model::Rng;

use super::{Drive, angles, at, skin};
use crate::detail::Detail;
use crate::hull::{self, Hull};
use crate::mesh::{Corner, Shape, densify, polygon_radius, rounded, triangulate};
use crate::metric::Metric;

pub struct Head {
    pub shape: Shape,
    pub hulls: Vec<Hull>,
}

#[derive(Clone, Copy, Debug)]
pub enum Top {
    Flat(f32),
    Dome { apex: f32, radius: f32 },
    Pan { base: f32, rise: f32, reach: f32, q: f32 },
}

impl Top {
    pub fn at(&self, r: f32) -> f32 {
        match *self {
            Top::Flat(k) => k,
            Top::Dome { apex, radius } => apex - radius + (radius * radius - r * r).max(0.0).sqrt(),
            Top::Pan { base, rise, reach, q } => base + rise * (1.0 - (r / reach).clamp(0.0, 1.0).powf(q)).max(0.0).powf(1.0 / q),
        }
    }

    pub fn profile(&self, from: f32, n: u32) -> Vec<Vec2> {
        match *self {
            Top::Flat(k) => vec![Vec2::new(from, k), Vec2::new(0.0, k)],
            Top::Dome { .. } => (0..=n)
                .map(|i| {
                    let r = from * (1.0 - i as f32 / n as f32);
                    Vec2::new(r, self.at(r))
                })
                .collect(),
            Top::Pan { base, rise, reach, q } => (0..=n)
                .map(|i| {
                    let a = FRAC_PI_2 * i as f32 / n as f32;
                    let (c, s) = (a.cos().max(0.0), a.sin().max(0.0));
                    Vec2::new(reach.min(from) * c.powf(2.0 / q), base + rise * s.powf(2.0 / q))
                })
                .collect(),
        }
    }
}

pub fn turned(profile: &[Vec2], angles: &[f32], shape: impl Fn(f32, usize, Vec2) -> Vec2, drive: &Drive, top: &Top) -> Shape {
    let top_at = |r: f32| top.at(r);
    match *drive {
        Drive::Slot { width, depth } => slotted(profile, angles.len() as u32, 0.5 * width, top.at(0.0) - depth),
        Drive::None => {
            let rings: Vec<Vec<Vec3>> =
                profile.iter().enumerate().map(|(i, &p)| angles.iter().map(|&t| at(t, shape(t, i, p))).collect()).collect();
            skin(angles, &rings, |_, _| true)
        }
        _ => {
            let cut = truncate(profile, drive.reach() * 1.1);
            let mut rings: Vec<Vec<Vec3>> =
                cut.iter().enumerate().map(|(i, &p)| angles.iter().map(|&t| at(t, shape(t, i, p))).collect()).collect();
            let from = cut.last().map_or(0.0, |p| p.x);
            rings.extend(drive.rings(angles, &top_at, from));
            skin(angles, &rings, |_, _| true)
        }
    }
}

pub fn seat(profile: &mut [Vec2], drive: &Drive, top: &Top) -> f32 {
    let shank = profile[2].x;
    let bottom = drive.bottom(&|r| top.at(r)) - 0.1 * shank;
    if bottom >= profile[0].y {
        return 0.0;
    }
    profile[0] = Vec2::new(0.0, bottom);
    profile[1] = Vec2::new(shank, bottom);
    bottom + 0.002 * shank
}

fn truncate(profile: &[Vec2], r: f32) -> Vec<Vec2> {
    let widest = (0..profile.len()).max_by(|&a, &b| profile[a].x.total_cmp(&profile[b].x)).unwrap_or(0);
    let mut out = profile[..=widest].to_vec();
    for w in profile[widest..].windows(2) {
        let (a, b) = (w[0], w[1]);
        if b.x < r {
            let t = (a.x - r) / (a.x - b.x);
            out.push(Vec2::new(r, a.y + (b.y - a.y) * t));
            return out;
        }
        out.push(b);
    }
    out
}

pub fn slotted(profile: &[Vec2], n: u32, half: f32, floor: f32) -> Shape {
    let rise = (0..profile.len() - 1).find(|&i| profile[i].y < floor && profile[i + 1].y >= floor).unwrap_or(0);
    let (a, b) = (profile[rise], profile[rise + 1]);
    let at_floor = a.lerp(b, (floor - a.y) / (b.y - a.y));
    let mut lower = profile[..=rise].to_vec();
    lower.push(at_floor);
    let mut upper = vec![at_floor];
    for &p in &profile[rise + 1..] {
        let q = *upper.last().expect("non-empty");
        if p.x <= half {
            let t = (q.x - half) / (q.x - p.x);
            upper.push(Vec2::new(half, q.y + (p.y - q.y) * t));
            break;
        }
        upper.push(p);
    }
    let edge = (half / at_floor.x).min(1.0).asin();
    let mut angles: Vec<f32> = (0..n).map(|j| TAU * (j as f32 + 0.5) / n as f32).collect();
    angles.retain(|&t| [edge, PI - edge, PI + edge, TAU - edge].iter().all(|&e| (t - e).abs() > 1e-3));
    angles.extend([edge, PI - edge, PI + edge, TAU - edge]);
    angles.sort_by(f32::total_cmp);
    let clamp = |t: f32, r: f32| {
        let e = (half / r).min(1.0).asin();
        if t < e {
            e
        } else if t > TAU - e {
            TAU - e
        } else if t > PI - e && t < PI {
            PI - e
        } else if (PI..PI + e).contains(&t) {
            PI + e
        } else {
            t
        }
    };
    let mut rings: Vec<Vec<Vec3>> = lower.iter().map(|&p| angles.iter().map(|&t| at(t, p)).collect()).collect();
    let first_upper = rings.len();
    rings.extend(upper.iter().map(|&p| angles.iter().map(|&t| at(clamp(t, p.x), p)).collect::<Vec<_>>()));
    let last = angles.len() - 1;
    let crosses = |j: usize| j == last || (angles[j] < PI && angles[j + 1] > PI);
    let mut s = skin(&angles, &rings, |i, j| i < first_upper || !crosses(j));

    let x = (at_floor.x * at_floor.x - half * half).max(0.0).sqrt();
    let corners = [Vec3::new(x, floor, -half), Vec3::new(-x, floor, -half), Vec3::new(-x, floor, half), Vec3::new(x, floor, half)];
    let base = s.positions.len() as u32;
    for c in corners {
        s.vertex(c, Vec2::new(c.x, c.z));
    }
    s.quad(base, base + 1, base + 2, base + 3);

    let wall_x = |p: Vec2| (p.x * p.x - half * half).max(0.0).sqrt();
    let mut outline: Vec<Vec2> = upper.iter().map(|&p| Vec2::new(wall_x(p), p.y)).collect();
    outline.extend(upper.iter().rev().skip(1).map(|&p| Vec2::new(-wall_x(p), p.y)));
    let (points, tris) = triangulate(&outline, &[]);
    for (z, facing_plus_z) in [(-half, true), (half, false)] {
        s.face(points.iter().map(|p| (p.extend(z), *p)), &tris, facing_plus_z);
    }
    s
}

pub fn knurl(r: f32, teeth: u32, depth: f32, theta: f32) -> f32 {
    let x = (theta / TAU * teeth as f32).rem_euclid(1.0);
    r - depth * (1.0 - (2.0 * x - 1.0).abs())
}

pub fn refine(points: &[Vec2], step: f32) -> Vec<Vec2> {
    let mut out = Vec::with_capacity(points.len() * 2);
    for i in 0..points.len() - 1 {
        let (a, b) = (points[i], points[i + 1]);
        let sloped = (a.x - b.x).abs() > 1e-7 && (a.y - b.y).abs() > 1e-7;
        let seg = if sloped { densify(&[a, b], step, false) } else { vec![a, b] };
        out.extend_from_slice(&seg[..seg.len() - 1]);
    }
    out.push(points[points.len() - 1]);
    out
}

#[derive(Clone, Copy, Debug)]
pub struct Hex {
    pub s: f32,
    pub k: f32,
    pub washer_face: Option<(f32, f32)>,
    pub top_r: f32,
    pub slope: f32,
}

impl Hex {
    pub fn sample(size: &Metric, rng: &mut Rng) -> Hex {
        let mm = super::MM;
        let s = size.hex * mm * rng.range(&(0.985..1.0));
        let k = size.hex_head * mm * rng.range(&(0.95..1.05));
        let washer_face = rng.chance(0.75).then(|| (0.92 * s, rng.range(&(0.25..0.55)) * mm * (size.d / 8.0).sqrt()));
        let top_r = 0.5 * s * rng.range(&(0.9..0.98));
        let slope = rng.range(&(15f32..30.0)).to_radians().tan();
        Hex { s, k, washer_face, top_r, slope }
    }

    fn wide(&self) -> f32 {
        self.s / 3f32.sqrt() * 1.05
    }

    fn base(&self) -> f32 {
        self.washer_face.map_or(0.0, |w| w.1)
    }

    pub fn flats(&self, theta: f32) -> f32 {
        polygon_radius(6, 0.5 * self.s, 0.0, theta)
    }

    pub fn rings(&self, angles: &[f32], start: &[Vec2]) -> Vec<Vec<Vec2>> {
        let ring = |f: &dyn Fn(f32) -> Vec2| -> Vec<Vec2> { angles.iter().map(|&t| f(t)).collect() };
        let mut rings: Vec<Vec<Vec2>> = start.iter().map(|&p| ring(&|_| p)).collect();
        if let Some((dw, h)) = self.washer_face {
            rings.push(ring(&|_| Vec2::new(0.5 * dw, 0.0)));
            rings.push(ring(&|_| Vec2::new(0.5 * dw, h)));
        }
        let (c, edge) = (self.base(), self.wide() - 0.04 * self.s);
        rings.push(ring(&|t| Vec2::new(self.flats(t).min(edge), c)));
        rings.extend(self.upper_rings(angles, |t| Vec2::new(self.flats(t), c + (self.flats(t) - edge).max(0.0))));
        rings
    }

    pub fn upper_rings(&self, angles: &[f32], bottom: impl Fn(f32) -> Vec2) -> Vec<Vec<Vec2>> {
        let ring = |f: &dyn Fn(f32) -> Vec2| -> Vec<Vec2> { angles.iter().map(|&t| f(t)).collect() };
        let meet = |t: f32| Vec2::new(self.flats(t), self.k - (self.flats(t) - self.top_r) * self.slope);
        let mut rings = vec![ring(&bottom), ring(&meet)];
        for step in 1..=4 {
            rings.push(ring(&|t| meet(t).lerp(Vec2::new(self.top_r, self.k), step as f32 / 4.0)));
        }
        rings.push(ring(&|_| Vec2::new(0.96 * self.top_r, self.k)));
        rings.push(ring(&|_| Vec2::new(0.0, self.k)));
        rings
    }

    pub fn hulls(&self) -> Vec<Hull> {
        let (corner, c) = (self.s / 3f32.sqrt(), self.base());
        let cone_low = self.k - (self.wide() - self.top_r) * self.slope;
        let corners = |y: f32, r: f32| {
            (0..6).map(move |k| {
                let a = TAU * k as f32 / 6.0;
                Vec3::new(r * a.cos(), y, -r * a.sin())
            })
        };
        let mut hulls = vec![corners(c, corner).chain(corners(cone_low.max(c), corner)).chain(corners(self.k, self.top_r)).collect()];
        if let Some((dw, h)) = self.washer_face {
            hulls.push(hull::cylinder(0.5 * dw, 0.0, h));
        }
        hulls
    }
}

pub fn hex_head(size: &Metric, rng: &mut Rng) -> Head {
    let hex = Hex::sample(size, rng);
    let angles = angles(96);
    let shape = surface(&angles, &hex.rings(&angles, &[Vec2::new(0.5 * size.d * super::MM, 0.0)]));
    Head { shape, hulls: hex.hulls() }
}

pub fn surface(angles: &[f32], rings: &[Vec<Vec2>]) -> Shape {
    let rings: Vec<Vec<Vec3>> = rings.iter().map(|ring| ring.iter().zip(angles).map(|(&p, &t)| at(t, p)).collect()).collect();
    skin(angles, &rings, |_, _| true)
}

pub fn cap_profile(start: &[Vec2], r: f32, k: f32, edge: f32, chamfer: f32) -> Vec<Vec2> {
    let foot = *start.last().expect("non-empty");
    let side = rounded(
        &[foot, Vec2::new(r, 0.0), Vec2::new(r, k - 0.6 * chamfer), Vec2::new(r - chamfer, k), Vec2::new(0.0, k)],
        &[Corner::Sharp, Corner::Fillet(edge), Corner::Fillet(0.3 * chamfer), Corner::Fillet(0.3 * chamfer)],
        false,
    );
    let mut profile = start[..start.len() - 1].to_vec();
    profile.extend(refine(&side, 0.25 * chamfer.max(edge)));
    profile
}

pub fn countersunk_profile(start: &[Vec2], shank: f32, r: f32, k: f32) -> Vec<Vec2> {
    let rim = (k - (r - shank)).max(0.02 * r);
    let cone_top = k - rim;
    let mut profile = start.to_vec();
    let edge = 0.3 * rim;
    profile.extend([Vec2::new(r, cone_top), Vec2::new(r, k - edge), Vec2::new(r - edge, k), Vec2::new(0.0, k)]);
    profile
}

pub fn dome_profile(start: &[Vec2], r: f32, floor: f32, rim: f32, k: f32) -> (Vec<Vec2>, Top) {
    let rise = k - rim;
    let radius = (r * r + rise * rise) / (2.0 * rise);
    let top = Top::Dome { apex: k, radius };
    let foot = *start.last().expect("non-empty");
    let mut points = vec![foot, Vec2::new(r, floor)];
    points.extend(top.profile(r, 16));
    let mut corners = vec![Corner::Sharp, Corner::Fillet(0.25 * (rim - floor)), Corner::Fillet(0.6 * (rim - floor))];
    corners.resize(points.len(), Corner::Sharp);
    let mut profile = start[..start.len() - 1].to_vec();
    profile.extend(rounded(&points, &corners, false));
    (profile, top)
}

pub fn pan_profile(start: &[Vec2], r: f32, side: f32, k: f32, q: f32) -> (Vec<Vec2>, Top) {
    let reach = 0.97 * r;
    let top = Top::Pan { base: side, rise: k - side, reach, q };
    let foot = *start.last().expect("non-empty");
    let mut profile = start[..start.len() - 1].to_vec();
    profile.extend(rounded(&[foot, Vec2::new(r, 0.0), Vec2::new(reach, side)], &[Corner::Sharp, Corner::Fillet(0.04 * r)], false));
    profile.extend(top.profile(reach, 12).into_iter().skip(1));
    (profile, top)
}

pub fn cheese_profile(start: &[Vec2], r: f32, k: f32) -> (Vec<Vec2>, Top) {
    let edge = 0.12 * r;
    let top = Top::Pan { base: k - edge, rise: edge, reach: 0.96 * r, q: 2.6 };
    let foot = *start.last().expect("non-empty");
    let mut profile = start[..start.len() - 1].to_vec();
    profile.extend(rounded(&[foot, Vec2::new(r, 0.0), Vec2::new(0.96 * r, k - edge)], &[Corner::Sharp, Corner::Fillet(0.03 * r)], false));
    profile.extend(top.profile(0.96 * r, 10).into_iter().skip(1));
    (profile, top)
}

pub fn head_angles(r: f32, detail: Detail) -> Vec<f32> {
    let n = ((r * 1000.0).sqrt() * 2.2).round().clamp(5.0, 8.0) as u32 * 24;
    angles(if detail.coarse() { 48 } else { n })
}
