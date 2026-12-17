use std::f32::consts::{PI, TAU};

use glam::{Vec2, Vec3};
use rrender_model::Rng;

use crate::hull::Hull;
use crate::mesh::{self, Corner, Shape};
use crate::metric::MM;
use crate::vessel::Vessel;

#[derive(Clone, Debug)]
pub struct Section {
    points: Vec<Vec2>,
    at: Vec<f32>,
}

impl Section {
    pub fn new(points: Vec<Vec2>) -> Self {
        let mut at = vec![0.0; points.len()];
        for i in 1..points.len() {
            at[i] = at[i - 1] + points[i].distance(points[i - 1]);
        }
        Self { points, at }
    }

    pub fn length(&self) -> f32 {
        *self.at.last().expect("a section")
    }

    pub fn points(&self) -> &[Vec2] {
        &self.points
    }

    pub fn arc(&self, index: usize) -> f32 {
        self.at[index]
    }

    pub fn point(&self, s: f32) -> Vec2 {
        let s = s.clamp(0.0, self.length());
        let k = self.at.partition_point(|&a| a < s).clamp(1, self.at.len() - 1);
        let (a, b) = (self.at[k - 1], self.at[k]);
        let t = if b > a { (s - a) / (b - a) } else { 0.0 };
        self.points[k - 1].lerp(self.points[k], t)
    }

    pub fn arc_at_height(&self, range: (f32, f32), y: f32) -> f32 {
        let steps = 400;
        (0..=steps)
            .map(|k| range.0 + (range.1 - range.0) * k as f32 / steps as f32)
            .min_by(|a, b| (self.point(*a).y - y).abs().total_cmp(&(self.point(*b).y - y).abs()))
            .unwrap_or(range.0)
    }

    pub fn band(&self, from: f32, to: f32, segments: u32) -> Shape {
        self.wavy_band(&|_| from, &|_| to, segments)
    }

    pub fn wavy_band(&self, from: &dyn Fn(f32) -> f32, to: &dyn Fn(f32) -> f32, segments: u32) -> Shape {
        let (s0, s1) = (from(0.0), to(0.0));
        let mut stations = vec![s0];
        stations.extend(self.at.iter().copied().filter(|&a| a > s0 + 1e-6 && a < s1 - 1e-6));
        stations.push(s1);
        let around = TAU * self.points.iter().map(|p| p.x).fold(0.0, f32::max);
        let cols = segments + 1;
        let mut shape = Shape::new();
        for &nominal in &stations {
            let t = if s1 > s0 { (nominal - s0) / (s1 - s0) } else { 0.0 };
            for j in 0..cols {
                let theta = TAU * j as f32 / segments as f32;
                let (a, b) = (from(theta % TAU), to(theta % TAU));
                let p = self.point(a + (b - a) * t);
                shape.vertex(
                    Vec3::new(p.x * theta.cos(), p.y, -p.x * theta.sin()),
                    Vec2::new(around * j as f32 / segments as f32, nominal - s0),
                );
            }
        }
        for i in 0..stations.len() as u32 - 1 {
            for j in 0..segments {
                let (a, b) = (i * cols + j, i * cols + j + 1);
                shape.quad(a, b, b + cols, a + cols);
            }
        }
        shape
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Rim {
    Round,
    Rolled(f32),
}

#[derive(Clone, Debug)]
pub struct Walls {
    pub section: Section,
    pub rim_start: f32,
    pub rim_end: f32,
    pub vessel: Vessel,
    pub rim_top: f32,
}

impl Walls {
    pub fn outside(&self, segments: u32) -> Shape {
        self.section.band(0.0, self.rim_start, segments)
    }

    pub fn rim(&self, segments: u32) -> Shape {
        self.section.band(self.rim_start, self.rim_end, segments)
    }

    pub fn inside(&self, segments: u32) -> Shape {
        self.section.band(self.rim_end, self.section.length(), segments)
    }

    pub fn whole(&self, segments: u32) -> Shape {
        self.section.band(0.0, self.section.length(), segments)
    }

    pub fn radius_at(&self, y: f32) -> f32 {
        self.vessel.radius_at(y)
    }

    pub fn hulls(&self, bands: usize, pieces: u32) -> Vec<Hull> {
        self.vessel.hulls(bands, pieces)
    }
}

pub fn walls(outside: Vec<Vec2>, wall: f32, floor: f32, fillet: f32, rim: Rim) -> Walls {
    walls_tapered(outside, wall, wall, floor, fillet, rim)
}

pub fn walls_tapered(outside: Vec<Vec2>, wall: f32, wall_at_rim: f32, floor: f32, fillet: f32, rim: Rim) -> Walls {
    let mut vessel = Vessel { outside, wall, floor, fillet, bore: None };
    let top = vessel.rim().y;
    let mut inside = vessel.inside();
    for p in &mut inside {
        let t = ((p.y - floor) / (top - floor)).clamp(0.0, 1.0);
        p.x += (wall - wall_at_rim) * t;
    }
    let inside = soften_floor(inside, floor, fillet);
    let (mut body, rim_points, rim_top) = match rim {
        Rim::Round => round_rim(&vessel.outside, inside[0]),
        Rim::Rolled(radius) => rolled_rim(&vessel.outside, inside[0], radius),
    };
    if body[0].x > 0.0 {
        body.insert(0, Vec2::new(0.0, body[0].y));
    }
    let rim_start_index = body.len() - 1;
    vessel.outside = body.clone();
    body.extend(rim_points);
    let rim_end_index = body.len() - 1;
    body.extend(inside.into_iter().skip(1));
    let section = Section::new(body);
    Walls { rim_start: section.arc(rim_start_index), rim_end: section.arc(rim_end_index), section, vessel, rim_top }
}

fn soften_floor(inside: Vec<Vec2>, floor: f32, radius: f32) -> Vec<Vec2> {
    let mut points = mesh::densify(&inside, 2.5 * MM, false);
    let reach = floor + radius;
    let last = points.len() - 1;
    for _ in 0..60 {
        let before = points.clone();
        for i in 1..last {
            if before[i].y < reach {
                let blended = before[i - 1] * 0.25 + before[i] * 0.5 + before[i + 1] * 0.25;
                points[i] = Vec2::new(blended.x, blended.y.max(floor));
            }
        }
    }
    points
}

fn round_rim(outside: &[Vec2], inner: Vec2) -> (Vec<Vec2>, Vec<Vec2>, f32) {
    let a = *outside.last().expect("an outside");
    let (c, r) = ((a + inner) * 0.5, a.distance(inner) * 0.5);
    let along = (a - c) / r;
    let up = along.perp();
    let rise = r.min(1.2 * MM);
    let points: Vec<Vec2> = (1..=8).map(|k| PI * k as f32 / 8.0).map(|t| c + along * (r * t.cos()) + up * (rise * t.sin())).collect();
    (outside.to_vec(), points, c.y + rise)
}

fn rolled_rim(outside: &[Vec2], inner: Vec2, radius: f32) -> (Vec<Vec2>, Vec<Vec2>, f32) {
    let center = Vec2::new(inner.x + radius, inner.y);
    let start = -60f32.to_radians();
    let stop_y = center.y + radius * start.sin();
    let mut body: Vec<Vec2> = outside.iter().copied().take_while(|p| p.y < stop_y).collect();
    if body.is_empty() {
        body.push(outside[0]);
    }
    let last = *body.last().expect("a body");
    let curl = center + radius * Vec2::new(start.cos(), start.sin());
    body.push(Vec2::new(last.x.max(curl.x - 0.2 * MM), stop_y - 0.3 * MM));
    let points: Vec<Vec2> =
        (0..=14).map(|k| start + (PI - start) * k as f32 / 14.0).map(|a| center + radius * Vec2::new(a.cos(), a.sin())).collect();
    (body, points, center.y + radius)
}

pub fn profile(points: &[Vec2], corners: &[Corner], step: f32) -> Vec<Vec2> {
    mesh::densify(&mesh::rounded(points, corners, false), step, false)
}

#[derive(Clone, Copy, Debug)]
pub struct Wobble {
    radius: f32,
    phase: [f32; 4],
    radial: f32,
    rim: f32,
    height: f32,
}

impl Wobble {
    pub fn thrown(rng: &mut Rng, height: f32, radius: f32, amount: f32) -> Self {
        Self {
            radius,
            phase: std::array::from_fn(|_| rng.range(&(0.0..TAU))),
            radial: rng.range(&(0.4..1.0)) * amount,
            rim: rng.range(&(0.3..1.0)) * amount,
            height,
        }
    }

    pub fn is_none(&self) -> bool {
        self.radial == 0.0 && self.rim == 0.0
    }

    fn radial_offset(&self, theta: f32) -> f32 {
        self.radial
            * (0.6 * (2.0 * theta + self.phase[0]).sin()
                + 0.3 * (3.0 * theta + self.phase[1]).sin()
                + 0.1 * (5.0 * theta + self.phase[2]).sin())
    }

    pub fn apply(&self, shape: Shape) -> Shape {
        if self.is_none() {
            return shape;
        }
        let (rim, height) = (self.rim, self.height);
        shape.deform(|p| {
            let theta = p.z.atan2(p.x);
            let spread = (Vec2::new(p.x, p.z).length() / self.radius).clamp(0.0, 1.0);
            let t = (p.y / height).clamp(0.0, 1.0) * spread * spread;
            let scale = 1.0 + self.radial_offset(theta) * t;
            let lift = height * rim * (0.7 * (3.0 * theta + self.phase[3]).sin() + 0.3 * (2.0 * theta + self.phase[1]).sin()) * t;
            Vec3::new(p.x * scale, p.y + lift, p.z * scale)
        })
    }
}

pub fn pour_lips(shape: Shape, angles: &[f32], from_y: f32, top: f32, lip: f32, half_angle: f32) -> Shape {
    shape.deform(|p| {
        let height = ((p.y - from_y) / (top - from_y)).clamp(0.0, 1.0);
        if height <= 0.0 {
            return p;
        }
        let theta = p.z.atan2(p.x);
        let reach: f32 = angles
            .iter()
            .map(|a| {
                let d = ((theta - a + PI).rem_euclid(TAU) - PI).abs();
                let t = (1.0 - d / half_angle).clamp(0.0, 1.0);
                t * t * (3.0 - 2.0 * t)
            })
            .fold(0.0, f32::max);
        let out = lip * reach * height * height;
        let r = Vec2::new(p.x, p.z).length().max(1e-6);
        let scale = 1.0 + out / r;
        Vec3::new(p.x * scale, p.y - 0.25 * lip * reach * height, p.z * scale)
    })
}

pub fn ring_hulls(outside: &[Vec2], bands: usize, wall: f32, pieces: u32) -> Vec<Hull> {
    let top = outside.last().expect("an outside").y;
    let radius = |y: f32| crate::vessel::radius_at(outside, y);
    (0..bands)
        .flat_map(|k| {
            let (y0, y1) = (top * k as f32 / bands as f32, top * (k + 1) as f32 / bands as f32);
            crate::vessel::ring_band(radius(y0), radius(y1), wall, y0, y1, pieces)
        })
        .collect()
}
