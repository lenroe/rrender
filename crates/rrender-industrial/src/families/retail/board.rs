use std::ops::Range;

use glam::{Vec2, Vec3};

use crate::mesh::{Shape, area2, triangulate};

#[derive(Clone, Debug, Default)]
pub struct Layer {
    pub printed: Shape,
    pub raw: Shape,
}

impl Layer {
    pub fn new() -> Self {
        Self::default()
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Frame {
    pub origin: Vec3,
    pub x: Vec3,
    pub y: Vec3,
}

impl Frame {
    pub fn new(origin: Vec3, x: Vec3, y: Vec3) -> Self {
        Self { origin, x, y }
    }

    pub fn normal(&self) -> Vec3 {
        self.x.cross(self.y)
    }

    pub fn at(&self, p: Vec2) -> Vec3 {
        self.origin + self.x * p.x + self.y * p.y
    }
}

#[derive(Clone, Debug)]
pub struct Section {
    pub points: Vec<Vec2>,
    pub s: Vec<f32>,
    pub closed: bool,
    pub printed_left: bool,
}

impl Section {
    pub fn length(&self) -> f32 {
        *self.s.last().expect("a section")
    }

    fn normals(&self) -> Vec<Vec2> {
        let n = self.points.len();
        let side = if self.printed_left { 1.0 } else { -1.0 };
        (0..n)
            .map(|i| {
                let prev = if i > 0 {
                    self.points[i - 1]
                } else if self.closed {
                    self.points[n - 2]
                } else {
                    self.points[0]
                };
                let next = if i + 1 < n {
                    self.points[i + 1]
                } else if self.closed {
                    self.points[1]
                } else {
                    self.points[n - 1]
                };
                let d = (next - prev).normalize_or_zero();
                Vec2::new(-d.y, d.x) * side
            })
            .collect()
    }
}

pub fn rounded_section(corners: &[Vec2], radius: f32, arc_steps: u32, closed: bool, printed_left: bool) -> Section {
    let n = corners.len();
    let mut points: Vec<Vec2> = Vec::new();
    let round = |i: usize, points: &mut Vec<Vec2>| {
        let p = corners[i];
        let a = (corners[(i + n - 1) % n] - p).normalize();
        let b = (corners[(i + 1) % n] - p).normalize();
        let half = 0.5 * a.angle_to(b).abs();
        let tangent = radius / half.tan();
        let center = p + (a + b).normalize() * (radius / half.sin());
        let (from, to) = (p + a * tangent, p + b * tangent);
        let (a0, mut sweep) = ((from - center).to_angle(), (to - center).to_angle() - (from - center).to_angle());
        while sweep > std::f32::consts::PI {
            sweep -= std::f32::consts::TAU;
        }
        while sweep < -std::f32::consts::PI {
            sweep += std::f32::consts::TAU;
        }
        for k in 0..=arc_steps {
            points.push(center + radius * Vec2::from_angle(a0 + sweep * k as f32 / arc_steps as f32));
        }
    };
    if closed {
        for i in 0..n {
            round(i, &mut points);
        }
        let mid = (arc_steps / 2) as usize;
        points.rotate_left(mid);
        let first = points[0];
        points.push(first);
    } else {
        points.push(corners[0]);
        for i in 1..n - 1 {
            round(i, &mut points);
        }
        points.push(corners[n - 1]);
    }
    let mut s = vec![0.0f32; points.len()];
    for i in 1..points.len() {
        s[i] = s[i - 1] + points[i].distance(points[i - 1]);
    }
    Section { points, s, closed, printed_left }
}

pub struct SweepFrame {
    pub origin: Vec3,
    pub x: Vec3,
    pub y: Vec3,
    pub axis: Vec3,
}

impl SweepFrame {
    fn at(&self, p: Vec2, a: f32) -> Vec3 {
        self.origin + self.x * p.x + self.y * p.y + self.axis * a
    }
}

fn oriented(shape: &mut Shape, corners: [(Vec3, Vec2); 4], normal: Vec3) {
    let (a, b, c) = (corners[0].0, corners[1].0, corners[2].0);
    let forward = (b - a).cross(c - a).dot(normal) >= 0.0;
    let i: Vec<u32> = corners.iter().map(|&(p, uv)| shape.vertex(p, uv)).collect();
    if forward {
        shape.quad(i[0], i[1], i[2], i[3]);
    } else {
        shape.quad(i[3], i[2], i[1], i[0]);
    }
}

pub fn sweep(layer: &mut Layer, section: &Section, frame: &SweepFrame, a: Range<f32>, thickness: f32, uv: impl Fn(f32, f32) -> Vec2) {
    let normals = section.normals();
    let outer = &section.points;
    let inner: Vec<Vec2> = outer.iter().zip(&normals).map(|(p, n)| *p - *n * thickness).collect();
    let flat = |v: Vec2| v.x * frame.x + v.y * frame.y;
    for i in 0..outer.len() - 1 {
        let normal = flat(normals[i] + normals[i + 1]);
        let (s0, s1) = (section.s[i], section.s[i + 1]);
        oriented(
            &mut layer.printed,
            [
                (frame.at(outer[i], a.start), uv(s0, a.start)),
                (frame.at(outer[i + 1], a.start), uv(s1, a.start)),
                (frame.at(outer[i + 1], a.end), uv(s1, a.end)),
                (frame.at(outer[i], a.end), uv(s0, a.end)),
            ],
            normal,
        );
        let blank = Vec2::ZERO;
        oriented(
            &mut layer.raw,
            [
                (frame.at(inner[i], a.start), blank),
                (frame.at(inner[i + 1], a.start), blank),
                (frame.at(inner[i + 1], a.end), blank),
                (frame.at(inner[i], a.end), blank),
            ],
            -normal,
        );
        for (at, normal) in [(a.start, -frame.axis), (a.end, frame.axis)] {
            oriented(
                &mut layer.raw,
                [
                    (frame.at(outer[i], at), blank),
                    (frame.at(outer[i + 1], at), blank),
                    (frame.at(inner[i + 1], at), blank),
                    (frame.at(inner[i], at), blank),
                ],
                normal,
            );
        }
    }
    if !section.closed {
        for i in [0, outer.len() - 1] {
            let along = if i == 0 { outer[0] - outer[1] } else { outer[i] - outer[i - 1] };
            let blank = Vec2::ZERO;
            oriented(
                &mut layer.raw,
                [
                    (frame.at(outer[i], a.start), blank),
                    (frame.at(inner[i], a.start), blank),
                    (frame.at(inner[i], a.end), blank),
                    (frame.at(outer[i], a.end), blank),
                ],
                flat(along),
            );
        }
    }
}

pub fn plate(layer: &mut Layer, frame: &Frame, outline: &[Vec2], holes: &[Vec<Vec2>], thickness: f32, uv: impl Fn(Vec2) -> Vec2) {
    let mut outer = outline.to_vec();
    if area2(&outer) < 0.0 {
        outer.reverse();
    }
    let holes: Vec<Vec<Vec2>> = holes
        .iter()
        .map(|h| {
            let mut h = h.clone();
            if area2(&h) > 0.0 {
                h.reverse();
            }
            h
        })
        .collect();
    let (points, tris) = triangulate(&outer, &holes);
    let n = frame.normal();
    let top = |p: Vec2| frame.at(p);
    let below = |p: Vec2| frame.at(p) - n * thickness;
    layer.printed.face(points.iter().map(|&p| (top(p), uv(p))), &tris, true);
    layer.raw.face(points.iter().map(|&p| (below(p), Vec2::ZERO)), &tris, false);
    for lp in std::iter::once(&outer).chain(holes.iter()) {
        let m = lp.len();
        for i in 0..m {
            let (a, b) = (lp[i], lp[(i + 1) % m]);
            let edge = b - a;
            let side = frame.x * edge.y - frame.y * edge.x;
            oriented(&mut layer.raw, [(top(a), Vec2::ZERO), (top(b), Vec2::ZERO), (below(b), Vec2::ZERO), (below(a), Vec2::ZERO)], side);
        }
    }
}
