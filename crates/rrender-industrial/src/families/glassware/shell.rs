use std::f32::consts::{PI, TAU};

use glam::{Vec2, Vec3};
use rrender_model::{Material, Rng};

use crate::mesh::{self, Corner, Shape, ease};
use crate::metric::MM;

pub const GAP: f32 = 0.25 * MM;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Hue {
    Flint,
    Antique,
    Olive,
    Amber,
    Cobalt,
    Black,
    Aqua,
}

impl Hue {
    pub fn name(self) -> &'static str {
        match self {
            Self::Flint => "flint",
            Self::Antique => "antique green",
            Self::Olive => "olive",
            Self::Amber => "amber",
            Self::Cobalt => "cobalt",
            Self::Black => "black",
            Self::Aqua => "aqua",
        }
    }

    pub fn material(self, rng: &mut Rng, frosted: bool) -> Material {
        let (color, distance) = match self {
            Self::Flint => (Vec3::new(0.93, 0.975, 0.95), 0.1),
            Self::Antique => (Vec3::new(0.24, 0.52, 0.18), 0.0035),
            Self::Olive => (Vec3::new(0.55, 0.5, 0.14), 0.003),
            Self::Amber => (Vec3::new(0.72, 0.36, 0.07), 0.003),
            Self::Cobalt => (Vec3::new(0.12, 0.24, 0.85), 0.004),
            Self::Black => (Vec3::new(0.18, 0.18, 0.16), 0.0015),
            Self::Aqua => (Vec3::new(0.5, 0.82, 0.78), 0.006),
        };
        let roughness = if frosted { rng.range(&(0.25..0.45)) } else { rng.range(&(0.0..0.012)) };
        Material::glass(1.52).absorption(color, distance * rng.range(&(0.8..1.25))).roughness(roughness)
    }
}

pub fn outline(points: &[(Vec2, f32)], step: f32) -> Vec<Vec2> {
    let at: Vec<Vec2> = points.iter().map(|p| p.0).collect();
    let corners: Vec<Corner> = points.iter().map(|p| if p.1 > 0.0 { Corner::Fillet(p.1) } else { Corner::Sharp }).collect();
    mesh::densify(&mesh::rounded(&at, &corners, false), step, false)
}

pub fn wall_profile(base: f32, side: f32, heel: f32) -> impl Fn(f32) -> f32 {
    move |y: f32| side + (base - side) * ease((heel - y) / heel)
}

fn offset_open(points: &[Vec2], amount: impl Fn(Vec2) -> f32) -> Vec<Vec2> {
    let n = points.len();
    (0..n)
        .map(|i| {
            let before = if i > 0 { (points[i] - points[i - 1]).normalize_or_zero() } else { Vec2::ZERO };
            let after = if i + 1 < n { (points[i + 1] - points[i]).normalize_or_zero() } else { before };
            let d = (before + after).normalize_or(Vec2::Y);
            points[i] + d.perp() * amount(points[i])
        })
        .collect()
}

fn distance_to(polyline: &[Vec2], p: Vec2) -> f32 {
    polyline
        .windows(2)
        .map(|w| {
            let ab = w[1] - w[0];
            let t = ((p - w[0]).dot(ab) / ab.length_squared().max(1e-12)).clamp(0.0, 1.0);
            p.distance(w[0] + ab * t)
        })
        .fold(f32::MAX, f32::min)
}

fn relax(points: &mut [Vec2], passes: usize) {
    for _ in 0..passes {
        let copy = points.to_vec();
        for i in 1..copy.len().saturating_sub(1) {
            points[i] = copy[i] * 0.5 + (copy[i - 1] + copy[i + 1]) * 0.25;
        }
    }
}

pub fn fair(points: &mut [Vec2], from_y: f32, to_y: f32, passes: usize) {
    let start = points.iter().position(|p| p.y >= from_y).unwrap_or(0);
    let end = points.iter().rposition(|p| p.y <= to_y).unwrap_or(points.len() - 1);
    if end > start + 2 {
        relax(&mut points[start..=end], passes);
    }
}

pub fn rounded_polygon_radius(n: u32, apothem: f32, corner: f32, theta: f32) -> f32 {
    let sector = TAU / n as f32;
    let half = 0.5 * sector;
    let a = (theta.rem_euclid(sector) - half).abs();
    let corner = corner.clamp(1e-5, 0.95 * apothem);
    let tangent = ((apothem - corner) * half.tan()).atan2(apothem);
    if a <= tangent {
        return apothem / a.cos();
    }
    let center = (apothem - corner) / half.cos();
    let beta = half - a;
    center * beta.cos() + (corner * corner - (center * beta.sin()).powi(2)).max(0.0).sqrt()
}

#[derive(Clone, Debug)]
pub struct Shell {
    pub outside: Vec<Vec2>,
    pub inside: Vec<Vec2>,
    pub section: Vec<Vec2>,
    pub rings_outside: usize,
}

impl Shell {
    pub fn new(outside: Vec<Vec2>, wall: impl Fn(f32) -> f32, bore: Option<(f32, f32)>) -> Self {
        let raw = offset_open(&outside, |p| wall(p.y));
        let mut inside: Vec<Vec2> = raw
            .into_iter()
            .filter(|p| p.x >= 0.0 && distance_to(&outside, *p) >= 0.9 * wall(p.y))
            .map(|p| match bore {
                Some((from, r)) if p.y >= from => Vec2::new(p.x.min(r), p.y),
                _ => p,
            })
            .collect();
        if inside.first().is_none_or(|p| p.x > 1e-6) {
            let y = inside.first().map_or(outside[0].y + wall(outside[0].y), |p| p.y);
            inside.insert(0, Vec2::new(0.0, y));
        }
        relax(&mut inside, 3);
        inside[0].x = 0.0;
        if let Some((_, r)) = bore {
            let last = *inside.last().expect("an inside");
            let rim = outside[outside.len() - 1];
            if last.y < rim.y - 1.0 * MM {
                inside.push(Vec2::new(r, rim.y - 0.6 * MM));
            }
        }
        let rings_outside = outside.len() + 7;
        let mut section = outside.clone();
        let (a, b) = (*outside.last().expect("an outside"), *inside.last().expect("an inside"));
        let (c, r) = ((a + b) * 0.5, a.distance(b) * 0.5);
        let (along, up) = ((a - c) / r, ((a - c) / r).perp());
        section.extend((1..8).map(|k| {
            let t = PI * k as f32 / 8.0;
            c + along * (r * t.cos()) + up * (r.min(0.45 * MM) * t.sin())
        }));
        section.extend(inside.iter().rev());
        Self { outside, inside, section, rings_outside }
    }

    pub fn is_outside(&self, ring: usize) -> bool {
        ring < self.rings_outside
    }

    pub fn volume(&self, below: f32) -> f32 {
        self.inside
            .windows(2)
            .filter(|w| w[0].y.min(w[1].y) < below)
            .map(|w| {
                let (a, b) = (w[0], w[1]);
                PI * (a.x * a.x + a.x * b.x + b.x * b.x) / 3.0 * (a.y - b.y).abs()
            })
            .sum()
    }

    pub fn radius_at(&self, y: f32) -> f32 {
        crate::vessel::radius_at(&self.outside, y)
    }

    pub fn liquid(&self, level: f32, meniscus: f32) -> Vec<Vec2> {
        let offset = offset_open(&self.inside, |_| GAP);
        let mut p: Vec<Vec2> = Vec::with_capacity(offset.len() + 24);
        for w in offset.windows(2) {
            p.push(w[0]);
            if w[0].y < level && w[1].y >= level {
                let t = (level - w[0].y) / (w[1].y - w[0].y);
                p.push(w[0].lerp(w[1], t));
                break;
            }
        }
        p[0].x = 0.0;
        let edge = *p.last().expect("a liquid wall");
        for k in 1..=18 {
            let d = edge.x * (k as f32 / 18.0).powi(2);
            p.push(Vec2::new((edge.x - d).max(0.0), edge.y - meniscus * (1.0 - (-d / (2.2 * MM)).exp())));
        }
        p
    }
}

pub fn columns(base: u32, refine: &[(f32, f32, f32)]) -> Vec<f32> {
    let mut all: Vec<f32> = (0..base).map(|k| TAU * k as f32 / base as f32).collect();
    for &(center, half, step) in refine {
        let n = (half / step).ceil() as i32;
        all.extend((-n..=n).map(|k| (center + step * k as f32).rem_euclid(TAU)));
    }
    all.sort_by(f32::total_cmp);
    all.dedup_by(|a, b| (*a - *b).abs() < 1e-4);
    all
}

pub fn radial_at(thetas: &[f32], rings: usize, f: impl Fn(f32, usize) -> Vec2) -> Shape {
    let mut s = Shape::new();
    if rings < 2 || thetas.len() < 3 {
        return s;
    }
    let profile: Vec<Vec2> = (0..rings).map(|i| f(0.0, i)).collect();
    let around = TAU * profile.iter().map(|p| p.x).fold(0.0, f32::max);
    let mut v = vec![0.0f32; rings];
    for i in 1..rings {
        v[i] = v[i - 1] + profile[i].distance(profile[i - 1]);
    }
    let cols = thetas.len() + 1;
    for (i, &v) in v.iter().enumerate() {
        for j in 0..cols {
            let theta = if j == cols - 1 { TAU } else { thetas[j] };
            let p = f(thetas[j % thetas.len()], i);
            s.vertex(Vec3::new(p.x * theta.cos(), p.y, -p.x * theta.sin()), Vec2::new(around * theta / TAU, v));
        }
    }
    let cols = cols as u32;
    for i in 0..rings as u32 - 1 {
        for j in 0..cols - 1 {
            let (a, b) = (i * cols + j, i * cols + j + 1);
            s.quad(a, b, b + cols, a + cols);
        }
    }
    s
}

pub fn near_angle(theta: f32, center: f32) -> f32 {
    (theta - center + PI).rem_euclid(TAU) - PI
}

pub fn seam(theta: f32, radius: f32, half_width: f32) -> f32 {
    let d = near_angle(theta, 0.0).abs().min(near_angle(theta, PI).abs()) * radius;
    1.0 - ease(d / half_width)
}

#[derive(Clone, Debug)]
pub struct Wobble {
    terms: Vec<(i32, f32, f32, f32)>,
}

impl Wobble {
    pub fn new(rng: &mut Rng, amplitude: f32, lobes: &[i32], along: f32) -> Self {
        let terms = lobes
            .iter()
            .map(|&m| {
                (
                    m,
                    rng.range(&(0.5..1.5)) * along * if rng.chance(0.5) { 1.0 } else { -1.0 },
                    rng.range(&(0.0..TAU)),
                    amplitude * rng.range(&(0.4..1.0)),
                )
            })
            .collect();
        Self { terms }
    }

    pub fn none() -> Self {
        Self { terms: Vec::new() }
    }

    pub fn at(&self, theta: f32, y: f32) -> f32 {
        self.terms.iter().map(|&(m, n, phase, a)| a * (m as f32 * theta + n * y + phase).sin()).sum()
    }
}

#[derive(Clone, Debug)]
pub struct Relief {
    segments: Vec<(Vec2, Vec2)>,
    pub center: f32,
    pub radius: f32,
    pub half_width: f32,
    pub soft: f32,
    pub depth: f32,
    pub span: Vec2,
    pub band: (f32, f32),
}

impl Relief {
    pub fn lettering(text: &str, center: f32, radius: f32, y: f32, height: f32, stroke: f32, depth: f32) -> Self {
        let segments = crate::text::stroke_segments(text, Vec2::new(0.0, y), height);
        Self::from_segments(segments, center, radius, stroke, depth)
    }

    pub fn from_segments(segments: Vec<(Vec2, Vec2)>, center: f32, radius: f32, stroke: f32, depth: f32) -> Self {
        let (lo, hi) = segments.iter().flat_map(|s| [s.0, s.1]).fold((Vec2::MAX, Vec2::MIN), |(l, h), p| (l.min(p), h.max(p)));
        let pad = stroke + 0.6 * MM;
        Self {
            center,
            radius,
            half_width: 0.5 * stroke,
            soft: 0.45 * stroke,
            depth,
            span: Vec2::new(0.5 * (hi.x - lo.x) + pad, 0.0),
            band: (lo.y - pad, hi.y + pad),
            segments,
        }
    }

    pub fn height(&self, theta: f32, y: f32) -> f32 {
        if y < self.band.0 || y > self.band.1 {
            return 0.0;
        }
        let s = near_angle(theta, self.center) * self.radius;
        if s.abs() > self.span.x {
            return 0.0;
        }
        let p = Vec2::new(s, y);
        let mut best = f32::MAX;
        for &(a, b) in &self.segments {
            let ab = b - a;
            let t = ((p - a).dot(ab) / ab.length_squared().max(1e-12)).clamp(0.0, 1.0);
            best = best.min(p.distance(a + ab * t));
        }
        self.depth * (1.0 - ease((best - self.half_width + self.soft) / (2.0 * self.soft)))
    }

    pub fn refine(&self, step: f32) -> (f32, f32, f32) {
        (self.center, self.span.x / self.radius, step / self.radius)
    }
}

pub fn densify_band(points: &[Vec2], band: (f32, f32), step: f32) -> Vec<Vec2> {
    let mut out = Vec::with_capacity(points.len() * 2);
    for w in points.windows(2) {
        let (a, b) = (w[0], w[1]);
        out.push(a);
        let crosses = a.y.max(b.y) > band.0 && a.y.min(b.y) < band.1;
        if crosses {
            let n = (a.distance(b) / step).floor() as i32;
            out.extend((1..n).map(|k| a.lerp(b, k as f32 / n as f32)));
        }
    }
    if let Some(&last) = points.last() {
        out.push(last);
    }
    out
}

pub fn thread(y: f32, theta: f32, start: f32, pitch: f32, height: f32, width: f32, turns: f32) -> f32 {
    let along = (y - start) / pitch - theta / TAU;
    let wrap = ((along - along.floor()) * pitch - 0.5 * pitch).abs();
    let extent = (y - start).clamp(0.0, turns * pitch);
    let taper = ease(extent / (0.5 * pitch)) * ease((turns * pitch - extent) / (0.5 * pitch));
    height * taper * (1.0 - ease((wrap - 0.5 * width) / (0.4 * width)))
}
