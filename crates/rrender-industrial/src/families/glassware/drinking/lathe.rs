use std::f32::consts::{PI, TAU};

use glam::{Vec2, Vec3};
use rrender_model::{Material, Rng};

use super::super::capacity;
use crate::hull::Hull;
use crate::mesh::{Shape, ease};
use crate::metric::MM;
use crate::vessel::Vessel;
use crate::{Part, finish};

const MIN_RELIEF_WALL: f32 = 0.9e-3;
const MAX_DECOR_SEGMENTS: u32 = 360;
const MAX_BODY_TRIANGLES: usize = 260_000;
const MIN_BODY_SEGMENTS: u32 = 64;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Tint {
    Clear,
    Crystal,
    Aqua,
    Smoke,
    Amber,
    Cobalt,
    Rose,
    Emerald,
    Olive,
}

impl Tint {
    pub fn name(self) -> &'static str {
        match self {
            Self::Clear => "clear",
            Self::Crystal => "crystal",
            Self::Aqua => "recycled aqua",
            Self::Smoke => "smoke",
            Self::Amber => "amber",
            Self::Cobalt => "cobalt",
            Self::Rose => "rose",
            Self::Emerald => "emerald",
            Self::Olive => "olive",
        }
    }

    pub fn tableware(rng: &mut Rng) -> Self {
        rng.weighted(&[
            (Self::Clear, 8.0),
            (Self::Smoke, 0.7),
            (Self::Amber, 0.6),
            (Self::Cobalt, 0.5),
            (Self::Rose, 0.5),
            (Self::Emerald, 0.5),
            (Self::Olive, 0.3),
        ])
    }

    fn absorption(self) -> (Vec3, f32) {
        match self {
            Self::Clear => (Vec3::new(0.93, 0.975, 0.95), 0.1),
            Self::Crystal => (Vec3::new(0.985, 0.985, 0.98), 0.1),
            Self::Aqua => (Vec3::new(0.58, 0.86, 0.76), 0.012),
            Self::Smoke => (Vec3::new(0.52, 0.5, 0.48), 0.006),
            Self::Amber => (Vec3::new(0.74, 0.38, 0.08), 0.004),
            Self::Cobalt => (Vec3::new(0.1, 0.2, 0.75), 0.004),
            Self::Rose => (Vec3::new(0.86, 0.48, 0.56), 0.006),
            Self::Emerald => (Vec3::new(0.2, 0.62, 0.3), 0.009),
            Self::Olive => (Vec3::new(0.52, 0.56, 0.16), 0.009),
        }
    }

    fn ior(self) -> f32 {
        if self == Self::Crystal { 1.57 } else { 1.52 }
    }
}

pub(super) fn glass(rng: &mut Rng, tint: Tint) -> Material {
    let (color, distance) = tint.absorption();
    Material::glass(tint.ior()).absorption(color, distance * rng.range(&(0.85..1.2))).roughness(rng.range(&(0.0..0.008))).worn(
        if rng.chance(0.3) { rng.range(&(0.0..0.012)) } else { 0.0 },
        rng.range(&(0.0..0.05)),
        0.0,
    )
}

fn frosted(rng: &mut Rng, tint: Tint) -> Material {
    let (color, distance) = tint.absorption();
    Material::glass(tint.ior()).absorption(color, distance).roughness(rng.range(&(0.32..0.5)))
}

pub(super) fn spline(keys: &[Vec2], per_span: usize) -> Vec<Vec2> {
    let n = keys.len();
    let mut out = Vec::with_capacity(per_span * (n - 1) + 1);
    for i in 0..n - 1 {
        let p0 = if i > 0 { keys[i - 1] } else { 2.0 * keys[0] - keys[1] };
        let (p1, p2) = (keys[i], keys[i + 1]);
        let p3 = if i + 2 < n { keys[i + 2] } else { 2.0 * keys[n - 1] - keys[n - 2] };
        for s in 0..per_span {
            let t = s as f32 / per_span as f32;
            let (t2, t3) = (t * t, t * t * t);
            out.push(0.5 * (2.0 * p1 + (p2 - p0) * t + (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * t2 + (3.0 * p1 - p0 - 3.0 * p2 + p3) * t3));
        }
    }
    out.push(keys[n - 1]);
    out
}

pub(super) fn refine(points: &[Vec2], band: Option<(f32, f32)>, fine: f32, coarse: f32) -> Vec<Vec2> {
    let mut out = Vec::with_capacity(points.len() * 2);
    for w in points.windows(2) {
        let (a, b) = (w[0], w[1]);
        let inside = band.is_some_and(|(y0, y1)| a.y.max(b.y) > y0 - 2.0 * MM && a.y.min(b.y) < y1 + 2.0 * MM);
        let step = if inside { fine } else { coarse };
        let k = (a.distance(b) / step).ceil().max(1.0) as u32;
        out.extend((0..k).map(|j| a.lerp(b, j as f32 / k as f32)));
    }
    if let Some(&last) = points.last() {
        out.push(last);
    }
    out
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Lip {
    FirePolished,
    Cut,
    Bead(f32),
}

impl Lip {
    fn points(self, outer: Vec2, inner: Vec2) -> Vec<Vec2> {
        let center = 0.5 * (outer + inner);
        let half = 0.5 * outer.distance(inner);
        let along = (outer - center) / half;
        let up = along.perp();
        match self {
            Self::Cut => vec![center + along * (0.82 * half) + up * (0.2 * half), center - along * (0.82 * half) + up * (0.2 * half)],
            Self::FirePolished => (1..10)
                .map(|k| {
                    let t = PI * k as f32 / 10.0;
                    center + along * (half * t.cos()) + up * (0.85 * half * t.sin())
                })
                .collect(),
            Self::Bead(extra) => (1..14)
                .map(|k| {
                    let t = PI * k as f32 / 14.0;
                    let r = half + extra * t.sin().powi(2);
                    center + along * (r * t.cos()) + up * ((half + 0.6 * extra) * t.sin())
                })
                .collect(),
        }
    }
}

#[derive(Clone, Debug)]
pub struct Turned {
    pub outer: Vec<Vec2>,
    pub inner: Vec<Vec2>,
    pub lip: Lip,
}

impl Turned {
    fn lip_points(&self) -> Vec<Vec2> {
        self.lip.points(*self.outer.last().expect("an outer"), self.inner[0])
    }

    pub fn section(&self) -> Vec<Vec2> {
        let mut s = self.outer.clone();
        s.extend(self.lip_points());
        s.extend(self.inner.iter().copied());
        s
    }

    pub fn outside_rings(&self) -> usize {
        self.outer.len() + self.lip_points().len()
    }

    pub fn rim(&self) -> f32 {
        self.outer.last().expect("an outer").y
    }

    pub fn capacity(&self) -> f32 {
        capacity(&self.inner)
    }

    pub fn level(&self, volume: f32) -> f32 {
        let floor = self.inner.last().expect("an inner").y;
        let rim = self.rim();
        let mut y = floor;
        while y < rim {
            let clipped: Vec<Vec2> = self.inner.iter().map(|p| Vec2::new(p.x, p.y.min(y))).collect();
            if capacity(&clipped) >= volume {
                break;
            }
            y += 0.25 * MM;
        }
        y
    }

    pub fn hulls(&self, floor: f32, wall: f32, bands: usize, pieces: u32) -> Vec<Hull> {
        Vessel { outside: self.outer.clone(), wall, floor, fillet: 0.0, bore: None }.hulls(bands, pieces)
    }
}

pub(super) fn base_points(radius: f32, ring: f32, heel: f32, kick: f32) -> (Vec<Vec2>, Vec<crate::mesh::Corner>) {
    use crate::mesh::Corner;
    let ring_in = (radius - heel - ring).max(0.35 * radius);
    (
        vec![Vec2::new(0.0, kick), Vec2::new(0.55 * ring_in, kick * 0.92), Vec2::new(ring_in, 0.0), Vec2::new(radius, 0.0)],
        vec![Corner::Sharp, Corner::Fillet(2.0 * MM), Corner::Fillet(0.7 * ring), Corner::Fillet(heel)],
    )
}

pub(super) fn inner_wall(outer: &[Vec2], floor: f32, wall: impl Fn(f32) -> f32) -> Vec<Vec2> {
    let mut inner: Vec<Vec2> =
        outer.iter().rev().filter(|p| p.y > floor + 0.5 * MM).map(|p| Vec2::new((p.x - wall(p.y)).max(0.1 * MM), p.y)).collect();
    inner.dedup_by(|a, b| a.distance(*b) < 1.0e-5);
    inner
}

pub(super) fn cup_floor(mut wall: Vec<Vec2>, floor: f32, fillet: f32, dome: f32) -> Vec<Vec2> {
    use crate::mesh::{Corner, rounded};
    let foot = wall.pop().expect("a wall");
    let corners = [wall.last().copied().unwrap_or(foot), Vec2::new(foot.x, floor), Vec2::new(0.0, floor + dome)];
    let curve = rounded(&corners, &[Corner::Sharp, Corner::Fillet(fillet), Corner::Sharp], false);
    wall.extend(curve.into_iter().skip(1));
    wall
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wobble {
    terms: [(f32, f32, f32, f32); 4],
    tilt: f32,
    tilt_phase: f32,
    height: f32,
}

impl Wobble {
    pub fn sample(rng: &mut Rng, strength: f32, height: f32) -> Self {
        let term = |rng: &mut Rng, k: f32, amp: f32| {
            (k, rng.range(&(0.0..TAU)), rng.range(&(0.0..TAU)) / height, amp * strength * rng.range(&(0.5..1.0)))
        };
        Self {
            terms: [term(rng, 2.0, 0.004), term(rng, 3.0, 0.003), term(rng, 5.0, 0.0015), term(rng, 7.0, 0.0008)],
            tilt: strength * rng.range(&(0.2..0.8)) * MM,
            tilt_phase: rng.range(&(0.0..TAU)),
            height,
        }
    }

    fn apply(&self, theta: f32, p: Vec2) -> Vec2 {
        let scale: f32 = self.terms.iter().map(|&(k, phase, along, amp)| amp * (k * theta + phase + along * p.y).sin()).sum();
        let lift = self.tilt * (p.y / self.height).clamp(0.0, 1.0).powi(3) * (theta - self.tilt_phase).cos();
        Vec2::new(p.x * (1.0 + scale), p.y + lift)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Relief {
    Plain,
    Panels { count: u32, y0: f32, y1: f32, arch: f32, soft: f32 },
    Flutes { count: u32, y0: f32, y1: f32, depth: f32 },
    Swirl { count: u32, y0: f32, y1: f32, depth: f32, turns: f32 },
    Rings { pitch: f32, y0: f32, y1: f32, depth: f32 },
    Dimples { count: u32, rows: u32, y0: f32, y1: f32, depth: f32 },
    Hobnails { count: u32, rows: u32, y0: f32, y1: f32, height: f32 },
    Diamonds { count: u32, y0: f32, y1: f32, depth: f32 },
    Hammered { count: u32, rows: u32, y0: f32, y1: f32, depth: f32, seed: u32 },
    Weave { count: u32, rows: u32, y0: f32, y1: f32, depth: f32 },
}

impl Relief {
    pub fn name(self) -> &'static str {
        match self {
            Self::Plain => "plain",
            Self::Panels { .. } => "paneled",
            Self::Flutes { .. } => "fluted",
            Self::Swirl { .. } => "swirl-ribbed",
            Self::Rings { .. } => "ringed",
            Self::Dimples { .. } => "dimpled",
            Self::Hobnails { .. } => "hobnail",
            Self::Diamonds { .. } => "diamond cut",
            Self::Hammered { .. } => "hammered",
            Self::Weave { .. } => "basket cut",
        }
    }

    pub fn band(self) -> Option<(f32, f32)> {
        match self {
            Self::Plain => None,
            Self::Panels { y0, y1, .. }
            | Self::Flutes { y0, y1, .. }
            | Self::Swirl { y0, y1, .. }
            | Self::Rings { y0, y1, .. }
            | Self::Dimples { y0, y1, .. }
            | Self::Hobnails { y0, y1, .. }
            | Self::Diamonds { y0, y1, .. }
            | Self::Weave { y0, y1, .. }
            | Self::Hammered { y0, y1, .. } => Some((y0, y1)),
        }
    }

    fn around(self) -> u32 {
        match self {
            Self::Panels { count, .. }
            | Self::Flutes { count, .. }
            | Self::Swirl { count, .. }
            | Self::Dimples { count, .. }
            | Self::Hobnails { count, .. }
            | Self::Weave { count, .. }
            | Self::Diamonds { count, .. } => count,
            Self::Plain | Self::Rings { .. } | Self::Hammered { .. } => 0,
        }
    }

    pub fn segments(self, radius: f32, base: u32) -> u32 {
        let per = match self {
            Self::Plain => return base,
            Self::Rings { .. } => return base.max(96),
            Self::Hammered { .. } => return base.max(((TAU * radius) / (1.1 * MM)) as u32),
            Self::Panels { soft, .. } if soft < 0.05 * MM => 8,
            Self::Panels { .. } => 12,
            Self::Flutes { .. } | Self::Swirl { .. } => 12,
            Self::Dimples { .. } | Self::Hobnails { .. } => 16,
            Self::Diamonds { .. } => 20,
            Self::Weave { .. } => 18,
        };
        let n = self.around();
        (base.div_ceil(n) * n).max(per * n)
    }

    pub fn repeats(self) -> Option<u32> {
        match self.around() {
            0 => None,
            n => Some(n),
        }
    }

    pub fn irregular(self) -> bool {
        matches!(self, Self::Hammered { .. })
    }

    pub fn hammered(rng: &mut Rng, radius: f32, y0: f32, y1: f32, depth: f32) -> Self {
        let cell = rng.range(&(4.5..9.0)) * MM;
        let count = ((TAU * radius / cell) as u32).max(8);
        let rows = (((y1 - y0) / cell) as u32).max(2);
        Self::Hammered { count, rows, y0, y1, depth, seed: rng.below(100_000) as u32 }
    }

    pub fn offset(self, r: f32, theta: f32, y: f32) -> f32 {
        let Some((y0, y1)) = self.band() else { return 0.0 };
        if y < y0 || y > y1 {
            return 0.0;
        }
        let fade = (0.25 * (y1 - y0)).clamp(0.2 * MM, 2.5 * MM);
        let window = ease((y - y0) / fade) * ease((y1 - y) / fade);
        window
            * match self {
                Self::Plain => 0.0,
                Self::Panels { count, y1, arch, soft, .. } => {
                    let n = count as f32;
                    let a = theta.rem_euclid(TAU / n) - PI / n;
                    let top = y1 - arch * (a / (PI / n)).powi(2);
                    let w = ease((top - y) / fade.max(1.0 * MM));
                    let cut = (r - r * (PI / n).cos() / a.cos().max(1e-6)).max(0.0);
                    -w * ((cut * cut + soft * soft).sqrt() - soft)
                }
                Self::Flutes { count, depth, .. } => -depth * (0.5 + 0.5 * (count as f32 * theta).cos()).powf(1.4),
                Self::Swirl { count, y0, y1, depth, turns } => {
                    let twist = turns * TAU * (y - y0) / (y1 - y0);
                    -depth * (0.5 + 0.5 * (count as f32 * (theta + twist)).cos()).powf(1.4)
                }
                Self::Rings { pitch, y0, depth, .. } => -depth * (0.5 + 0.5 * (TAU * (y - y0) / pitch).cos()).powi(2),
                Self::Dimples { count, rows, y0, y1, depth } => {
                    let d = lattice_distance(r, theta, y, count, rows, y0, y1);
                    -depth * (1.0 - d * d).max(0.0)
                }
                Self::Hobnails { count, rows, y0, y1, height } => {
                    let d = lattice_distance(r, theta, y, count, rows, y0, y1);
                    height * (1.0 - (d / 0.82).powi(2)).max(0.0).sqrt()
                }
                Self::Diamonds { count, y0, depth, .. } => {
                    let u = theta * count as f32 / TAU;
                    let v = (y - y0) * count as f32 / (TAU * r);
                    let groove = |x: f32| 1.0 - 2.0 * (x.rem_euclid(1.0) - 0.5).abs();
                    let g = groove(u + v).max(groove(u - v));
                    -depth * ((g - 0.45) / 0.55).max(0.0).powf(0.9)
                }
                Self::Weave { count, rows, y0, y1, depth } => {
                    let u = theta * count as f32 / TAU;
                    let v = (y - y0) / (y1 - y0) * rows as f32;
                    let across = if (u.floor() as i32 + v.floor() as i32).rem_euclid(2) == 0 { u } else { v };
                    let line = (across * 5.0).rem_euclid(1.0);
                    -depth * (1.0 - (2.0 * line - 1.0).abs()).powf(1.5)
                }
                Self::Hammered { count, rows, y0, y1, depth, seed } => {
                    let d = cell_distance(theta, y, count, rows, y0, y1, seed);
                    -depth * (1.0 - d * d).max(0.0)
                }
            }
    }
}

fn scatter(i: i32, j: i32, seed: u32, salt: f32) -> f32 {
    let x = (i as f32 * 12.9898 + j as f32 * 78.233 + seed as f32 * 0.137 + salt).sin() * 43758.547;
    x - x.floor()
}

fn cell_distance(theta: f32, y: f32, count: u32, rows: u32, y0: f32, y1: f32, seed: u32) -> f32 {
    let (n, row_h) = (count as f32, (y1 - y0) / rows as f32);
    let (u, v) = (theta * n / TAU, (y - y0) / row_h);
    let (cu, cv) = (u.floor() as i32, v.floor() as i32);
    let mut best = f32::MAX;
    for j in cv - 1..=cv + 1 {
        for i in cu - 1..=cu + 1 {
            let wrapped = i.rem_euclid(count as i32);
            let center_u = i as f32 + 0.15 + 0.7 * scatter(wrapped, j, seed, 0.0);
            let center_v = j as f32 + 0.15 + 0.7 * scatter(wrapped, j, seed, 1.7);
            best = best.min((u - center_u).hypot(v - center_v));
        }
    }
    (best / 0.72).min(1.0)
}

fn lattice_distance(r: f32, theta: f32, y: f32, count: u32, rows: u32, y0: f32, y1: f32) -> f32 {
    let (n, row_h) = (count as f32, (y1 - y0) / rows as f32);
    let pitch = TAU * r / n;
    let v = (y - y0) / row_h - 0.5;
    let row = v.round();
    let mut best = f32::MAX;
    for j in [row - 1.0, row, row + 1.0] {
        if j < 0.0 || j >= rows as f32 {
            continue;
        }
        let shift = if (j as i32).rem_euclid(2) == 0 { 0.0 } else { 0.5 };
        let u = (theta * n / TAU + shift).rem_euclid(1.0);
        let du = (u - 0.5).abs() * pitch;
        let dv = (v - j).abs() * row_h;
        let d = ((du / (0.5 * pitch)).powi(2) + (dv / (0.5 * row_h)).powi(2)).sqrt();
        best = best.min(d);
    }
    best
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Paint {
    Frost,
    Enamel(Vec3),
    Gold,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Motif {
    Solid,
    Dots(u32),
    Stripes(u32),
    Zigzag(u32),
    Scales(u32),
    Checks(u32, u32),
    Leaves(u32),
}

impl Motif {
    fn covers(self, u: f32, v: f32) -> bool {
        let wrap = |x: f32| x.rem_euclid(1.0);
        match self {
            Self::Solid => true,
            Self::Dots(n) => {
                let (a, b) = (wrap(u * n as f32) - 0.5, v - 0.5);
                a * a + b * b < 0.13
            }
            Self::Stripes(n) => wrap(u * n as f32) < 0.45,
            Self::Zigzag(n) => (v - (0.5 + 0.34 * (2.0 * (wrap(u * n as f32) - 0.5).abs() * 2.0 - 1.0))).abs() < 0.14,
            Self::Scales(n) => {
                let (a, row) = (wrap(u * n as f32 + 0.5 * (v * 3.0).floor()) - 0.5, wrap(v * 3.0));
                row > 0.55 - 0.45 * (1.0 - (2.0 * a).powi(2)).max(0.0) && row < 0.92
            }
            Self::Checks(n, rows) => ((u * n as f32).floor() as i32 + (v * rows as f32).floor() as i32).rem_euclid(2) == 0,
            Self::Leaves(n) => {
                let phase = wrap(u * n as f32);
                let stem = 0.5 + 0.2 * (TAU * phase).sin();
                let leaf = |center: f32, side: f32| {
                    let tip = 0.5 + 0.2 * (TAU * center).sin() + side * 0.2;
                    ((phase - center) * 5.0).powi(2) + ((v - tip) * 4.2).powi(2) < 1.0
                };
                (v - stem).abs() < 0.05 || leaf(0.25, -1.0) || leaf(0.75, 1.0)
            }
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Decor {
    pub y0: f32,
    pub y1: f32,
    pub paint: Paint,
    pub motif: Motif,
}

impl Decor {
    pub fn band(y0: f32, y1: f32, paint: Paint) -> Self {
        Self { y0, y1, paint, motif: Motif::Solid }
    }

    fn covers(self, theta: f32, y: f32, outside: bool) -> bool {
        if y < self.y0 || y > self.y1 {
            return false;
        }
        if !outside && self.paint != Paint::Gold {
            return false;
        }
        self.motif.covers(theta / TAU, (y - self.y0) / (self.y1 - self.y0))
    }

    fn material(self, rng: &mut Rng, tint: Tint) -> Material {
        match self.paint {
            Paint::Frost => frosted(rng, tint),
            Paint::Enamel(color) => Material::plastic(color, rng.range(&(0.24..0.42))).worn(rng.range(&(0.0..0.2)), 0.0, 0.0),
            Paint::Gold => Material::metal(finish::f0::GOLD, rng.range(&(0.12..0.28))).worn(rng.range(&(0.1..0.5)), 0.0, 0.0),
        }
    }
}

pub(super) fn decor_segments(decors: &[Decor], radius: f32, base: u32) -> u32 {
    if decors.iter().any(|d| d.motif != Motif::Solid) {
        base.max(((TAU * radius / (0.8 * MM)) as u32).min(MAX_DECOR_SEGMENTS))
    } else {
        base
    }
}

pub(super) fn columns(segments: u32, seams: &[f32], halfwidth: f32) -> Vec<f32> {
    let mut thetas: Vec<f32> = (0..segments).map(|k| TAU * k as f32 / segments as f32).collect();
    for &seam in seams {
        thetas.extend((-3i32..=3).map(|k| (seam + halfwidth * k as f32 / 3.0).rem_euclid(TAU)));
    }
    thetas.sort_by(f32::total_cmp);
    thetas.dedup_by(|a, b| (*a - *b).abs() < 1e-4);
    thetas
}

pub(super) fn painted_lathe(
    section: &[Vec2],
    thetas: &[f32],
    slots: usize,
    position: impl Fn(f32, usize) -> Vec2,
    paint: impl Fn(f32, f32, usize) -> usize,
) -> Vec<Shape> {
    let (rings, n) = (section.len(), thetas.len());
    let cols = n + 1;
    let around = TAU * section.iter().map(|p| p.x).fold(0.0, f32::max);
    let mut v = vec![0.0f32; rings];
    for i in 1..rings {
        v[i] = v[i - 1] + section[i].distance(section[i - 1]);
    }
    let vertex_at = |i: usize, j: usize| {
        let theta = if j == n { thetas[0] + TAU } else { thetas[j] };
        let p = position(theta.rem_euclid(TAU), i);
        (Vec3::new(p.x * theta.cos(), p.y, -p.x * theta.sin()), Vec2::new(around * theta / TAU, v[i]))
    };
    let mut shapes: Vec<Shape> = (0..slots).map(|_| Shape::new()).collect();
    let mut seen: Vec<Vec<u32>> = vec![vec![u32::MAX; rings * cols]; slots];
    for i in 0..rings - 1 {
        for j in 0..n {
            let next = if j + 1 == n { thetas[0] + TAU } else { thetas[j + 1] };
            let mid = 0.5 * (thetas[j] + next);
            let slot = paint(mid.rem_euclid(TAU), 0.5 * (section[i].y + section[i + 1].y), i);
            let mut index = |ring: usize, col: usize| {
                let key = ring * cols + col;
                if seen[slot][key] == u32::MAX {
                    let (p, uv) = vertex_at(ring, col);
                    seen[slot][key] = shapes[slot].vertex(p, uv);
                }
                seen[slot][key]
            };
            let (a, b, c, d) = (index(i, j), index(i, j + 1), index(i + 1, j + 1), index(i + 1, j));
            shapes[slot].quad(a, b, c, d);
        }
    }
    shapes
}

#[derive(Clone, Copy, Debug)]
pub struct Seams {
    pub angles: [f32; 2],
    pub height: f32,
    pub width: f32,
}

pub(super) struct Body<'a> {
    pub turned: &'a Turned,
    pub reliefs: &'a [Relief],
    pub decors: &'a [Decor],
    pub tint: Tint,
    pub wobble: Option<Wobble>,
    pub seams: Option<Seams>,
    pub warp: Option<&'a dyn Fn(f32, Vec2) -> Vec2>,
    pub crease: f32,
    pub segments: u32,
}

impl Body<'_> {
    pub fn add_to(&self, part: &mut Part, glass_slot: usize, rng: &mut Rng) {
        let section = self.turned.section();
        let outside = self.turned.outside_rings();
        let seams: Vec<f32> = self.seams.map_or(Vec::new(), |s| s.angles.to_vec());
        let radius = section.iter().map(|p| p.x).fold(0.0, f32::max).max(1.0 * MM);
        let seam_half = self.seams.map_or(0.0, |s| 2.2 * s.width / radius);
        let budget = (MAX_BODY_TRIANGLES / (2 * section.len())) as u32;
        let thetas = columns(self.segments.min(budget).max(MIN_BODY_SEGMENTS), &seams, seam_half);
        let inner = &self.turned.inner;
        let floor = inner.last().expect("an inner").y;
        let limits: Vec<f32> = section[..outside]
            .iter()
            .map(|p| if p.y > floor { crate::vessel::radius_at(inner, p.y) + MIN_RELIEF_WALL } else { 0.0 })
            .collect();
        let position = |theta: f32, i: usize| {
            let p = section[i];
            let mut r = p.x;
            if i < outside && r > 0.0 {
                let carved = r + self.reliefs.iter().map(|relief| relief.offset(p.x, theta, p.y)).sum::<f32>();
                r = carved.max(limits[i].min(p.x));
                if let Some(s) = self.seams {
                    let d = s.angles.iter().map(|a| ((theta - a + PI).rem_euclid(TAU) - PI).abs() * p.x).fold(f32::MAX, f32::min);
                    r += s.height * (-(d / s.width).powi(2)).exp();
                }
            }
            let shaped = match self.wobble {
                Some(w) => w.apply(theta, Vec2::new(r, p.y)),
                None => Vec2::new(r, p.y),
            };
            match self.warp {
                Some(warp) => warp(theta, shaped),
                None => shaped,
            }
        };
        let decors = self.decors;
        let slots: Vec<usize> = decors.iter().map(|d| part.material(d.material(rng, self.tint))).collect();
        let paint = |theta: f32, y: f32, i: usize| decors.iter().position(|d| d.covers(theta, y, i < outside)).map_or(0, |d| d + 1);
        let shapes = painted_lathe(&section, &thetas, slots.len() + 1, position, paint);
        let crease = self.crease;
        for (k, shape) in shapes.iter().enumerate() {
            if !shape.is_empty() {
                part.add_creased(if k == 0 { glass_slot } else { slots[k - 1] }, shape, crease);
            }
        }
    }
}

pub(super) struct Wall<'a> {
    pub turned: &'a Turned,
    pub lift: f32,
    pub base: f32,
}

impl Wall<'_> {
    fn at(&self, s: f32, y: f32, reference: f32, lift: f32) -> Vec3 {
        let theta = s / reference;
        let r = crate::vessel::radius_at(&self.turned.outer, y) + lift;
        Vec3::new(r * theta.cos(), y, -r * theta.sin())
    }

    pub fn stroke(&self, shape: &mut Shape, a: Vec2, b: Vec2, width: f32, reference: f32) {
        let along = b - a;
        let length = along.length();
        if length < 1e-6 {
            return;
        }
        let side = along.perp() / length * (0.5 * width);
        let steps = (length / (1.5 * MM)).ceil().max(1.0) as usize;
        let mut rows = Vec::with_capacity(steps + 1);
        for k in 0..=steps {
            let t = k as f32 / steps as f32;
            let c = a.lerp(b, t);
            let (l, r) = (c + side, c - side);
            rows.push([
                self.at(l.x, l.y, reference, self.base),
                self.at(r.x, r.y, reference, self.base),
                self.at(r.x, r.y, reference, self.lift),
                self.at(l.x, l.y, reference, self.lift),
            ]);
        }
        let mut grid = |p: Vec3, q: Vec3, r: Vec3, s2: Vec3| {
            let (i, j, k, l) =
                (shape.vertex(p, Vec2::ZERO), shape.vertex(q, Vec2::ZERO), shape.vertex(r, Vec2::ZERO), shape.vertex(s2, Vec2::ZERO));
            shape.quad(i, j, k, l);
        };
        for w in rows.windows(2) {
            let (p, q) = (&w[0], &w[1]);
            for c in 0..4 {
                let d = (c + 1) % 4;
                grid(p[c], p[d], q[d], q[c]);
            }
        }
        for (cap, flip) in [(&rows[0], false), (&rows[rows.len() - 1], true)] {
            if flip {
                grid(cap[3], cap[2], cap[1], cap[0]);
            } else {
                grid(cap[0], cap[1], cap[2], cap[3]);
            }
        }
    }

    pub fn text(&self, shape: &mut Shape, text: &str, center: Vec2, height: f32, width: f32, reference: f32) {
        for (a, b) in crate::text::stroke_segments(text, center, height) {
            self.stroke(shape, a, b, width, reference);
        }
    }

    pub fn arc(&self, shape: &mut Shape, s0: f32, s1: f32, y: f32, width: f32, reference: f32) {
        self.stroke(shape, Vec2::new(s0, y), Vec2::new(s1, y), width, reference);
    }
}

pub(super) fn strap(path: &[Vec3], half: impl Fn(f32) -> Vec2, power: f32, sides: u32) -> Shape {
    let frames = crate::mesh::path_frames(path, false, Vec3::Z);
    let n = path.len();
    let rows: Vec<Vec<Vec3>> = (0..n)
        .map(|i| {
            let (tangent, normal) = frames[i];
            let binormal = tangent.cross(normal);
            let t = i as f32 / (n - 1) as f32;
            let h = half(t);
            let e = 2.0 / power;
            (0..sides)
                .map(|k| {
                    let (sn, cs) = (TAU * k as f32 / sides as f32).sin_cos();
                    let (x, y) = (h.x * cs.signum() * cs.abs().powf(e), h.y * sn.signum() * sn.abs().powf(e));
                    path[i] + binormal * x + normal * y
                })
                .collect()
        })
        .collect();
    crate::mesh::loft(&rows)
}

pub(super) fn strap_hulls(path: &[Vec3], half: impl Fn(f32) -> Vec2, pieces: usize) -> Vec<Hull> {
    let n = path.len();
    let frames = crate::mesh::path_frames(path, false, Vec3::Z);
    (0..pieces)
        .map(|k| {
            let (a, b) = (k * (n - 1) / pieces, ((k + 1) * (n - 1) / pieces).min(n - 1));
            let mut points = Vec::with_capacity(16);
            for i in [a, b] {
                let (tangent, normal) = frames[i];
                let binormal = tangent.cross(normal);
                let h = half(i as f32 / (n - 1) as f32);
                for (sx, sy) in [(1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)] {
                    points.push(path[i] + binormal * (h.x * sx) + normal * (h.y * sy));
                }
            }
            points
        })
        .collect()
}

pub(super) fn with_ink(part: &mut Part, ink: Material, shape: &Shape) {
    if !shape.is_empty() {
        let slot = part.material(ink);
        part.add(slot, shape);
    }
}
