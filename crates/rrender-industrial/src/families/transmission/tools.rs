use std::f32::consts::{PI, TAU};

use glam::{Affine3A, Vec2, Vec3};

use crate::mesh::{Shape, grid, revolve, segments_for};
use crate::metric;

#[derive(Clone, Debug)]
pub struct Polar {
    pub points: Vec<Vec2>,
}

impl Polar {
    pub fn from_outline(outline: &[Vec2]) -> Self {
        let mut points: Vec<Vec2> = outline.iter().map(|p| Vec2::new(p.to_angle().rem_euclid(TAU), p.length())).collect();
        if let Some(start) = (0..points.len()).min_by(|&a, &b| points[a].x.total_cmp(&points[b].x)) {
            points.rotate_left(start);
        }
        for i in 1..points.len() {
            points[i].x = points[i].x.max(points[i - 1].x);
        }
        Self { points }
    }

    pub fn circle(radius: f32, n: u32) -> Self {
        Self { points: (0..n).map(|k| Vec2::new(TAU * k as f32 / n as f32, radius)).collect() }
    }

    pub fn radius_at(&self, angle: f32) -> f32 {
        let a = angle.rem_euclid(TAU);
        let n = self.points.len();
        let i = self.points.partition_point(|p| p.x <= a);
        let (p0, p1) = if i == 0 || i == n {
            let (last, first) = (self.points[n - 1], self.points[0]);
            (last - Vec2::new(if i == 0 { TAU } else { 0.0 }, 0.0), first + Vec2::new(if i == 0 { 0.0 } else { TAU }, 0.0))
        } else {
            (self.points[i - 1], self.points[i])
        };
        let span = p1.x - p0.x;
        if span <= 1e-9 { p1.y } else { p0.y + (p1.y - p0.y) * (a - p0.x) / span }
    }

    pub fn min_radius(&self) -> f32 {
        self.points.iter().map(|p| p.y).fold(f32::MAX, f32::min)
    }

    pub fn outline(&self) -> Vec<Vec2> {
        self.points.iter().map(|p| Vec2::from_angle(p.x) * p.y).collect()
    }
}

pub fn clamped_turn(profile: &[Vec2], closed: bool, inner: Option<&Polar>, outer: Option<&Polar>, turn: impl Fn(usize) -> f32) -> Shape {
    let max_r = profile.iter().map(|p| p.x).fold(0.0, f32::max);
    TurnSamples::new(inner, outer, max_r).turn(profile, closed, turn)
}

pub struct TurnSamples(pub Vec<(f32, f32, f32)>);

impl TurnSamples {
    pub fn new(inner: Option<&Polar>, outer: Option<&Polar>, max_r: f32) -> Self {
        let mut samples: Vec<(f32, f32, f32)> = Vec::new();
        if let Some(o) = outer {
            samples.extend(o.points.iter().map(|p| (p.x, inner.map_or(0.0, |i| i.radius_at(p.x)), p.y)));
        }
        if let Some(i) = inner {
            samples.extend(i.points.iter().map(|p| (p.x, p.y, outer.map_or(f32::MAX, |o| o.radius_at(p.x)))));
        }
        if samples.is_empty() {
            let n = segments_for(max_r);
            samples.extend((0..n).map(|k| (TAU * k as f32 / n as f32, 0.0, f32::MAX)));
        }
        for s in &mut samples {
            if s.0 < PI {
                s.0 += TAU;
            }
        }
        samples.sort_by(|a, b| a.0.total_cmp(&b.0));
        samples.dedup_by(|a, b| (a.0 - b.0).abs() < 1e-7 && (a.1 - b.1).abs() < 1e-9 && (a.2 - b.2).abs() < 1e-9);
        let first = samples[0];
        samples.push((first.0 + TAU, first.1, first.2));
        Self(samples)
    }

    pub fn arc(a0: f32, a1: f32, steps: u32) -> Self {
        Self((0..=steps).map(|k| (a0 + (a1 - a0) * k as f32 / steps as f32, 0.0, f32::MAX)).collect())
    }

    pub fn angles(&self) -> Vec<f32> {
        self.0.iter().map(|s| s.0).collect()
    }

    pub fn turn(&self, profile: &[Vec2], closed: bool, turn: impl Fn(usize) -> f32) -> Shape {
        self.turn_with(profile, closed, |i| (turn(i), 0.0))
    }

    pub fn turn_with(&self, profile: &[Vec2], closed: bool, ring: impl Fn(usize) -> (f32, f32)) -> Shape {
        let mut s = Shape::new();
        let rings = profile.len();
        if rings < 2 {
            return s;
        }
        let samples = &self.0;
        let around = profile.iter().map(|p| p.x).fold(0.0, f32::max).min(samples.iter().map(|s| s.2).fold(0.0, f32::max));
        let mut v = vec![0.0f32; rings + 1];
        for i in 1..=rings {
            v[i] = v[i - 1] + profile[i % rings].distance(profile[i - 1]);
        }
        let ring_count = if closed { rings + 1 } else { rings };
        let cols = samples.len() as u32;
        for (i, &v) in v.iter().enumerate().take(ring_count) {
            let p = profile[i % rings];
            let (twist, lift) = ring(i % rings);
            let (prev, next) = if closed {
                (profile[(i + rings - 1) % rings], profile[(i + 1) % rings])
            } else {
                (profile[i.saturating_sub(1)], profile[(i + 1).min(rings - 1)])
            };
            let along = (next - prev).normalize_or_zero().x;
            for &(theta, lo, hi) in samples {
                let r = p.x.min(hi + lift).max(lo);
                let a = theta + twist;
                s.vertex(Vec3::new(r * a.cos(), p.y, -r * a.sin()), Vec2::new(around * theta, v + (r - p.x) * along));
            }
        }
        for i in 0..ring_count as u32 - 1 {
            for j in 0..cols - 1 {
                let (a, b) = (i * cols + j, i * cols + j + 1);
                s.quad(a, b, b + cols, a + cols);
            }
        }
        s
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum HoleEnd {
    Drilled,
    Tapped(f32, f32),
    Flat,
}

#[derive(Clone, Copy, Debug)]
pub struct BandHole {
    pub at: Vec3,
    pub axis: Vec3,
    pub radius: f32,
    pub depth: f32,
    pub end: HoleEnd,
}

impl BandHole {
    pub fn radial(angle: f32, y: f32, radius: f32, depth: f32, end: HoleEnd) -> Self {
        Self { at: Vec3::new(0.0, y, 0.0), axis: Vec3::new(angle.cos(), 0.0, -angle.sin()), radius, depth, end }
    }

    pub fn set_screw(angle: f32, y: f32, d: f32, pitch: f32, depth: f32) -> Self {
        Self::radial(angle, y, metric::internal_minor(d, pitch), depth, HoleEnd::Tapped(d, pitch))
    }

    pub fn origin(&self, radius: f32) -> Vec3 {
        self.at + self.axis * onto_cylinder(self.at, self.axis, radius)
    }

    pub fn frame(&self, radius: f32) -> Affine3A {
        let x = Vec3::Y.cross(self.axis).normalize_or(Vec3::X);
        Affine3A::from_cols(x.into(), self.axis.into(), x.cross(self.axis).into(), self.origin(radius).into())
    }
}

pub fn onto_cylinder(p: Vec3, dir: Vec3, radius: f32) -> f32 {
    let (q, d) = (Vec2::new(p.x, p.z), Vec2::new(dir.x, dir.z));
    let a = d.length_squared().max(1e-12);
    let b = 2.0 * q.dot(d);
    let c = q.length_squared() - radius * radius;
    let disc = (b * b - 4.0 * a * c).max(0.0).sqrt();
    let (t0, t1) = ((-b - disc) / (2.0 * a), (-b + disc) / (2.0 * a));
    if c < 0.0 || t1.abs() < t0.abs() { t1 } else { t0 }
}

pub fn pierced_band(radius: f32, y0: f32, y1: f32, angles: &[f32], holes: &[BandHole]) -> Shape {
    let r = radius;
    let cols = angles.len();
    let du = r * (angles[cols - 1] - angles[0]) / (cols - 1) as f32;
    let smallest = holes.iter().map(|h| h.radius).fold(f32::MAX, f32::min);
    let step = du.max(0.3 * smallest.min(y1 - y0));
    let rows_n = ((y1 - y0) / step).ceil().clamp(1.0, 64.0).min((24_000 / cols).max(4) as f32) as usize;
    let ys: Vec<f32> = (0..=rows_n).map(|i| y0 + (y1 - y0) * i as f32 / rows_n as f32).collect();
    let point = |theta: f32, y: f32| Vec3::new(r * theta.cos(), y, -r * theta.sin());
    let angle_of = |p: Vec3| (-p.z).atan2(p.x);
    let mut s = Shape::new();
    for &y in &ys {
        for &a in angles {
            s.vertex(point(a, y), Vec2::new(r * a, y));
        }
    }
    let index = |i: usize, j: usize| (i * cols + j) as u32;
    let edge_point = |h: &BandHole, toward: Vec3| {
        let o = h.origin(r);
        let side = toward - o;
        let dir = (side - h.axis * side.dot(h.axis)).normalize_or(Vec3::Y);
        let q = o + dir * h.radius;
        q + h.axis * onto_cylinder(q, h.axis, r)
    };
    let windows: Vec<(usize, usize, usize, usize)> = holes
        .iter()
        .map(|h| {
            let o = h.origin(r);
            let center = angle_of(o);
            let near = |a: f32| (a - center + PI).rem_euclid(TAU) - PI;
            let x = Vec3::Y.cross(h.axis).normalize_or(Vec3::X);
            let around: Vec<Vec3> = (0..16)
                .map(|k| {
                    let a = TAU * k as f32 / 16.0;
                    edge_point(h, o + (x * a.cos() + Vec3::Y * a.sin()) * h.radius)
                })
                .collect();
            let margin = 0.6 * h.radius;
            let lo = around.iter().map(|p| near(angle_of(*p))).fold(f32::MAX, f32::min) - margin / r;
            let hi = around.iter().map(|p| near(angle_of(*p))).fold(f32::MIN, f32::max) + margin / r;
            let (ylo, yhi) = around.iter().fold((f32::MAX, f32::MIN), |(a, b), p| (a.min(p.y), b.max(p.y)));
            let middle = (0..cols).min_by(|&a, &b| near(angles[a]).abs().total_cmp(&near(angles[b]).abs())).unwrap_or(0);
            let j0 = (0..=middle).rev().find(|&j| near(angles[j]) <= lo).unwrap_or(0);
            let j1 = (middle..cols).find(|&j| near(angles[j]) >= hi).unwrap_or(cols - 1);
            let i0 = ys.iter().rposition(|&y| y <= ylo - margin).unwrap_or(0);
            let i1 = ys.iter().position(|&y| y >= yhi + margin).unwrap_or(ys.len() - 1);
            (i0, i1, j0, j1)
        })
        .collect();
    for i in 0..ys.len() - 1 {
        for j in 0..cols - 1 {
            if windows.iter().any(|&(i0, i1, j0, j1)| i >= i0 && i < i1 && j >= j0 && j < j1) {
                continue;
            }
            s.quad(index(i, j), index(i, j + 1), index(i + 1, j + 1), index(i + 1, j));
        }
    }
    for (h, &(i0, i1, j0, j1)) in holes.iter().zip(&windows) {
        let mut edge: Vec<(usize, usize)> = (j0..=j1).map(|j| (i0, j)).collect();
        edge.extend((i0 + 1..=i1).map(|i| (i, j1)));
        edge.extend((j0..j1).rev().map(|j| (i1, j)));
        edge.extend((i0 + 1..i1).rev().map(|i| (i, j0)));
        let o = h.origin(r);
        let center = angle_of(o);
        let near = |a: f32| (a - center + PI).rem_euclid(TAU) - PI;
        let outer: Vec<Vec2> = edge.iter().map(|&(i, j)| Vec2::new(near(angles[j]), ys[i])).collect();
        let rim_points: Vec<Vec3> = edge.iter().map(|&(i, j)| edge_point(h, point(angles[j], ys[i]))).collect();
        let rim: Vec<Vec2> = rim_points.iter().map(|p| Vec2::new(near(angle_of(*p)), p.y)).collect();
        let base = s.positions.len() as u32;
        let rings = 3u32;
        for k in 0..rings {
            let t = (k as f32 / rings as f32).powf(1.5);
            for (m, (a, b)) in rim.iter().zip(&outer).enumerate() {
                let p = a.lerp(*b, t);
                let at = if k == 0 { rim_points[m] } else { point(center + p.x, p.y) };
                s.vertex(at, Vec2::new(r * (center + p.x), p.y));
            }
        }
        let n = edge.len() as u32;
        for k in 0..rings {
            for m in 0..n {
                let next = (m + 1) % n;
                let (a, b) = (base + k * n + m, base + k * n + next);
                let (c, d) = if k + 1 == rings {
                    let ((ei, ej), (fi, fj)) = (edge[next as usize], edge[m as usize]);
                    (index(ei, ej), index(fi, fj))
                } else {
                    (base + (k + 1) * n + next, base + (k + 1) * n + m)
                };
                s.quad(a, d, c, b);
            }
        }
        let lowest = rim_points.iter().map(|p| (*p - o).dot(h.axis)).fold(0.0, f32::min);
        let wall_end = match h.end {
            HoleEnd::Tapped(..) => lowest - 0.3 * h.radius,
            _ => -h.depth,
        };
        let bottom: Vec<Vec3> = rim_points.iter().map(|&p| p - h.axis * ((p - o).dot(h.axis) - wall_end)).collect();
        let wall = orient(grid(&[rim_points.clone(), bottom], true), |c, nrm| {
            let off = c - o;
            nrm.dot(-(off - h.axis * off.dot(h.axis))) > 0.0
        });
        s.append(&wall);
        s.append_at(&hole_end(h, wall_end), h.frame(r));
    }
    s
}

fn hole_end(h: &BandHole, wall_end: f32) -> Shape {
    let mut s = Shape::new();
    let floor = -h.depth.max(-wall_end + 0.1 * h.radius);
    let mut wall_r = h.radius;
    match h.end {
        HoleEnd::Flat => return metric::annulus(0.0, h.radius, wall_end, true, segments_for(h.radius)),
        HoleEnd::Tapped(d, p) => {
            let major = 0.5 * d;
            s.append(&metric::internal_thread(d, p, floor, wall_end, |r, _| r));
            s.append(&metric::annulus(h.radius, major, wall_end, true, segments_for(major)));
            wall_r = major;
        }
        HoleEnd::Drilled => {}
    }
    let tip = wall_r / 59f32.to_radians().tan();
    let at = if h.end == HoleEnd::Drilled { wall_end } else { floor };
    s.append(&revolve(&[Vec2::new(wall_r, at), Vec2::new(0.0, at - tip)], segments_for(wall_r)));
    s
}

pub fn orient(shape: Shape, faces: impl Fn(Vec3, Vec3) -> bool) -> Shape {
    let Some(t) = shape.indices.first_chunk::<3>() else { return shape };
    let [a, b, c] = t.map(|i| shape.positions[i as usize]);
    if faces((a + b + c) / 3.0, (b - a).cross(c - a)) { shape } else { shape.flipped() }
}

pub fn din6885(d: f32) -> (f32, f32, f32, f32) {
    const KEYS: [(f32, f32, f32, f32, f32); 17] = [
        (8.0, 2.0, 2.0, 1.2, 1.0),
        (10.0, 3.0, 3.0, 1.8, 1.4),
        (12.0, 4.0, 4.0, 2.5, 1.8),
        (17.0, 5.0, 5.0, 3.0, 2.3),
        (22.0, 6.0, 6.0, 3.5, 2.8),
        (30.0, 8.0, 7.0, 4.0, 3.3),
        (38.0, 10.0, 8.0, 5.0, 3.3),
        (44.0, 12.0, 8.0, 5.0, 3.3),
        (50.0, 14.0, 9.0, 5.5, 3.8),
        (58.0, 16.0, 10.0, 6.0, 4.3),
        (65.0, 18.0, 11.0, 7.0, 4.4),
        (75.0, 20.0, 12.0, 7.5, 4.9),
        (85.0, 22.0, 14.0, 9.0, 5.4),
        (95.0, 25.0, 14.0, 9.0, 5.4),
        (110.0, 28.0, 16.0, 10.0, 6.4),
        (130.0, 32.0, 18.0, 11.0, 7.4),
        (150.0, 36.0, 20.0, 12.0, 8.4),
    ];
    let k = KEYS.iter().find(|k| d <= k.0).unwrap_or(&KEYS[KEYS.len() - 1]);
    (k.1, k.2, k.3, k.4)
}

pub fn keyed_bore(radius: f32, key: Option<(f32, f32)>) -> Polar {
    let n = segments_for(radius).max(48);
    let Some((width, depth)) = key else { return Polar::circle(radius, n) };
    let w = 0.5 * width.min(1.6 * radius);
    let floor = radius + depth;
    let wall_x = (radius * radius - w * w).max(0.0).sqrt();
    let edge = (w / radius).asin();
    let mut outline = Vec::new();
    for k in 0..=3 {
        outline.push(Vec2::new(floor, w * k as f32 / 3.0));
    }
    for k in 1..=3 {
        outline.push(Vec2::new(floor + (wall_x - floor) * k as f32 / 3.0, w));
    }
    let arc_points = ((TAU - 2.0 * edge) / TAU * n as f32).ceil().max(8.0) as u32;
    for k in 1..arc_points {
        outline.push(Vec2::from_angle(edge + (TAU - 2.0 * edge) * k as f32 / arc_points as f32) * radius);
    }
    for k in 0..3 {
        outline.push(Vec2::new(wall_x + (floor - wall_x) * k as f32 / 3.0, -w));
    }
    for k in 0..3 {
        outline.push(Vec2::new(floor, -w + w * k as f32 / 3.0));
    }
    Polar::from_outline(&outline)
}

pub fn plate_hulls(outline: &[Vec2], y0: f32, y1: f32) -> Vec<crate::hull::Hull> {
    let inner = 0.2 * outline.iter().map(|p| p.length()).fold(f32::MAX, f32::min);
    let angle = |p: &Vec2| p.to_angle().rem_euclid(TAU);
    (0..8)
        .map(|k| {
            let (a0, a1) = (TAU * k as f32 / 8.0, TAU * (k + 1) as f32 / 8.0);
            let mut pts: Vec<Vec2> = outline.iter().copied().filter(|p| angle(p) >= a0 - 1e-4 && angle(p) <= a1 + 1e-4).collect();
            for a in [a0, a1] {
                let reach =
                    outline.iter().filter(|p| (angle(p) - a.rem_euclid(TAU)).abs() < 0.08).map(|p| p.length()).fold(inner, f32::max);
                pts.extend([Vec2::from_angle(a) * inner, Vec2::from_angle(a) * reach]);
            }
            pts.iter().flat_map(|p| [Vec3::new(p.x, y0, -p.y), Vec3::new(p.x, y1, -p.y)]).collect()
        })
        .collect()
}
