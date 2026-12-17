use std::f32::consts::TAU;

use glam::{Quat, Vec3};
use rrender_model::{Aabb, Rng};

use super::Cable;
use super::path::{End, length};
use crate::mesh::ease;
use crate::metric::MM;

#[derive(Clone, Copy, Debug)]
pub struct Lay {
    pub tidiness: f32,
    pub down: Vec3,
    pub floor: Option<f32>,
    pub inside: Option<Aabb>,
}

impl Lay {
    pub fn new(tidiness: f32, down: Vec3) -> Self {
        Self { tidiness: tidiness.clamp(0.0, 1.0), down: down.normalize_or(Vec3::NEG_Y), floor: None, inside: None }
    }

    pub fn sample(down: Vec3, rng: &mut Rng) -> Self {
        let tidiness = match rng.below(5) {
            0 => rng.range(&(0.85..0.95)),
            1 => rng.range(&(0.1..0.35)),
            _ => {
                let mut u = [rng.f32(), rng.f32(), rng.f32(), rng.f32()];
                u.sort_by(f32::total_cmp);
                u[2]
            }
        };
        Self::new(tidiness, down)
    }

    pub fn with_floor(self, height: f32) -> Self {
        Self { floor: Some(height), ..self }
    }

    pub fn with_inside(self, room: Aabb) -> Self {
        Self { inside: Some(room), ..self }
    }

    pub fn untidy(&self) -> Self {
        Self { tidiness: 0.3 * self.tidiness, ..*self }
    }

    pub fn outlier(&self, p: f32, rng: &mut Rng) -> bool {
        rng.chance(p * (1.2 - self.tidiness))
    }

    pub fn slack(&self, rng: &mut Rng) -> f32 {
        let median = 0.08 + 0.25 * (1.0 - self.tidiness);
        (median * (0.6 * rng.normal()).exp()).clamp(0.01, 1.5)
    }

    fn up(&self) -> Vec3 {
        -self.down
    }

    fn confine(&self, p: Vec3, radius: f32) -> Vec3 {
        let mut p = p;
        if let Some(floor) = self.floor {
            let h = p.dot(self.up());
            if h < floor + radius {
                p += self.up() * (floor + radius - h);
            }
        }
        if let Some(b) = self.inside {
            let r = Vec3::splat(radius).min(0.5 * (b.max - b.min));
            p = p.clamp(b.min + r, b.max - r);
        }
        p
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Via {
    pub at: Vec3,
    pub room: Vec3,
    pub taut: bool,
}

impl Via {
    pub fn at(at: Vec3) -> Self {
        Self { at, room: Vec3::ZERO, taut: false }
    }

    pub fn room(self, half: Vec3) -> Self {
        Self { room: half, ..self }
    }

    pub fn taut(self) -> Self {
        Self { taut: true, ..self }
    }
}

fn step(cable: &Cable) -> f32 {
    (0.3 * cable.min_bend).clamp(2.0 * MM, 15.0 * MM)
}

fn lead(cable: &Cable, rng: &mut Rng) -> f32 {
    cable.diameter * rng.range(&(1.5..4.0))
}

pub fn route(from: End, via: &[Via], to: End, cable: &Cable, lay: &Lay, rng: &mut Rng) -> Vec<Vec3> {
    let (la, lb) = (lead(cable, rng), lead(cable, rng));
    let mut anchors: Vec<(Vec3, bool)> = vec![(from.at + from.dir * la, false)];
    for v in via {
        let jitter = Vec3::new(rng.range(&(-1.0..1.0)), rng.range(&(-1.0..1.0)), rng.range(&(-1.0..1.0)));
        anchors.push((v.at + v.room * jitter, v.taut));
    }
    anchors.push((to.at + to.dir * lb, false));
    let n = anchors.len();
    let tangent = |i: usize| -> Vec3 {
        if i == 0 {
            from.dir
        } else if i == n - 1 {
            -to.dir
        } else {
            (anchors[i + 1].0 - anchors[i - 1].0).normalize_or(from.dir)
        }
    };
    let mut path = vec![from.at, anchors[0].0];
    let mut spans = Vec::new();
    for i in 0..n - 1 {
        let slack = if anchors[i].1 { rng.range(&(0.01..0.04)) } else { lay.slack(rng) * (1.0 - 0.5 * cable.stiffness) };
        let points = span(anchors[i].0, tangent(i), anchors[i + 1].0, tangent(i + 1), slack, cable, lay, rng);
        let start = path.len();
        path.extend_from_slice(&points);
        spans.push((start, path.len(), anchors[i].1));
    }
    path.push(to.at);
    if rng.chance(0.05 * (1.0 - lay.tidiness))
        && let Some(&(a, b, _)) = spans.iter().filter(|s| !s.2).max_by(|p, q| length(&path[p.0..p.1]).total_cmp(&length(&path[q.0..q.1])))
    {
        let radius = cable.min_bend * rng.range(&(2.0..4.0));
        service_loop(&mut path, a, b, radius, cable.diameter, lay, rng);
    }
    settle(&path, cable, lay, [la, lb])
}

#[allow(clippy::too_many_arguments)]
pub fn span(a: Vec3, ta: Vec3, b: Vec3, tb: Vec3, slack: f32, cable: &Cable, lay: &Lay, rng: &mut Rng) -> Vec<Vec3> {
    let chord = b - a;
    let len = chord.length();
    if len < 1e-6 {
        return vec![b];
    }
    let steps = ((len / step(cable)).ceil() as usize).clamp(6, 600);
    let weight = |rng: &mut Rng| (len * rng.range(&(0.3..0.8)) + 4.0 * cable.min_bend).min(1.5 * len);
    let (ma, mb) = (weight(rng), weight(rng));
    let hermite = |t: f32| {
        let (t2, t3) = (t * t, t * t * t);
        a * (2.0 * t3 - 3.0 * t2 + 1.0) + ta * ma * (t3 - 2.0 * t2 + t) + b * (-2.0 * t3 + 3.0 * t2) + tb * mb * (t3 - t2)
    };
    let sag = sag(chord, slack, lay, rng);
    let side = chord.cross(lay.down).normalize_or(chord.any_orthonormal_vector());
    let other = side.cross(chord / len);
    let amplitude = len * (0.01 + 0.05 * (1.0 - lay.tidiness)) * (1.2 - cable.stiffness) * (0.2 + 4.0 * slack).min(1.0);
    let modes: Vec<(Vec3, f32, f32, f32)> = (0..rng.count(&(2..5)))
        .map(|_| {
            let dir = if rng.chance(0.5) { side } else { other };
            let wavelength = rng.range(&((4.0 * cable.min_bend).min(2.0 * len)..2.0 * len));
            (dir, amplitude * rng.normal() * 0.6, len / wavelength.max(1e-6), rng.range(&(0.0..TAU)))
        })
        .collect();
    let depth = (1..8).map(|k| sag(k as f32 / 8.0).length()).fold(amplitude, f32::max);
    let room = 0.5 * len;
    let deepest = room * room / (12.0 * cable.min_bend);
    let scale = (deepest / depth.max(1e-9)).min(1.0);
    let fade = ((12.0 * depth * scale * cable.min_bend).sqrt().max(3.0 * cable.min_bend) / len).clamp(0.05, 0.5);
    (1..=steps)
        .map(|k| {
            let t = k as f32 / steps as f32;
            let taper = ease(t / fade) * ease((1.0 - t) / fade);
            let deviation: Vec3 = modes.iter().map(|(dir, amp, f, phase)| *dir * *amp * (TAU * f * t + phase).sin()).sum();
            let p = hermite(t) + (sag(t) + deviation) * scale * taper;
            if k == steps { b } else { p }
        })
        .collect()
}

fn sag(chord: Vec3, slack: f32, lay: &Lay, rng: &mut Rng) -> impl Fn(f32) -> Vec3 + use<> {
    let up = -lay.down;
    let length = chord.length() * (1.0 + slack);
    let v = chord.dot(up);
    let horizontal = chord - up * v;
    let h = horizontal.length();
    let catenary = h > 0.2 * chord.length();
    let aside = {
        let a = Vec3::new(rng.normal(), rng.normal(), rng.normal());
        (a - chord * a.dot(chord) / chord.length_squared().max(1e-12)).normalize_or(chord.any_orthonormal_vector())
    };
    let bulge = chord.length() * (3.0 * slack / 8.0).sqrt();
    let k = ((length * length - v * v).max(h * h * 1.0001)).sqrt() / h.max(1e-9);
    let mut beta = (6.0 * (k - 1.0)).sqrt().max(1e-3);
    for _ in 0..30 {
        let f = beta.sinh() / beta - k;
        let df = (beta * beta.cosh() - beta.sinh()) / (beta * beta);
        beta = (beta - f / df.max(1e-9)).clamp(1e-4, 20.0);
    }
    let a_ = h / (2.0 * beta);
    let x0 = 0.5 * h - a_ * (v / length).clamp(-0.999, 0.999).atanh();
    move |t: f32| {
        if catenary {
            let (u, u0) = ((h * t - x0) / a_, -x0 / a_);
            let y = 2.0 * a_ * (0.5 * (u + u0)).sinh() * (0.5 * (u - u0)).sinh();
            up * (y - v * t)
        } else {
            aside * bulge * 4.0 * t * (1.0 - t)
        }
    }
}

fn service_loop(path: &mut Vec<Vec3>, a: usize, b: usize, radius: f32, diameter: f32, lay: &Lay, rng: &mut Rng) {
    if b < a + 4 {
        return;
    }
    let i = a + (b - a) / 3 + rng.below((b - a) / 3);
    let t = (path[i + 1] - path[i - 1]).normalize_or(Vec3::X);
    let hang = if rng.chance(0.7) { lay.down } else { Vec3::new(rng.normal(), rng.normal(), rng.normal()) };
    let v = (hang - t * hang.dot(t)).normalize_or(t.any_orthonormal_vector());
    let side = t.cross(v) * 1.1 * diameter;
    let center = path[i] + v * radius;
    let steps = 36;
    let mut ring: Vec<Vec3> = (1..steps)
        .map(|k| {
            let theta = TAU * k as f32 / steps as f32;
            center - v * radius * theta.cos() + t * radius * theta.sin() + side * (k as f32 / steps as f32)
        })
        .collect();
    for (k, p) in path[i..b].iter_mut().enumerate() {
        let u = k as f32 / (b - i) as f32;
        *p += side * (1.0 - ease(u));
    }
    ring.retain(|p| p.is_finite());
    path.splice(i..i, ring);
}

pub fn hang(from: End, length: f32, cable: &Cable, lay: &Lay, rng: &mut Rng) -> Vec<Vec3> {
    let ds = step(cable);
    let lead = lead(cable, rng);
    let r = 0.5 * cable.diameter;
    let up = -lay.down;
    let turn = (1.0 - 0.75 * cable.stiffness) / cable.min_bend.max(1e-4);
    let wander = (0.4 + 2.5 * (1.0 - lay.tidiness)) * (1.0 - 0.6 * cable.stiffness);
    let coil = rng.chance(0.2 * (1.0 - lay.tidiness));
    let (mut p, mut d) = (from.at, from.dir);
    let mut path = vec![p];
    let mut s = 0.0;
    let mut curl = 0.0f32;
    let mut on_floor = false;
    while s < length {
        if s >= lead {
            let resting = lay.floor.is_some_and(|f| p.dot(up) <= f + r + 1e-4);
            if resting && !on_floor {
                on_floor = true;
                let flat = d - up * d.dot(up);
                d = if flat.length() > 1e-3 { flat.normalize() } else { up.any_orthonormal_vector() };
            }
            if on_floor {
                curl = if coil { 1.0 / (2.5 * cable.min_bend) } else { (curl + rng.normal() * 6.0 * ds.sqrt()).clamp(-turn, turn) };
                d = Quat::from_axis_angle(up, curl * ds) * d;
            } else {
                let target = lay.down;
                let angle = d.angle_between(target);
                let axis = d.cross(target);
                if angle > 1e-4 && axis.length() > 1e-6 {
                    d = Quat::from_axis_angle(axis.normalize(), angle.min(turn * ds)) * d;
                }
                let sway = d.any_orthonormal_vector();
                let sway = Quat::from_axis_angle(d, rng.range(&(0.0..TAU))) * sway;
                d = (Quat::from_axis_angle(sway, rng.normal() * wander * ds.sqrt() * 0.3) * d).normalize();
            }
        }
        p = lay.confine(p + d * ds, r);
        if on_floor && coil {
            p += up * (cable.diameter * ds / (TAU * 2.5 * cable.min_bend));
        }
        path.push(p);
        s += ds;
    }
    settle(&path, cable, lay, [lead, 0.0])
}

pub fn settle(path: &[Vec3], cable: &Cable, lay: &Lay, keep: [f32; 2]) -> Vec<Vec3> {
    let r = 0.5 * cable.diameter;
    let total = length(path);
    if path.len() < 2 || total < 1e-6 {
        return path.to_vec();
    }
    let (k0, k1) = (keep[0].clamp(0.0, 0.45 * total), keep[1].clamp(0.0, 0.45 * total));
    let mut points = Vec::new();
    let mut pinned = Vec::new();
    if k0 > 0.0 {
        points.push(path[0]);
        pinned.push(true);
    }
    let middle = resample(&super::path::section(path, k0, total - k1), step(cable));
    let m = middle.len();
    for (i, p) in middle.into_iter().enumerate() {
        points.push(lay.confine(p, r));
        pinned.push((i == 0 && k0 > 0.0) || (i == m - 1 && k1 > 0.0));
    }
    if k1 > 0.0 {
        points.push(path[path.len() - 1]);
        pinned.push(true);
    }
    relax(&mut points, cable.min_bend, &pinned);
    let last = points.len() - 1;
    for (i, p) in points.iter_mut().enumerate() {
        if i != 0 && i != last && !pinned[i] {
            *p = lay.confine(*p, r);
        }
    }
    let keep: Vec<bool> =
        (0..points.len()).map(|i| pinned[i] && (pinned.get(i + 1) == Some(&false) || (i > 0 && !pinned[i - 1]))).collect();
    simplify(&points, 0.8f32.to_radians(), 20.0 * cable.diameter.max(2.0 * MM), &keep)
}

pub(super) struct PathWalk<'a> {
    path: &'a [Vec3],
    segment: usize,
    walked: f32,
}

impl<'a> PathWalk<'a> {
    pub(super) fn new(path: &'a [Vec3]) -> Self {
        Self { path, segment: 0, walked: 0.0 }
    }

    pub(super) fn to(&mut self, s: f32) -> (usize, Vec3) {
        let (path, mut i) = (self.path, self.segment);
        while i + 2 < path.len() && self.walked + path[i].distance(path[i + 1]) < s {
            self.walked += path[i].distance(path[i + 1]);
            i += 1;
        }
        self.segment = i;
        let l = path[i].distance(path[i + 1]).max(1e-9);
        (i, path[i].lerp(path[i + 1], ((s - self.walked) / l).clamp(0.0, 1.0)))
    }
}

pub fn resample(path: &[Vec3], step: f32) -> Vec<Vec3> {
    let total = length(path);
    if path.len() < 2 || total < 1e-9 {
        return path.to_vec();
    }
    let n = ((total / step).ceil() as usize).max(1);
    let mut walk = PathWalk::new(path);
    (0..=n).map(|k| walk.to(total * k as f32 / n as f32).1).collect()
}

fn turning_radius(a: Vec3, b: Vec3, c: Vec3) -> f32 {
    let area2 = (b - a).cross(c - a).length();
    if area2 < 1e-12 { f32::INFINITY } else { a.distance(b) * b.distance(c) * c.distance(a) / (2.0 * area2) }
}

pub fn relax(path: &mut [Vec3], min_bend: f32, pinned: &[bool]) {
    let n = path.len();
    if n < 3 {
        return;
    }
    let fixed = |i: usize| pinned.get(i).copied().unwrap_or(false) || i == 0 || i == n - 1;
    let smooth = |path: &mut [Vec3], i: usize| {
        if !fixed(i) {
            path[i] = path[i].lerp(0.5 * (path[i - 1] + path[i + 1]), 0.5);
        }
    };
    for _ in 0..400 {
        let mut moved = false;
        for i in 1..n - 1 {
            if turning_radius(path[i - 1], path[i], path[i + 1]) < 0.98 * min_bend {
                if fixed(i) && !fixed(i + 1) {
                    let ahead = path[i] + (path[i] - path[i - 1]).normalize_or_zero() * path[i + 1].distance(path[i]);
                    path[i + 1] = path[i + 1].lerp(ahead, 0.5);
                }
                if fixed(i) && !fixed(i - 1) {
                    let back = path[i] + (path[i] - path[i + 1]).normalize_or_zero() * path[i - 1].distance(path[i]);
                    path[i - 1] = path[i - 1].lerp(back, 0.5);
                }
                for j in i.saturating_sub(2).max(1)..(i + 3).min(n - 1) {
                    smooth(path, j);
                }
                moved = true;
            }
        }
        if !moved {
            break;
        }
    }
}

fn simplify(path: &[Vec3], angle: f32, longest: f32, keep: &[bool]) -> Vec<Vec3> {
    if path.len() < 3 {
        return path.to_vec();
    }
    let mut out = vec![path[0]];
    let mut since = 0.0;
    for i in 1..path.len() - 1 {
        let last = out[out.len() - 1];
        since += path[i].distance(path[i - 1]);
        let (u, v) = ((path[i] - last).normalize_or_zero(), (path[i + 1] - path[i]).normalize_or_zero());
        if keep[i] || u.angle_between(v) > angle || since >= longest {
            out.push(path[i]);
            since = 0.0;
        }
    }
    out.push(path[path.len() - 1]);
    out
}

pub fn coil(frame: glam::Affine3A, radius: f32, turns: f32, cable: &Cable, rng: &mut Rng) -> Vec<Vec3> {
    let steps = (turns * 48.0).ceil() as usize;
    let wobble: Vec<f32> = (0..3).map(|_| rng.range(&(0.0..TAU))).collect();
    let spread = cable.diameter * rng.range(&(0.8..2.0));
    (0..=steps)
        .map(|k| {
            let a = TAU * turns * k as f32 / steps as f32;
            let r = radius
                * (1.0 + 0.08 * (a * 0.5 + wobble[0]).sin() * (1.0 - a.cos()) + 0.05 * (a * 1.3 + wobble[1]).sin() * (1.0 - a.cos()));
            let z = spread * (a / TAU) + 0.3 * cable.diameter * (a * 0.7 + wobble[2]).sin();
            frame.transform_point3(Vec3::new(r * a.sin(), radius - r * a.cos(), z))
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cord() -> Cable {
        Cable::patch("Cat6", 6.0 * MM, Vec3::new(0.02, 0.12, 0.5))
    }

    fn tightest(path: &[Vec3]) -> f32 {
        path.windows(3).map(|w| turning_radius(w[0], w[1], w[2])).fold(f32::INFINITY, f32::min)
    }

    #[test]
    fn routes_leave_their_exits_straight_and_bend_no_tighter_than_the_cable() {
        let mut rng = Rng::new(2);
        let cable = cord();
        for k in 0..20 {
            let lay = Lay::sample(Vec3::NEG_Y, &mut rng);
            let from = End::new(Vec3::ZERO, Vec3::Z);
            let to = End::new(Vec3::new(0.4, -0.1, 0.0), Vec3::Z);
            let p = route(from, &[Via::at(Vec3::new(0.2, -0.15, 0.1)).room(Vec3::splat(0.02))], to, &cable, &lay, &mut rng);
            assert_eq!(p[0], from.at, "{k}");
            assert!(p.last().unwrap().distance(to.at) < 1e-5, "{k}");
            assert!((p[1] - p[0]).normalize().dot(Vec3::Z) > 0.99, "{k}: leaves along its exit");
            let n = p.len();
            assert!((p[n - 2] - p[n - 1]).normalize().dot(Vec3::Z) > 0.99, "{k}: enters along its exit");
            assert!(tightest(&p) > 0.6 * cable.min_bend, "{k}: radius {}", tightest(&p));
            let l = length(&p);
            assert!(l > 0.45 && l < 2.5, "{k}: {l}");
        }
    }

    #[test]
    fn spans_sag_as_much_as_their_slack_and_two_cords_differ() {
        let mut rng = Rng::new(9);
        let cable = cord();
        let lay = Lay::new(0.5, Vec3::NEG_Y);
        let (a, b) = (Vec3::ZERO, Vec3::new(0.6, 0.0, 0.0));
        let tight = span(a, Vec3::X, b, Vec3::X, 0.02, &cable, &lay, &mut rng);
        let slack = span(a, Vec3::X, b, Vec3::X, 0.5, &cable, &lay, &mut rng);
        let low = |p: &[Vec3]| p.iter().map(|q| q.y).fold(f32::MAX, f32::min);
        assert!(low(&slack) < low(&tight) - 0.1, "{} vs {}", low(&slack), low(&tight));
        assert!(low(&slack) > -0.4);
        let again = span(a, Vec3::X, b, Vec3::X, 0.5, &cable, &lay, &mut rng);
        assert!(slack.iter().zip(&again).any(|(p, q)| p.distance(*q) > 0.005), "each span its own");
    }

    #[test]
    fn hanging_cables_fall_and_rest_on_the_floor() {
        let mut rng = Rng::new(4);
        let cable = cord();
        let lay = Lay::new(0.4, Vec3::NEG_Y).with_floor(-0.2);
        for _ in 0..10 {
            let p = hang(End::new(Vec3::ZERO, Vec3::Z), 0.6, &cable, &lay, &mut rng);
            assert!(p.iter().all(|q| q.y >= -0.2 + 0.5 * cable.diameter - 1e-3), "above the floor");
            assert!(p.last().unwrap().y < -0.18, "comes to rest on it: {}", p.last().unwrap());
            assert!((length(&p) - 0.6).abs() < 0.05, "{}", length(&p));
        }
    }

    #[test]
    fn service_loops_and_coils_keep_the_cable_whole() {
        let mut rng = Rng::new(1);
        let cable = cord();
        let lay = Lay::new(0.0, Vec3::NEG_Y);
        let mut path = resample(&[Vec3::ZERO, Vec3::new(0.8, 0.0, 0.0)], 0.01);
        let n = path.len();
        service_loop(&mut path, 1, n - 1, 0.05, cable.diameter, &lay, &mut rng);
        assert!(path.len() > n && length(&path) > 0.8 + 0.25, "{}", length(&path));
        assert!(path.windows(2).all(|w| w[0].distance(w[1]) < 0.02), "no jumps");
        let c = coil(glam::Affine3A::IDENTITY, 0.08, 3.0, &cable, &mut rng);
        assert!((length(&c) - 3.0 * TAU * 0.08).abs() < 0.15, "{}", length(&c));
        assert!(c.iter().all(|p| p.truncate().length() < 0.2));
    }
}
