use std::f32::consts::{PI, TAU};

use glam::{Affine3A, Vec3};

use crate::hull::Hull;
use crate::mesh::{circle, sweep};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct End {
    pub at: Vec3,
    pub dir: Vec3,
}

impl End {
    pub fn new(at: Vec3, dir: Vec3) -> Self {
        Self { at, dir: dir.normalize_or(Vec3::Y) }
    }

    pub fn of(pose: Affine3A, at: Vec3, axis: Vec3) -> Self {
        Self::new(pose.transform_point3(at), pose.transform_vector3(axis))
    }
}

pub fn path(from: End, via: &[Vec3], to: End, lead: f32, bend: f32) -> Vec<Vec3> {
    let mut corners = vec![from.at, from.at + from.dir * lead];
    corners.extend_from_slice(via);
    corners.push(to.at + to.dir * lead);
    corners.push(to.at);
    corners.dedup_by(|a, b| a.distance(*b) < 1e-6);
    rounded(&corners, bend)
}

pub fn rounded(corners: &[Vec3], radius: f32) -> Vec<Vec3> {
    let n = corners.len();
    if n < 3 {
        return corners.to_vec();
    }
    let mut out = vec![corners[0]];
    for i in 1..n - 1 {
        let (a, b, c) = (corners[i - 1], corners[i], corners[i + 1]);
        let (u, v) = ((a - b).normalize_or_zero(), (c - b).normalize_or_zero());
        let angle = u.dot(v).clamp(-1.0, 1.0).acos();
        if !(0.01..PI - 0.01).contains(&angle) {
            out.push(b);
            continue;
        }
        let room = 0.5 * a.distance(b).min(b.distance(c));
        let t = (radius / (0.5 * angle).tan()).min(room);
        let r = t * (0.5 * angle).tan();
        let (p, q) = (b + u * t, b + v * t);
        let center = b + (u + v).normalize() * (r / (0.5 * angle).sin());
        let turn = PI - angle;
        let steps = ((turn / (8f32).to_radians()).ceil() as u32).max(2);
        let (e0, e1) = (p - center, q - center);
        for k in 0..=steps {
            out.push(center + slerp(e0, e1, k as f32 / steps as f32));
        }
    }
    out.push(corners[n - 1]);
    out.dedup_by(|a, b| a.distance(*b) < 1e-7);
    out
}

fn slerp(a: Vec3, b: Vec3, t: f32) -> Vec3 {
    let (la, lb) = (a.length(), b.length());
    let (ua, ub) = (a / la, b / lb);
    let angle = ua.dot(ub).clamp(-1.0, 1.0).acos();
    let dir = if angle < 1e-5 { ua } else { (ua * ((1.0 - t) * angle).sin() + ub * (t * angle).sin()) / angle.sin() };
    dir * (la + (lb - la) * t)
}

pub fn length(path: &[Vec3]) -> f32 {
    path.windows(2).map(|w| w[0].distance(w[1])).sum()
}

pub fn section(path: &[Vec3], from: f32, to: f32) -> Vec<Vec3> {
    let mut out = vec![along(path, from).0];
    let mut s = 0.0;
    for w in path.windows(2) {
        s += w[0].distance(w[1]);
        if s > from && s < to {
            out.push(w[1]);
        }
    }
    out.push(along(path, to).0);
    out.dedup_by(|a, b| a.distance(*b) < 1e-7);
    out
}

pub fn along(path: &[Vec3], s: f32) -> (Vec3, Vec3) {
    let mut left = s.max(0.0);
    for w in path.windows(2) {
        let l = w[0].distance(w[1]);
        if left <= l && l > 0.0 {
            return (w[0].lerp(w[1], left / l), (w[1] - w[0]) / l);
        }
        left -= l;
    }
    let n = path.len();
    let t = if n >= 2 { (path[n - 1] - path[n - 2]).normalize_or(Vec3::Y) } else { Vec3::Y };
    (path[n - 1], t)
}

pub fn bundle_radius(count: usize, radius: f32) -> f32 {
    match count {
        0 | 1 => radius,
        2..=6 => radius * (1.0 + 1.0 / (PI / count as f32).sin()),
        _ => radius * (1.0 + 2.0 * ((count - 1) as f32 / 6.0).sqrt().ceil()),
    }
}

pub fn round(path: &[Vec3], radius: f32) -> crate::mesh::Shape {
    let sides = (crate::mesh::segments_for(radius) / 2).max(16);
    sweep(path, &circle(radius, sides), false, true, Vec3::Y)
}

pub fn hulls(path: &[Vec3], radius: f32, pieces: usize) -> Vec<Hull> {
    let total = length(path);
    let r = radius / (PI / 8.0).cos();
    (0..pieces)
        .map(|k| {
            let (s0, s1) = (total * k as f32 / pieces as f32, total * (k + 1) as f32 / pieces as f32);
            (0..=4)
                .flat_map(|j| {
                    let (p, t) = along(path, s0 + (s1 - s0) * j as f32 / 4.0);
                    let (u, v) = t.any_orthonormal_pair();
                    (0..8).map(move |a| {
                        let a = TAU * a as f32 / 8.0;
                        p + (u * a.cos() + v * a.sin()) * r
                    })
                })
                .collect()
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn paths_leave_their_ends_straight_and_bend_no_tighter_than_asked() {
        let from = End::new(Vec3::ZERO, Vec3::X);
        let to = End::new(Vec3::new(0.3, 0.2, 0.0), Vec3::NEG_Y);
        let p = path(from, &[Vec3::new(0.3, 0.0, 0.0)], to, 0.02, 0.05);
        assert_eq!(p[0], Vec3::ZERO);
        assert_eq!(*p.last().unwrap(), to.at);
        assert!((p[1] - p[0]).normalize().dot(Vec3::X) > 0.999);
        for w in p.windows(3) {
            let (a, b, c) = (w[0], w[1], w[2]);
            let area2 = (b - a).cross(c - a).length();
            if area2 > 1e-9 {
                let r = a.distance(b) * b.distance(c) * c.distance(a) / (2.0 * area2);
                assert!(r > 0.049, "radius {r}");
            }
        }
    }

    #[test]
    fn along_finds_points_and_tangents() {
        let p = [Vec3::ZERO, Vec3::new(0.2, 0.0, 0.0), Vec3::new(0.2, 0.2, 0.0)];
        assert!((length(&p) - 0.4).abs() < 1e-6);
        let (at, t) = along(&p, 0.3);
        assert!(at.abs_diff_eq(Vec3::new(0.2, 0.1, 0.0), 1e-6) && t.abs_diff_eq(Vec3::Y, 1e-6));
        assert_eq!(along(&p, 1.0).0, p[2]);
    }
}
