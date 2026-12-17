use std::f32::consts::{PI, TAU};

use glam::{Vec2, Vec3};

use crate::hull::Hull;
use crate::mesh::{self, Corner, Shape};

const LIP: f32 = 1.0e-3;

#[derive(Clone, Debug)]
pub struct Vessel {
    pub outside: Vec<Vec2>,
    pub wall: f32,
    pub floor: f32,
    pub fillet: f32,
    pub bore: Option<(f32, f32)>,
}

impl Vessel {
    pub fn rim(&self) -> Vec2 {
        *self.outside.last().expect("an outside")
    }

    pub fn inside(&self) -> Vec<Vec2> {
        let o = &self.outside;
        let n = o.len();
        let mut inner: Vec<Vec2> = (0..n)
            .map(|i| {
                let d0 = if i > 0 { (o[i] - o[i - 1]).normalize_or_zero() } else { Vec2::ZERO };
                let d1 = if i + 1 < n { (o[i + 1] - o[i]).normalize_or_zero() } else { d0 };
                let d = (d0 + d1).normalize_or(Vec2::Y);
                o[i] + d.perp() * self.wall
            })
            .filter(|p| p.y > self.floor + 0.25 * self.wall && p.x > 0.25 * self.wall)
            .map(|p| match self.bore {
                Some((from, r)) if p.y >= from => Vec2::new(p.x.min(r), p.y),
                _ => p,
            })
            .collect();
        for i in 1..inner.len() {
            inner[i].y = inner[i].y.max(inner[i - 1].y + 1e-5);
        }
        let first = inner.first().copied().unwrap_or(Vec2::new(self.wall, self.floor + self.wall));
        let mut up = vec![Vec2::new(0.0, self.floor), Vec2::new(first.x, self.floor)];
        up.extend(inner);
        let mut corners = vec![Corner::Sharp, Corner::Fillet(self.fillet)];
        corners.resize(up.len(), Corner::Sharp);
        let mut down = mesh::rounded(&up, &corners, false);
        down.reverse();
        down
    }

    pub fn section(&self) -> Vec<Vec2> {
        let mut s = Vec::with_capacity(self.outside.len() * 2 + 12);
        if self.outside[0].x > 0.0 {
            s.push(Vec2::new(0.0, self.outside[0].y));
        }
        s.extend(&self.outside);
        let inside = self.inside();
        let (a, b) = (self.rim(), inside[0]);
        let (c, r) = ((a + b) * 0.5, a.distance(b) * 0.5);
        let (along, up) = ((a - c) / r, ((a - c) / r).perp());
        let rise = r.min(LIP);
        s.extend((1..8).map(|k| {
            let t = PI * k as f32 / 8.0;
            c + along * (r * t.cos()) + up * (rise * t.sin())
        }));
        s.extend(inside);
        s
    }

    pub fn radius_at(&self, y: f32) -> f32 {
        radius_at(&self.outside, y)
    }

    pub fn hulls(&self, bands: usize, pieces: u32) -> Vec<Hull> {
        let bottom: Vec<Vec2> = self.outside.iter().copied().filter(|p| p.y <= self.floor).collect();
        let foot = self.outside[0].y.min(0.0);
        let r0 = self.radius_at(self.floor);
        let mut hulls = vec![crate::hull::frustum(bottom.iter().map(|p| p.x).fold(r0, f32::max), foot, r0, self.floor.max(foot + 1e-4))];
        let top = self.rim().y + 0.5 * self.wall;
        for k in 0..bands {
            let (y0, y1) = (
                self.floor + (top - self.floor) * k as f32 / bands as f32,
                self.floor + (top - self.floor) * (k + 1) as f32 / bands as f32,
            );
            let outer = |y: f32| self.radius_at(y.min(self.rim().y));
            hulls.extend(ring_band(outer(y0), outer(y1), self.wall * 1.2, y0, y1, pieces));
        }
        hulls
    }
}

pub fn radius_at(profile: &[Vec2], y: f32) -> f32 {
    let mut best: Option<f32> = None;
    for w in profile.windows(2) {
        let (a, b) = (w[0], w[1]);
        if (a.y <= y && y <= b.y) || (b.y <= y && y <= a.y) {
            let t = if (b.y - a.y).abs() < 1e-9 { 1.0 } else { (y - a.y) / (b.y - a.y) };
            let r = a.x + (b.x - a.x) * t;
            best = Some(best.map_or(r, |m: f32| m.max(r)));
        }
    }
    best.unwrap_or_else(|| if y < profile[0].y { profile[0].x } else { profile[profile.len() - 1].x })
}

pub fn turned_hulls(profile: &[Vec2], heights: &[f32]) -> Vec<Hull> {
    heights.windows(2).map(|w| crate::hull::frustum(radius_at(profile, w[0]), w[0], radius_at(profile, w[1]), w[1])).collect()
}

pub fn ring_band(r0: f32, r1: f32, wall: f32, y0: f32, y1: f32, pieces: u32) -> Vec<Hull> {
    let pieces = pieces.max(3);
    let grow = 1.0 / (TAU / (4.0 * pieces as f32)).cos();
    (0..pieces)
        .map(|k| {
            let (a0, a1) = (TAU * k as f32 / pieces as f32, TAU * (k + 1) as f32 / pieces as f32);
            let mut h = Vec::with_capacity(10);
            for (r, y) in [(r0, y0), (r1, y1)] {
                for a in [a0, 0.5 * (a0 + a1), a1] {
                    h.push(Vec3::new(r * grow * a.cos(), y, -r * grow * a.sin()));
                }
                let inner = (r - wall).max(0.0);
                for a in [a0, a1] {
                    h.push(Vec3::new(inner * a.cos(), y, -inner * a.sin()));
                }
            }
            h
        })
        .collect()
}

pub fn handle_path(x_top: f32, y_top: f32, x_bottom: f32, y_bottom: f32, reach: f32, round: f32, into: f32) -> Vec<Vec3> {
    let out = x_top.max(x_bottom) + reach;
    let span = (y_top - y_bottom).abs();
    let r = round.clamp(0.05, 1.0) * 0.5 * reach.min(span);
    let corners = [
        Vec2::new(x_top - into, y_top),
        Vec2::new(out, y_top + 0.04 * span),
        Vec2::new(out, y_bottom - 0.02 * span),
        Vec2::new(x_bottom - into, y_bottom),
    ];
    let pts = mesh::rounded(&corners, &[Corner::Sharp, Corner::Fillet(r), Corner::Fillet(r), Corner::Sharp], false);
    mesh::densify(&pts, 0.004, false).into_iter().map(|p| p.extend(0.0)).collect()
}

pub fn handle(path: &[Vec3], half: Vec2, pieces: usize) -> (Shape, Vec<Hull>) {
    let section = mesh::rounded(
        &[Vec2::new(half.x, -half.y), Vec2::new(half.x, half.y), Vec2::new(-half.x, half.y), Vec2::new(-half.x, -half.y)],
        &[Corner::Fillet(0.9 * half.min_element()); 4],
        true,
    );
    let shape = mesh::sweep(path, &section, false, true, Vec3::Z.cross(path[1] - path[0]));
    let n = path.len();
    let hulls = (0..pieces)
        .map(|k| {
            let (a, b) = (k * (n - 1) / pieces, ((k + 1) * (n - 1) / pieces).min(n - 1));
            let chunk = &path[a..=b];
            mesh::sweep(chunk, &section, false, true, Vec3::Z.cross(path[1] - path[0])).positions
        })
        .collect();
    (shape, hulls)
}

#[derive(Clone, Copy, Debug)]
pub struct Station {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub width: f32,
    pub thick: f32,
    pub dish: f32,
    pub wedge: f32,
}

impl Station {
    pub fn new(x: f32, y: f32, width: f32, thick: f32) -> Self {
        Self { x, y, z: 0.0, width, thick, dish: 0.0, wedge: 0.0 }
    }
}

pub fn section(s: &Station, power: f32, sides: u32) -> Vec<Vec2> {
    let half = Vec2::new(0.5 * s.width.max(2e-4), 0.5 * s.thick.max(1e-4));
    let e = 2.0 / power;
    (0..sides)
        .map(|k| {
            let (sn, cs) = (TAU * k as f32 / sides as f32).sin_cos();
            let a = half.x * cs.signum() * cs.abs().powf(e);
            let t = a / half.x;
            let up = half.y * sn.signum() * sn.abs().powf(e) * (1.0 - 0.5 * s.wedge * (1.0 - t));
            Vec2::new(a + s.z, s.y + up - s.dish * (1.0 - t * t))
        })
        .collect()
}

pub fn lofted(stations: &[Station], power: f32, sides: u32, per_hull: usize) -> (Shape, Vec<Hull>) {
    let rows: Vec<Vec<Vec3>> =
        stations.iter().map(|s| section(s, power, sides).into_iter().map(|p| Vec3::new(s.x, p.y, p.x)).collect()).collect();
    let shape = mesh::loft(&rows);
    let per = per_hull.max(1);
    let hulls = (0..rows.len().saturating_sub(1))
        .step_by(per)
        .map(|i| rows[i..=(i + per).min(rows.len() - 1)].iter().flatten().copied().collect())
        .collect();
    (shape, hulls)
}

pub fn interpolate(keys: &[Station], n: usize) -> Vec<Station> {
    let (x0, x1) = (keys[0].x, keys[keys.len() - 1].x);
    (0..n)
        .map(|i| {
            let x = x0 + (x1 - x0) * i as f32 / (n - 1) as f32;
            let k = keys.windows(2).position(|w| x <= w[1].x).unwrap_or(keys.len() - 2);
            let (a, b) = (keys[k], keys[k + 1]);
            let t = if b.x > a.x { ((x - a.x) / (b.x - a.x)).clamp(0.0, 1.0) } else { 1.0 };
            let t = t * t * (3.0 - 2.0 * t);
            let mix = |p: f32, q: f32| p + (q - p) * t;
            Station {
                x,
                y: mix(a.y, b.y),
                z: mix(a.z, b.z),
                width: mix(a.width, b.width),
                thick: mix(a.thick, b.thick),
                dish: mix(a.dish, b.dish),
                wedge: mix(a.wedge, b.wedge),
            }
        })
        .collect()
}

pub fn rounded_end(s: Station, length: f32, dir: f32, steps: u32) -> Vec<Station> {
    (1..=steps)
        .map(|k| {
            let a = 0.5 * PI * k as f32 / steps as f32;
            let f = a.cos().max(0.06);
            Station { x: s.x + dir * length * a.sin(), width: s.width * f, thick: s.thick * (0.5 + 0.5 * f), ..s }
        })
        .collect()
}
