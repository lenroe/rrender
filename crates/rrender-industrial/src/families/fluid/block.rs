use std::f32::consts::{FRAC_PI_4, PI, TAU};

use glam::{Affine3A, Vec2, Vec3};

use super::PortThread;
use super::lathe::{Lathe, Thread, segments};
use crate::Part;
use crate::hull::Hull;
use crate::mesh::{self, Shape, along, triangulate};
use crate::metric::MM;

#[derive(Clone, Copy, Debug)]
pub struct BlockOpening {
    pub normal: Vec3,
    pub center: Vec3,
    pub radius: f32,
    pub segments: u32,
}

impl BlockOpening {
    pub fn frame(&self) -> Affine3A {
        along(self.center, self.normal)
    }

    fn outline(&self, u: Vec3, v: Vec3) -> Vec<Vec2> {
        let f = self.frame();
        (0..self.segments)
            .map(|j| {
                let a = TAU * j as f32 / self.segments as f32;
                let p = f.transform_point3(Vec3::new(self.radius * a.cos(), 0.0, -self.radius * a.sin()));
                Vec2::new(p.dot(u), p.dot(v))
            })
            .collect()
    }
}

pub fn rounded_block(half: Vec3, radius: f32, steps: u32, openings: &[BlockOpening]) -> Shape {
    let r = radius.clamp(1e-5, 0.999 * half.min_element());
    let steps = steps.max(1);
    let inner = half - Vec3::splat(r);
    let coords = |h: f32| -> Vec<f32> {
        let zone: Vec<f32> = (0..=steps).map(|k| (h - r) + r * (FRAC_PI_4 * k as f32 / steps as f32).tan()).collect();
        zone.iter().rev().map(|z| -z).chain(zone.iter().copied()).collect()
    };
    let round = |p: Vec3| {
        let q = p.clamp(-inner, inner);
        q + (p - q).normalize_or_zero() * r
    };
    let mut s = Shape::new();
    for n in [Vec3::X, Vec3::NEG_X, Vec3::Y, Vec3::NEG_Y, Vec3::Z, Vec3::NEG_Z] {
        let (u, v) = mesh::face_axes(n);
        let (hu, hv, hn) = (half.dot(u), half.dot(v), half.dot(n.abs()));
        let (cu, cv) = (coords(hu), coords(hv));
        let base = s.positions.len() as u32;
        for &b in &cv {
            for &a in &cu {
                let p = round(n * hn + u * a + v * b);
                s.vertex(p, Vec2::new(p.dot(u), p.dot(v)));
            }
        }
        let cols = cu.len() as u32;
        let (mid_u, mid_v) = (steps, steps);
        for j in 0..cv.len() as u32 - 1 {
            for i in 0..cols - 1 {
                if i == mid_u && j == mid_v {
                    continue;
                }
                let a = base + j * cols + i;
                s.quad(a, a + 1, a + 1 + cols, a + cols);
            }
        }
        let (u0, u1, v0, v1) = (-inner.dot(u.abs()), inner.dot(u.abs()), -inner.dot(v.abs()), inner.dot(v.abs()));
        let outer = [(u0, v0), (u1, v0), (u1, v1), (u0, v1)].map(|(a, b)| n * hn + u * a + v * b);
        let inside: Vec<&BlockOpening> = openings.iter().filter(|o| o.normal.dot(n) > 0.99).collect();
        holed_face(&mut s, n, &outer, &inside);
    }
    s
}

#[derive(Default)]
pub struct Holes {
    pub openings: Vec<BlockOpening>,
    pub linings: Vec<Shape>,
}

impl Holes {
    pub fn push(&mut self, (o, l): (BlockOpening, Shape)) -> BlockOpening {
        self.openings.push(o);
        self.linings.push(l);
        o
    }

    pub fn tapped(&mut self, normal: Vec3, center: Vec3, t: PortThread) -> BlockOpening {
        self.thread(normal, center, &t.thread(false), t.depth())
    }

    pub fn thread(&mut self, normal: Vec3, center: Vec3, t: &Thread, depth: f32) -> BlockOpening {
        let shown = (6.0 * t.pitch.abs()).max(3.0 * MM).min(depth);
        let (l, mouth) = threaded_port(t, shown, depth - shown);
        let o = opening(normal, center, mouth);
        self.push((o, l.shape(o.segments).transformed(o.frame())))
    }

    pub fn drilled(&mut self, normal: Vec3, center: Vec3, d: f32, depth: f32) -> BlockOpening {
        let drill = 0.5 * crate::metric::Metric::of((d / MM * 2.0).round() / 2.0).tap_drill();
        let mouth = 0.5 * d + 0.25 * MM;
        let mut l = Lathe::at(mouth, 0.0);
        l.to(drill, -(mouth - drill)).to(drill, -depth).to(0.0, -depth - 0.6 * drill);
        let o = opening(normal, center, mouth);
        self.push((o, l.shape(o.segments).transformed(o.frame())))
    }

    pub fn through(&mut self, normal: Vec3, entry: Vec3, r: f32, length: f32) {
        let o = opening(normal, entry, r);
        let mut l = Lathe::at(r, 0.0);
        l.to(r, -length);
        self.openings.push(o);
        self.linings.push(l.shape(o.segments).transformed(o.frame()));
        self.openings.push(opening(-normal, entry - normal * length, r));
    }

    pub fn add_block(&self, part: &mut Part, slot: usize, half: Vec3, radius: f32, t: Affine3A) {
        part.add(slot, &rounded_block(half, radius, 3, &self.openings).transformed(t));
        for l in &self.linings {
            part.add(slot, &l.clone().transformed(t));
        }
        let link = part.pieces[slot].link;
        part.hull_on(link, block_hull(half, radius, t));
    }

    pub fn add_bar(&self, part: &mut Part, slot: usize, half: Vec3, radius: f32, splits: &[f32], t: Affine3A) {
        part.add(slot, &bar_block(half, radius, 3, splits, &self.openings).transformed(t));
        for l in &self.linings {
            part.add(slot, &l.clone().transformed(t));
        }
        let link = part.pieces[slot].link;
        part.hull_on(link, block_hull(half, radius, t));
    }
}

fn holed_face(s: &mut Shape, n: Vec3, outer: &[Vec3], openings: &[&BlockOpening]) {
    let (u, v) = mesh::face_axes(n);
    let mut outline: Vec<Vec2> = outer.iter().map(|&p| Vec2::new(p.dot(u), p.dot(v))).collect();
    if mesh::area2(&outline) < 0.0 {
        outline.reverse();
    }
    let holes: Vec<Vec<Vec2>> = openings
        .iter()
        .map(|o| {
            let mut h = o.outline(u, v);
            if mesh::area2(&h) > 0.0 {
                h.reverse();
            }
            h
        })
        .collect();
    let depth = outer[0].dot(n);
    let (points, tris) = triangulate(&outline, &holes);
    s.face(points.iter().map(|p| (n * depth + u * p.x + v * p.y, *p)), &tris, true);
}

pub fn bar_block(half: Vec3, radius: f32, steps: u32, splits: &[f32], openings: &[BlockOpening]) -> Shape {
    let r = radius.clamp(1e-5, 0.999 * half.y.min(half.z));
    let steps = steps.max(1);
    let mut xs = vec![-half.x];
    xs.extend(splits.iter().copied().filter(|&x| x > -half.x + 1e-5 && x < half.x - 1e-5));
    xs.push(half.x);
    xs.sort_by(f32::total_cmp);
    let corners = [(1.0, 1.0, 0.0), (-1.0, 1.0, 0.5 * PI), (-1.0, -1.0, PI), (1.0, -1.0, 1.5 * PI)];
    let mut ring = Vec::new();
    for (sy, sz, a0) in corners {
        let c = Vec2::new(sy * (half.y - r), sz * (half.z - r));
        for k in 0..=steps {
            let a = a0 + 0.5 * PI * k as f32 / steps as f32;
            ring.push(c + r * Vec2::new(a.cos(), a.sin()));
        }
    }
    let p3 = |x: f32, q: Vec2| Vec3::new(x, q.x, q.y);
    let mut s = Shape::new();
    let per = steps as usize + 1;
    for q in 0..4 {
        for j in 0..steps as usize {
            let (a, b) = (ring[q * per + j], ring[q * per + j + 1]);
            for w in xs.windows(2) {
                let i = [p3(w[0], a), p3(w[1], a), p3(w[1], b), p3(w[0], b)].map(|p| s.vertex(p, Vec2::new(p.x, p.y + p.z)));
                s.quad(i[0], i[3], i[2], i[1]);
            }
        }
    }
    let normals = [Vec3::Z, Vec3::NEG_Y, Vec3::NEG_Z, Vec3::Y];
    for (q, n) in normals.into_iter().enumerate() {
        let (a, b) = (ring[q * per + steps as usize], ring[((q + 1) % 4) * per]);
        for (k, w) in xs.windows(2).enumerate() {
            let last = k + 2 == xs.len();
            let inside: Vec<&BlockOpening> =
                openings.iter().filter(|o| o.normal.dot(n) > 0.99 && o.center.x >= w[0] && (o.center.x < w[1] || last)).collect();
            holed_face(&mut s, n, &[p3(w[0], a), p3(w[1], a), p3(w[1], b), p3(w[0], b)], &inside);
        }
    }
    for (x, n) in [(half.x, Vec3::X), (-half.x, Vec3::NEG_X)] {
        let outline: Vec<Vec3> = ring.iter().map(|&q| p3(x, q)).collect();
        let inside: Vec<&BlockOpening> = openings.iter().filter(|o| o.normal.dot(n) > 0.99).collect();
        holed_face(&mut s, n, &outline, &inside);
    }
    s
}

pub fn block_hull(half: Vec3, radius: f32, t: Affine3A) -> Hull {
    let r = radius.clamp(0.0, half.min_element());
    let cut = r * (1.0 - std::f32::consts::FRAC_1_SQRT_2);
    let mut h = Vec::with_capacity(24);
    for sx in [-1.0, 1.0] {
        for sy in [-1.0, 1.0] {
            for sz in [-1.0, 1.0] {
                let c = Vec3::new(sx, sy, sz);
                for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
                    let p = c * (half - Vec3::splat(cut)) + axis * c * cut;
                    h.push(t.transform_point3(p));
                }
            }
        }
    }
    h
}

pub fn threaded_port(t: &Thread, length: f32, extra: f32) -> (Lathe, f32) {
    let mouth = Lathe::mouth(t, 0.0);
    let mut l = Lathe::at(mouth, 0.0);
    l.female(t, 0.0, -length, mouth);
    let drill = l.last().x;
    l.to(drill, -length - extra).to(0.0, -length - extra - drill * 0.6);
    (l, mouth)
}

pub fn bore(r: f32, depth: f32) -> Lathe {
    let mut l = Lathe::at(r, 0.0);
    l.to(r, -depth).to(0.0, -depth - 0.6 * r);
    l
}

pub fn opening(normal: Vec3, center: Vec3, radius: f32) -> BlockOpening {
    BlockOpening { normal, center, radius, segments: segments(radius) }
}

pub fn clip(outline: &[Vec2], n: Vec2, d: f32) -> Vec<Vec2> {
    let mut out = Vec::with_capacity(outline.len() + 2);
    for i in 0..outline.len() {
        let (a, b) = (outline[i], outline[(i + 1) % outline.len()]);
        let (da, db) = (n.dot(a) - d, n.dot(b) - d);
        if da >= 0.0 {
            out.push(a);
        }
        if (da >= 0.0) != (db >= 0.0) {
            out.push(a + (b - a) * (da / (da - db)));
        }
    }
    out
}

pub fn slotted_hex_head(s: f32, h: f32, flange: (f32, f32), slot: (f32, f32)) -> Shape {
    let (fr, fh) = flange;
    let low = h - slot.1;
    let mut l = Lathe::at(0.0, 0.0);
    l.to(fr, 0.0).bevel(fr, fh, 0.15 * fh).to(0.5 * s * 0.95, fh).polygon(6, s, fh, low, (false, false)).to(0.0, low);
    let mut shape = l.shape(segments(fr));
    let corner = 0.5 * s / (TAU / 12.0).cos();
    let hex: Vec<Vec2> = (0..6).map(|k| Vec2::from_angle(TAU * k as f32 / 6.0) * corner).collect();
    for side in [1.0, -1.0] {
        let half = clip(&hex, Vec2::new(side, 0.0), 0.5 * slot.0);
        shape.append(&mesh::plate(&half, &[], low - 1e-5, h, 0.06 * s));
    }
    shape
}

pub fn port(normal: Vec3, center: Vec3, t: &Thread, length: f32) -> (BlockOpening, Shape) {
    let (lining, mouth) = threaded_port(t, length, 0.3 * length);
    let o = opening(normal, center, mouth);
    (o, lining.shape(o.segments).transformed(o.frame()))
}

pub fn plain(normal: Vec3, center: Vec3, r: f32, depth: f32) -> (BlockOpening, Shape) {
    let o = opening(normal, center, r);
    (o, bore(r, depth).shape(o.segments).transformed(o.frame()))
}

pub fn counterbore(normal: Vec3, center: Vec3, r: f32, depth: f32) -> (BlockOpening, Shape) {
    let o = opening(normal, center, r);
    let mut l = Lathe::at(r, 0.0);
    l.to(r, -depth).to(0.0, -depth);
    (o, l.shape(o.segments).transformed(o.frame()))
}
