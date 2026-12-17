use std::f32::consts::{PI, TAU};

use glam::{Affine3A, Quat, Vec2, Vec3};

use crate::hull::Hull;
use crate::mesh::{Corner, Shape, area2, cap, circle, fillet_arc, grid, lathe, polygon_radius, prism, revolve, rounded, triangulate};

#[derive(Clone, Copy, Debug)]
pub struct Frame {
    pub origin: Vec3,
    pub u: Vec3,
    pub w: Vec3,
    pub n: Vec3,
}

impl Frame {
    pub fn flat(origin: Vec3) -> Self {
        Self { origin, u: Vec3::X, w: Vec3::NEG_Z, n: Vec3::Y }
    }

    pub fn at(&self, p: Vec2, depth: f32) -> Vec3 {
        self.origin + self.u * p.x + self.w * p.y + self.n * depth
    }

    pub fn affine(&self) -> Affine3A {
        Affine3A::from_mat3_translation(glam::Mat3::from_cols(self.u, self.w, self.n), self.origin)
    }
}

pub struct Sheet {
    pub thickness: f32,
    pub radius: f32,
    pub shape: Shape,
    pub hulls: Vec<Hull>,
}

impl Sheet {
    pub fn new(thickness: f32, radius: f32) -> Self {
        Self { thickness, radius, shape: Shape::new(), hulls: Vec::new() }
    }

    pub fn flange(&mut self, frame: &Frame, outline: &[Vec2], holes: &[Vec<Vec2>]) {
        self.shape.append_at(&prism(outline, holes, 0.0, self.thickness, 0.0), frame.affine());
        let (min, max) = outline.iter().fold((Vec2::MAX, Vec2::MIN), |(lo, hi), p| (lo.min(*p), hi.max(*p)));
        let corners = [min, Vec2::new(max.x, min.y), max, Vec2::new(min.x, max.y)];
        self.hulls.push(corners.iter().flat_map(|&p| [frame.at(p, 0.0), frame.at(p, self.thickness)]).collect());
    }

    pub fn bend(&mut self, frame: &Frame, a: Vec2, b: Vec2, angle: f32) -> Frame {
        let t = self.thickness;
        let e = (b - a).normalize();
        let out = Vec2::new(e.y, -e.x);
        let out3 = frame.u * out.x + frame.w * out.y;
        let e3 = frame.u * e.x + frame.w * e.y;
        let center = frame.at(a, 0.0) + frame.n * if angle > 0.0 { self.radius + t } else { -self.radius };
        let turn = |phi: f32, p: Vec3| center + Quat::from_axis_angle(-e3, phi) * (p - center);
        let steps = ((angle.abs() / (PI / 20.0)).ceil() as usize).max(2);
        let corners = [frame.at(a, 0.0), frame.at(b, 0.0), frame.at(b, t), frame.at(a, t)];
        let rows: Vec<Vec<Vec3>> =
            (0..=steps).map(|k| corners.iter().map(|&p| turn(angle * k as f32 / steps as f32, p)).collect()).collect();
        let mut piece = grid(&rows, true);
        for (row, forward) in [(&rows[0], true), (&rows[steps], false)] {
            let base = piece.positions.len() as u32;
            for p in row {
                piece.vertex(*p, Vec2::new(p.x, p.z));
            }
            if forward {
                piece.quad(base, base + 1, base + 2, base + 3);
            } else {
                piece.quad(base, base + 3, base + 2, base + 1);
            }
        }
        if piece.signed_volume() < 0.0 {
            piece = piece.flipped();
        }
        self.hulls.push(piece.positions.clone());
        self.shape.append(&piece);
        let q = Quat::from_axis_angle(-e3, angle);
        Frame { origin: turn(angle, frame.at(a, 0.0)), u: q * out3, w: e3, n: q * frame.n }
    }
}

pub fn rounded_slab(outline: &[Vec2], y0: f32, y1: f32, r0: f32, r1: f32) -> Shape {
    let (r0, r1) = (r0.min(0.49 * (y1 - y0)), r1.min(0.49 * (y1 - y0)));
    let mut profile = Vec::new();
    if r0 > 0.0 {
        profile.extend(fillet_arc(Vec2::new(-r0, y0), Vec2::new(0.0, y0 + r0), Vec2::new(-r0, y0 + r0), 4));
    } else {
        profile.push(Vec2::new(0.0, y0));
    }
    if r1 > 0.0 {
        profile.extend(fillet_arc(Vec2::new(0.0, y1 - r1), Vec2::new(-r1, y1), Vec2::new(-r1, y1 - r1), 4));
    } else {
        profile.push(Vec2::new(0.0, y1));
    }
    let mut s = lathe(outline, &profile);
    s.append(&cap(outline, -r0, y0, false, &[]));
    s.append(&cap(outline, -r1, y1, true, &[]));
    s
}

pub fn extrude(outline: &[Vec2], holes: &[Vec<Vec2>], z0: f32, z1: f32) -> (Shape, Shape) {
    let oriented = |o: &[Vec2], ccw: bool| {
        let mut o = o.to_vec();
        if (area2(&o) > 0.0) != ccw {
            o.reverse();
        }
        o
    };
    let outer = oriented(outline, true);
    let holes: Vec<Vec<Vec2>> = holes.iter().map(|h| oriented(h, false)).collect();
    let mut walls = Shape::new();
    for lp in std::iter::once(&outer).chain(&holes) {
        walls.append(&loop_wall(lp, z0, z1));
    }
    let mut caps = flat_face(&outer, &holes, z1, true);
    caps.append(&flat_face(&outer, &holes, z0, false));
    (walls, caps)
}

pub fn loop_wall(lp: &[Vec2], z0: f32, z1: f32) -> Shape {
    let rows: Vec<Vec<Vec3>> = [z0, z1].iter().map(|&z| lp.iter().map(|p| p.extend(z)).collect()).collect();
    grid(&rows, true).flipped()
}

pub fn strip_wall(points: &[Vec2], z0: f32, z1: f32) -> Shape {
    let rows: Vec<Vec<Vec3>> = [z0, z1].iter().map(|&z| points.iter().map(|p| p.extend(z)).collect()).collect();
    grid(&rows, false).flipped()
}

pub fn revolve_runs(profile: &[Vec2], runs: &[(usize, usize)], segments: u32) -> Vec<Shape> {
    runs.iter().map(|&(a, b)| revolve(&profile[a..=b], segments)).collect()
}

pub fn flat_face(outline: &[Vec2], holes: &[Vec<Vec2>], z: f32, up: bool) -> Shape {
    let oriented = |o: &[Vec2], ccw: bool| {
        let mut o = o.to_vec();
        if (area2(&o) > 0.0) != ccw {
            o.reverse();
        }
        o
    };
    let holes: Vec<Vec<Vec2>> = holes.iter().map(|h| oriented(h, false)).collect();
    let (points, tris) = triangulate(&oriented(outline, true), &holes);
    let mut s = Shape::new();
    for p in &points {
        s.vertex(p.extend(z), *p);
    }
    for t in &tris {
        if up {
            s.triangle(t[0], t[1], t[2]);
        } else {
            s.triangle(t[0], t[2], t[1]);
        }
    }
    s
}

pub fn mitred(section: &[Vec2], holes: &[Vec<Vec2>], length: f32) -> Shape {
    let (mut s, caps) = extrude(section, holes, -0.5 * length, 0.5 * length);
    s.append(&caps);
    s.deform(|p| Vec3::new(p.x, p.y, p.z.signum() * (0.5 * length + p.x)))
}

#[allow(clippy::too_many_arguments)]
pub fn perforated(
    outline: &[Vec2],
    holes: &[Vec<Vec2>],
    center: Vec2,
    nx: u32,
    ny: u32,
    pitch: f32,
    radius: f32,
    z0: f32,
    z1: f32,
) -> Shape {
    let n = 16u32;
    let a = 0.5 * pitch;
    let dirs: Vec<Vec2> = (0..n).map(|k| Vec2::from_angle(TAU * k as f32 / n as f32)).collect();
    let square: Vec<Vec2> = dirs.iter().map(|d| *d * polygon_radius(4, a, 0.25 * PI, d.to_angle())).collect();
    let mut cell = Shape::new();
    for (z, up) in [(z1, true), (z0, false)] {
        let base = cell.positions.len() as u32;
        for k in 0..n as usize {
            let (c, q) = (dirs[k] * radius, square[k]);
            cell.vertex(c.extend(z), c);
            cell.vertex(q.extend(z), q);
        }
        for k in 0..n {
            let (i, j) = (base + 2 * k, base + 2 * ((k + 1) % n));
            if up {
                cell.quad(i, i + 1, j + 1, j);
            } else {
                cell.quad(i, j, j + 1, i + 1);
            }
        }
    }
    let wall: Vec<Vec2> = circle(radius, n).into_iter().rev().collect();
    let rows: Vec<Vec<Vec3>> = [z0, z1].iter().map(|&z| wall.iter().map(|p| p.extend(z)).collect()).collect();
    cell.append(&grid(&rows, true).flipped());
    let mut s = Shape::new();
    let origin = center - 0.5 * Vec2::new(nx as f32, ny as f32) * pitch + Vec2::splat(a);
    for i in 0..nx {
        for j in 0..ny {
            let c = origin + Vec2::new(i as f32, j as f32) * pitch;
            s.append_at(&cell, Affine3A::from_translation(c.extend(0.0)));
        }
    }
    let (hx, hy) = (0.5 * nx as f32 * pitch, 0.5 * ny as f32 * pitch);
    let side = |count: u32, from: Vec2, along: Vec2, across: Vec2| -> Vec<Vec2> {
        let mut out = Vec::new();
        for c in 0..count {
            let cell = from + along * (c as f32 + 0.5) * pitch - across * a;
            let mut pts: Vec<Vec2> = square.iter().filter(|q| q.dot(across) > a - 1e-6).map(|q| cell + *q).collect();
            pts.sort_by(|p, q| (*p - cell).dot(along).total_cmp(&(*q - cell).dot(along)));
            pts.pop();
            out.extend(pts);
        }
        out
    };
    let mut opening = side(nx, center + Vec2::new(-hx, -hy), Vec2::X, Vec2::NEG_Y);
    opening.extend(side(ny, center + Vec2::new(hx, -hy), Vec2::Y, Vec2::X));
    opening.extend(side(nx, center + Vec2::new(hx, hy), Vec2::NEG_X, Vec2::Y));
    opening.extend(side(ny, center + Vec2::new(-hx, hy), Vec2::NEG_Y, Vec2::NEG_X));
    let mut all = vec![opening];
    all.extend_from_slice(holes);
    s.append(&extrude(outline, holes, z0, z1).0);
    s.append(&extrude(outline, &all, z0, z1).1);
    s
}

pub fn filleted(points: &[Vec2], r: f32) -> Vec<Vec2> {
    rounded(points, &vec![Corner::Fillet(r); points.len()], true)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::{circle_at, rect};

    #[test]
    fn perforated_sheet_keeps_its_volume() {
        let outline = rect(Vec2::ZERO, Vec2::new(0.2, 0.15));
        let hole = circle_at(Vec2::new(0.01, 0.01), 0.003, 16);
        let s = perforated(&outline, std::slice::from_ref(&hole), Vec2::new(0.1, 0.075), 12, 8, 0.01, 0.003, 0.0, 0.002);
        let holes = 97.0 * 0.5 * area2(&hole);
        let expect = (0.2 * 0.15 - holes) * 0.002;
        let v = s.signed_volume();
        assert!((v / expect - 1.0).abs() < 1e-3, "{v} vs {expect}");
    }

    #[test]
    fn bends_are_closed() {
        let mut sheet = Sheet::new(0.002, 0.003);
        let base = Frame::flat(Vec3::ZERO);
        sheet.flange(&base, &rect(Vec2::ZERO, Vec2::new(0.04, 0.03)), &[]);
        let up = sheet.bend(&base, Vec2::new(0.04, 0.0), Vec2::new(0.04, 0.03), 0.5 * PI);
        sheet.flange(&up, &rect(Vec2::ZERO, Vec2::new(0.02, 0.03)), &[]);
        let v = sheet.shape.signed_volume();
        let bend = 0.25 * PI * (0.005f32.powi(2) - 0.003f32.powi(2)) * 0.03;
        let expect = 0.002 * 0.03 * 0.06 + bend;
        assert!((v / expect - 1.0).abs() < 0.01, "{v} vs {expect}");
        assert!((up.origin - Vec3::new(0.045, 0.005, 0.0)).length() < 1e-6, "{}", up.origin);
    }
}
