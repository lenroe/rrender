use std::f32::consts::{PI, TAU};

use glam::{Quat, Vec2, Vec3};

use crate::hull::Hull;
use crate::mesh::{Corner, Shape, area2, grid, revolve, rounded, segments_for, triangulate};
use crate::metric;

pub fn facing_quad(s: &mut Shape, [a, b, c, d]: [u32; 4], outward: Vec3) {
    let p = |i: u32| s.positions[i as usize];
    let n = (p(b) - p(a)).cross(p(c) - p(a)) + (p(c) - p(a)).cross(p(d) - p(a));
    if n.dot(outward) >= 0.0 { s.quad(a, b, c, d) } else { s.quad(a, d, c, b) }
}

pub fn cross_drilled(radius: f32, y0: f32, y1: f32, hole_y: f32, hole_r: f32, segments: u32) -> Shape {
    let segments = (segments.max(16) / 4 * 4) as i32;
    let step = TAU / segments as f32;
    let m = ((1.6 * hole_r / radius).min(0.9).asin() / step).ceil().clamp(2.0, (segments / 4 - 1) as f32) as i32;
    let half = (radius * (m as f32 * step).sin()).min(0.98 * (hole_y - y0).min(y1 - hole_y));
    let k = 2 * m;
    let mut ys = vec![y0];
    ys.extend((0..=k).map(|i| hole_y - half + 2.0 * half * i as f32 / k as f32));
    ys.push(y1);
    let cols = segments + 1;
    let mut s = Shape::new();
    for &y in &ys {
        for j in 0..cols {
            let t = step * j as f32;
            s.vertex(Vec3::new(radius * t.cos(), y, -radius * t.sin()), Vec2::new(radius * t, y));
        }
    }
    let index = |row: i32, col: i32| (row * cols + col.rem_euclid(segments)) as u32;
    let opposite = segments / 2;
    for r in 0..ys.len() as i32 - 1 {
        for j in 0..segments {
            let drilled = j < m || j >= segments - m || (opposite - m..opposite + m).contains(&j);
            if (1..=k).contains(&r) && drilled {
                continue;
            }
            let (a, b) = ((r * cols + j) as u32, (r * cols + j + 1) as u32);
            s.quad(a, b, b + cols as u32, a + cols as u32);
        }
    }
    for center in [0, opposite] {
        let turn = Quat::from_rotation_y(center as f32 * step);
        let mut boundary: Vec<(i32, i32)> = (-m..=m).map(|j| (1, j)).collect();
        boundary.extend((2..=k + 1).map(|r| (r, m)));
        boundary.extend((-m..m).rev().map(|j| (k + 1, j)));
        boundary.extend((2..=k).rev().map(|r| (r, -m)));
        let n = boundary.len();
        let outer: Vec<Vec2> = boundary.iter().map(|&(r, j)| Vec2::new(-radius * (j as f32 * step).sin(), ys[r as usize])).collect();
        let edge: Vec<Vec2> = outer
            .iter()
            .map(|p| {
                let phi = (p.y - hole_y).atan2(p.x);
                Vec2::new(hole_r * phi.cos(), hole_y + hole_r * phi.sin())
            })
            .collect();
        let mut rings: Vec<Vec<u32>> = Vec::new();
        for t in [0.0, 0.1, 0.25, 0.45, 0.7] {
            let ring = (0..n)
                .map(|q| {
                    let p = edge[q].lerp(outer[q], t);
                    let x = (radius * radius - p.x * p.x).max(0.0).sqrt();
                    let uv = Vec2::new(radius * (center as f32 * step + (-p.x).atan2(x)), p.y);
                    s.vertex(turn * Vec3::new(x, p.y, p.x), uv)
                })
                .collect();
            rings.push(ring);
        }
        rings.push(boundary.iter().map(|&(r, j)| index(r, center + j)).collect());
        let middle: Vec<u32> = (0..n)
            .map(|q| s.vertex(turn * Vec3::new(0.0, edge[q].y, edge[q].x), Vec2::new(hole_r * q as f32 * TAU / n as f32, 0.0)))
            .collect();
        for w in rings.windows(2) {
            for q in 0..n {
                let quad = [w[0][q], w[0][(q + 1) % n], w[1][(q + 1) % n], w[1][q]];
                let c = s.positions[quad[0] as usize];
                facing_quad(&mut s, quad, Vec3::new(c.x, 0.0, c.z));
            }
        }
        for q in 0..n {
            let quad = [middle[q], middle[(q + 1) % n], rings[0][(q + 1) % n], rings[0][q]];
            let c = 0.5 * (s.positions[quad[0] as usize] + s.positions[quad[2] as usize]);
            facing_quad(&mut s, quad, Vec3::new(0.0, hole_y - c.y, -c.z));
        }
    }
    s
}

pub fn tapped_hole(d: f32, pitch: f32, face: f32, depth: f32, sink: f32, up: bool, drill: Option<f32>) -> Shape {
    let minor = metric::internal_minor(d, pitch);
    let s = if up { 1.0 } else { -1.0 };
    let bottom = face - s * depth;
    let (y0, y1) = if up { (bottom, face) } else { (face, bottom) };
    let run_out = 1.5 * pitch.abs();
    let mut shape = metric::internal_thread(d, pitch, y0, y1, |r, y| {
        let below_face = (face - y) * s;
        let fade = ((depth - below_face) / run_out).clamp(0.0, 1.0);
        (minor + (r - minor) * fade).max(sink - below_face)
    });
    if let Some(extra) = drill {
        let tip = bottom - s * (extra + 0.6 * minor);
        let pts = if up {
            [Vec2::new(minor, bottom), Vec2::new(minor, bottom - extra), Vec2::new(0.0, tip)]
        } else {
            [Vec2::new(0.0, tip), Vec2::new(minor, bottom + extra), Vec2::new(minor, bottom)]
        };
        shape.append(&revolve(&pts, segments_for(0.5 * d)));
    }
    shape
}

pub fn countersink(d: f32, sink: f32, face: f32, up: bool) -> [Vec2; 2] {
    let depth = sink - 0.5 * d;
    if up { [Vec2::new(sink, face), Vec2::new(0.5 * d, face - depth)] } else { [Vec2::new(0.5 * d, face + depth), Vec2::new(sink, face)] }
}

pub fn skin(path: &[Vec3], normals: &[Vec3], section: &[Vec2], scales: &[f32]) -> Shape {
    let n = path.len();
    let rows: Vec<Vec<Vec3>> = (0..n)
        .map(|i| {
            let t = (path[(i + 1).min(n - 1)] - path[i.saturating_sub(1)]).normalize_or(Vec3::Y);
            let normal = (normals[i] - t * normals[i].dot(t)).normalize_or(t.any_orthonormal_vector());
            let binormal = t.cross(normal);
            section.iter().map(|q| path[i] + (normal * q.x + binormal * q.y) * scales[i]).collect()
        })
        .collect();
    let mut s = grid(&rows, true).flipped();
    s.fan(&rows[0], false);
    s.fan(&rows[n - 1], true);
    s
}

pub fn planar_normals(path: &[Vec3]) -> Vec<Vec3> {
    let n = path.len();
    (0..n).map(|i| Vec3::Z.cross(path[(i + 1).min(n - 1)] - path[i.saturating_sub(1)]).normalize_or(Vec3::X)).collect()
}

pub fn extrude_tapered(outline: &[Vec2], rows: &[(f32, f32)]) -> Shape {
    let mut o = outline.to_vec();
    if area2(&o) < 0.0 {
        o.reverse();
    }
    let lift = |p: Vec2, (y, k): (f32, f32)| Vec3::new(p.x * k, y, -p.y * k);
    let walls: Vec<Vec<Vec3>> = rows.iter().map(|&row| o.iter().map(|&p| lift(p, row)).collect()).collect();
    let mut s = grid(&walls, true).flipped();
    let (points, tris) = triangulate(&o, &[]);
    for (row, up) in [(rows[rows.len() - 1], true), (rows[0], false)] {
        s.face(points.iter().map(|&p| (lift(p, row), p * row.1)), &tris, up);
    }
    s
}

pub fn fillet(points: &[Vec2], corners: &[(usize, f32)]) -> Vec<Vec2> {
    let n = points.len();
    let corner = |i: usize| corners.iter().find(|c| c.0 == i).map(|c| c.1);
    let mut keep = vec![true; n];
    for &(c, r) in corners {
        for dir in [1, n - 1] {
            let mut k = (c + dir) % n;
            let mut steps = 0;
            while corner(k).is_none() && points[k].distance(points[c]) < 2.2 * r && steps < n / 4 {
                keep[k] = false;
                k = (k + dir) % n;
                steps += 1;
            }
        }
    }
    let kept: Vec<usize> = (0..n).filter(|&i| keep[i]).collect();
    let pts: Vec<Vec2> = kept.iter().map(|&i| points[i]).collect();
    let spec: Vec<Corner> = kept.iter().map(|&i| corner(i).map_or(Corner::Sharp, Corner::Fillet)).collect();
    rounded(&pts, &spec, true)
}

pub fn thin<T: Copy>(items: &[T], max: usize) -> Vec<T> {
    if items.len() <= max {
        return items.to_vec();
    }
    (0..max).map(|k| items[k * (items.len() - 1) / (max - 1)]).collect()
}

pub fn sector_hulls(outline: &[Vec2], pieces: u32, y0: f32, y1: f32) -> Vec<Hull> {
    let width = TAU / pieces as f32;
    (0..pieces)
        .filter_map(|k| {
            let center = width * (k as f32 + 0.5);
            let inside: Vec<Vec2> =
                outline.iter().copied().filter(|p| ((p.y.atan2(p.x) - center + PI).rem_euclid(TAU) - PI).abs() <= 0.7 * width).collect();
            (inside.len() >= 3)
                .then(|| thin(&inside, 48).iter().flat_map(|p| [Vec3::new(p.x, y0, -p.y), Vec3::new(p.x, y1, -p.y)]).collect())
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_cross_drilled_pin_loses_the_hole_volume() {
        let (r, h) = (0.005, 0.0015);
        let mut s = cross_drilled(r, 0.0, 0.03, 0.015, h, 64);
        s.append(&revolve(&[Vec2::new(0.0, 0.0), Vec2::new(r, 0.0)], 64));
        s.append(&revolve(&[Vec2::new(r, 0.03), Vec2::new(0.0, 0.03)], 64));
        let expect = PI * r * r * 0.03 - PI * h * h * 2.0 * r;
        let v = s.signed_volume();
        assert!((v / expect - 1.0).abs() < 0.01, "{v} vs {expect}");
    }

    #[test]
    fn extrusions_and_skins_face_outward() {
        let square = [Vec2::new(-0.01, -0.01), Vec2::new(0.01, -0.01), Vec2::new(0.01, 0.01), Vec2::new(-0.01, 0.01)];
        let v = extrude_tapered(&square, &[(0.0, 1.0), (0.02, 1.0)]).signed_volume();
        assert!((v / 8e-6 - 1.0).abs() < 1e-3, "{v}");
        let mut reversed = square;
        reversed.reverse();
        assert!((extrude_tapered(&reversed, &[(0.0, 1.0), (0.02, 1.0)]).signed_volume() / v - 1.0).abs() < 1e-3);
        let path: Vec<Vec3> = (0..=10).map(|i| Vec3::new(0.0, 0.002 * i as f32, 0.0)).collect();
        let section = crate::mesh::circle(0.001, 16);
        let v = skin(&path, &planar_normals(&path), &section, &[1.0; 11]).signed_volume();
        assert!(v > 0.0 && (v / (PI * 1e-6 * 0.02) - 1.0).abs() < 0.03, "{v}");
    }
}
