use std::f32::consts::{PI, TAU};

use glam::{Affine3A, Vec2, Vec3, Vec3A};

use crate::hull::Hull;
use crate::mesh::{Shape, area2, polygon_radius, radial, revolve, sphere, triangulate};

pub fn polar(r: f32, theta: f32, y: f32) -> Vec3 {
    Vec3::new(r * theta.cos(), y, -r * theta.sin())
}

pub fn polar_frame(theta: f32) -> Affine3A {
    let (s, c) = theta.sin_cos();
    Affine3A::from_cols(Vec3A::new(-s, 0.0, -c), Vec3A::Y, Vec3A::new(c, 0.0, -s), Vec3A::ZERO)
}

pub fn revolve_arc(section: &[Vec2], a0: f32, a1: f32, segments: u32) -> Shape {
    let mut section = section.to_vec();
    if area2(&section) < 0.0 {
        section.reverse();
    }
    let n = section.len();
    let cols = segments + 1;
    let mut s = Shape::new();
    let reach = section.iter().map(|p| p.x).fold(0.0, f32::max) * (a1 - a0);
    let mut v = 0.0;
    for i in 0..=n {
        if i > 0 {
            v += section[i % n].distance(section[i - 1]);
        }
        let p = section[i % n];
        for j in 0..cols {
            let t = j as f32 / segments as f32;
            s.vertex(polar(p.x, a0 + (a1 - a0) * t, p.y), Vec2::new(reach * t, v));
        }
    }
    for i in 0..n as u32 {
        for j in 0..segments {
            let (a, b) = (i * cols + j, i * cols + j + 1);
            s.quad(a, b, b + cols, a + cols);
        }
    }
    let (points, tris) = triangulate(&section, &[]);
    for (angle, start) in [(a0, true), (a1, false)] {
        s.face(points.iter().map(|p| (polar(p.x, angle, p.y), *p)), &tris, start);
    }
    s
}

#[derive(Clone, Debug)]
pub struct BarHole {
    pub x: f32,
    pub z: f32,
    pub profile: Vec<Vec2>,
    pub segments: u32,
}

impl BarHole {
    pub fn counterbored(at: Vec2, top: f32, bottom: f32, head: (f32, f32), bore: f32, chamfer: f32) -> Self {
        let ((x, z), (head, depth)) = ((at.x, at.y), head);
        let c = chamfer.min(0.3 * (head - bore)).max(0.0);
        let profile = vec![
            Vec2::new(head + c, top),
            Vec2::new(head, top - c),
            Vec2::new(head, top - depth),
            Vec2::new(bore + c, top - depth),
            Vec2::new(bore, top - depth - c),
            Vec2::new(bore, bottom),
        ];
        Self { x, z, profile, segments: hole_segments(head) }
    }

    pub fn through(x: f32, z: f32, top: f32, bottom: f32, bore: f32, chamfer: f32) -> Self {
        let profile = vec![Vec2::new(bore + chamfer, top), Vec2::new(bore, top - chamfer), Vec2::new(bore, bottom)];
        Self { x, z, profile, segments: hole_segments(bore) }
    }

    pub fn tapped(x: f32, z: f32, top: f32, minor: f32, major: f32, depth: f32) -> Self {
        let sink = 1.1 * major - minor;
        let point = minor * (59f32.to_radians()).tan().recip();
        let profile = vec![
            Vec2::new(1.1 * major, top),
            Vec2::new(minor, top - sink),
            Vec2::new(minor, top - depth),
            Vec2::new(0.0, top - depth - point),
        ];
        Self { x, z, profile, segments: hole_segments(major) }
    }

    fn opening(&self, at_top: bool) -> Option<(f32, f32)> {
        let p = if at_top { *self.profile.first()? } else { *self.profile.last()? };
        (p.x > 0.0).then_some((p.x, p.y))
    }
}

fn hole_segments(radius: f32) -> u32 {
    crate::mesh::segments_for(radius).clamp(24, 48) / 4 * 4
}

pub fn bar(section: &[Vec2], bores: &[Vec<Vec2>], z0: f32, z1: f32, holes: &[BarHole]) -> Shape {
    let mut outline = section.to_vec();
    if area2(&outline) < 0.0 {
        outline.reverse();
    }
    let bores: Vec<Vec<Vec2>> = bores
        .iter()
        .map(|b| {
            let mut b = b.clone();
            if area2(&b) > 0.0 {
                b.reverse();
            }
            b
        })
        .collect();
    let mut s = Shape::new();
    for (k, lp) in std::iter::once(&outline).chain(bores.iter()).enumerate() {
        let n = lp.len();
        let mut v = 0.0;
        for i in 0..n {
            let (a, b) = (lp[i], lp[(i + 1) % n]);
            let len = a.distance(b);
            let horizontal = (a.y - b.y).abs() < 1e-7;
            let up = b.x < a.x;
            let (lo, hi) = (a.x.min(b.x), a.x.max(b.x));
            let openings: Vec<(f32, f32, f32, u32)> = if k == 0 && horizontal {
                holes
                    .iter()
                    .filter_map(|h| {
                        let (r, y) = h.opening(up)?;
                        ((y - a.y).abs() < 1e-6 && h.x - r > lo && h.x + r < hi).then_some((h.x, h.z, r, h.segments))
                    })
                    .collect()
            } else {
                Vec::new()
            };
            if openings.is_empty() {
                let base = s.positions.len() as u32;
                s.vertex(a.extend(z0), Vec2::new(z0, v));
                s.vertex(b.extend(z0), Vec2::new(z0, v + len));
                s.vertex(b.extend(z1), Vec2::new(z1, v + len));
                s.vertex(a.extend(z1), Vec2::new(z1, v));
                s.quad(base, base + 1, base + 2, base + 3);
            } else {
                let rect = [Vec2::new(lo, -z1), Vec2::new(hi, -z1), Vec2::new(hi, -z0), Vec2::new(lo, -z0)];
                let loops: Vec<Vec<Vec2>> = openings
                    .iter()
                    .map(|&(x, z, r, segs)| {
                        (0..segs)
                            .rev()
                            .map(|j| {
                                let t = TAU * j as f32 / segs as f32;
                                Vec2::new(x + r * t.cos(), -z + r * t.sin())
                            })
                            .collect()
                    })
                    .collect();
                let (points, tris) = triangulate(&rect, &loops);
                s.face(points.iter().map(|p| (Vec3::new(p.x, a.y, -p.y), Vec2::new(-p.y, p.x))), &tris, up);
            }
            v += len;
        }
    }
    let (points, tris) = triangulate(&outline, &bores);
    for (z, front) in [(z1, true), (z0, false)] {
        s.face(points.iter().map(|p| (p.extend(z), *p)), &tris, front);
    }
    for h in holes {
        s.append_at(&revolve(&h.profile, h.segments), Affine3A::from_translation(Vec3::new(h.x, 0.0, h.z)));
    }
    s
}

pub fn roller(r0: f32, r1: f32, y0: f32, y1: f32, chamfer: f32, segments: u32) -> Shape {
    let c = chamfer.min(0.3 * r0.min(r1)).min(0.2 * (y1 - y0));
    let dish = 0.04 * (y1 - y0);
    let mut profile = vec![Vec2::new(0.0, y0 + dish), Vec2::new(0.55 * r0, y0 + dish), Vec2::new(0.6 * r0, y0)];
    profile.extend(crate::mesh::arc(Vec2::new(r0 - c, y0 + c), c, -0.5 * PI, 0.0, 3));
    profile.extend(crate::mesh::arc(Vec2::new(r1 - c, y1 - c), c, 0.0, 0.5 * PI, 3));
    profile.extend([Vec2::new(0.6 * r1, y1), Vec2::new(0.55 * r1, y1 - dish), Vec2::new(0.0, y1 - dish)]);
    revolve(&profile, segments)
}

pub fn barrel(half: f32, edge: f32, segments: u32, radius: impl Fn(f32) -> f32) -> Shape {
    let rows = 10;
    let mut profile = vec![Vec2::new(0.0, -half), Vec2::new(radius(-half) - edge, -half)];
    for k in 0..=rows {
        let t = -half + edge + (2.0 * (half - edge)) * k as f32 / rows as f32;
        profile.push(Vec2::new(radius(t), t));
    }
    profile.extend([Vec2::new(radius(half) - edge, half), Vec2::new(0.0, half)]);
    revolve(&profile, segments)
}

pub fn ball(radius: f32, center: Vec3) -> Shape {
    let segments =
        if crate::detail::Detail::ambient().coarse() { 8 } else { (crate::mesh::segments_for(radius) * 3 / 4).clamp(20, 40) / 2 * 2 };
    sphere(radius, segments).transformed(Affine3A::from_translation(center))
}

pub fn grease_nipple(scale: f32) -> Shape {
    let mm = 0.001 * scale;
    let s = 7.0 * mm;
    let hex_h = 3.6 * mm;
    let corner = s / 3f32.sqrt();
    let c = 0.07 * s;
    let profile = crate::mesh::densify(
        &[
            Vec2::new(0.0, -2.0 * mm),
            Vec2::new(2.6 * mm, -2.0 * mm),
            Vec2::new(2.6 * mm, 0.0),
            Vec2::new(corner * 1.04 - c, 0.0),
            Vec2::new(corner * 1.04, c),
            Vec2::new(corner * 1.04, hex_h - c),
            Vec2::new(corner * 1.04 - c, hex_h),
            Vec2::new(2.1 * mm, hex_h),
        ],
        0.25 * mm,
        false,
    );
    let mut shape = radial(profile.len(), 48, false, |theta, i| {
        let p = profile[i];
        if p.y >= 0.0 && p.y < hex_h + 1e-6 && p.x > 2.6 * mm { Vec2::new(p.x.min(polygon_radius(6, 0.5 * s, 0.0, theta)), p.y) } else { p }
    });
    let (center, radius) = (hex_h + 3.5 * mm, 3.2 * mm);
    let mut head = vec![Vec2::new(2.1 * mm, hex_h), Vec2::new(2.0 * mm, hex_h + 0.9 * mm)];
    let a0 = ((hex_h + 1.1 * mm - center) / radius).asin();
    head.extend(
        crate::mesh::arc(Vec2::new(0.0, center), radius, a0, 55f32.to_radians(), 10).into_iter().map(|p| Vec2::new(p.x.max(1.9 * mm), p.y)),
    );
    let top = center + radius * 55f32.to_radians().sin();
    head.extend([Vec2::new(1.25 * mm, top), Vec2::new(1.0 * mm, top - 0.5 * mm), Vec2::new(0.0, top - 0.5 * mm)]);
    shape.append(&revolve(&head, 40));
    shape.append(&ball(0.95 * mm, Vec3::new(0.0, top - 0.45 * mm, 0.0)));
    shape
}

pub fn grease_nipple_height(scale: f32) -> f32 {
    (3.6 + 3.5 + 3.2 * 55f32.to_radians().sin() + 0.5) * 0.001 * scale
}

pub fn set_screw_end(d: f32, key: f32, depth: f32) -> Shape {
    let r = 0.5 * d;
    let c = 0.08 * d;
    let socket = 0.6 * d;
    let corner = key / 3f32.sqrt();
    let profile = [
        Vec2::new(0.0, -depth),
        Vec2::new(r, -depth),
        Vec2::new(r, -c),
        Vec2::new(r - c, 0.0),
        Vec2::new(corner * 1.08, 0.0),
        Vec2::new(corner * 1.02, -0.05 * d),
        Vec2::new(corner * 1.02, -socket),
        Vec2::new(0.0, -socket - 0.3 * key),
    ];
    radial(profile.len(), 48, false, |theta, i| {
        let p = profile[i];
        if i >= 5 && p.x > 0.0 { Vec2::new(p.x.min(polygon_radius(6, 0.5 * key, 0.0, theta)), p.y) } else { p }
    })
}

pub fn tapered_ring(inner0: f32, outer0: f32, y0: f32, inner1: f32, outer1: f32, y1: f32, pieces: u32) -> Vec<Hull> {
    let pieces = pieces.max(3);
    let wide = 1.0 / (TAU / (4.0 * pieces as f32)).cos();
    (0..pieces)
        .map(|k| {
            let (a0, a1) = (TAU * k as f32 / pieces as f32, TAU * (k + 1) as f32 / pieces as f32);
            let mut h = Vec::with_capacity(10);
            for (inner, outer, y) in [(inner0, outer0, y0), (inner1, outer1, y1)] {
                h.extend([a0, 0.5 * (a0 + a1), a1].map(|a| polar(outer * wide, a, y)));
                h.extend([a0, a1].map(|a| polar(inner, a, y)));
            }
            h
        })
        .collect()
}
