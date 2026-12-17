use std::f32::consts::{PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use crate::finish::{self, Grain};
use crate::hull::Hull;
use crate::mesh::{Corner, Shape, area2, circle_at, grid, offset, polygon_radius, radial, revolve, rounded, segments_for};
use crate::metric::{self, MM};

pub use crate::finish::Named as Finish;

#[derive(Clone, Debug)]
pub struct ChamferedHole {
    pub outline: Vec<Vec2>,
    pub bottom: f32,
    pub top: f32,
}

impl ChamferedHole {
    pub fn round(center: Vec2, radius: f32, chamfer: f32) -> Self {
        Self::countersunk(center, radius, chamfer, chamfer)
    }

    pub fn countersunk(center: Vec2, radius: f32, bottom: f32, top: f32) -> Self {
        let n = segments_for(radius + top).max(24);
        Self { outline: circle_at(center, radius, n), bottom, top }
    }
}

pub fn plate(outline: &[Vec2], holes: &[ChamferedHole], z0: f32, z1: f32, bottom: f32, top: f32) -> Shape {
    let ccw = |o: &[Vec2], want_ccw: bool| -> Vec<Vec2> {
        let mut o = o.to_vec();
        if (area2(&o) > 0.0) != want_ccw {
            o.reverse();
        }
        o
    };
    let limit = |c0: f32, c1: f32| {
        let k = (0.95 * (z1 - z0) / (c0 + c1).max(1e-9)).min(1.0);
        (c0.max(0.0) * k, c1.max(0.0) * k)
    };
    let outer = (ccw(outline, true), limit(bottom, top));
    let loops: Vec<(Vec<Vec2>, (f32, f32))> =
        std::iter::once(outer).chain(holes.iter().map(|h| (ccw(&h.outline, false), limit(h.bottom, h.top)))).collect();
    let inset = |lp: &[Vec2], c: f32| if c > 0.0 { offset(lp, -c * area2(lp).signum()) } else { lp.to_vec() };
    let mut s = Shape::new();
    for (lp, (c0, c1)) in &loops {
        let mut rings = Vec::with_capacity(4);
        if *c0 > 0.0 {
            rings.push((inset(lp, *c0), z0));
        }
        rings.push((lp.clone(), z0 + c0));
        rings.push((lp.clone(), z1 - c1));
        if *c1 > 0.0 {
            rings.push((inset(lp, *c1), z1));
        }
        let rows: Vec<Vec<Vec3>> = rings.iter().map(|(l, z)| l.iter().map(|p| p.extend(*z)).collect()).collect();
        s.append(&grid(&rows, true).flipped());
    }
    for (z, up) in [(z1, true), (z0, false)] {
        let face: Vec<Vec<Vec2>> = loops.iter().map(|(lp, (c0, c1))| inset(lp, if up { *c1 } else { *c0 })).collect();
        let (points, tris) = crate::mesh::triangulate(&face[0], &face[1..]);
        s.face(points.iter().map(|p| (p.extend(z), *p)), &tris, up);
    }
    s
}

pub fn superellipse(half: Vec2, power: f32, sides: u32) -> Vec<Vec2> {
    let e = 2.0 / power;
    (0..sides)
        .map(|k| {
            let (s, c) = (TAU * k as f32 / sides as f32).sin_cos();
            Vec2::new(half.x * c.signum() * c.abs().powf(e), half.y * s.signum() * s.abs().powf(e))
        })
        .collect()
}

pub fn loft(path: &[Vec3], half: &[Vec2], power: f32, up: Vec3, sides: u32) -> Shape {
    let n = path.len();
    let tangent = |i: usize| (path[(i + 1).min(n - 1)] - path[i.saturating_sub(1)]).normalize_or(Vec3::Y);
    let rows: Vec<Vec<Vec3>> = (0..n)
        .map(|i| {
            let t = tangent(i);
            let nn = (up - t * up.dot(t)).normalize_or(t.any_orthonormal_vector());
            let b = t.cross(nn);
            superellipse(half[i].max(Vec2::splat(1e-7)), power, sides).iter().map(|s| path[i] + nn * s.x + b * s.y).collect()
        })
        .collect();
    let mut s = grid(&rows, true).flipped();
    s.fan(&rows[0], false);
    s.fan(&rows[n - 1], true);
    s
}

pub fn dome(steps: u32) -> Vec<(f32, f32)> {
    (0..=steps).map(|k| (0.5 * PI * k as f32 / steps as f32).sin_cos()).map(|(s, c)| (1.0 - s, c)).collect()
}

pub fn tapped_hole(d: f32, pitch: f32, depth: f32, mouth: f32) -> Shape {
    let minor = metric::internal_minor(d, pitch);
    let major = 0.5 * d;
    let fade = 1.5 * pitch;
    let mut s = metric::internal_thread(d, pitch, 0.0, depth, |r, y| {
        let r = r.min(minor + (major - minor) * ((depth - y) / fade).clamp(0.0, 1.0));
        r.max(mouth - y)
    });
    s.append(&revolve(&[Vec2::new(0.0, depth + 0.6 * minor), Vec2::new(minor, depth)], segments_for(major)));
    s
}

pub fn blind_bore(r: f32, depth: f32, mouth: f32) -> Shape {
    let c = (mouth - r).max(0.0);
    revolve(&[Vec2::new(0.0, depth + 0.6 * r), Vec2::new(r, depth), Vec2::new(r, c), Vec2::new(mouth.max(r), 0.0)], segments_for(r))
}

pub fn stud(d: f32, pitch: f32, length: f32, embed: f32) -> Shape {
    let major = 0.5 * d;
    let minor = metric::external_minor(d, pitch);
    let tip = -length;
    let tip_r = minor - 0.1 * pitch;
    let run_out = 1.5 * pitch;
    let mut s =
        metric::external_thread(d, pitch, tip, 0.0, |r, y| (major - (major - r) * (-y / run_out).clamp(0.0, 1.0)).min(tip_r + (y - tip)));
    let segments = segments_for(major);
    s.append(&revolve(&[Vec2::new(major, 0.0), Vec2::new(major, embed), Vec2::new(0.0, embed)], segments));
    s.append(&metric::annulus(0.0, tip_r, tip, false, segments));
    s
}

pub fn threaded_insert(d: f32, pitch: f32, outer: f32, proud: f32, top: f32, through: bool) -> Shape {
    let mouth = 0.5 * d * 1.08;
    let c = 0.1 * (outer - mouth);
    let y0 = -proud;
    let segments = segments_for(outer);
    if through {
        let mut s = revolve(
            &rounded(
                &[Vec2::new(mouth, y0), Vec2::new(outer, y0), Vec2::new(outer, top), Vec2::new(mouth, top)],
                &[Corner::Sharp, Corner::Chamfer(c), Corner::Chamfer(c), Corner::Sharp],
                false,
            ),
            segments,
        );
        let sink = |y: f32| (mouth - (y - y0)).max(mouth - (top - y));
        s.append(&metric::internal_thread(d, pitch, y0, top, |r, y| r.max(sink(y))));
        s
    } else {
        let mut s = revolve(
            &rounded(
                &[Vec2::new(mouth, y0), Vec2::new(outer, y0), Vec2::new(outer, top), Vec2::new(0.0, top)],
                &[Corner::Sharp, Corner::Chamfer(c)],
                false,
            ),
            segments,
        );
        let depth = (top - y0) - 0.6 * metric::internal_minor(d, pitch) - 0.8 * MM;
        s.append(&tapped_hole(d, pitch, depth, mouth).transformed(Affine3A::from_translation(Vec3::new(0.0, y0, 0.0))));
        s
    }
}

pub fn hex_prism(s: f32, m: f32, inner: f32, bottom: bool, top: bool) -> Shape {
    let wide = s / 3f32.sqrt() * 1.05;
    let face = 0.5 * s * 0.95;
    let low = ((wide - face) * 34f32.to_radians().tan()).min(0.4 * m);
    let mut pts = vec![Vec2::new(inner, 0.0)];
    pts.extend(if bottom { vec![Vec2::new(face, 0.0), Vec2::new(wide, low)] } else { vec![Vec2::new(wide, 0.0)] });
    pts.extend(if top { vec![Vec2::new(wide, m - low), Vec2::new(face, m)] } else { vec![Vec2::new(wide, m)] });
    pts.push(Vec2::new(inner, m));
    let profile = crate::mesh::densify(&pts, 0.04 * s, false);
    radial(profile.len(), 96, inner > 0.0, |theta, i| {
        let p = profile[i];
        Vec2::new(p.x.min(polygon_radius(6, 0.5 * s, 0.0, theta)), p.y)
    })
}

pub fn sector_hull(f: impl Fn(f32, usize) -> Vec2, rings: &[usize], a0: f32, a1: f32, steps: u32) -> Hull {
    let mut h = Vec::new();
    for &i in rings {
        h.push(Vec3::new(0.0, f(a0, i).y, 0.0));
        for k in 0..=steps {
            let a = a0 + (a1 - a0) * k as f32 / steps as f32;
            let p = f(a.rem_euclid(TAU), i);
            h.push(Vec3::new(p.x * a.cos(), p.y, -p.x * a.sin()));
        }
    }
    h
}

pub fn grip_plastic(rng: &mut Rng) -> (&'static str, Material) {
    match rng.below(10) {
        0..=4 => ("duroplast", Material::plastic(Vec3::splat(rng.range(&(0.012..0.025))), rng.range(&(0.12..0.28))).clearcoat(0.3, 0.1)),
        5..=8 => ("PA", Material::plastic(Vec3::splat(rng.range(&(0.015..0.035))), rng.range(&(0.4..0.6)))),
        _ => {
            let c = *rng.choose(&[
                Vec3::new(0.5, 0.03, 0.02),
                Vec3::new(0.25, 0.27, 0.28),
                Vec3::new(0.02, 0.08, 0.3),
                Vec3::new(0.7, 0.33, 0.02),
            ]);
            ("PA", Material::plastic(c, rng.range(&(0.35..0.55))))
        }
    }
}

pub fn insert_metal(rng: &mut Rng) -> (&'static str, Material) {
    if rng.chance(0.5) { ("brass", finish::brass(rng, Grain::U)) } else { ("zinc plated steel", finish::zinc_plated(rng)) }
}

pub fn thread_travel(name: &str, parent: usize, axis: Vec3, origin: Vec3, pitch: f32, travel: std::ops::Range<f32>) -> crate::Joint {
    let (lo, hi) = (travel.start.min(0.0), travel.end.max(0.0));
    crate::Joint::screw(name, parent, 0, axis, origin, pitch, lo * TAU / pitch..hi * TAU / pitch).held()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::rounded_rect;

    #[test]
    fn plates_with_countersinks_face_outward() {
        let outer = rounded_rect(Vec2::new(0.1, 0.05), 0.005);
        let hole = ChamferedHole::countersunk(Vec2::ZERO, 0.004, 0.0005, 0.003);
        let flat = plate(&outer, &[], 0.0, 0.006, 0.0, 0.0).signed_volume();
        let v = plate(&outer, &[hole], 0.0, 0.006, 0.0005, 0.0005).signed_volume();
        assert!(v > 0.9 * flat && v < flat, "{v} vs {flat}");
    }

    #[test]
    fn lofts_studs_and_holes_have_their_volume() {
        let path = [Vec3::ZERO, Vec3::new(0.05, 0.0, 0.0), Vec3::new(0.1, 0.0, 0.0)];
        let v = loft(&path, &[Vec2::splat(0.005); 3], 2.0, Vec3::Y, 64).signed_volume();
        assert!((v / (PI * 25e-6 * 0.1) - 1.0).abs() < 0.01, "{v}");
        let v = stud(0.008, 0.00125, 0.02, 0.002).signed_volume();
        assert!(v > 0.7 * PI * 16e-6 * 0.022 && v < PI * 16e-6 * 0.022, "{v}");
        assert!(tapped_hole(0.008, 0.00125, 0.012, 0.0045).signed_volume() < 0.0);
        assert!(blind_bore(0.004, 0.01, 0.0045).signed_volume() < 0.0);
    }

    #[test]
    fn plates_with_hole_patterns_triangulate_fully() {
        let outer = rounded_rect(Vec2::new(0.09, 0.075), 0.01);
        let holes: Vec<ChamferedHole> = [(-1.0f32, -1.0f32), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
            .iter()
            .map(|&(x, y)| ChamferedHole::round(Vec2::new(x * 0.035, y * 0.027), 0.0045, 0.0))
            .collect();
        let s = plate(&outer, &holes, 0.0, 0.003, 0.0, 0.0);
        let top: f32 = s
            .indices
            .as_chunks::<3>()
            .0
            .iter()
            .map(|t| t.map(|i| s.positions[i as usize]))
            .filter(|[a, b, c]| a.z > 0.0029 && b.z > 0.0029 && c.z > 0.0029)
            .map(|[a, b, c]| 0.5 * (b - a).cross(c - a).z)
            .sum();
        let expect = 0.5 * area2(&outer) - holes.iter().map(|h| 0.5 * area2(&h.outline).abs()).sum::<f32>();
        assert!((top / expect - 1.0).abs() < 1e-3, "{top} vs {expect}");
    }
}
