use std::f32::consts::TAU;

use glam::{Affine3A, Vec2, Vec3};

use crate::mesh::Shape;

pub type Hull = Vec<Vec3>;

pub fn cylinder(radius: f32, y0: f32, y1: f32) -> Hull {
    frustum(radius, y0, radius, y1)
}

pub fn frustum(r0: f32, y0: f32, r1: f32, y1: f32) -> Hull {
    let mut h = Vec::with_capacity(32);
    for (r, y) in [(r0, y0), (r1, y1)] {
        if r <= 0.0 {
            h.push(Vec3::new(0.0, y, 0.0));
            continue;
        }
        let r = r / (TAU / 32.0).cos();
        h.extend((0..16).map(|k| {
            let a = TAU * k as f32 / 16.0;
            Vec3::new(r * a.cos(), y, -r * a.sin())
        }));
    }
    h
}

pub fn polygon_prism(sides: u32, across: f32, y0: f32, y1: f32, phase: f32) -> Hull {
    let corner = 0.5 * across / (TAU / (2 * sides) as f32).cos() * 1.02;
    let mut h = Vec::with_capacity(2 * sides as usize);
    for y in [y0, y1] {
        h.extend((0..sides).map(|k| {
            let a = phase + TAU * k as f32 / sides as f32;
            Vec3::new(corner * a.cos(), y, -corner * a.sin())
        }));
    }
    h
}

pub fn hex_prism(across: f32, y0: f32, y1: f32, phase: f32) -> Hull {
    polygon_prism(6, across, y0, y1, phase)
}

pub fn ring(inner: f32, outer: f32, y0: f32, y1: f32, pieces: u32) -> Vec<Hull> {
    let pieces = pieces.max(3);
    let outer = outer / (TAU / (4.0 * pieces as f32)).cos();
    (0..pieces)
        .map(|k| {
            let (a0, a1) = (TAU * k as f32 / pieces as f32, TAU * (k + 1) as f32 / pieces as f32);
            let mut h = Vec::with_capacity(12);
            for y in [y0, y1] {
                for a in [a0, 0.5 * (a0 + a1), a1] {
                    h.push(Vec3::new(outer * a.cos(), y, -outer * a.sin()));
                }
                for a in [a0, a1] {
                    h.push(Vec3::new(inner * a.cos(), y, -inner * a.sin()));
                }
            }
            h
        })
        .collect()
}

pub fn cuboid(min: Vec3, max: Vec3) -> Hull {
    let mut h = Vec::with_capacity(8);
    for x in [min.x, max.x] {
        for y in [min.y, max.y] {
            for z in [min.z, max.z] {
                h.push(Vec3::new(x, y, z));
            }
        }
    }
    h
}

pub fn prism(outline: &[Vec2], z0: f32, z1: f32) -> Hull {
    outline.iter().flat_map(|p| [p.extend(z0), p.extend(z1)]).collect()
}

pub fn of(shape: &Shape) -> Hull {
    shape.positions.clone()
}

pub fn transformed(hull: &[Vec3], t: Affine3A) -> Hull {
    hull.iter().map(|&p| t.transform_point3(p)).collect()
}
