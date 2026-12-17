use std::f32::consts::{PI, TAU};

use glam::{Vec2, Vec3};

use crate::hull::Hull;
use crate::mesh::{self, Corner, Shape};
use crate::sdf::{Axis, Mesher, Sdf, Sdf2};

pub fn blank(outline: Sdf2, y0: f32, y1: f32, edge: f32) -> Sdf {
    Sdf::extrude(outline.offset(-edge), Axis::Y, y0 + edge, y1 - edge).offset(edge)
}

pub fn cut_through(outline: Sdf2, y0: f32, y1: f32) -> Sdf {
    Sdf::extrude(outline, Axis::Y, y0, y1)
}

pub fn pocket(outline: Sdf2, floor: f32, top: f32, wall: f32) -> Sdf {
    Sdf::extrude_drafted(outline, Axis::Y, floor, top, -wall.atan2(top - floor))
}

pub fn both_faces(upper: Sdf) -> Sdf {
    upper.clone().union(upper.mirror(Vec3::Y))
}

pub fn meshed(solid: &Sdf, cell: f32) -> Shape {
    Mesher { cell, tolerance: 0.12 }.mesh(solid)
}

pub fn tapered_panel(x0: f32, x1: f32, half0: f32, half1: f32, fillet: f32) -> Vec<Vec2> {
    let corners = [Vec2::new(x0, half0), Vec2::new(x1, half1), Vec2::new(x1, -half1), Vec2::new(x0, -half0)];
    mesh::rounded(&corners, &[Corner::Fillet(fillet); 4], true)
}

pub fn ribbon(path: &[Vec2], halves: &[f32]) -> Vec<Vec2> {
    let n = path.len();
    let normal = |i: usize| (path[(i + 1).min(n - 1)] - path[i.saturating_sub(1)]).normalize_or_zero().perp();
    let left = (0..n).map(|i| path[i] + normal(i) * halves[i]);
    let right = (0..n).rev().map(|i| path[i] - normal(i) * halves[i]);
    left.chain(right).collect()
}

pub fn split_by(shape: &Shape, into_first: impl Fn(Vec3) -> bool) -> (Shape, Shape) {
    let mut first = Shape { positions: shape.positions.clone(), uvs: shape.uvs.clone(), indices: Vec::new() };
    let mut second = first.clone();
    for t in shape.indices.as_chunks::<3>().0 {
        let center = t.iter().map(|&i| shape.positions[i as usize]).sum::<Vec3>() / 3.0;
        if into_first(center) {
            first.indices.extend_from_slice(t);
        } else {
            second.indices.extend_from_slice(t);
        }
    }
    (first, second)
}

pub fn spline(points: &[Vec2], per_segment: usize) -> Vec<Vec2> {
    let n = points.len();
    let at = |i: isize| -> Vec2 {
        match i {
            i if i < 0 => 2.0 * points[0] - points[1],
            i if i as usize >= n => 2.0 * points[n - 1] - points[n - 2],
            i => points[i as usize],
        }
    };
    let mut out = Vec::with_capacity((n - 1) * per_segment + 1);
    for i in 0..n as isize - 1 {
        let (p0, p1, p2, p3) = (at(i - 1), at(i), at(i + 1), at(i + 2));
        out.extend((0..per_segment).map(|k| {
            let t = k as f32 / per_segment as f32;
            0.5 * (2.0 * p1 + (p2 - p0) * t + (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * t * t + (3.0 * p1 - p0 - 3.0 * p2 + p3) * t * t * t)
        }));
    }
    out.push(points[n - 1]);
    out
}

pub fn dodecagram(center: Vec2, across_flats: f32) -> Vec<Vec2> {
    (0..24)
        .map(|k| {
            let radius = if k % 2 == 0 { across_flats / 3.0f32.sqrt() } else { 0.5 * across_flats / (PI / 12.0).cos() };
            center + Vec2::from_angle(TAU * k as f32 / 24.0) * radius
        })
        .collect()
}

pub fn prism_hull(outline: &[Vec2], y0: f32, y1: f32) -> Hull {
    outline.iter().flat_map(|p| [Vec3::new(p.x, y0, p.y), Vec3::new(p.x, y1, p.y)]).collect()
}

pub fn rounded_extrude(outline: &[Vec2], axis: Axis, from: f32, to: f32, r: f32) -> Sdf {
    Sdf::extrude(Sdf2::polygon(outline).offset(-r), axis, from + r, to - r).offset(r)
}
