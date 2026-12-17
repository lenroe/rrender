use std::f32::consts::PI;

use glam::{Affine3A, Vec2, Vec3};

use crate::Part;
use crate::families::handling::shapes::loft;
use crate::hull::{self, Hull};
use crate::mesh::{self, Corner, Shape};
use crate::metric::MM;
use crate::sdf::{Axis, Sdf, Sdf2};

pub const HANDLE_CELL: f32 = 1.1 * MM;

pub fn rivet(radius: f32, at: Vec3, out: Vec3) -> Shape {
    let h = 0.5 * radius;
    let mut p = vec![Vec2::new(0.0, -0.3 * radius), Vec2::new(radius, -0.3 * radius)];
    p.extend((0..=7).map(|k| {
        let a = 0.5 * PI * k as f32 / 7.0;
        Vec2::new(radius * a.cos(), h * a.sin())
    }));
    mesh::revolve(&p, 20).transformed(mesh::along(at, out))
}

pub fn screw_head(radius: f32, at: Vec3, out: Vec3) -> Shape {
    let h = 0.42 * radius;
    let top = radius * 0.86;
    let p = vec![
        Vec2::new(0.0, -0.3 * radius),
        Vec2::new(radius, -0.3 * radius),
        Vec2::new(radius, h * 0.45),
        Vec2::new(top, h),
        Vec2::new(0.45 * radius, h),
        Vec2::new(0.42 * radius, h - 0.4 * radius),
        Vec2::new(0.0, h - 0.4 * radius),
    ];
    mesh::revolve(&p, 24).transformed(mesh::along(at, out))
}

pub fn both_sides(shape: &Shape) -> Shape {
    let mut s = shape.clone();
    s.append(&shape.clone().transformed(Affine3A::from_rotation_y(PI)));
    s
}

pub fn wall_plate(radius: f32, y: f32, width: f32, height: f32, thick: f32) -> Shape {
    let half = 0.5 * width / radius;
    let n = 18;
    let section: Vec<Vec2> = mesh::rounded(
        &[
            Vec2::new(radius - 0.2 * MM, y - 0.5 * height),
            Vec2::new(radius + thick, y - 0.5 * height + 0.5 * thick),
            Vec2::new(radius + thick, y + 0.5 * height - 0.5 * thick),
            Vec2::new(radius - 0.2 * MM, y + 0.5 * height),
        ],
        &[Corner::Sharp, Corner::Fillet(0.6 * thick), Corner::Fillet(0.6 * thick), Corner::Sharp],
        false,
    );
    let rows: Vec<Vec<Vec3>> = (0..=n)
        .map(|k| {
            let t = 2.0 * k as f32 / n as f32 - 1.0;
            let squeeze = (1.0 - t.powi(4)).max(0.0).sqrt();
            let a = half * t;
            section
                .iter()
                .map(|p| {
                    let mid = y + (p.y - y) * squeeze.max(0.2);
                    let r = (radius - 0.2 * MM) + (p.x - radius + 0.2 * MM) * squeeze;
                    Vec3::new(r * a.cos(), mid, r * a.sin())
                })
                .collect()
        })
        .collect();
    let mut s = mesh::grid(&rows, false);
    let close = |rim: &[Vec3], s: &mut Shape, forward: bool| s.fan(rim, forward);
    close(&rows[0], &mut s, false);
    close(&rows[n], &mut s, true);
    s
}

#[derive(Clone, Debug)]
pub struct HandlePlan {
    pub length: f32,
    pub root: f32,
    pub neck: f32,
    pub neck_at: f32,
    pub tail: f32,
    pub thick_root: f32,
    pub thick_tail: f32,
    pub arch: f32,
    pub hole: Option<Vec2>,
    pub groove: f32,
}

impl HandlePlan {
    fn half_width(&self, x: f32) -> f32 {
        let t = (x / self.length).clamp(0.0, 1.0);
        let smooth = |a: f32, b: f32, u: f32| {
            let v = ((u - a) / (b - a)).clamp(0.0, 1.0);
            v * v * (3.0 - 2.0 * v)
        };
        let w = if t < self.neck_at {
            self.root + (self.neck - self.root) * smooth(0.0, self.neck_at, t)
        } else {
            self.neck + (self.tail - self.neck) * smooth(self.neck_at, 1.0, t)
        };
        0.5 * w
    }

    fn outline(&self) -> Vec<Vec2> {
        let n = 32;
        let end = 0.5 * self.tail;
        let straight = self.length - end;
        let mut upper: Vec<Vec2> = (0..=n).map(|k| straight * k as f32 / n as f32).map(|x| Vec2::new(x, self.half_width(x))).collect();
        upper.extend((1..=12).map(|k| {
            let a = 0.5 * PI * k as f32 / 12.0;
            Vec2::new(straight + end * a.sin(), end * a.cos())
        }));
        let mut lower: Vec<Vec2> = upper.iter().rev().skip(1).map(|p| Vec2::new(p.x, -p.y)).collect();
        upper.append(&mut lower);
        upper
    }

    fn lift(&self, x: f32) -> f32 {
        let t = (x / self.length).clamp(0.0, 1.0);
        self.arch * (4.0 * t * (1.0 - t))
    }

    fn scale_thickness(&self, x: f32) -> f32 {
        let t = (x / self.length).clamp(0.0, 1.0);
        let shape = self.thick_root + (self.thick_tail - self.thick_root) * t;
        shape / self.thick_root.max(self.thick_tail)
    }

    pub fn solid(&self, cell: f32) -> Shape {
        let thick = self.thick_root.max(self.thick_tail);
        let round = (0.4 * thick).min(0.45 * self.neck);
        let plan = Sdf2::polygon(&self.outline()).offset(-round);
        let mut sdf = Sdf::extrude(plan, Axis::Y, -0.5 * thick + round, 0.5 * thick - round).offset(round);
        if self.groove > 0.0 {
            let channel = Sdf::capsule(
                Vec3::new(0.18 * self.length, 0.5 * thick + 0.7 * self.groove, 0.0),
                Vec3::new(0.82 * self.length, 0.5 * thick + 0.7 * self.groove, 0.0),
                1.5 * self.groove,
            );
            sdf = sdf.smooth_subtract(channel, 1.2 * self.groove);
        }
        if let Some(size) = self.hole {
            let tail = self.length - 0.5 * self.tail;
            let a = Vec2::new(tail - 0.5 * size.x, 0.0);
            let b = Vec2::new(tail + 0.5 * size.x, 0.0);
            let bore = Sdf::extrude(Sdf2::slot(a, b, 0.5 * size.y), Axis::Y, -thick, thick);
            sdf = sdf.subtract(bore);
        }
        sdf.mesh(cell).deform(|p| {
            let s = self.scale_thickness(p.x);
            Vec3::new(p.x, p.y * s + self.lift(p.x), p.z)
        })
    }

    pub fn hulls(&self, at: Affine3A, pieces: usize) -> Vec<Hull> {
        let thick = self.thick_root.max(self.thick_tail);
        (0..pieces)
            .map(|k| {
                let (x0, x1) = (self.length * k as f32 / pieces as f32, self.length * (k + 1) as f32 / pieces as f32);
                let mut h = Vec::with_capacity(8);
                for x in [x0, x1] {
                    let w = self.half_width(x).max(1.0 * MM);
                    let t = 0.5 * thick * self.scale_thickness(x);
                    for (sy, sz) in [(-1.0, -1.0), (-1.0, 1.0), (1.0, -1.0), (1.0, 1.0)] {
                        h.push(at.transform_point3(Vec3::new(x, sy * t + self.lift(x), sz * w)));
                    }
                }
                h
            })
            .collect()
    }
}

pub fn frame(at: Vec3, tilt_degrees: f32) -> Affine3A {
    Affine3A::from_translation(at) * Affine3A::from_rotation_z(tilt_degrees.to_radians())
}

pub fn tube_handle(length: f32, radius: f32, flatten: f32, at: Affine3A) -> (Shape, Vec<Hull>) {
    let n = 28;
    let path: Vec<Vec3> = (0..=n).map(|k| at.transform_point3(Vec3::new(length * k as f32 / n as f32, 0.0, 0.0))).collect();
    let up = at.transform_vector3(Vec3::Y);
    let half: Vec<Vec2> = (0..=n)
        .map(|k| {
            let s = k as f32 / n as f32;
            let root = 1.0 + 0.5 * (1.0 - (s / 0.12).clamp(0.0, 1.0)).powi(2);
            let cap = (1.0 - ((s - 0.97) / 0.03).max(0.0).powi(2)).max(0.02).sqrt();
            Vec2::new(radius * root * cap * flatten, radius * root * cap)
        })
        .collect();
    let shape = loft(&path, &half, 2.0, up, 18);
    let hulls = (0..n).step_by(7).map(|i| loft(&path[i..=(i + 7).min(n)], &half[i..=(i + 7).min(n)], 2.0, up, 8).positions).collect();
    (shape, hulls)
}

#[derive(Clone, Copy, Debug)]
pub struct LoopHandle {
    pub width: f32,
    pub height: f32,
    pub thick: f32,
    pub reach: f32,
    pub round: f32,
}

pub fn loop_handle(spec: &LoopHandle, radius: f32, y: f32) -> (Shape, Vec<Hull>) {
    let span = 0.5 * spec.height;
    let foot = (radius * radius - span * span).max(0.0).sqrt() - 2.0 * MM;
    let out = radius + spec.reach;
    let corner = spec.round.clamp(0.1, 1.0) * 0.5 * spec.reach.min(spec.height);
    let pts = [Vec2::new(foot, -span), Vec2::new(out, -1.12 * span), Vec2::new(out, 1.12 * span), Vec2::new(foot, span)];
    let outline = mesh::rounded(&pts, &[Corner::Sharp, Corner::Fillet(corner), Corner::Fillet(corner), Corner::Sharp], false);
    let path: Vec<Vec3> = mesh::densify(&outline, 3.0 * MM, false).into_iter().map(|p| Vec3::new(p.x, y, p.y)).collect();
    let n = path.len() - 1;
    let half: Vec<Vec2> = (0..=n)
        .map(|i| {
            let t = (2.0 * i as f32 / n as f32 - 1.0).abs();
            let foot = 1.0 + 0.3 * ((t - 0.82) / 0.18).max(0.0).powi(2);
            Vec2::new(0.5 * spec.width * foot, 0.5 * spec.thick)
        })
        .collect();
    let shape = loft(&path, &half, 2.6, Vec3::Y, 14);
    (shape, chunk_hulls(&path, &half, 2.6, Vec3::Y, 8))
}

pub fn cast_ear(radius: f32, y: f32, reach: f32, width: f32, thick: f32) -> (Shape, Vec<Hull>) {
    let keys = [
        crate::vessel::Station::new(radius - 3.0 * MM, y, 1.25 * width, thick * 1.5),
        crate::vessel::Station::new(radius + 0.35 * reach, y + 0.08 * thick, 1.1 * width, thick * 1.05),
        crate::vessel::Station::new(radius + 0.85 * reach, y + 0.1 * thick, width, thick * 0.95),
    ];
    let mut stations = crate::vessel::interpolate(&keys, 12);
    let last = stations[stations.len() - 1];
    stations.extend(crate::vessel::rounded_end(last, 0.15 * reach, 1.0, 8));
    crate::vessel::lofted(&stations, 3.2, 20, 4)
}

pub fn knob_mushroom(radius: f32, height: f32, y: f32) -> Shape {
    let stem = 0.42 * radius;
    let p = mesh::rounded(
        &[
            Vec2::new(0.0, y - 1.0 * MM),
            Vec2::new(stem * 1.25, y - 1.0 * MM),
            Vec2::new(stem, y + 0.3 * height),
            Vec2::new(radius * 0.92, y + 0.55 * height),
            Vec2::new(radius, y + 0.8 * height),
            Vec2::new(0.0, y + height),
        ],
        &[Corner::Sharp, Corner::Fillet(1.5 * MM), Corner::Fillet(2.0 * MM), Corner::Fillet(0.2 * height), Corner::Fillet(0.55 * radius)],
        false,
    );
    mesh::revolve(&mesh::densify(&p, 1.5 * MM, false), 32)
}

pub fn knob_ball(radius: f32, height: f32, y: f32) -> Shape {
    let neck = 0.5 * radius;
    let profile: Vec<Vec2> = mesh::rounded(
        &[
            Vec2::new(0.0, y - 1.0 * MM),
            Vec2::new(neck * 1.5, y - 1.0 * MM),
            Vec2::new(neck, y + 0.25 * height),
            Vec2::new(radius, y + 0.55 * height),
            Vec2::new(0.0, y + height),
        ],
        &[Corner::Sharp, Corner::Fillet(1.5 * MM), Corner::Fillet(0.3 * height), Corner::Fillet(0.8 * radius)],
        false,
    );
    mesh::revolve(&mesh::densify(&profile, 1.5 * MM, false), 32)
}

pub fn knob_loop(span: f32, rise: f32, width: f32, thick: f32, y: f32) -> (Shape, Vec<Hull>) {
    let n = 24;
    let path: Vec<Vec3> = (0..=n)
        .map(|k| {
            let t = k as f32 / n as f32;
            let x = (t - 0.5) * span;
            let a = (2.0 * t - 1.0).abs();
            let arch = (1.0 - a.powf(2.6)).max(0.0);
            Vec3::new(x, y + rise * arch, 0.0)
        })
        .collect();
    let half: Vec<Vec2> = (0..=n)
        .map(|k| {
            let t = (k as f32 / n as f32 * 2.0 - 1.0).abs();
            let foot = 1.0 + 0.45 * ((t - 0.82) / 0.18).max(0.0).powi(2);
            Vec2::new(0.5 * thick, 0.5 * width * foot)
        })
        .collect();
    let shape = loft(&path, &half, 2.6, Vec3::Y, 14);
    let hulls = (0..n).step_by(6).map(|i| loft(&path[i..=(i + 6).min(n)], &half[i..=(i + 6).min(n)], 2.6, Vec3::Y, 6).positions).collect();
    (shape, hulls)
}

pub fn chunk_hulls(path: &[Vec3], half: &[Vec2], power: f32, up: Vec3, per: usize) -> Vec<Hull> {
    (0..path.len().saturating_sub(1))
        .step_by(per)
        .map(|i| {
            let j = (i + per).min(path.len() - 1);
            loft(&path[i..=j], &half[i..=j], power, up, 8).positions
        })
        .collect()
}

pub fn knob_hull(radius: f32, y0: f32, y1: f32) -> Hull {
    hull::cylinder(radius, y0, y1)
}

pub fn add_hull_set(part: &mut Part, hulls: Vec<Hull>, at: Affine3A) {
    for h in hulls {
        part.hull(hull::transformed(&h, at));
    }
}
