use std::f32::consts::{FRAC_PI_2, PI};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::articulation::Joint;

use super::loft::{RoundRect, block, fillets, loft};
use crate::families::molded::{Color, Resin};
use crate::hull::Hull;
use crate::mesh::{Shape, arc, cylinder, extrude_x, prism};
use crate::metric::MM;
use crate::sdf::{Axis, Mesher, Sdf, Sdf2};
use crate::{Part, hull};

const DRAFT: f32 = 1.0 * PI / 180.0;

#[derive(Clone, Copy)]
enum End {
    At(f32),
    Side,
}

#[allow(clippy::too_many_arguments)]
fn wall(along_x: bool, at: f32, from: End, to: End, y0: f32, y1: f32, thick: f32, inner: impl Fn(f32) -> f32) -> Shape {
    let end = |e: End, sign: f32, y: f32| match e {
        End::At(v) => v,
        End::Side => sign * (inner(y) + 0.4 * thick),
    };
    let outline = [
        Vec2::new(end(from, -1.0, y0), y0),
        Vec2::new(end(to, 1.0, y0), y0),
        Vec2::new(end(to, 1.0, y1), y1),
        Vec2::new(end(from, -1.0, y1), y1),
    ];
    let (a0, a1) = (at - 0.5 * thick, at + 0.5 * thick);
    if along_x { prism(&outline, &[], a0, a1, 0.0) } else { extrude_x(&outline, &[], a0, a1, 0.0) }
}

fn rod(radius: f32, x0: f32, x1: f32, y: f32, z: f32, segments: u32) -> Shape {
    cylinder(radius, x0, x1, 0.0, segments)
        .transformed(Affine3A::from_translation(Vec3::new(0.0, y, z)) * Affine3A::from_rotation_z(-FRAC_PI_2))
}

#[derive(Clone, Debug, PartialEq)]
pub enum Layout {
    Fixed(Vec<u32>),
    Inserts(u32, u32),
}

#[derive(Clone, Debug)]
pub struct AssortmentBox {
    pub size: Vec2,
    pub base_height: f32,
    pub lid_height: f32,
    pub wall: f32,
    pub corner: f32,
    pub layout: Layout,
    pub resin: Resin,
    pub clear: bool,
    pub latches: u32,
    pub handle: bool,
    pub opening: f32,
}

impl AssortmentBox {
    const GAP: f32 = 0.3 * MM;
    const KNUCKLE: f32 = 3.5 * MM;

    pub fn sample(rng: &mut Rng) -> Self {
        let width = rng.range(&(240.0..460.0)) * MM;
        let depth = (width * rng.range(&(0.55..0.8))).clamp(160.0 * MM, 340.0 * MM);
        let layout = if rng.chance(0.5) {
            let rows = rng.count(&(2..5));
            let max = ((width / (45.0 * MM)) as u32).clamp(2, 8);
            Layout::Fixed((0..rows).map(|_| rng.count(&(1..max + 1))).collect())
        } else {
            let unit = Vec2::new(rng.range(&(50.0..70.0)), rng.range(&(50.0..75.0))) * MM;
            Layout::Inserts(((width / unit.x) as u32).clamp(3, 8), ((depth / unit.y) as u32).clamp(2, 6))
        };
        Self::new(Vec2::new(width, depth), layout, rng)
    }

    pub fn new(size: Vec2, layout: Layout, rng: &mut Rng) -> Self {
        let color = match rng.below(10) {
            0..=2 => Color { name: "blue", rgb: Vec3::new(0.03, 0.15, 0.45), translucent: false },
            3 | 4 => Color { name: "black", rgb: Vec3::splat(0.03), translucent: false },
            5 => Color { name: "red", rgb: Vec3::new(0.5, 0.04, 0.03), translucent: false },
            6 => Color { name: "orange", rgb: Vec3::new(0.75, 0.25, 0.02), translucent: false },
            7 => Color { name: "gray", rgb: Vec3::new(0.35, 0.37, 0.38), translucent: false },
            8 => Color { name: "yellow", rgb: Vec3::new(0.8, 0.58, 0.04), translucent: false },
            _ => Color { name: "green", rgb: Vec3::new(0.06, 0.3, 0.1), translucent: false },
        };
        let handle = rng.chance(0.5);
        Self {
            size,
            base_height: rng.range(&(38.0..70.0)) * MM,
            lid_height: rng.range(&(9.0..16.0)) * MM,
            wall: rng.range(&(1.8..2.4)) * MM,
            corner: rng.range(&(6.0..14.0)) * MM,
            layout,
            resin: Resin { name: "PP", color, filled: false },
            clear: rng.chance(0.65),
            latches: if handle { 2 } else { *rng.choose(&[0u32, 1, 2, 2]) },
            handle,
            opening: if rng.chance(0.6) { rng.range(&(100.0f32..115.0)).to_radians() } else { PI },
        }
    }

    pub fn floor(&self) -> f32 {
        self.wall
    }

    fn inner_half(&self, y: f32) -> Vec2 {
        0.5 * self.size - Vec2::splat(self.wall + (self.base_height - y) * DRAFT.tan())
    }

    pub fn inner(&self) -> Vec2 {
        2.0 * self.inner_half(self.floor())
    }

    pub fn compartments(&self) -> Vec<(Vec2, Vec2)> {
        let inner = self.inner();
        let rows: Vec<u32> = match &self.layout {
            Layout::Fixed(rows) => rows.clone(),
            Layout::Inserts(nx, nz) => vec![*nx; *nz as usize],
        };
        let w = if matches!(self.layout, Layout::Fixed(_)) { self.wall } else { 0.0 };
        let nz = rows.len() as f32;
        let row_depth = (inner.y - (nz - 1.0) * w) / nz;
        let mut out = Vec::new();
        for (r, &n) in rows.iter().enumerate() {
            let z = 0.5 * inner.y - (r as f32 + 0.5) * row_depth - r as f32 * w;
            let width = (inner.x - (n as f32 - 1.0) * w) / n as f32;
            for c in 0..n {
                let x = -0.5 * inner.x + (c as f32 + 0.5) * width + c as f32 * w;
                out.push((Vec2::new(x, z), Vec2::new(width, row_depth)));
            }
        }
        out
    }

    pub fn hinge(&self) -> Vec3 {
        Vec3::new(0.0, self.base_height + 0.5 * Self::GAP, -0.5 * self.size.y - 0.7 * Self::KNUCKLE)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (w, d) = (self.size.x, self.size.y);
        let (hb, hl, t) = (self.base_height, self.lid_height, self.wall);
        let slope = DRAFT.tan();
        let gap = Self::GAP;
        let outline = RoundRect::new(Vec2::ZERO, self.size, self.corner);
        let arc_n = 5;
        let edge = rng.range(&(1.5..3.0)) * MM;
        let mut base = Shape::new();
        let mut inside = Shape::new();
        let u = |y: f32| (hb - y) * slope;
        let section = fillets(
            &[
                Vec2::new(u(0.0) + 6.0 * MM, 0.0),
                Vec2::new(u(0.0), 0.0),
                Vec2::new(0.0, hb),
                Vec2::new(t, hb),
                Vec2::new(t + u(t), t),
                Vec2::new(t + u(t) + 6.0 * MM, t),
            ],
            &[0.0, edge, 0.4 * MM, 0.4 * MM, 1.5 * MM, 0.0],
            3,
        );
        let loops: Vec<(RoundRect, f32)> = std::iter::once((RoundRect::point(Vec2::ZERO), 0.0))
            .chain(section.iter().map(|p| (outline.inset(p.x), p.y)))
            .chain(std::iter::once((RoundRect::point(Vec2::ZERO), t)))
            .collect();
        let rim = section.iter().position(|p| p.y >= hb - 1e-6 && p.x > 0.5 * t).unwrap_or(section.len() / 2) + 1;
        base.append(&loft(&loops[..=rim], arc_n));
        inside.append(&loft(&loops[rim..], arc_n));
        let cells = self.compartments();
        let (wall_top, wall_t) = match self.layout {
            Layout::Fixed(_) => (hb - 0.5 * MM, t),
            Layout::Inserts(..) => (t + 2.5 * MM, 0.8 * MM),
        };
        let c = hb + gap;
        let top = c + hl;
        let lid_u = |y: f32| (y - c) * slope;
        let lid_inner = |y: f32| 0.5 * self.size - Vec2::splat(t + lid_u(y));
        let rib_y = (c + 1.0 * MM, top - t + 0.3 * MM);
        let mut lid_ribs = Shape::new();
        let inner = |y: f32| self.inner_half(y);
        let mut rows_z: Vec<f32> = Vec::new();
        for pair in cells.windows(2) {
            let ((a, sa), (b, sb)) = (pair[0], pair[1]);
            if (a.y - b.y).abs() < 1e-5 {
                let x = 0.5 * (a.x + 0.5 * sa.x + b.x - 0.5 * sb.x);
                let (z0, z1) = (a.y - 0.5 * sa.y - 0.5 * wall_t, a.y + 0.5 * sa.y + 0.5 * wall_t);
                let end = |z: f32, sign: f32| if (z - sign * self.inner_half(t).y).abs() < 2.0 * t { End::Side } else { End::At(z) };
                inside.append(&wall(false, x, end(z0, -1.0), end(z1, 1.0), 0.5 * t, wall_top, wall_t, |y| inner(y).y));
                lid_ribs.append(&wall(false, x, end(z0, -1.0), end(z1, 1.0), rib_y.0, rib_y.1, 1.2 * MM, |y| lid_inner(y).y));
            } else {
                rows_z.push(0.5 * (a.y - 0.5 * sa.y + b.y + 0.5 * sb.y));
            }
        }
        for &z in &rows_z {
            inside.append(&wall(true, z, End::Side, End::Side, 0.5 * t, wall_top, wall_t, |y| inner(y).x));
            lid_ribs.append(&wall(true, z, End::Side, End::Side, rib_y.0, rib_y.1, 1.2 * MM, |y| lid_inner(y).x));
        }
        let panel = rng.range(&(8.0..16.0)) * MM;
        let lid_section = fillets(
            &[
                Vec2::new(t + lid_u(top - t) + 6.0 * MM, top - t),
                Vec2::new(t + lid_u(top - t), top - t),
                Vec2::new(t, c),
                Vec2::new(0.0, c),
                Vec2::new(lid_u(top), top),
                Vec2::new(panel, top),
                Vec2::new(panel + 0.5 * MM, top - 0.4 * MM),
                Vec2::new(panel + 6.0 * MM, top - 0.4 * MM),
            ],
            &[0.0, 1.0 * MM, 0.3 * MM, 0.3 * MM, edge, 0.3 * MM, 0.3 * MM, 0.0],
            3,
        );
        let lid_loops: Vec<(RoundRect, f32)> = std::iter::once((RoundRect::point(Vec2::ZERO), top - t))
            .chain(lid_section.iter().map(|p| (outline.inset(p.x), p.y)))
            .chain(std::iter::once((RoundRect::point(Vec2::ZERO), top - 0.4 * MM)))
            .collect();
        let mut lid = loft(&lid_loops, arc_n);
        lid.append(&lid_ribs);
        let kr = Self::KNUCKLE;
        let hinge = self.hinge();
        let knuckles = 2 * rng.count(&(2..4)) + 1;
        let span = rng.range(&(0.6..0.85)) * w;
        let seg = span / knuckles as f32;
        let back = -0.5 * d;
        for k in 0..knuckles {
            let x0 = -0.5 * span + k as f32 * seg + 0.3 * MM;
            let x1 = x0 + seg - 0.6 * MM;
            let barrel = rod(kr, x0, x1, hinge.y, hinge.z, 20);
            if k % 2 == 0 {
                base.append(&barrel);
                base.append(&block(Vec2::new(x0, hinge.z), Vec2::new(x1, back + t), hinge.y - 2.5 * kr, hinge.y));
            } else {
                lid.append(&barrel);
                lid.append(&block(Vec2::new(x0, hinge.z), Vec2::new(x1, back + t), hinge.y, hinge.y + 2.0 * kr));
            }
        }
        let front = 0.5 * d;
        let latch_w = rng.range(&(22.0..34.0)) * MM;
        let pivot = Vec3::new(0.0, hb - rng.range(&(9.0..13.0)) * MM, front + 2.5 * MM);
        let latch_x: Vec<f32> = match self.latches {
            0 => Vec::new(),
            1 => vec![0.0],
            n => (0..n).map(|k| -0.32 * w + 0.64 * w * k as f32 / (n - 1) as f32).collect(),
        };
        let nub_y = c + 0.35 * hl;
        let mut latches = Vec::new();
        for &x in &latch_x {
            for side in [-1.0f32, 1.0] {
                let lx = x + side * (0.5 * latch_w + 1.5 * MM);
                base.append(&rod(3.0 * MM, lx - 1.5 * MM, lx + 1.5 * MM, pivot.y, pivot.z, 16));
                base.append(&block(
                    Vec2::new(lx - 1.5 * MM, front - 1.0 * MM),
                    Vec2::new(lx + 1.5 * MM, pivot.z),
                    pivot.y - 3.0 * MM,
                    pivot.y + 3.0 * MM,
                ));
            }
            let nub = [
                Vec2::new(front - 0.5 * MM, nub_y - 1.5 * MM),
                Vec2::new(front + 1.8 * MM, nub_y),
                Vec2::new(front + 1.8 * MM, nub_y + 2.0 * MM),
                Vec2::new(front - 0.5 * MM, nub_y + 2.0 * MM),
            ];
            lid.append(&extrude_x(&nub, &[], x - 0.4 * latch_w, x + 0.4 * latch_w, 0.0));
            latches.push(self.latch(x, latch_w, pivot, nub_y, rng));
        }
        if self.latches == 0 {
            let lw = rng.range(&(25.0..45.0)) * MM;
            let (y0, y1) = (hb - 6.5 * MM, c + 0.6 * hl);
            let tab = [Vec2::new(-0.5 * lw, y0), Vec2::new(0.5 * lw, y0), Vec2::new(0.5 * lw, y1), Vec2::new(-0.5 * lw, y1)];
            let window = [
                Vec2::new(-0.3 * lw, hb - 5.0 * MM),
                Vec2::new(0.3 * lw, hb - 5.0 * MM),
                Vec2::new(0.3 * lw, hb - 2.0 * MM),
                Vec2::new(-0.3 * lw, hb - 2.0 * MM),
            ];
            lid.append(&prism(&tab, &[window.to_vec()], front - 0.2 * MM, front + 1.4 * MM, 0.3 * MM));
            let nub = [
                Vec2::new(front - 0.5 * MM, hb - 5.0 * MM),
                Vec2::new(front + 1.0 * MM, hb - 4.5 * MM),
                Vec2::new(front + 1.0 * MM, hb - 2.5 * MM),
                Vec2::new(front - 0.5 * MM, hb - 2.0 * MM),
            ];
            base.append(&extrude_x(&nub, &[], -0.25 * lw, 0.25 * lw, 0.0));
        }
        let handle = self.handle.then(|| {
            let grip = rng.range(&(0.25..0.35)) * w;
            let axis = Vec3::new(0.0, 0.55 * hb, front + 4.0 * MM);
            for side in [-1.0f32, 1.0] {
                let lx = side * (0.5 * grip + 4.0 * MM);
                base.append(&rod(4.0 * MM, lx - 2.5 * MM, lx + 2.5 * MM, axis.y, axis.z, 16));
                base.append(&block(
                    Vec2::new(lx - 2.5 * MM, front - 1.0 * MM),
                    Vec2::new(lx + 2.5 * MM, axis.z),
                    axis.y - 4.0 * MM,
                    axis.y + 4.0 * MM,
                ));
            }
            (axis, self.handle_part(grip, axis, rng))
        });

        let mut part = Part::new(
            "assortment_box",
            format!(
                "Assortment box {:.0}×{:.0}×{:.0}, {}, {}, {}{}{}",
                w / MM,
                d / MM,
                top / MM,
                match &self.layout {
                    Layout::Fixed(rows) => format!("{} compartments", rows.iter().sum::<u32>()),
                    Layout::Inserts(nx, nz) => format!("{nx}×{nz} insert grid"),
                },
                self.resin.designation(),
                if self.clear { "clear PC lid" } else { "lid to match" },
                match self.latches {
                    0 => ", snap latch".to_string(),
                    n => format!(", {n} latches"),
                },
                if self.handle { ", handle" } else { "" },
            ),
        );
        let outer = part.material(self.resin.textured(rng));
        let polished = part.material(self.resin.polished(rng));
        part.add(outer, &base);
        part.add(polished, &inside);
        let (hx, hz) = (0.5 * w, 0.5 * d);
        part.hulls([
            hull::cuboid(Vec3::new(-hx, 0.0, -hz), Vec3::new(hx, t, hz)),
            hull::cuboid(Vec3::new(-hx, 0.0, -hz + t), Vec3::new(-hx + t, hb, hz - t)),
            hull::cuboid(Vec3::new(hx - t, 0.0, -hz + t), Vec3::new(hx, hb, hz - t)),
            hull::cuboid(Vec3::new(-hx, 0.0, -hz - 1.7 * kr), Vec3::new(hx, hb, -hz + t)),
            hull::cuboid(Vec3::new(-hx, 0.0, hz - t), Vec3::new(hx, hb, hz)),
        ]);

        let lid_link = part.joint("lid", Joint::revolute("hinge", 0, 0, Vec3::NEG_X, hinge, 0.0..self.opening));
        let lid_material = if self.clear {
            Material::glass(1.585).absorption(Vec3::new(0.95, 0.96, 0.96), rng.range(&(0.03..0.1))).roughness(rng.range(&(0.01..0.04)))
        } else {
            self.resin.textured(rng)
        };
        let m = part.material_on(lid_link, lid_material);
        part.add(m, &lid);
        for h in [
            hull::cuboid(Vec3::new(-hx, top - t, -hz), Vec3::new(hx, top, hz)),
            hull::cuboid(Vec3::new(-hx, c, -hz - 1.7 * kr), Vec3::new(hx, top, -hz + t)),
            hull::cuboid(Vec3::new(-hx, c, hz - t), Vec3::new(hx, top, hz + 1.8 * MM)),
        ] {
            part.hull_on(lid_link, h);
        }
        let fitting = Resin { color: Color::mostly(rng, 0.6, "black", Vec3::splat(0.03)), ..self.resin };
        for (k, (shape, hull)) in latches.into_iter().enumerate() {
            let x = latch_x[k];
            let name = format!("latch {}", k + 1);
            let link = part.joint(name.clone(), Joint::revolute(name, 0, 0, Vec3::X, Vec3::new(x, pivot.y, pivot.z), 0.0..2.3));
            let m = part.material_on(link, fitting.textured(rng));
            part.add(m, &shape);
            part.hull_on(link, hull);
        }
        if let Some((axis, (shape, hulls))) = handle {
            let link = part.joint("handle", Joint::revolute("handle", 0, 0, Vec3::NEG_X, axis, 0.0..1.75));
            let m = part.material_on(link, fitting.textured(rng));
            part.add(m, &shape);
            for h in hulls {
                part.hull_on(link, h);
            }
        }
        part
    }

    fn latch(&self, x: f32, width: f32, pivot: Vec3, nub_y: f32, rng: &mut Rng) -> (Shape, Hull) {
        let front = 0.5 * self.size.y;
        let th = 1.8 * MM;
        let z_out = pivot.z + 1.2 * MM;
        let top = nub_y + 3.5 * MM;
        let section = Sdf2::polygon(&[
            Vec2::new(pivot.y, z_out - th),
            Vec2::new(pivot.y, z_out),
            Vec2::new(top, z_out),
            Vec2::new(top, front - 0.3 * MM),
            Vec2::new(top - 1.6 * MM, front - 0.3 * MM),
            Vec2::new(top - 1.6 * MM, z_out - th),
        ]);
        let half = 0.5 * width;
        let mut sdf = Sdf::extrude(section, Axis::X, x - half, x + half)
            | Sdf::cylinder(Vec3::new(x - half, pivot.y, pivot.z), Vec3::new(x + half, pivot.y, pivot.z), 2.4 * MM);
        for k in 0..rng.count(&(2..5)) {
            let y = pivot.y + 4.0 * MM + k as f32 * 2.2 * MM;
            if y < top - 3.0 * MM {
                sdf = sdf | Sdf::cylinder(Vec3::new(x - 0.4 * width, y, z_out), Vec3::new(x + 0.4 * width, y, z_out), 0.6 * MM);
            }
        }
        let shape = Mesher { cell: 0.35 * MM, tolerance: 0.2 }.mesh(&sdf);
        let hull = hull::cuboid(Vec3::new(x - half, pivot.y - 2.4 * MM, front - 0.3 * MM), Vec3::new(x + half, top, z_out + 0.6 * MM));
        (shape, hull)
    }

    fn handle_part(&self, grip: f32, axis: Vec3, rng: &mut Rng) -> (Shape, Vec<Hull>) {
        let r = rng.range(&(4.0..5.5)) * MM;
        let drop = (0.55 * self.base_height - r - 3.0 * MM).min(rng.range(&(25.0..35.0)) * MM);
        let arm = 0.5 * grip + 7.5 * MM;
        let z = axis.z + 0.5 * MM;
        let low = axis.y - drop;
        let mut sdf = Sdf::capsule(Vec3::new(-0.5 * grip, low, z), Vec3::new(0.5 * grip, low, z), r);
        for side in [-1.0f32, 1.0] {
            sdf =
                sdf.smooth_union(Sdf::capsule(Vec3::new(side * arm, axis.y, z), Vec3::new(side * 0.5 * grip, low, z), 2.2 * MM), 2.0 * MM);
            sdf = sdf
                | Sdf::cylinder(
                    Vec3::new(side * arm - 1.5 * MM, axis.y, axis.z),
                    Vec3::new(side * arm + 1.5 * MM, axis.y, axis.z),
                    3.0 * MM,
                );
        }
        let shape = Mesher { cell: 0.45 * MM, tolerance: 0.2 }.mesh(&sdf);
        let hulls = vec![
            hull::cuboid(Vec3::new(-0.5 * grip - r, low - r, z - r), Vec3::new(0.5 * grip + r, low + r, z + r)),
            hull::cuboid(Vec3::new(-arm - 3.0 * MM, low, z - 3.0 * MM), Vec3::new(-0.5 * grip, axis.y + 3.0 * MM, z + 3.0 * MM)),
            hull::cuboid(Vec3::new(0.5 * grip, low, z - 3.0 * MM), Vec3::new(arm + 3.0 * MM, axis.y + 3.0 * MM, z + 3.0 * MM)),
        ];
        (shape, hulls)
    }
}

pub fn assortment_box(rng: &mut Rng) -> Part {
    AssortmentBox::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug)]
pub struct AssortmentInsert {
    pub size: Vec2,
    pub height: f32,
    pub wall: f32,
    pub resin: Resin,
    pub scoop: bool,
}

impl AssortmentInsert {
    pub const TAB: f32 = 1.4 * MM;

    pub fn sample(rng: &mut Rng) -> Self {
        let unit = Vec2::new(rng.range(&(50.0..70.0)), rng.range(&(50.0..75.0))) * MM;
        let units = (rng.count(&(1..4)), rng.count(&(1..3)));
        Self::for_cells(unit, units, rng.range(&(35.0..65.0)) * MM, rng)
    }

    pub fn for_cells(unit: Vec2, units: (u32, u32), height: f32, rng: &mut Rng) -> Self {
        let color = match rng.below(9) {
            0 | 1 => Color { name: "red", rgb: Vec3::new(0.55, 0.05, 0.04), translucent: false },
            2 | 3 => Color { name: "blue", rgb: Vec3::new(0.04, 0.18, 0.5), translucent: false },
            4 => Color { name: "yellow", rgb: Vec3::new(0.82, 0.62, 0.05), translucent: false },
            5 => Color { name: "green", rgb: Vec3::new(0.08, 0.38, 0.12), translucent: false },
            6 => Color { name: "orange", rgb: Vec3::new(0.78, 0.28, 0.03), translucent: false },
            7 => Color { name: "black", rgb: Vec3::splat(0.03), translucent: false },
            _ => Color { name: "white", rgb: Vec3::new(0.78, 0.78, 0.75), translucent: false },
        };
        Self {
            size: unit * Vec2::new(units.0 as f32, units.1 as f32) - Vec2::splat(2.0 * MM),
            height,
            wall: rng.range(&(1.0..1.5)) * MM,
            resin: Resin { name: "PP", color, filled: false },
            scoop: rng.chance(0.7),
        }
    }

    pub fn floor(&self) -> f32 {
        self.wall
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let AssortmentInsert { size, height: h, wall: t, resin, scoop } = *self;
        let slope = rng.range(&(1.0f32..2.0)).to_radians().tan();
        let edge = rng.range(&(1.0..2.0)) * MM;
        let corner = rng.range(&(3.0..6.0)) * MM;
        let outline = RoundRect::new(Vec2::ZERO, size, corner);
        let u = |y: f32| (h - y) * slope;
        let lip = 0.6 * MM;
        let points = [
            Vec2::new(u(0.0) + 5.0 * MM, 0.0),
            Vec2::new(u(0.0), 0.0),
            Vec2::new(u(h - 2.0 * MM), h - 2.0 * MM),
            Vec2::new(-lip, h - 1.2 * MM),
            Vec2::new(-lip, h),
            Vec2::new(t, h),
            Vec2::new(t + u(t), t),
            Vec2::new(t + u(t) + 5.0 * MM, t),
        ];
        let section = fillets(&points, &[0.0, edge, 0.3 * MM, 0.2 * MM, 0.3 * MM, 0.3 * MM, 1.0 * MM, 0.0], 3);
        let loops: Vec<(RoundRect, f32)> = std::iter::once((RoundRect::point(Vec2::ZERO), 0.0))
            .chain(section.iter().map(|p| (outline.inset(p.x), p.y)))
            .chain(std::iter::once((RoundRect::point(Vec2::ZERO), t)))
            .collect();
        let rim = section.iter().position(|p| p.y >= h - 1e-6 && p.x > 0.5 * t).unwrap_or(section.len() / 2) + 1;
        let outside = loft(&loops[..=rim], 4);
        let mut inside = loft(&loops[rim..], 4);
        let half = 0.5 * size - Vec2::splat(t + u(t));
        if scoop {
            let r = (0.3 * size.y).clamp(8.0 * MM, 18.0 * MM).min(0.5 * h);
            let zw = half.y + 0.3 * t;
            let mut fill = vec![Vec2::new(zw, t - 0.3 * t), Vec2::new(zw, t + r)];
            fill.extend(arc(Vec2::new(zw - r, t + r), r, 0.0, -FRAC_PI_2, 10).into_iter().skip(1));
            fill.push(Vec2::new(zw - r, t - 0.3 * t));
            inside.append(&extrude_x(&fill, &[], -half.x - 0.3 * t, half.x + 0.3 * t, 0.0));
        }
        let tab_w = (0.4 * size.x).min(30.0 * MM);
        let mut tab = Shape::new();
        tab.append(&block(
            Vec2::new(-0.5 * tab_w, 0.5 * size.y - 1.0 * MM),
            Vec2::new(0.5 * tab_w, 0.5 * size.y + Self::TAB),
            h - 1.2 * MM,
            h,
        ));
        let mut part = Part::new(
            "assortment_insert",
            format!(
                "Insert box {:.0}×{:.0}×{:.0}, {}{}",
                size.x / MM,
                size.y / MM,
                h / MM,
                resin.designation(),
                if scoop { ", scoop" } else { "" }
            ),
        );
        let outer = part.material(resin.textured(rng));
        let inner = part.material(resin.polished(rng));
        part.add(outer, &outside);
        part.add(outer, &tab);
        part.add(inner, &inside);
        let (hx, hz) = (0.5 * size.x, 0.5 * size.y);
        part.hulls([
            hull::cuboid(Vec3::new(-hx, 0.0, -hz), Vec3::new(hx, t, hz)),
            hull::cuboid(Vec3::new(-hx - lip, 0.0, -hz - lip), Vec3::new(-hx + t, h, hz + lip)),
            hull::cuboid(Vec3::new(hx - t, 0.0, -hz - lip), Vec3::new(hx + lip, h, hz + lip)),
            hull::cuboid(Vec3::new(-hx, 0.0, -hz - lip), Vec3::new(hx, h, -hz + t)),
            hull::cuboid(Vec3::new(-hx, 0.0, hz - t), Vec3::new(hx, h, hz + Self::TAB)),
        ]);
        part
    }
}

pub fn assortment_insert(rng: &mut Rng) -> Part {
    AssortmentInsert::sample(rng).build(rng)
}
