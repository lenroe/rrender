use std::f32::consts::TAU;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::{MM, on_plane};
use crate::families::molded::split_by;
use crate::families::screws::t_slot_profile;
use crate::finish::{self, Grain};
use crate::hole::thread_surface;
use crate::mesh::{Shape, grid, offset, prism, radial, rounded_rect, triangulate};
use crate::metric::{self, Metric, decimal};
use crate::{Part, hull};

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum GridHole {
    Tapped(f32),
    Dowel(f32),
    Bushed(f32, f32),
    Counterbored(f32),
    System(f32),
    BlindTapped(f32, f32),
    Seat(f32, f32, f32),
}

impl GridHole {
    fn top_mouth(&self) -> f32 {
        match *self {
            GridHole::Tapped(d) | GridHole::BlindTapped(d, _) => 0.5 * d * MM * 1.1,
            GridHole::Dowel(d) | GridHole::System(d) => 0.5 * d * MM + chamfer(d),
            GridHole::Bushed(_, od) => 0.5 * od * MM,
            GridHole::Counterbored(d) => 0.5 * Metric::of(d).counterbore().0 + 0.4 * MM,
            GridHole::Seat(..) => 0.0,
        }
    }

    fn bottom_mouth(&self) -> f32 {
        match *self {
            GridHole::Tapped(d) => 0.5 * d * MM * 1.1,
            GridHole::Dowel(d) | GridHole::System(d) => 0.5 * d * MM + chamfer(d),
            GridHole::Bushed(_, od) => 0.5 * od * MM,
            GridHole::Counterbored(d) => 0.5 * Metric::of(d).clearance_hole(metric::Fit::Medium) + 0.3 * MM,
            GridHole::BlindTapped(..) => 0.0,
            GridHole::Seat(d, ..) => 0.5 * d * MM + 0.5 * MM,
        }
    }
}

fn chamfer(d: f32) -> f32 {
    (0.06 * d).clamp(0.5, 1.5) * MM
}

struct GridPlate {
    nx: usize,
    nz: usize,
    cell: f32,
    margin: f32,
    t: f32,
    edge: f32,
    holes: Vec<Option<GridHole>>,
}

struct GridShapes {
    plate: Shape,
    bushings: Shape,
}

impl GridPlate {
    fn size(&self) -> Vec2 {
        Vec2::new(self.nx as f32, self.nz as f32) * self.cell + Vec2::splat(2.0 * self.margin)
    }

    fn center(&self, i: usize, j: usize) -> Vec2 {
        Vec2::new((i as f32 + 0.5 - 0.5 * self.nx as f32) * self.cell, (j as f32 + 0.5 - 0.5 * self.nz as f32) * self.cell)
    }

    fn hole(&self, i: usize, j: usize) -> Option<GridHole> {
        self.holes[j * self.nx + i]
    }

    fn segments(radius: f32) -> u32 {
        if radius < 5.0 * MM {
            16
        } else if radius < 9.0 * MM {
            24
        } else {
            32
        }
    }

    fn build(&self) -> GridShapes {
        let size = self.size();
        let (t, e) = (self.t, self.edge);
        let mut plate = Shape::new();
        let outline = rounded_rect(size, 0.0);
        let rings = [(offset(&outline, -e), 0.0), (outline.clone(), e), (outline.clone(), t - e), (offset(&outline, -e), t)];
        let rows: Vec<Vec<Vec3>> = rings.iter().map(|(l, y)| l.iter().map(|p| Vec3::new(p.x, *y, -p.y)).collect()).collect();
        plate.append(&grid(&rows, true).flipped());
        let inner = Vec2::new(self.nx as f32, self.nz as f32) * self.cell;
        let mut hole_loop = rounded_rect(inner, 0.0);
        hole_loop.reverse();
        let (pts, tris) = triangulate(&offset(&outline, -e), &[hole_loop]);
        for (y, up) in [(t, true), (0.0, false)] {
            plate.face(pts.iter().map(|p| (Vec3::new(p.x, y, -p.y), *p)), &tris, up);
        }
        let mut bushings = Shape::new();
        for j in 0..self.nz {
            for i in 0..self.nx {
                let c = self.center(i, j);
                let hole = self.hole(i, j);
                let (top_r, bottom_r) = hole.map(|h| (h.top_mouth(), h.bottom_mouth())).unwrap_or((0.0, 0.0));
                let n = Self::segments(top_r.max(bottom_r));
                plate.append(&cell_face(c, self.cell, top_r, n, t, true));
                plate.append(&cell_face(c, self.cell, bottom_r, n, 0.0, false));
                if let Some(h) = hole {
                    let at = Affine3A::from_translation(Vec3::new(c.x, 0.0, -c.y));
                    let (wall, bushing) = hole_wall(h, t, n);
                    plate.append(&wall.transformed(at));
                    if let Some(b) = bushing {
                        bushings.append(&b.transformed(at));
                    }
                }
            }
        }
        GridShapes { plate, bushings }
    }
}

fn cell_face(center: Vec2, cell: f32, radius: f32, n: u32, y: f32, up: bool) -> Shape {
    let mut s = Shape::new();
    let h = 0.5 * cell;
    let at = |p: Vec2| Vec3::new(center.x + p.x, y, -(center.y + p.y));
    if radius <= 0.0 {
        let q: Vec<u32> =
            [Vec2::new(-h, -h), Vec2::new(h, -h), Vec2::new(h, h), Vec2::new(-h, h)].iter().map(|&p| s.vertex(at(p), center + p)).collect();
        if up {
            s.quad(q[0], q[1], q[2], q[3])
        } else {
            s.quad(q[0], q[3], q[2], q[1])
        }
        return s;
    }
    let mut inner = Vec::with_capacity(n as usize);
    let mut outer = Vec::with_capacity(n as usize);
    for k in 0..n {
        let a = TAU * k as f32 / n as f32;
        let d = Vec2::new(a.cos(), a.sin());
        let p = d * radius;
        let q = d * (h / d.x.abs().max(d.y.abs()));
        inner.push(s.vertex(at(p), center + p));
        outer.push(s.vertex(at(q), center + q));
    }
    for k in 0..n as usize {
        let k1 = (k + 1) % n as usize;
        if up { s.quad(inner[k], outer[k], outer[k1], inner[k1]) } else { s.quad(inner[k], inner[k1], outer[k1], outer[k]) }
    }
    s
}

fn hole_wall(hole: GridHole, t: f32, n: u32) -> (Shape, Option<Shape>) {
    let turn = |profile: &[Vec2]| radial(profile.len(), n, false, |_, i| profile[i]);
    match hole {
        GridHole::Tapped(d) => {
            let m = Metric::of(d);
            let (r, mouth) = (0.5 * m.d * MM, hole.top_mouth());
            let mut s = turn(&[Vec2::new(mouth, t), Vec2::new(r, t - (mouth - r)), Vec2::new(r, mouth - r), Vec2::new(mouth, 0.0)]);
            s.append(&thread_surface(m, t - 3.0 * m.pitch * MM, t - (mouth - r) + 0.1 * MM, n));
            s.append(&thread_surface(m, mouth - r - 0.1 * MM, 1.5 * m.pitch * MM, n));
            (s, None)
        }
        GridHole::BlindTapped(d, depth) => {
            let m = Metric::of(d);
            let (r, mouth) = (0.5 * m.d * MM, hole.top_mouth());
            let bottom = t - depth * MM;
            let minor = metric::internal_minor(m.d * MM, m.pitch * MM);
            let mut s = turn(&[
                Vec2::new(mouth, t),
                Vec2::new(r, t - (mouth - r)),
                Vec2::new(r, bottom),
                Vec2::new(minor, bottom),
                Vec2::new(0.0, bottom - 0.6 * minor),
            ]);
            s.append(&thread_surface(m, t - 4.0 * m.pitch * MM, t - (mouth - r) + 0.1 * MM, n));
            (s, None)
        }
        GridHole::Dowel(d) | GridHole::System(d) => {
            let (r, c) = (0.5 * d * MM, chamfer(d));
            (turn(&[Vec2::new(r + c, t), Vec2::new(r, t - c), Vec2::new(r, c), Vec2::new(r + c, 0.0)]), None)
        }
        GridHole::Bushed(bore, od) => {
            let (r, ro) = (0.5 * bore * MM, 0.5 * od * MM);
            let wall = turn(&[Vec2::new(ro, t), Vec2::new(ro, 0.0)]);
            let c = chamfer(bore);
            let e = 0.3 * MM;
            let y0 = 0.0;
            let bushing = radial(8, n, true, |_, i| {
                [
                    Vec2::new(r, y0 + c),
                    Vec2::new(r + c, y0),
                    Vec2::new(ro - e - 0.02 * MM, y0),
                    Vec2::new(ro - 0.02 * MM, y0 + e),
                    Vec2::new(ro - 0.02 * MM, t - 0.05 * MM - e),
                    Vec2::new(ro - e - 0.02 * MM, t - 0.05 * MM),
                    Vec2::new(r + c, t - 0.05 * MM),
                    Vec2::new(r, t - 0.05 * MM - c),
                ][i]
            });
            (wall, Some(bushing))
        }
        GridHole::Counterbored(d) => {
            let m = Metric::of(d);
            let (cb_d, cb_h) = m.counterbore();
            let (rc, rh) = (0.5 * cb_d, 0.5 * m.clearance_hole(metric::Fit::Medium));
            let c = 0.4 * MM;
            let floor = t - cb_h - 0.5 * MM;
            (
                turn(&[
                    Vec2::new(rc + c, t),
                    Vec2::new(rc, t - c),
                    Vec2::new(rc, floor),
                    Vec2::new(rh, floor),
                    Vec2::new(rh, 0.3 * MM),
                    Vec2::new(rh + 0.3 * MM, 0.0),
                ]),
                None,
            )
        }
        GridHole::Seat(d, depth, screw) => {
            let m = Metric::of(screw);
            let (r, rt) = (0.5 * d * MM, 0.5 * m.d * MM);
            let top = depth * MM;
            let tapped_top = (top + 2.0 * m.d * MM).min(t - 3.0 * MM);
            let minor = metric::internal_minor(m.d * MM, m.pitch * MM);
            let mut s = turn(&[
                Vec2::new(0.0, tapped_top + 0.6 * minor),
                Vec2::new(minor, tapped_top),
                Vec2::new(rt, tapped_top),
                Vec2::new(rt, top),
                Vec2::new(r, top),
                Vec2::new(r, 0.5 * MM),
                Vec2::new(r + 0.5 * MM, 0.0),
            ]);
            s.append(&thread_surface(m, top + 0.1 * MM, tapped_top, n));
            (s, None)
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlateMaterial {
    Aluminium,
    BlackAnodized,
    Steel,
    Nitrided,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PlatePattern {
    Modular { pitch: f32, thread: f32, dowel: f32 },
    Welding { bore: f32, pitch: f32 },
}

#[derive(Clone, Copy, Debug)]
pub struct FixturePlate {
    pub pattern: PlatePattern,
    pub cells_x: usize,
    pub cells_z: usize,
    pub thickness: f32,
    pub material: PlateMaterial,
    pub mounting: bool,
}

impl FixturePlate {
    pub fn sample(rng: &mut Rng) -> Self {
        if rng.chance(0.75) {
            let (pitch, thread, dowel) =
                *rng.choose(&[(25.0f32, 8.0f32, 8.0f32), (40.0, 10.0, 10.0), (50.0, 12.0, 12.0), (50.0, 10.0, 10.0)]);
            let scale = pitch / 50.0;
            let along = rng.range(&(0.25..0.6)) * scale.sqrt() * 1000.0;
            let across = rng.range(&(0.2..0.4)) * scale.sqrt() * 1000.0;
            Self::modular(pitch, thread, dowel, along, across, rng)
        } else {
            let (bore, pitch) = if rng.chance(0.65) { (16.0, 50.0) } else { (28.0, 100.0) };
            let along = rng.range(&(0.3..0.65)) * 1000.0;
            let across = rng.range(&(0.2..0.45)) * 1000.0;
            Self::welding(bore, pitch, along, across, rng)
        }
    }

    pub fn modular(pitch: f32, thread: f32, dowel: f32, along: f32, across: f32, rng: &mut Rng) -> Self {
        let cells = |l: f32| ((l / (0.5 * pitch)) as usize).max(5) | 1;
        let material = rng.weighted(&[(PlateMaterial::Aluminium, 2.0), (PlateMaterial::BlackAnodized, 1.5), (PlateMaterial::Steel, 2.0)]);
        Self {
            pattern: PlatePattern::Modular { pitch, thread, dowel },
            cells_x: cells(along),
            cells_z: cells(across),
            thickness: if pitch <= 25.0 { 20.0 } else { 25.0 },
            material,
            mounting: rng.chance(0.6),
        }
    }

    pub fn welding(bore: f32, pitch: f32, along: f32, across: f32, rng: &mut Rng) -> Self {
        let cells = |l: f32| ((l / pitch) as usize).max(3);
        let material = if rng.chance(0.7) { PlateMaterial::Nitrided } else { PlateMaterial::Steel };
        Self {
            pattern: PlatePattern::Welding { bore, pitch },
            cells_x: cells(along),
            cells_z: cells(across),
            thickness: if bore <= 16.0 { 12.0 } else { 25.0 },
            material,
            mounting: false,
        }
    }

    fn cell(&self) -> f32 {
        match self.pattern {
            PlatePattern::Modular { pitch, .. } => 0.5 * pitch * MM,
            PlatePattern::Welding { pitch, .. } => pitch * MM,
        }
    }

    pub fn size(&self) -> Vec2 {
        self.grid().size()
    }

    pub fn top(&self) -> f32 {
        self.thickness * MM
    }

    pub fn hole(&self, i: usize, j: usize) -> Option<GridHole> {
        let (nx, nz) = (self.cells_x, self.cells_z);
        match self.pattern {
            PlatePattern::Modular { thread, dowel, .. } => {
                let border = i == 0 || j == 0 || i == nx - 1 || j == nz - 1;
                let corner = self.mounting && (i == 2 || i == nx - 3) && (j == 2 || j == nz - 3);
                if corner {
                    Some(GridHole::Counterbored(thread))
                } else if i % 2 == 1 && j % 2 == 1 {
                    Some(GridHole::Tapped(thread))
                } else if !border && i.is_multiple_of(2) && j.is_multiple_of(2) {
                    Some(if matches!(self.material, PlateMaterial::Aluminium | PlateMaterial::BlackAnodized) {
                        GridHole::Bushed(dowel, dowel + 6.0)
                    } else {
                        GridHole::Dowel(dowel)
                    })
                } else {
                    None
                }
            }
            PlatePattern::Welding { bore, .. } => Some(GridHole::System(bore)),
        }
    }

    pub fn cell_center(&self, i: usize, j: usize) -> Vec2 {
        let c = self.grid().center(i, j);
        Vec2::new(c.x, -c.y)
    }

    pub fn holes(&self) -> Vec<(Vec2, GridHole)> {
        let mut out = Vec::new();
        for j in 0..self.cells_z {
            for i in 0..self.cells_x {
                if let Some(h) = self.hole(i, j) {
                    out.push((self.cell_center(i, j), h));
                }
            }
        }
        out
    }

    fn grid(&self) -> GridPlate {
        let edge = if self.thickness <= 12.0 { 1.0 } else { 1.5 } * MM;
        let mut holes = Vec::with_capacity(self.cells_x * self.cells_z);
        for j in 0..self.cells_z {
            for i in 0..self.cells_x {
                holes.push(self.hole(i, j));
            }
        }
        let margin = match self.pattern {
            PlatePattern::Modular { .. } => edge + 0.5 * MM,
            PlatePattern::Welding { .. } => edge + 0.5 * MM,
        };
        GridPlate { nx: self.cells_x, nz: self.cells_z, cell: self.cell(), margin, t: self.thickness * MM, edge, holes }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let size = self.size();
        let shapes = self.grid().build();
        let (material_name, material) = plate_finish(self.material, rng);
        let what = match self.pattern {
            PlatePattern::Modular { pitch, thread, dowel } => {
                let pins =
                    if matches!(self.material, PlateMaterial::Aluminium | PlateMaterial::BlackAnodized) { "bushings" } else { "bores" };
                format!("Modular fixture plate, M{} on {} grid, Ø{} {pins}", decimal(thread, 2), decimal(pitch, 2), decimal(dowel, 2))
            }
            PlatePattern::Welding { bore, pitch } => {
                format!("Welding table plate, System {} (Ø{} on {})", decimal(bore, 2), decimal(bore, 2), decimal(pitch, 2))
            }
        };
        let mut part = Part::new(
            "fixture_plate",
            format!("{what}, {}×{}×{}, {material_name}", decimal(size.x / MM, 2), decimal(size.y / MM, 2), decimal(self.thickness, 2)),
        );
        let slot = part.material(material);
        part.add(slot, &shapes.plate);
        if !shapes.bushings.is_empty() {
            let b = part.material(finish::ground_steel(rng, Grain::U));
            part.add(b, &shapes.bushings);
        }
        if let PlatePattern::Welding { bore, .. } = self.pattern {
            let ink = part.material(Material::plastic(Vec3::splat(0.05), 0.7));
            part.add(ink, &grid_lines(self, bore * MM));
        }
        part.hull(hull::cuboid(Vec3::new(-0.5 * size.x, 0.0, -0.5 * size.y), Vec3::new(0.5 * size.x, self.top(), 0.5 * size.y)));
        part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
        part
    }
}

fn plate_finish(material: PlateMaterial, rng: &mut Rng) -> (&'static str, Material) {
    match material {
        PlateMaterial::Aluminium => ("EN AW-5083, anodized", finish::anodized(rng, None)),
        PlateMaterial::BlackAnodized => ("EN AW-5083, black anodized", finish::anodized(rng, Some(Vec3::splat(0.03)))),
        PlateMaterial::Steel => ("C45, ground, black oxide", finish::black_oxide(rng)),
        PlateMaterial::Nitrided => {
            ("S355, plasma nitrided", Material::metal(finish::f0::IRON * rng.range(&(0.3..0.42)), rng.range(&(0.35..0.5))))
        }
    }
}

fn grid_lines(plate: &FixturePlate, bore: f32) -> Shape {
    let mut s = Shape::new();
    let (nx, nz) = (plate.cells_x, plate.cells_z);
    let y = plate.top() + 0.03 * MM;
    let w = 0.25 * MM;
    let gap = 0.5 * bore + 2.0 * MM;
    let mut line = |a: Vec2, b: Vec2| {
        let d = (b - a).normalize();
        let n = Vec2::new(-d.y, d.x) * w;
        let (a, b) = (a + d * gap, b - d * gap);
        let q = [a - n, b - n, b + n, a + n].map(|p| s.vertex(Vec3::new(p.x, y, p.y), p));
        s.quad(q[0], q[3], q[2], q[1]);
    };
    for j in 0..nz {
        for i in 0..nx {
            let c = plate.cell_center(i, j);
            if i + 1 < nx {
                line(c, plate.cell_center(i + 1, j));
            }
            if j + 1 < nz {
                line(c, plate.cell_center(i, j + 1));
            }
        }
    }
    s
}

#[derive(Clone, Copy, Debug)]
pub struct TSlotTable {
    pub bolt: f32,
    pub slots: u32,
    pub pitch: f32,
    pub length: f32,
}

impl TSlotTable {
    pub fn sample(rng: &mut Rng) -> Self {
        let (bolt, pitch) = *rng.choose(&[(12.0f32, 63.0f32), (12.0, 80.0), (16.0, 80.0), (16.0, 100.0), (20.0, 125.0)]);
        let slots = ((rng.range(&(0.25..0.6)) * 1000.0 / pitch) as u32).clamp(2, 7);
        Self { bolt, slots, pitch, length: (rng.range(&(0.3..0.65)) * 1000.0 / 10.0).round() * 10.0 }
    }

    pub fn width(&self) -> f32 {
        self.slots as f32 * self.pitch * MM
    }

    pub fn top(&self) -> f32 {
        let (_, _, _, h) = t_slot_profile(self.bolt);
        (h + 12.0 + 1.3 * h) * MM
    }

    pub fn slot_centers(&self) -> Vec<f32> {
        (0..self.slots).map(|k| (k as f32 + 0.5 - 0.5 * self.slots as f32) * self.pitch * MM).collect()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (a, b, c, h) = t_slot_profile(self.bolt);
        let (a, b, c, h) = (a * MM, b * MM, c * MM, h * MM);
        let (w, l) = (self.width(), self.length * MM);
        let top = self.top();
        let slab = top - (h + 12.0 * MM);
        let wall = (0.4 * h).max(12.0 * MM);
        let rib = 0.6 * wall;
        let x0 = -0.5 * w;
        let mut pts = vec![Vec2::new(x0, 0.0), Vec2::new(x0 + wall, 0.0), Vec2::new(x0 + wall, slab)];
        let centers = self.slot_centers();
        for (k, &cx) in centers.iter().enumerate() {
            if k > 0 {
                let land = 0.5 * (centers[k - 1] + cx);
                pts.extend([
                    Vec2::new(land - 0.5 * rib, slab),
                    Vec2::new(land - 0.5 * rib, 0.0),
                    Vec2::new(land + 0.5 * rib, 0.0),
                    Vec2::new(land + 0.5 * rib, slab),
                ]);
            }
        }
        pts.extend([Vec2::new(-x0 - wall, slab), Vec2::new(-x0 - wall, 0.0), Vec2::new(-x0, 0.0), Vec2::new(-x0, top)]);
        for &cx in centers.iter().rev() {
            let (neck, head) = (top - (h - c), top - h);
            pts.extend([
                Vec2::new(cx + 0.5 * a, top),
                Vec2::new(cx + 0.5 * a, neck),
                Vec2::new(cx + 0.5 * b, neck),
                Vec2::new(cx + 0.5 * b, head),
                Vec2::new(cx - 0.5 * b, head),
                Vec2::new(cx - 0.5 * b, neck),
                Vec2::new(cx - 0.5 * a, neck),
                Vec2::new(cx - 0.5 * a, top),
            ]);
        }
        pts.push(Vec2::new(x0, top));
        let body = prism(&pts, &[], -0.5 * l, 0.5 * l, 0.6 * MM);
        let mut ribs = Shape::new();
        let n_ribs = ((l / (2.0 * self.pitch * MM)) as u32).max(1);
        for k in 0..=n_ribs + 1 {
            let z = -0.5 * l + (l - wall) * k as f32 / (n_ribs + 1) as f32;
            let thick = if k == 0 || k == n_ribs + 1 { wall } else { rib };
            let z = if k == n_ribs + 1 { 0.5 * l - wall } else { z };
            ribs.append(&crate::mesh::cuboid(Vec3::new(x0 + 0.5 * wall, 0.0, z), Vec3::new(-x0 - 0.5 * wall, slab + 0.5 * MM, z + thick)));
        }
        let color = if rng.chance(0.5) { Vec3::new(0.2, 0.26, 0.24) } else { finish::machine_color(rng) };
        let (paint, ground) = (finish::paint(rng, color), finish::machined_cast_iron(rng, Grain::V));
        let mut part = Part::new(
            "t_slot_table",
            format!(
                "T-slot plate {}×{}, {} slots {} (DIN 650) on {}, EN-GJL-250",
                decimal(w / MM, 2),
                decimal(self.length, 2),
                self.slots,
                decimal(a / MM, 2),
                decimal(self.pitch, 2)
            ),
        );
        let painted = part.material(paint);
        let bright = part.material(ground);
        let in_slot = |p: Vec3| centers.iter().any(|&cx| (p.x - cx).abs() < 0.5 * b + 0.1 * MM) && p.y > top - h - 0.1 * MM;
        let faces = split_by(&body, |p, n| on_plane(p, n, Vec3::Y, top) || in_slot(p) || on_plane(p, n, Vec3::NEG_Y, 0.0));
        part.add_creased(painted, &faces.0, 20.0);
        part.add_creased(bright, &faces.1, 20.0);
        part.add(painted, &ribs);
        part.hull(hull::cuboid(Vec3::new(-0.5 * w, 0.0, -0.5 * l), Vec3::new(0.5 * w, top, 0.5 * l)));
        part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
        part
    }
}

pub(super) fn grid_plate(nx: usize, nz: usize, cell: f32, t: f32, holes: Vec<Option<GridHole>>) -> (Shape, Shape) {
    let edge = 1.5 * MM;
    let g = GridPlate { nx, nz, cell, margin: edge + 0.5 * MM, t, edge, holes }.build();
    (g.plate, g.bushings)
}

pub(super) fn grid_plate_size(nx: usize, nz: usize, cell: f32) -> Vec2 {
    Vec2::new(nx as f32, nz as f32) * cell + Vec2::splat(2.0 * (1.5 + 0.5) * MM)
}

pub fn fixture_plate(rng: &mut Rng) -> Part {
    FixturePlate::sample(rng).build(rng)
}

pub fn t_slot_table(rng: &mut Rng) -> Part {
    TSlotTable::sample(rng).build(rng)
}
