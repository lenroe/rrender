use glam::{Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::Finish;
use crate::mesh::{Corner, LAY_FLAT, Shape, grid, rounded, rounded_rect, triangulate};
use crate::metric::MM;
use crate::{Part, hull};

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TrayStyle {
    Compartments,
    Blister,
    Matrix,
}

#[derive(Clone, Copy, Debug)]
pub struct Pocket {
    pub center: Vec3,
    pub floor: Vec2,
    pub opening: Vec2,
    pub depth: f32,
}

#[derive(Clone, Debug)]
pub struct Tray {
    pub style: TrayStyle,
    pub columns: u32,
    pub rows: u32,
    pub pitch: Vec2,
    pub pocket: Vec2,
    pub corner: f32,
    pub depth: f32,
    pub floor: f32,
    pub rim: Vec2,
    pub draft: f32,
    pub divider_drop: f32,
    pub finish: Finish,
}

const JEDEC: (f32, f32, f32) = (322.6, 135.9, 7.62);

impl Tray {
    pub fn sample(rng: &mut Rng) -> Self {
        match rng.below(3) {
            0 => Self::sample_style(TrayStyle::Compartments, rng),
            1 => Self::sample_style(TrayStyle::Blister, rng),
            _ => Self::sample_style(TrayStyle::Matrix, rng),
        }
    }

    pub fn sample_style(style: TrayStyle, rng: &mut Rng) -> Self {
        match style {
            TrayStyle::Compartments => {
                let (columns, rows) = (rng.count(&(2..7)), rng.count(&(2..6)));
                let pocket = Vec2::new(rng.range(&(25.0..60.0)), rng.range(&(25.0..60.0))) * MM;
                Self::compartments(columns, rows, pocket, rng.range(&(25.0..60.0)) * MM, rng)
            }
            TrayStyle::Blister => {
                let (columns, rows) = (rng.count(&(2..9)), rng.count(&(2..7)));
                let side = rng.range(&(10.0..40.0));
                let pocket = if rng.chance(0.5) { Vec2::splat(side) } else { Vec2::new(side, side * rng.range(&(0.5..1.5))) } * MM;
                let depth = (side * rng.range(&(0.3..0.8))).clamp(5.0, 25.0) * MM;
                Self::blister(columns, rows, pocket, depth, rng)
            }
            TrayStyle::Matrix => Self::matrix(*rng.choose(&[7.0, 10.0, 12.0, 14.0, 17.0, 20.0, 24.0, 28.0, 32.0]) * MM, rng),
        }
    }

    pub fn compartments(columns: u32, rows: u32, pocket: Vec2, depth: f32, rng: &mut Rng) -> Self {
        let divider = rng.range(&(1.5..2.5)) * MM;
        let wall = rng.range(&(2.0..3.5)) * MM;
        let divider_drop = if rng.chance(0.5) { rng.range(&(0.1..0.3)) * depth } else { 0.0 };
        let (name, color) = *rng.choose(&[
            ("PP blue", Vec3::new(0.03, 0.12, 0.45)),
            ("PP blue", Vec3::new(0.03, 0.12, 0.45)),
            ("PP black", Vec3::splat(0.025)),
            ("PP gray", Vec3::new(0.3, 0.31, 0.32)),
            ("PP red", Vec3::new(0.55, 0.04, 0.03)),
            ("PP yellow", Vec3::new(0.85, 0.6, 0.03)),
            ("PP natural", Vec3::new(0.72, 0.7, 0.62)),
        ]);
        Self {
            style: TrayStyle::Compartments,
            columns,
            rows,
            pitch: pocket + Vec2::splat(divider),
            pocket,
            corner: rng.range(&(1.0..3.0)) * MM,
            depth,
            floor: rng.range(&(1.5..2.5)) * MM,
            rim: Vec2::splat(wall - 0.5 * divider),
            draft: rng.range(&(0.01..0.03)),
            divider_drop,
            finish: Finish { name, material: Material::plastic(color, rng.range(&(0.3..0.55))) },
        }
    }

    pub fn blister(columns: u32, rows: u32, pocket: Vec2, depth: f32, rng: &mut Rng) -> Self {
        let sheet = rng.range(&(0.4..1.0)) * MM;
        let land = rng.range(&(3.0..8.0)) * MM;
        let finish = match rng.below(6) {
            0..=2 => Finish {
                name: "PET clear",
                material: Material { transmission: 1.0, ior: 1.57, ..Material::plastic(Vec3::new(0.95, 0.96, 0.96), 0.03) },
            },
            3 => Finish { name: "PS black conductive", material: Material::plastic(Vec3::splat(0.02), rng.range(&(0.3..0.5))) },
            4 => Finish { name: "PS white", material: Material::plastic(Vec3::new(0.8, 0.8, 0.78), rng.range(&(0.2..0.4))) },
            _ => Finish {
                name: "PET tinted",
                material: Material { transmission: 1.0, ior: 1.57, ..Material::plastic(Vec3::new(0.65, 0.75, 0.9), 0.04) },
            },
        };
        Self {
            style: TrayStyle::Blister,
            columns,
            rows,
            pitch: pocket + Vec2::splat(2.0 * sheet + land),
            pocket,
            corner: rng.range(&(1.5..4.0)) * MM,
            depth,
            floor: sheet,
            rim: Vec2::splat(rng.range(&(8.0..15.0)) * MM),
            draft: rng.range(&(0.08..0.2)),
            divider_drop: 0.0,
            finish,
        }
    }

    pub fn matrix(pocket: f32, rng: &mut Rng) -> Self {
        let pitch = pocket + rng.range(&(2.0..4.0)) * MM;
        let size = Vec2::new(JEDEC.0, JEDEC.1) * MM;
        let min_rim = 8.0 * MM;
        let columns = ((size.x - 2.0 * min_rim) / pitch).floor().max(1.0) as u32;
        let rows = ((size.y - 2.0 * min_rim) / pitch).floor().max(1.0) as u32;
        let rim = 0.5 * (size - Vec2::new(columns as f32, rows as f32) * pitch);
        let depth = (0.25 * pocket).clamp(2.0 * MM, 5.0 * MM);
        let (name, color) = *rng.choose(&[
            ("MPPO black", Vec3::splat(0.02)),
            ("MPPO black", Vec3::splat(0.02)),
            ("MPPO black", Vec3::splat(0.02)),
            ("PES blue", Vec3::new(0.05, 0.12, 0.35)),
            ("PS gray", Vec3::new(0.3, 0.31, 0.32)),
            ("ABS beige", Vec3::new(0.62, 0.55, 0.42)),
        ]);
        Self {
            style: TrayStyle::Matrix,
            columns,
            rows,
            pitch: Vec2::splat(pitch),
            pocket: Vec2::splat(pocket),
            corner: 0.5 * MM,
            depth,
            floor: JEDEC.2 * MM - depth,
            rim,
            draft: 0.02,
            divider_drop: 0.0,
            finish: Finish { name, material: Material::plastic(color, rng.range(&(0.4..0.6))) },
        }
    }

    pub fn size(&self) -> Vec2 {
        Vec2::new(self.columns as f32, self.rows as f32) * self.pitch + 2.0 * self.rim
    }

    pub fn height(&self) -> f32 {
        self.floor + self.depth
    }

    fn centers(&self) -> Vec<Vec2> {
        let half = 0.5 * (Vec2::new(self.columns as f32, self.rows as f32) - Vec2::ONE) * self.pitch;
        (0..self.rows)
            .flat_map(|j| (0..self.columns).map(move |i| Vec2::new(i as f32, j as f32)))
            .map(|ij| ij * self.pitch - half)
            .collect()
    }

    fn pocket_depth(&self) -> f32 {
        self.depth - self.divider_drop
    }

    fn floor_size(&self) -> Vec2 {
        (self.pocket - Vec2::splat(2.0 * self.draft * self.pocket_depth())).max(Vec2::splat(MM))
    }

    pub fn pockets(&self) -> Vec<Pocket> {
        let (floor, opening, depth) = (self.floor_size(), self.pocket, self.pocket_depth());
        self.centers().into_iter().map(|c| Pocket { center: Vec3::new(c.x, self.floor, -c.y), floor, opening, depth }).collect()
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let size = self.size();
        let (h, t) = (self.height(), self.floor);
        let name = match self.style {
            TrayStyle::Compartments => format!(
                "Compartment box {}×{}, {:.0}×{:.0}×{:.0}, {}",
                self.columns,
                self.rows,
                size.x / MM,
                size.y / MM,
                h / MM,
                self.finish.name
            ),
            TrayStyle::Blister => format!(
                "Blister tray {}×{} pockets {:.0}×{:.0}×{:.0}, {}",
                self.columns,
                self.rows,
                self.pocket.x / MM,
                self.pocket.y / MM,
                self.depth / MM,
                self.finish.name
            ),
            TrayStyle::Matrix => {
                format!("JEDEC matrix tray {}×{}, pocket {:.1} mm, {}", self.columns, self.rows, self.pocket.x / MM, self.finish.name)
            }
        };
        let mut part = Part::new("tray", name);
        let m = part.material(self.finish.material.clone());
        let outline = self.outline();
        let edge = self.grid_edge();
        let centers = self.centers();
        let at = |size: Vec2, r: f32| -> Vec<Vec<Vec2>> { centers.iter().map(|&c| pocket_loop(c, size, r)).collect() };
        let (top, bottom) = (at(self.pocket, self.corner), at(self.floor_size(), self.corner));
        let mut s = Shape::new();
        match self.style {
            TrayStyle::Compartments | TrayStyle::Matrix => {
                let dividers = h - self.divider_drop;
                face(&mut s, &outline, &[], 0.0, false);
                wall(&mut s, &[(outline.clone(), 0.0), (outline.clone(), h)]);
                face(&mut s, &outline, &[reversed(&edge)], h, true);
                if self.divider_drop > 0.0 {
                    wall(&mut s, &[(reversed(&edge), dividers), (reversed(&edge), h)]);
                }
                self.cells(&mut s, &top, dividers, true);
                for (hi, lo) in top.iter().zip(&bottom) {
                    wall(&mut s, &[(reversed(lo), t), (reversed(hi), dividers)]);
                    face(&mut s, lo, &[], t, true);
                }
            }
            TrayStyle::Blister => {
                let grow = Vec2::splat(2.0 * t);
                let (outer_top, outer_bottom) = (at(self.pocket + grow, self.corner + t), at(self.floor_size() + grow, self.corner + t));
                wall(&mut s, &[(outline.clone(), h - t), (outline.clone(), h)]);
                face(&mut s, &outline, &[reversed(&edge)], h, true);
                self.cells(&mut s, &top, h, true);
                face(&mut s, &outline, &[reversed(&edge)], h - t, false);
                self.cells(&mut s, &outer_top, h - t, false);
                for k in 0..top.len() {
                    wall(&mut s, &[(reversed(&bottom[k]), t), (reversed(&top[k]), h)]);
                    face(&mut s, &bottom[k], &[], t, true);
                    wall(&mut s, &[(outer_bottom[k].clone(), 0.0), (outer_top[k].clone(), h - t)]);
                    face(&mut s, &outer_bottom[k], &[], 0.0, false);
                }
            }
        }
        let upright = LAY_FLAT;
        part.add(m, &s.transformed(upright));
        self.hulls(&mut part);
        let square =
            self.columns == self.rows && self.pitch.x == self.pitch.y && self.pocket.x == self.pocket.y && self.rim.x == self.rim.y;
        part.symmetry(match self.style {
            TrayStyle::Matrix => Symmetry::none(),
            _ => Symmetry::cyclic(Vec3::Y, if square { 4 } else { 2 }),
        });
        part
    }

    fn outline(&self) -> Vec<Vec2> {
        let half = 0.5 * self.size();
        let pts = [Vec2::new(-half.x, -half.y), Vec2::new(half.x, -half.y), half, Vec2::new(-half.x, half.y)];
        let r = match self.style {
            TrayStyle::Compartments => {
                let rim = self.rim.min_element();
                Corner::Fillet((self.corner + rim).min(2.5 * rim).min(8.0 * MM))
            }
            TrayStyle::Blister => Corner::Fillet(0.6 * self.rim.min_element()),
            TrayStyle::Matrix => Corner::Fillet(1.5 * MM),
        };
        let first = if self.style == TrayStyle::Matrix { Corner::Chamfer(0.6 * self.rim.min_element()) } else { r };
        rounded(&pts, &[first, r, r, r], true)
    }

    fn grid_edge(&self) -> Vec<Vec2> {
        let (n, m) = (self.columns as i32, self.rows as i32);
        let half = 0.5 * Vec2::new(n as f32, m as f32) * self.pitch;
        let p = |i: i32, j: i32| Vec2::new(i as f32, j as f32) * self.pitch - half;
        let mut out: Vec<Vec2> = (0..n).map(|i| p(i, 0)).collect();
        out.extend((0..m).map(|j| p(n, j)));
        out.extend((1..=n).rev().map(|i| p(i, m)));
        out.extend((1..=m).rev().map(|j| p(0, j)));
        out
    }

    fn cells(&self, s: &mut Shape, loops: &[Vec<Vec2>], z: f32, up: bool) {
        for (c, lp) in self.centers().into_iter().zip(loops) {
            let half = 0.5 * self.pitch;
            let cell = [c - half, Vec2::new(c.x + half.x, c.y - half.y), c + half, Vec2::new(c.x - half.x, c.y + half.y)];
            face(s, &cell, &[reversed(lp)], z, up);
        }
    }

    fn hulls(&self, part: &mut Part) {
        let size = self.size();
        let half = 0.5 * size;
        let h = self.height();
        let to3 = |x0: f32, y0: f32, x1: f32, y1: f32, top: f32| hull::cuboid(Vec3::new(x0, 0.0, -y1), Vec3::new(x1, top, -y0));
        part.hull(to3(-half.x, -half.y, half.x, half.y, self.floor));
        let grid_half = half - self.rim;
        let between = self.pitch - self.pocket;
        let inner_top = h - self.divider_drop;
        for i in 0..=self.columns {
            let x = -grid_half.x + i as f32 * self.pitch.x;
            let (x0, x1, top) = match i {
                0 => (-half.x, x + 0.5 * between.x, h),
                i if i == self.columns => (x - 0.5 * between.x, half.x, h),
                _ => (x - 0.5 * between.x, x + 0.5 * between.x, inner_top),
            };
            part.hull(to3(x0, -half.y, x1, half.y, top));
        }
        for j in 0..=self.rows {
            let y = -grid_half.y + j as f32 * self.pitch.y;
            let (y0, y1, top) = match j {
                0 => (-half.y, y + 0.5 * between.y, h),
                j if j == self.rows => (y - 0.5 * between.y, half.y, h),
                _ => (y - 0.5 * between.y, y + 0.5 * between.y, inner_top),
            };
            part.hull(to3(-half.x, y0, half.x, y1, top));
        }
    }
}

fn pocket_loop(c: Vec2, size: Vec2, r: f32) -> Vec<Vec2> {
    rounded_rect(size, r.clamp(0.05 * MM, 0.45 * size.min_element())).into_iter().map(|p| p + c).collect()
}

fn reversed(lp: &[Vec2]) -> Vec<Vec2> {
    lp.iter().rev().copied().collect()
}

fn wall(s: &mut Shape, loops: &[(Vec<Vec2>, f32)]) {
    let rows: Vec<Vec<Vec3>> = loops.iter().map(|(lp, z)| lp.iter().map(|p| p.extend(*z)).collect()).collect();
    s.append(&grid(&rows, true).flipped());
}

fn face(s: &mut Shape, outer: &[Vec2], holes: &[Vec<Vec2>], z: f32, up: bool) {
    let (points, tris) = triangulate(outer, holes);
    s.face(points.iter().map(|p| (p.extend(z), *p)), &tris, up);
}
