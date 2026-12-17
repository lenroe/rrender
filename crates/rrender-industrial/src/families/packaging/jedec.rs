use glam::{Vec2, Vec3};
use rrender_model::Rng;

use super::loft::{RoundRect, block, loft};
use crate::families::molded::{Color, Resin};
use crate::mesh::{Corner, Shape, offset, plate_xz, rounded};
use crate::metric::MM;
use crate::{Part, hull};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Seat {
    Flat,
    Ledge,
    Pedestal,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TrayPackage {
    pub name: &'static str,
    pub body: Vec2,
    pub span: Vec2,
    pub height: f32,
    pub standoff: f32,
    pub seat: Seat,
}

#[allow(clippy::too_many_arguments)]
const fn package(name: &'static str, bx: f32, bz: f32, sx: f32, sz: f32, height: f32, standoff: f32, seat: Seat) -> TrayPackage {
    TrayPackage {
        name,
        body: Vec2::new(bx * MM, bz * MM),
        span: Vec2::new(sx * MM, sz * MM),
        height: height * MM,
        standoff: standoff * MM,
        seat,
    }
}

pub const TRAY_PACKAGES: &[TrayPackage] = &[
    package("QFN-16 3×3 (MO-220)", 3.0, 3.0, 3.0, 3.0, 0.9, 0.0, Seat::Flat),
    package("QFN-24 4×4 (MO-220)", 4.0, 4.0, 4.0, 4.0, 0.9, 0.0, Seat::Flat),
    package("QFN-32 5×5 (MO-220)", 5.0, 5.0, 5.0, 5.0, 0.9, 0.0, Seat::Flat),
    package("QFN-40 6×6 (MO-220)", 6.0, 6.0, 6.0, 6.0, 0.9, 0.0, Seat::Flat),
    package("QFN-48 7×7 (MO-220)", 7.0, 7.0, 7.0, 7.0, 0.9, 0.0, Seat::Flat),
    package("QFN-64 9×9 (MO-220)", 9.0, 9.0, 9.0, 9.0, 0.9, 0.0, Seat::Flat),
    package("LQFP-48 7×7 (MS-026)", 7.0, 7.0, 9.0, 9.0, 1.6, 0.1, Seat::Pedestal),
    package("LQFP-64 10×10 (MS-026)", 10.0, 10.0, 12.0, 12.0, 1.6, 0.1, Seat::Pedestal),
    package("LQFP-100 14×14 (MS-026)", 14.0, 14.0, 16.0, 16.0, 1.6, 0.1, Seat::Pedestal),
    package("LQFP-144 20×20 (MS-026)", 20.0, 20.0, 22.0, 22.0, 1.6, 0.1, Seat::Pedestal),
    package("LQFP-176 24×24 (MS-026)", 24.0, 24.0, 26.0, 26.0, 1.6, 0.1, Seat::Pedestal),
    package("TQFP-44 10×10 (MS-026)", 10.0, 10.0, 12.0, 12.0, 1.2, 0.1, Seat::Pedestal),
    package("PQFP-100 14×20 (MS-022)", 20.0, 14.0, 23.2, 17.2, 3.4, 0.25, Seat::Pedestal),
    package("PQFP-208 28×28 (MS-022)", 28.0, 28.0, 30.6, 30.6, 3.7, 0.25, Seat::Pedestal),
    package("TSOP-48 12×20 (MO-142)", 18.4, 12.0, 20.0, 12.0, 1.2, 0.1, Seat::Pedestal),
    package("TSOP-54 10×22 (MS-024)", 22.2, 10.2, 22.2, 11.8, 1.2, 0.1, Seat::Pedestal),
    package("BGA-64 8×8 (MO-216)", 8.0, 8.0, 8.0, 8.0, 1.2, 0.3, Seat::Ledge),
    package("BGA-144 10×10 (MO-216)", 10.0, 10.0, 10.0, 10.0, 1.4, 0.35, Seat::Ledge),
    package("BGA-196 12×12 (MO-216)", 12.0, 12.0, 12.0, 12.0, 1.5, 0.4, Seat::Ledge),
    package("BGA-256 17×17 (MO-192)", 17.0, 17.0, 17.0, 17.0, 1.8, 0.45, Seat::Ledge),
    package("BGA-484 23×23 (MO-192)", 23.0, 23.0, 23.0, 23.0, 2.3, 0.5, Seat::Ledge),
    package("BGA-676 27×27 (MO-192)", 27.0, 27.0, 27.0, 27.0, 2.4, 0.6, Seat::Ledge),
    package("BGA-1156 35×35 (MO-192)", 35.0, 35.0, 35.0, 35.0, 2.6, 0.6, Seat::Ledge),
    package("PLCC-28 (MS-018)", 11.5, 11.5, 12.4, 12.4, 4.4, 0.0, Seat::Flat),
    package("PLCC-44 (MS-018)", 16.6, 16.6, 17.5, 17.5, 4.4, 0.0, Seat::Flat),
    package("PLCC-84 (MS-018)", 29.3, 29.3, 30.2, 30.2, 4.6, 0.0, Seat::Flat),
];

impl TrayPackage {
    pub fn turned(self) -> Self {
        Self { body: Vec2::new(self.body.y, self.body.x), span: Vec2::new(self.span.y, self.span.x), ..self }
    }

    pub fn above_seat(&self) -> f32 {
        match self.seat {
            Seat::Flat => self.height,
            Seat::Ledge | Seat::Pedestal => self.height - self.standoff,
        }
    }

    pub fn under_seat(&self) -> f32 {
        match self.seat {
            Seat::Flat => 0.0,
            Seat::Ledge => self.standoff + 0.35 * MM,
            Seat::Pedestal => self.standoff + 0.5 * MM,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct JedecTray {
    pub package: TrayPackage,
    pub matrix: (u32, u32),
    pub pitch: Vec2,
    pub height: f32,
    pub step: f32,
    pub recess: f32,
    pub depth: f32,
    pub clearance: f32,
    pub resin: Resin,
    pub rating: u32,
    pub windows: bool,
}

impl JedecTray {
    pub const LENGTH: f32 = 322.6 * MM;
    pub const WIDTH: f32 = 135.9 * MM;
    pub const THIN: f32 = 7.62 * MM;
    pub const THICK: f32 = 12.19 * MM;
    pub const PLAY: f32 = 0.2 * MM;
    const WEB: f32 = 0.8 * MM;

    pub fn sample(rng: &mut Rng) -> Self {
        let package = *rng.choose(TRAY_PACKAGES);
        Self::for_package(package, rng)
    }

    pub fn for_package(package: TrayPackage, rng: &mut Rng) -> Self {
        let clearance = rng.range(&(0.15..0.35)) * MM;
        let field = Vec2::new(Self::LENGTH - 2.0 * rng.range(&(9.5..13.0)) * MM, Self::WIDTH - 2.0 * rng.range(&(6.0..7.5)) * MM);
        let land = (rng.range(&(1.0..1.4)) + 0.04 * package.span.max_element() / MM) * MM;
        let fit = |p: &TrayPackage| {
            let min = p.span + Vec2::splat(2.0 * clearance + 2.0 * land);
            let (cols, rows) = ((field.x / min.x) as u32, (field.y / min.y) as u32);
            (cols.max(1), rows.max(1), min)
        };
        let turned = package.turned();
        let (a, b) = (fit(&package), fit(&turned));
        let (package, (cols, rows, min)) = if b.0 * b.1 > a.0 * a.1 { (turned, b) } else { (package, a) };
        let pitch = (field / Vec2::new(cols as f32, rows as f32)).min(min * 1.3);
        let step = rng.range(&(0.9..1.4)) * MM;
        let needed = package.above_seat() + package.under_seat() + Self::PLAY + Self::WEB + step;
        let height = if needed <= Self::THIN { Self::THIN } else { Self::THICK };
        let recess = rng.range(&(0.15..0.45)) * MM;
        let below = rng.range(&(-0.2..0.6)) * MM;
        let below = below.min(step + Self::PLAY - recess - 0.2 * MM);
        let depth = package.above_seat() + below;
        let (name, color, rating) = match rng.below(10) {
            0..=5 => ("MPPO", Color { name: "black", rgb: Vec3::splat(rng.range(&(0.018..0.035))), translucent: false }, 150),
            6 => ("PES", Color { name: "black", rgb: Vec3::splat(0.025), translucent: false }, 180),
            7 => ("MPPO", Color { name: "blue", rgb: Vec3::new(0.03, 0.06, 0.18), translucent: false }, 150),
            8 => ("MPPO", Color { name: "dark gray", rgb: Vec3::splat(0.08), translucent: false }, 135),
            _ => ("ABS", Color { name: "black", rgb: Vec3::splat(0.03), translucent: false }, 60),
        };
        let resin = Resin { name, color, filled: true };
        Self { package, matrix: (cols, rows), pitch, height, step, recess, depth, clearance, resin, rating, windows: rng.chance(0.35) }
    }

    pub fn pocket(&self) -> Vec2 {
        self.package.span + Vec2::splat(2.0 * self.clearance)
    }

    pub fn field(&self) -> Vec2 {
        self.pitch * Vec2::new(self.matrix.0 as f32, self.matrix.1 as f32)
    }

    pub fn land(&self) -> f32 {
        self.height - self.recess
    }

    pub fn seat(&self) -> f32 {
        self.land() - self.depth
    }

    pub fn stack_pitch(&self) -> f32 {
        self.height - self.step
    }

    pub fn hold_down(&self) -> f32 {
        self.seat() + self.package.above_seat() + Self::PLAY - self.stack_pitch()
    }

    pub fn pockets(&self) -> Vec<Vec3> {
        let (cols, rows) = self.matrix;
        let corner = -0.5 * self.field() + 0.5 * self.pitch;
        let y = match self.package.seat {
            Seat::Flat => self.seat(),
            Seat::Ledge | Seat::Pedestal => self.seat() - self.package.standoff,
        };
        (0..cols)
            .flat_map(|c| (0..rows).map(move |r| (c, r)))
            .map(|(c, r)| {
                let p = corner + self.pitch * Vec2::new(c as f32, r as f32);
                Vec3::new(p.x, y, p.y)
            })
            .collect()
    }

    fn outline(&self, corner: f32, chamfer: f32, notches: Option<(f32, f32, f32)>) -> Vec<Vec2> {
        let (x, z) = (0.5 * Self::LENGTH, 0.5 * Self::WIDTH);
        let mut points = vec![Vec2::new(-x, -z + chamfer), Vec2::new(-x + chamfer, -z)];
        let mut corners = vec![Corner::Fillet(0.6 * MM), Corner::Fillet(0.6 * MM)];
        let side = |points: &mut Vec<Vec2>, corners: &mut Vec<Corner>, z: f32, sign: f32| {
            if let Some((at, width, depth)) = notches {
                for c in [-sign * at, sign * at] {
                    let (a, b) = (c - sign * 0.5 * width, c + sign * 0.5 * width);
                    let inward = -z.signum() * depth;
                    points.extend([Vec2::new(a, z), Vec2::new(a, z + inward), Vec2::new(b, z + inward), Vec2::new(b, z)]);
                    corners.extend([
                        Corner::Fillet(0.3 * MM),
                        Corner::Fillet(0.4 * MM),
                        Corner::Fillet(0.4 * MM),
                        Corner::Fillet(0.3 * MM),
                    ]);
                }
            }
        };
        side(&mut points, &mut corners, -z, 1.0);
        points.extend([Vec2::new(x, -z), Vec2::new(x, z)]);
        corners.extend([Corner::Fillet(corner); 2]);
        side(&mut points, &mut corners, z, -1.0);
        points.push(Vec2::new(-x, z));
        corners.push(Corner::Fillet(corner));
        rounded(&points, &corners, true)
    }

    fn cell(&self, rng: &mut Rng, rib: f32) -> Shape {
        let pkg = self.package;
        let pocket = self.pocket();
        let land = self.land();
        let seat = self.seat();
        let floor = seat - pkg.under_seat();
        let hold = self.hold_down();
        let margin = 0.5 * (self.pitch - pocket).min_element();
        let arc = if pocket.max_element() < 8.0 * MM {
            2
        } else if pocket.max_element() < 20.0 * MM {
            3
        } else {
            4
        };
        let lead_in = (rng.range(&(0.3..0.7)) * MM).min(0.4 * margin).min(0.4 * self.depth);
        let draft = rng.range(&(1.0f32..3.0)).to_radians().tan();
        let radius = (0.06 * pocket.min_element()).clamp(0.3 * MM, 1.2 * MM);
        let border = RoundRect::new(Vec2::ZERO, self.pitch, 0.0);
        let p = RoundRect::new(Vec2::ZERO, pocket, radius).corner(2, (0.12 * pocket.min_element()).clamp(0.8 * MM, 3.0 * MM));
        let mut top = vec![(border, land), (p.inset(-lead_in), land), (p, land - lead_in)];
        let wall = |bottom: f32| p.inset((land - lead_in - bottom) * draft);
        let inner = match pkg.seat {
            Seat::Flat => {
                top.push((wall(seat), seat));
                (wall(seat), seat)
            }
            Seat::Ledge => {
                let ledge = wall(seat).inset(rng.range(&(0.5..0.9)) * MM);
                top.extend([(wall(seat), seat), (ledge, seat), (ledge.inset(0.05 * MM), floor)]);
                (ledge.inset(0.05 * MM), floor)
            }
            Seat::Pedestal => {
                let pedestal = RoundRect::new(Vec2::ZERO, pkg.body - Vec2::splat(2.0 * rng.range(&(0.4..1.0)) * MM), radius);
                top.extend([(wall(floor), floor), (pedestal.inset(-0.1 * MM), floor), (pedestal, seat)]);
                (pedestal, seat)
            }
        };
        let boss = RoundRect::new(Vec2::ZERO, pkg.body - Vec2::splat(2.0 * rng.range(&(0.6..1.5)) * MM), radius);
        let ceiling = floor - Self::WEB;
        let mut bottom = vec![(border, rib)];
        if ceiling > rib + 0.5 * MM {
            let cb = (0.4 * MM).min(0.3 * (ceiling - rib));
            bottom.extend([
                (p.inset(-cb), rib),
                (p, rib + cb),
                (p.inset((ceiling - rib) * draft), ceiling),
                (boss.inset(-0.1 * MM), ceiling),
            ]);
        } else {
            bottom.push((boss.inset(-0.1 * MM), rib));
        }
        bottom.push((boss, hold));
        let mut s = Shape::new();
        if self.windows {
            let size = (inner.0.size().min(boss.size()) * rng.range(&(0.35..0.6))).max(Vec2::splat(1.0 * MM));
            let window = RoundRect::new(Vec2::ZERO, size, (0.2 * size.min_element()).min(1.5 * MM));
            top.extend([(window, inner.1), (window, hold)]);
            top.extend(bottom.into_iter().rev());
            s.append(&loft(&top, arc));
        } else {
            top.push((RoundRect::point(Vec2::ZERO), inner.1));
            s.append(&loft(&top, arc));
            bottom.push((RoundRect::point(Vec2::ZERO), hold));
            bottom.reverse();
            s.append(&loft(&bottom, arc));
        }
        s
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let h = self.height;
        let (cols, rows) = self.matrix;
        let field = RoundRect::new(Vec2::ZERO, self.field(), 0.0);
        let wall = rng.range(&(1.0..1.2)) * MM;
        let shoulder = rng.range(&(2.0..2.8)) * MM;
        let inner_wall = rng.range(&(1.0..1.2)) * MM;
        let rib = self.step + 0.05 * MM;
        let corner = rng.range(&(1.5..3.0)) * MM;
        let chamfer = rng.range(&(4.0..7.0)) * MM;
        let notches = rng
            .chance(0.7)
            .then(|| (rng.range(&(0.25..0.38)) * Self::LENGTH, rng.range(&(8.0..16.0)) * MM, (shoulder - wall - 0.3 * MM).max(0.4 * MM)));
        let outline = self.outline(corner, chamfer, notches);
        let plain = self.outline(corner, chamfer, None);

        let mut s = Shape::new();
        let cell = self.cell(rng, rib);
        let first = -0.5 * self.field() + 0.5 * self.pitch;
        for c in 0..cols {
            for r in 0..rows {
                let at = first + self.pitch * Vec2::new(c as f32, r as f32);
                s.append_at(&cell, glam::Affine3A::from_translation(Vec3::new(at.x, 0.0, at.y)));
            }
        }
        s.append(&loft(&[(field, rib), (field, self.land())], 1));
        let overlap = 0.3 * MM;
        let field_hole = field.inset(overlap).points(0);
        s.append(&plate_xz(&outline, &[offset(&outline, -wall)], 0.0, h - self.step, 0.0));
        s.append(&plate_xz(
            &offset(&outline, -0.5 * wall),
            &[offset(&plain, -(shoulder + 0.5 * wall))],
            h - self.step - wall,
            h - self.step,
            0.0,
        ));
        s.append(&plate_xz(&offset(&plain, -shoulder), &[offset(&plain, -(shoulder + wall))], self.step, h - 0.3 * wall, 0.0));
        s.append(&plate_xz(&offset(&plain, -shoulder), std::slice::from_ref(&field_hole), h - wall, h, 0.0));
        s.append(&plate_xz(&field.inset(-inner_wall).points(0), &[field_hole], self.step, h - 0.3 * wall, 0.0));
        let inside = 0.5 * Self::LENGTH - shoulder - 0.5 * wall;
        let ribs = rng.count(&(3..7));
        let span = field.half.y - 2.0 * MM;
        for side in [-1.0f32, 1.0] {
            let (x0, x1) = (field.half.x + 0.5 * inner_wall, inside);
            if x1 - x0 < 1.0 * MM {
                continue;
            }
            for k in 0..ribs {
                let z = -span + 2.0 * span * (k as f32 + 0.5) / ribs as f32;
                let (a, b) = (side * x0, side * x1);
                s.append(&block(
                    Vec2::new(a.min(b), z - 0.5 * wall),
                    Vec2::new(a.max(b), z + 0.5 * wall),
                    self.step + 0.3 * MM,
                    h - 0.3 * wall,
                ));
            }
        }
        let end = 0.5 * Self::LENGTH - shoulder;
        let zone = (end - field.half.x - inner_wall).max(2.0 * MM);
        let tip = Vec2::new(-end + 0.25 * zone, -0.5 * Self::WIDTH + chamfer + 2.0 * MM);
        let size = (0.5 * zone).min(4.0 * MM);
        let arrow = [tip, tip + Vec2::new(size, 0.3 * size), tip + Vec2::new(0.3 * size, size)];
        s.append(&plate_xz(&arrow, &[], h - 0.1 * MM, h + 0.15 * MM, 0.0));

        let pkg = self.package;
        let mut part = Part::new(
            "jedec_tray",
            format!(
                "JEDEC tray {}, {}×{} ({}), {} {}, {} °C{}",
                pkg.name,
                cols,
                rows,
                cols * rows,
                self.resin.designation(),
                if h > Self::THIN { "thick" } else { "7.62 mm" },
                self.rating,
                if self.windows { ", vented" } else { "" },
            ),
        );
        let m = part.material(self.resin.textured(rng));
        part.add(m, &s);
        let (x, z) = (0.5 * Self::LENGTH, 0.5 * Self::WIDTH);
        let f = field.half;
        part.hulls([
            hull::cuboid(Vec3::new(-x, 0.0, -z), Vec3::new(x, h, -f.y)),
            hull::cuboid(Vec3::new(-x, 0.0, f.y), Vec3::new(x, h, z)),
            hull::cuboid(Vec3::new(-x, 0.0, -f.y), Vec3::new(-f.x, h, f.y)),
            hull::cuboid(Vec3::new(f.x, 0.0, -f.y), Vec3::new(x, h, f.y)),
            hull::cuboid(Vec3::new(-f.x, self.hold_down().min(rib), -f.y), Vec3::new(f.x, self.seat() - pkg.under_seat(), f.y)),
        ]);
        part
    }
}

pub fn jedec_tray(rng: &mut Rng) -> Part {
    JedecTray::sample(rng).build(rng)
}
