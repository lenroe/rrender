use std::f32::consts::FRAC_PI_2;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use crate::families::housings::build::{Frame, Sheet};
use crate::hull::{self, Hull};
use crate::mesh::{circle_at, cylinder, plate_xz, rect, rounded_rect};
use crate::metric::MM;
use crate::{Part, finish};

#[derive(Clone, Debug)]
pub struct SteelCabinet {
    pub width: f32,
    pub height: f32,
    pub depth: f32,
    pub door_depth: f32,
    pub sheet: f32,
    pub flange: f32,
    pub hinge_left: bool,
    pub paint: Material,
    pub color_name: &'static str,
}

const GAP: f32 = 1.5 * MM;

impl SteelCabinet {
    pub fn new(width: f32, height: f32, depth: f32, rng: &mut Rng) -> Self {
        let (color_name, color) = match rng.below(10) {
            0..=5 => ("RAL 7035", Vec3::new(0.6, 0.62, 0.6)),
            6 => ("RAL 7032", Vec3::new(0.46, 0.43, 0.36)),
            7 => ("RAL 7016", Vec3::new(0.045, 0.05, 0.056)),
            8 => ("RAL 9005", Vec3::splat(0.018)),
            _ => ("RAL 5015", Vec3::new(0.02, 0.17, 0.45)),
        };
        let shade = rng.range(&(0.95..1.04));
        let mut paint = Material::plastic(color * shade, rng.range(&(0.3..0.55)));
        if rng.chance(0.3) {
            paint = paint.clearcoat(rng.range(&(0.2..0.4)), rng.range(&(0.1..0.25)));
        }
        Self {
            width,
            height,
            depth,
            door_depth: rng.range(&(18.0..25.0)) * MM,
            sheet: if width.max(height) > 450.0 * MM { 2.0 * MM } else { 1.5 * MM },
            flange: rng.range(&(14.0..20.0)) * MM,
            hinge_left: rng.chance(0.65),
            paint,
            color_name,
        }
    }

    fn radius(&self) -> f32 {
        self.sheet
    }

    pub fn front(&self) -> f32 {
        self.depth + GAP + self.door_depth
    }

    pub fn hinge(&self) -> (Vec3, Vec3) {
        let s = if self.hinge_left { -1.0 } else { 1.0 };
        (Vec3::new(s * (0.5 * self.width + 4.0 * MM), 0.0, self.depth + 0.5 * GAP), Vec3::Y)
    }

    pub fn door_opening(&self) -> std::ops::Range<f32> {
        if self.hinge_left { -2.3..0.0 } else { 0.0..2.3 }
    }

    pub fn studs(&self, plate: Vec2, inset: f32) -> ([Vec3; 4], f32) {
        let (x, y) = (0.5 * plate.x - inset, 0.5 * plate.y - inset);
        ([Vec3::new(-x, -y, 0.0), Vec3::new(x, -y, 0.0), Vec3::new(x, y, 0.0), Vec3::new(-x, y, 0.0)], self.plate_z())
    }

    pub fn plate_z(&self) -> f32 {
        self.sheet + 10.0 * MM + self.plate_thickness()
    }

    pub fn plate_thickness(&self) -> f32 {
        if self.width.max(self.height) > 450.0 * MM { 3.0 * MM } else { 2.5 * MM }
    }

    pub fn gland_cutout(&self) -> (Vec3, Vec2) {
        let size = Vec2::new((0.5 * self.width).min(250.0 * MM), (0.5 * self.depth).min(110.0 * MM));
        (Vec3::new(0.0, -0.5 * self.height, 0.5 * self.depth), size)
    }

    pub fn body(&self, gland_holes: &[Vec2], rng: &mut Rng) -> Part {
        let (w, h, d, t, r) = (self.width, self.height, self.depth, self.sheet, self.radius());
        let mut part = Part::new(
            "cabinet_enclosure",
            format!("Compact enclosure {:.0}×{:.0}×{:.0} mm, sheet steel {} mm, {}", w / MM, h / MM, d / MM, t / MM, self.color_name),
        );
        let paint = part.material(self.paint.clone());
        let mut sheet = Sheet::new(t, r);
        let e = r + t;
        let back = Frame { origin: Vec3::ZERO, u: Vec3::X, w: Vec3::Y, n: Vec3::Z };
        let corners = inset_corners(w, h, e);
        sheet.flange(&back, &rect(corners[0], corners[2]), &[]);
        let relief = 0.5 * MM;
        let (gland_center, gland_size) = self.gland_cutout();
        for k in 0..4 {
            let (a, b) = (corners[k], corners[(k + 1) % 4]);
            let dir = (b - a).normalize();
            let (a, b) = (a + dir * relief, b - dir * relief);
            let wall = sheet.bend(&back, a, b, FRAC_PI_2);
            let len = a.distance(b);
            let u = d - 2.0 * e;
            let holes: Vec<Vec<Vec2>> = if k == 0 {
                let to_wall = |x: f32, z: f32| Vec2::new(z - e, x - a.x);
                let c = to_wall(gland_center.x, gland_center.z);
                let mut cuts = vec![rect(
                    c - Vec2::new(0.5 * gland_size.y - 8.0 * MM, 0.5 * gland_size.x - 8.0 * MM),
                    c + Vec2::new(0.5 * gland_size.y - 8.0 * MM, 0.5 * gland_size.x - 8.0 * MM),
                )];
                cuts.extend(gland_holes.iter().map(|p| circle_at(to_wall(p.x, p.y), 1.7 * MM, 12)));
                cuts
            } else {
                Vec::new()
            };
            sheet.flange(&wall, &rect(Vec2::ZERO, Vec2::new(u, len)), &holes);
            let lip = sheet.bend(&wall, Vec2::new(u, 0.0), Vec2::new(u, len), FRAC_PI_2);
            let f = self.flange - 2.0 * e;
            let c = f.min(0.45 * len);
            sheet.flange(&lip, &[Vec2::new(0.0, len), Vec2::new(0.0, 0.0), Vec2::new(f, c), Vec2::new(f, len - c)], &[]);
        }
        part.add(paint, &sheet.shape);
        for (sx, sy) in [(-1.0f32, -1.0f32), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
            let c = Vec3::new(sx * (0.5 * w - e), sy * (0.5 * h - e), 0.0);
            let post = cylinder(e, 0.5 * t, d - 0.5 * t, 0.0, 16);
            part.add(paint, &post.transformed(Affine3A::from_translation(c) * Affine3A::from_rotation_x(FRAC_PI_2)));
            let fl = self.flange;
            let lo =
                Vec3::new(if sx < 0.0 { -0.5 * w + t } else { 0.5 * w - fl }, if sy < 0.0 { -0.5 * h + t } else { 0.5 * h - fl }, d - t);
            part.add(paint, &crate::mesh::cuboid(lo, lo + Vec3::new(fl - t, fl - t, t)));
        }
        let zinc = part.material(finish::zinc_plated(rng));
        let plate = self.plate_size();
        let (studs, _) = self.studs(plate, self.plate_inset());
        for s in studs {
            let up = Affine3A::from_translation(s) * Affine3A::from_rotation_x(FRAC_PI_2);
            part.add(zinc, &crate::mesh::tube(3.2 * MM, 5.0 * MM, t, t + 10.0 * MM, 0.4 * MM, 24).transformed(up));
            part.add(zinc, &cylinder(2.9 * MM, t, self.plate_z() + 9.0 * MM, 0.5 * MM, 20).transformed(up));
        }
        let (axis_at, _) = self.hinge();
        let dark = part.material(Material::plastic(Vec3::splat(0.03), 0.5));
        for y in self.hinge_ys() {
            let at = Affine3A::from_translation(Vec3::new(axis_at.x, y - 9.0 * MM, axis_at.z));
            part.add(dark, &cylinder(4.5 * MM, 0.0, 9.0 * MM, 0.6 * MM, 24).transformed(at));
            let side = axis_at.x.signum();
            let lug = crate::mesh::cuboid(
                Vec3::new(axis_at.x.min(side * 0.5 * w), y - 9.0 * MM, axis_at.z - 7.0 * MM),
                Vec3::new(axis_at.x.max(side * 0.5 * w), y, axis_at.z - 1.0 * MM),
            );
            part.add(dark, &lug);
        }
        let hulls = self.body_hulls();
        part.hulls(hulls);
        part
    }

    fn hinge_ys(&self) -> Vec<f32> {
        let h = self.height;
        if h > 500.0 * MM { vec![-0.38 * h, 0.0, 0.38 * h] } else { vec![-0.35 * h, 0.35 * h] }
    }

    pub fn plate_size(&self) -> Vec2 {
        Vec2::new(self.width - 2.0 * (self.flange + 5.0 * MM), self.height - 2.0 * (self.flange + 5.0 * MM))
    }

    pub fn plate_inset(&self) -> f32 {
        12.0 * MM
    }

    fn body_hulls(&self) -> Vec<Hull> {
        let (w, h, d, t) = (0.5 * self.width, 0.5 * self.height, self.depth, self.sheet);
        let f = self.flange;
        let mut hulls = vec![hull::cuboid(Vec3::new(-w, -h, 0.0), Vec3::new(w, h, t))];
        for (lo, hi, flo, fhi) in [
            (Vec3::new(-w, -h, 0.0), Vec3::new(w, -h + t, d), Vec3::new(-w, -h, d - t), Vec3::new(w, -h + f, d)),
            (Vec3::new(-w, h - t, 0.0), Vec3::new(w, h, d), Vec3::new(-w, h - f, d - t), Vec3::new(w, h, d)),
            (Vec3::new(-w, -h, 0.0), Vec3::new(-w + t, h, d), Vec3::new(-w, -h, d - t), Vec3::new(-w + f, h, d)),
            (Vec3::new(w - t, -h, 0.0), Vec3::new(w, h, d), Vec3::new(w - f, -h, d - t), Vec3::new(w, h, d)),
        ] {
            let mut pts = hull::cuboid(lo, hi);
            pts.extend(hull::cuboid(flo, fhi));
            hulls.push(pts);
        }
        hulls
    }

    pub fn door(&self, cuts: &[Vec<Vec2>], rng: &mut Rng) -> Part {
        let (w, h, t, r) = (self.width - 1.0 * MM, self.height - 1.0 * MM, self.sheet, self.radius());
        let mut part = Part::new(
            "cabinet_door",
            format!("Enclosure door {:.0}×{:.0} mm, {} cut-outs, {}", self.width / MM, self.height / MM, cuts.len(), self.color_name),
        );
        let paint = part.material(self.paint.clone());
        let mut sheet = Sheet::new(t, r);
        let e = r + t;
        let zf = self.front();
        let front = Frame { origin: Vec3::new(0.0, 0.0, zf), u: Vec3::X, w: Vec3::NEG_Y, n: Vec3::NEG_Z };
        let corners = inset_corners(w, h, e);
        let holes: Vec<Vec<Vec2>> = cuts.iter().map(|c| c.iter().map(|p| Vec2::new(p.x, -p.y)).collect()).collect();
        sheet.flange(&front, &rect(corners[0], corners[2]), &holes);
        let relief = 0.5 * MM;
        for k in 0..4 {
            let (a, b) = (corners[k], corners[(k + 1) % 4]);
            let dir = (b - a).normalize();
            let (a, b) = (a + dir * relief, b - dir * relief);
            let side = sheet.bend(&front, a, b, FRAC_PI_2);
            sheet.flange(&side, &rect(Vec2::ZERO, Vec2::new(self.door_depth - e, a.distance(b))), &[]);
        }
        part.add(paint, &sheet.shape);
        for (sx, sy) in [(-1.0f32, -1.0f32), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
            let c = Vec3::new(sx * (0.5 * w - e), sy * (0.5 * h - e), zf - self.door_depth + 0.5 * t);
            part.add(
                paint,
                &cylinder(e, 0.0, self.door_depth - t, 0.0, 16)
                    .transformed(Affine3A::from_translation(c) * Affine3A::from_rotation_x(FRAC_PI_2)),
            );
        }
        let gasket = part.material(Material::plastic(Vec3::splat(rng.range(&(0.02..0.05))), 0.85));
        let outer = rounded_rect(Vec2::new(w - 2.0 * (e + 3.0 * MM), h - 2.0 * (e + 3.0 * MM)), 4.0 * MM);
        let inner = rounded_rect(Vec2::new(w - 2.0 * (e + 13.0 * MM), h - 2.0 * (e + 13.0 * MM)), 2.0 * MM);
        let ring = crate::mesh::prism(&outer, &[inner], zf - t - 6.0 * MM, zf - t + 0.1 * MM, 1.5 * MM);
        part.add(gasket, &ring);
        let (axis_at, _) = self.hinge();
        let dark = part.material(Material::plastic(Vec3::splat(0.03), 0.5));
        for y in self.hinge_ys() {
            let at = Affine3A::from_translation(Vec3::new(axis_at.x, y, axis_at.z));
            part.add(dark, &cylinder(4.5 * MM, 0.2 * MM, 9.0 * MM, 0.6 * MM, 24).transformed(at));
            let side = axis_at.x.signum();
            let lug = crate::mesh::cuboid(
                Vec3::new(axis_at.x.min(side * 0.5 * w), y + 0.2 * MM, axis_at.z + 0.5 * MM),
                Vec3::new(axis_at.x.max(side * 0.5 * w), y + 9.0 * MM, axis_at.z + 7.0 * MM),
            );
            part.add(dark, &lug);
        }
        let (hw, hh) = (0.5 * w, 0.5 * h);
        let z0 = zf - self.door_depth;
        part.hull(hull::cuboid(Vec3::new(-hw, -hh, zf - t - 6.0 * MM), Vec3::new(hw, hh, zf)));
        for (lo, hi) in [
            (Vec3::new(-hw, -hh, z0), Vec3::new(hw, -hh + t, zf)),
            (Vec3::new(-hw, hh - t, z0), Vec3::new(hw, hh, zf)),
            (Vec3::new(-hw, -hh, z0), Vec3::new(-hw + t, hh, zf)),
            (Vec3::new(hw - t, -hh, z0), Vec3::new(hw, hh, zf)),
        ] {
            part.hull(hull::cuboid(lo, hi));
        }
        part
    }

    pub fn gland_plate(&self, holes: &[(Vec2, f32)], rng: &mut Rng) -> Part {
        let (_, size) = self.gland_cutout();
        let t = 2.0 * MM;
        let mut part = Part::new("gland_plate", format!("Gland plate {:.0}×{:.0} mm, {} entries", size.x / MM, size.y / MM, holes.len()));
        let m = part.material(if rng.chance(0.6) { self.paint.clone() } else { finish::galvanized(rng) });
        let mut cuts: Vec<Vec<Vec2>> = holes.iter().map(|&(c, d)| circle_at(c, 0.5 * d, 40)).collect();
        cuts.extend(self.gland_plate_screws().iter().map(|&p| circle_at(p, 2.2 * MM, 16)));
        part.add(m, &plate_xz(&rounded_rect(size, 3.0 * MM), &cuts, 0.0, t, 0.3 * MM));
        part.hull(hull::cuboid(Vec3::new(-0.5 * size.x, 0.0, -0.5 * size.y), Vec3::new(0.5 * size.x, t, 0.5 * size.y)));
        part
    }

    pub fn gland_plate_screws(&self) -> [Vec2; 4] {
        let (_, size) = self.gland_cutout();
        let (x, z) = (0.5 * size.x - 5.0 * MM, 0.5 * size.y - 5.0 * MM);
        [Vec2::new(-x, -z), Vec2::new(x, -z), Vec2::new(x, z), Vec2::new(-x, z)]
    }

    pub fn gland_plate_at(&self) -> Affine3A {
        let (c, _) = self.gland_cutout();
        Affine3A::from_translation(c - Vec3::Y * 2.0 * MM)
    }
}

fn inset_corners(w: f32, h: f32, e: f32) -> [Vec2; 4] {
    [
        Vec2::new(-0.5 * w + e, -0.5 * h + e),
        Vec2::new(0.5 * w - e, -0.5 * h + e),
        Vec2::new(0.5 * w - e, 0.5 * h - e),
        Vec2::new(-0.5 * w + e, 0.5 * h - e),
    ]
}
