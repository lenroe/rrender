use std::f32::consts::{FRAC_PI_2, PI};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use super::{
    DriveCarrier, DriveForm, HOLE_SPACING, PANEL_WIDTH, SheetFinish, Touch, U, U_HOLES, black_plastic, honeycomb, label, light_pipe,
    matrix_code, srgb, status_color,
};
use crate::families::housings::build::perforated;
use crate::finish;
use crate::mesh::{Shape, circle, cuboid, cylinder, prism, radial, rect, rounded_box, rounded_rect, slot};
use crate::metric::MM;
use crate::text::Canvas;
use crate::text::code;
use crate::{Joint, Part, hull};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Bay {
    Drives(DriveForm),
    Vented,
}

const STANDOFF: f32 = 4.0 * MM;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RearCut {
    pub min: Vec2,
    pub max: Vec2,
}

#[derive(Clone, Debug)]
pub struct ChassisTub {
    pub units: u32,
    pub width: f32,
    pub depth: f32,
    pub sheet: f32,
    pub finish: SheetFinish,
    pub bay: Bay,
    pub columns: u32,
    pub rows: u32,
    pub rear: Vec<RearCut>,
    pub board_holes: Vec<Vec2>,
}

impl ChassisTub {
    pub fn sample(rng: &mut Rng) -> Self {
        let units = *rng.choose(&[1, 1, 2, 2, 2, 4]);
        Self::new(units, rng)
    }

    pub fn new(units: u32, rng: &mut Rng) -> Self {
        let form = if rng.chance(0.5) { DriveForm::Sff } else { DriveForm::Lff };
        let bay = if rng.chance(0.92) { Bay::Drives(form) } else { Bay::Vented };
        let (columns, rows) = match (bay, units) {
            (Bay::Vented, _) => (0, 0),
            (Bay::Drives(DriveForm::Lff), 1) => (4, 1),
            (Bay::Drives(DriveForm::Lff), 2) => (4, *rng.choose(&[2, 3, 3])),
            (Bay::Drives(DriveForm::Lff), _) => (4, *rng.choose(&[3, 4, 6])),
            (Bay::Drives(DriveForm::Sff), 1) => (*rng.choose(&[4, 5]), 2),
            (Bay::Drives(DriveForm::Sff), 2) => (*rng.choose(&[8, 16, 24]), 1),
            (Bay::Drives(DriveForm::Sff), _) => (24, 2),
        };
        let width = *rng.choose(&[430.0, 432.0, 434.0, 434.0]) * MM;
        let depth = rng.range(&(620.0..780.0)) * MM;
        let mut tub = Self {
            units,
            width,
            depth,
            sheet: *rng.choose(&[1.0, 1.0, 1.2]) * MM,
            finish: if rng.chance(0.7) { SheetFinish::Zinc } else { SheetFinish::sample(rng) },
            bay,
            columns,
            rows,
            rear: Vec::new(),
            board_holes: Vec::new(),
        };
        let crps = super::ServerPsu::crps(rng);
        let mut cuts: Vec<RearCut> = tub.psu_bays(2, true).iter().map(|at| tub.psu_cut(at, &crps)).collect();
        cuts.extend(tub.default_cuts());
        tub.rear = cuts;
        tub.board_holes = tub.default_board_holes();
        tub
    }

    pub fn height(&self) -> f32 {
        self.units as f32 * U - 0.8 * MM
    }

    pub fn wall_height(&self) -> f32 {
        self.height() - self.sheet
    }

    pub fn carrier(&self, rng: &mut Rng) -> Option<DriveCarrier> {
        match self.bay {
            Bay::Drives(form) => Some(DriveCarrier::new(form, rng)),
            Bay::Vented => None,
        }
    }

    pub fn vertical(&self) -> bool {
        self.bay == Bay::Drives(DriveForm::Sff) && self.units >= 2
    }

    fn pitch(&self) -> Vec2 {
        match (self.bay, self.vertical()) {
            (Bay::Drives(DriveForm::Lff), _) => Vec2::new(106.5 * MM, 27.9 * MM),
            (Bay::Drives(DriveForm::Sff), false) => Vec2::new(77.0 * MM, 16.8 * MM),
            (Bay::Drives(DriveForm::Sff), true) => Vec2::new(17.0 * MM, 77.0 * MM),
            (Bay::Vented, _) => Vec2::ZERO,
        }
    }

    pub fn vent_pitch(&self) -> f32 {
        if self.units > 2 { 5.0 * MM } else { 4.0 * MM }
    }

    pub fn cage_depth(&self) -> f32 {
        match self.bay {
            Bay::Drives(DriveForm::Lff) => 178.0 * MM,
            Bay::Drives(DriveForm::Sff) => 127.0 * MM,
            Bay::Vented => 30.0 * MM,
        }
    }

    pub fn bays(&self) -> Vec<Affine3A> {
        let p = self.pitch();
        let x0 = -0.5 * (self.columns as f32 - 1.0) * p.x;
        let y0 = self.sheet + 1.0 * MM;
        let mut out = Vec::new();
        for c in 0..self.columns {
            for r in 0..self.rows {
                let x = x0 + c as f32 * p.x;
                let y = y0 + r as f32 * p.y;
                out.push(if self.vertical() {
                    Affine3A::from_translation(Vec3::new(x + 8.2 * MM, y + 38.0 * MM, 0.0)) * Affine3A::from_rotation_z(FRAC_PI_2)
                } else {
                    Affine3A::from_translation(Vec3::new(x, y, 0.0))
                });
            }
        }
        out
    }

    fn bay_openings(&self) -> Vec<(Vec2, Vec2)> {
        let p = self.pitch();
        self.bays()
            .iter()
            .map(|at| {
                let c = Vec2::new(at.translation.x, at.translation.y);
                if self.vertical() {
                    (
                        Vec2::new(c.x - 0.5 * p.x - 8.2 * MM + 0.3 * MM, c.y - 38.0 * MM),
                        Vec2::new(c.x + 0.5 * p.x - 8.2 * MM - 0.3 * MM, c.y + 38.0 * MM + 0.5 * MM),
                    )
                } else {
                    (Vec2::new(c.x - 0.5 * p.x + 0.3 * MM, c.y - 0.3 * MM), Vec2::new(c.x + 0.5 * p.x - 0.3 * MM, c.y + p.y - 0.6 * MM))
                }
            })
            .collect()
    }

    pub fn psu_bays(&self, count: u32, crps: bool) -> Vec<Affine3A> {
        let (w, h) = if crps { (73.5 * MM, 39.0 * MM) } else { (54.5 * MM, 40.5 * MM) };
        let stacked = self.units >= 2;
        (0..count)
            .map(|k| {
                let (col, row) = if stacked { (0, k) } else { (k, 0) };
                let x = 0.5 * self.width - self.sheet - 1.0 * MM - (col as f32 + 0.5) * (w + 1.5 * MM);
                let y = self.sheet + 0.5 * MM + row as f32 * (h + 1.5 * MM);
                Affine3A::from_translation(Vec3::new(x, y, -self.depth)) * Affine3A::from_rotation_y(PI)
            })
            .collect()
    }

    pub fn psu_cut(&self, at: &Affine3A, psu: &super::ServerPsu) -> RearCut {
        let s = psu.size();
        let c = Vec2::new(at.translation.x, at.translation.y);
        RearCut {
            min: Vec2::new(c.x - 0.5 * s.x - 0.5 * MM, c.y - 0.3 * MM),
            max: Vec2::new(c.x + 0.5 * s.x + 0.5 * MM, c.y + s.y + 0.5 * MM),
        }
    }

    fn default_cuts(&self) -> Vec<RearCut> {
        let left = -0.5 * self.width + self.sheet + 8.0 * MM;
        let y0 = self.sheet + 3.0 * MM;
        let mut cuts = vec![
            RearCut { min: Vec2::new(left, y0), max: Vec2::new(left + 78.0 * MM, y0 + 14.0 * MM) },
            RearCut { min: Vec2::new(left + 90.0 * MM, y0), max: Vec2::new(left + 170.0 * MM, y0 + 14.0 * MM) },
        ];
        let slots = if self.units == 1 { 1 } else { (self.units * 3 / 2).min(3) };
        let span = if self.units == 1 { 80.0 * MM } else { 116.0 * MM };
        let groups = 2;
        for g in 0..groups {
            for k in 0..slots {
                let x = left + g as f32 * (span + 12.0 * MM);
                let y = y0 + 20.0 * MM + k as f32 * 20.32 * MM;
                if y + 16.0 * MM > self.wall_height() - 2.0 * MM {
                    break;
                }
                cuts.push(RearCut { min: Vec2::new(x, y), max: Vec2::new(x + span, y + 16.0 * MM) });
            }
        }
        cuts
    }

    pub fn board_area(&self) -> (Vec2, Vec2) {
        let z1 = -self.cage_depth() - 75.0 * MM;
        (
            Vec2::new(-0.5 * self.width + self.sheet + 4.0 * MM, -self.depth + self.sheet + 2.0 * MM),
            Vec2::new(0.5 * self.width - self.sheet - 4.0 * MM, z1),
        )
    }

    fn default_board_holes(&self) -> Vec<Vec2> {
        let (lo, hi) = self.board_area();
        let (nx, nz) = (4, 3);
        let mut holes = Vec::new();
        for i in 0..nx {
            for j in 0..nz {
                let x = lo.x + 6.0 * MM + i as f32 * (0.62 * (hi.x - lo.x) - 12.0 * MM) / (nx - 1) as f32;
                let z = lo.y + 6.0 * MM + j as f32 * (hi.y - lo.y - 12.0 * MM) / (nz - 1) as f32;
                holes.push(Vec2::new(x, z));
            }
        }
        holes
    }

    pub fn standoffs(&self) -> Vec<Vec3> {
        self.board_holes.iter().map(|h| Vec3::new(h.x, self.sheet + STANDOFF, h.y)).collect()
    }

    pub fn rail_studs(&self) -> Vec<Vec3> {
        let y = 0.5 * U;
        let zs = [-50.0 * MM, -0.5 * self.depth, -self.depth + 60.0 * MM];
        [-1.0f32, 1.0].iter().flat_map(|&s| zs.iter().map(move |&z| Vec3::new(s * (0.5 * self.width + 2.0 * MM), y, z))).collect()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (hw, d, t, wh) = (0.5 * self.width, self.depth, self.sheet, self.wall_height());
        let bays = match self.bay {
            Bay::Drives(DriveForm::Lff) => format!("{} × 3.5\" bays", self.columns * self.rows),
            Bay::Drives(DriveForm::Sff) => format!("{} × 2.5\" bays", self.columns * self.rows),
            Bay::Vented => "no bays".to_string(),
        };
        let mut part = Part::new(
            "chassis_tub",
            format!("{}U server chassis {:.0}×{:.0} mm, {bays}, {}", self.units, self.width / MM, d / MM, self.finish.name()),
        );
        let sheet = part.material(self.finish.material(rng));
        part.add(sheet, &cuboid(Vec3::new(-hw, 0.0, -d), Vec3::new(hw, t, 0.0)));
        for s in [-1.0f32, 1.0] {
            let (x0, x1) = (s * hw, s * (hw - t));
            part.add(sheet, &cuboid(Vec3::new(x0.min(x1), 0.0, -d), Vec3::new(x0.max(x1), wh, 0.0)));
            let (a, b) = (s * (hw - t), s * (hw - 8.0 * MM));
            part.add(sheet, &cuboid(Vec3::new(a.min(b), wh - t, -d), Vec3::new(a.max(b), wh, -self.cage_depth())));
        }
        let cuts: Vec<Vec<Vec2>> = self.rear.iter().map(|c| rect(c.min, c.max)).collect();
        let wall = prism(&rect(Vec2::new(-hw + t, t), Vec2::new(hw - t, wh)), &cuts, -d, -d + t, 0.0);
        part.add(sheet, &wall);
        part.hull(hull::cuboid(Vec3::new(-hw, 0.0, -d), Vec3::new(hw, t, 0.0)));
        part.hull(hull::cuboid(Vec3::new(-hw, 0.0, -d), Vec3::new(-hw + t, wh, 0.0)));
        part.hull(hull::cuboid(Vec3::new(hw - t, 0.0, -d), Vec3::new(hw, wh, 0.0)));
        part.hull(hull::cuboid(Vec3::new(-hw, 0.0, -d), Vec3::new(hw, wh, -d + t)));

        let cd = self.cage_depth();
        let openings: Vec<Vec<Vec2>> = self.bay_openings().iter().map(|&(lo, hi)| rect(lo, hi)).collect();
        let front_outline = rect(Vec2::new(-hw + t, t), Vec2::new(hw - t, wh));
        if self.bay == Bay::Vented {
            let pitch = self.vent_pitch();
            let (nx, ny) = (((2.0 * hw - 60.0 * MM) / pitch) as u32, ((wh - 12.0 * MM) / pitch) as u32);
            part.add(sheet, &perforated(&front_outline, &[], Vec2::new(0.0, 0.5 * (t + wh)), nx, ny, pitch, 0.375 * pitch, -t, 0.0));
        } else {
            part.add(sheet, &prism(&front_outline, &openings, -t, 0.0, 0.0));
        }
        part.add(sheet, &cuboid(Vec3::new(-hw + t, wh - t, -cd), Vec3::new(hw - t, wh, 0.0)));
        if let Bay::Drives(_) = self.bay {
            let p = self.pitch();
            let x0 = -0.5 * self.columns as f32 * p.x;
            let mut dividers = Shape::new();
            for c in 0..=self.columns {
                let x = x0 + c as f32 * p.x;
                dividers.append(&cuboid(Vec3::new(x - 0.4 * MM, t, -cd), Vec3::new(x + 0.4 * MM, wh - t, -t)));
            }
            if !self.vertical() {
                for r in 1..self.rows {
                    let y = self.sheet + 1.0 * MM + r as f32 * p.y - 0.4 * MM;
                    dividers.append(&cuboid(Vec3::new(x0, y - 0.3 * MM, -cd), Vec3::new(-x0, y + 0.3 * MM, -t)));
                }
            }
            part.add(sheet, &dividers);
        }
        part.add(sheet, &cuboid(Vec3::new(-hw + t, t, -cd - 2.0 * MM), Vec3::new(hw - t, t + 4.0 * MM, -cd)));
        part.hull(hull::cuboid(Vec3::new(-hw, t, -cd), Vec3::new(hw, wh, 0.0)));

        let brass = part.material(finish::brass(rng, finish::Grain::U));
        let mut standoffs = Shape::new();
        for s in self.standoffs() {
            standoffs.append_at(
                &radial(2, 6, false, |_, i| if i == 0 { Vec2::new(3.2 * MM, 0.0) } else { Vec2::new(3.2 * MM, STANDOFF) }),
                Affine3A::from_translation(Vec3::new(s.x, t, s.z)),
            );
            standoffs.append_at(
                &crate::mesh::revolve(
                    &[
                        Vec2::new(3.2 * MM, STANDOFF),
                        Vec2::new(1.4 * MM, STANDOFF),
                        Vec2::new(1.4 * MM, 3.0 * MM),
                        Vec2::new(0.0, 3.0 * MM),
                    ],
                    12,
                ),
                Affine3A::from_translation(Vec3::new(s.x, t, s.z)),
            );
        }
        part.add(brass, &standoffs);
        let studs = part.material(finish::zinc_plated(rng));
        let mut stud_shape = Shape::new();
        for s in self.rail_studs() {
            let out = s.x.signum();
            let at = Affine3A::from_translation(Vec3::new(out * hw, s.y, s.z)) * Affine3A::from_rotation_z(-out * FRAC_PI_2);
            stud_shape.append_at(&cylinder(2.0 * MM, 0.0, 3.2 * MM, 0.0, 16), at);
            stud_shape.append_at(&cylinder(3.0 * MM, 2.2 * MM, 3.2 * MM, 0.3 * MM, 16), at);
        }
        part.add(studs, &stud_shape);
        part
    }
}

pub fn chassis_tub(rng: &mut Rng) -> Part {
    ChassisTub::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct TopCover {
    pub width: f32,
    pub front: f32,
    pub rear: f32,
    pub y: f32,
    pub sheet: f32,
    pub finish: SheetFinish,
    pub touch: Touch,
    pub vents: bool,
}

impl TopCover {
    pub fn sample(rng: &mut Rng) -> Self {
        let tub = ChassisTub::sample(rng);
        Self::for_tub(&tub, rng)
    }

    pub fn for_tub(tub: &ChassisTub, rng: &mut Rng) -> Self {
        Self {
            width: tub.width,
            front: -tub.cage_depth(),
            rear: -tub.depth,
            y: tub.wall_height(),
            sheet: tub.sheet,
            finish: tub.finish,
            touch: if rng.chance(0.7) { Touch::HotSwap } else { Touch::ColdSwap },
            vents: rng.chance(0.4),
        }
    }

    pub fn latch_hinge(&self) -> Vec3 {
        Vec3::new(0.0, self.y + self.sheet, self.front - 76.0 * MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (hw, t) = (0.5 * self.width, self.sheet);
        let mut part = Part::new(
            "top_cover",
            format!("Server top cover {:.0}×{:.0} mm, {}", self.width / MM, (self.front - self.rear) / MM, self.finish.name()),
        );
        let sheet = part.material(self.finish.material(rng));
        let (z0, z1) = (self.rear, self.front);
        let y = self.y;
        let pocket = rect(Vec2::new(-22.0 * MM, -(z1 - 20.0 * MM)), Vec2::new(22.0 * MM, -(z1 - 80.0 * MM)));
        let outline = rect(Vec2::new(-hw - t, -z1), Vec2::new(hw + t, -z0));
        if self.vents {
            let pitch = 5.0 * MM;
            let (nx, ny) = (((2.0 * hw - 80.0 * MM) / pitch) as u32, (80.0 * MM / pitch) as u32);
            let top =
                perforated(&outline, std::slice::from_ref(&pocket), Vec2::new(0.0, -z0 - 50.0 * MM), nx, ny, pitch, 1.8 * MM, y, y + t);
            part.add(sheet, &top.transformed(crate::mesh::LAY_FLAT));
        } else {
            part.add(sheet, &crate::mesh::plate(&outline, std::slice::from_ref(&pocket), y, y + t, 0.0));
        }
        for s in [-1.0f32, 1.0] {
            let (x0, x1) = (s * hw, s * (hw + t));
            part.add(sheet, &cuboid(Vec3::new(x0.min(x1), y - 12.0 * MM, z0), Vec3::new(x0.max(x1), y + t, z1)));
        }
        part.add(sheet, &cuboid(Vec3::new(-hw - t, y - 8.0 * MM, z0 - t), Vec3::new(hw + t, y + t, z0)));
        part.add(sheet, &cuboid(Vec3::new(-22.0 * MM, y - 4.0 * MM, z1 - 80.0 * MM), Vec3::new(22.0 * MM, y - 3.0 * MM, z1 - 20.0 * MM)));
        let (lw, ll) = (180.0 * MM, 150.0 * MM);
        let mut c = Canvas::new(540, 450, srgb(Vec3::splat(0.86)));
        let ink = [20, 20, 22];
        c.rect(0, 420, 540, 450, ink, true);
        c.small_text(10, 428, 3, "SYSTEM INFORMATION", [230, 230, 230]);
        for k in 0..6 {
            let (x, yy) = (12 + (k % 3) * 176, 230 + (k / 3) * 90);
            c.frame(x, yy, x + 160, yy + 80, 2, ink);
            c.small_text(x + 6, yy + 64, 2, &format!("{} {}", ["CPU", "DIMM", "PSU", "FAN", "PCIE", "DRIVE"][k as usize], k + 1), ink);
            for r in 0..4 {
                c.rect(x + 8, yy + 8 + r * 12, x + 8 + 40 + (r * 23) % 100, yy + 12 + r * 12, [120, 120, 125], true);
            }
        }
        for r in 0..8 {
            c.small_text(12, 200 - r * 18, 2, &format!("{} {}", code(rng, 2, 3), code(rng, 4, 6)), ink);
        }
        matrix_code(&mut c, rng, 400, 20, 120, ink);
        let at = Affine3A::from_cols(
            Vec3::X.into(),
            Vec3::NEG_Z.into(),
            Vec3::Y.into(),
            Vec3::new(-0.5 * lw - 40.0 * MM, y + t, 0.5 * (z0 + z1) + 0.5 * ll).into(),
        );
        label(&mut part, &c, Vec2::new(lw, ll), at, 0.35);
        part.hull(hull::cuboid(Vec3::new(-hw - t, y - 12.0 * MM, z0 - t), Vec3::new(hw + t, y + t, z1)));

        let hinge = self.latch_hinge();
        let latch = part.joint("latch", Joint::revolute("latch", 0, 0, Vec3::NEG_X, hinge, 0.0..1.3).spread(0.4));
        let lm = part.material_on(latch, self.touch.material(rng));
        part.add(
            lm,
            &rounded_box(Vec3::new(-19.0 * MM, y - 3.0 * MM, z1 - 78.0 * MM), Vec3::new(19.0 * MM, y + t, z1 - 22.0 * MM), 1.5 * MM),
        );
        let lock = part.material_on(latch, finish::chrome(rng));
        part.add(
            lock,
            &cylinder(4.0 * MM, y, y + t + 0.25 * MM, 0.3 * MM, 24).transformed(Affine3A::from_translation(Vec3::new(
                0.0,
                0.0,
                z1 - 35.0 * MM,
            ))),
        );
        let slot_m = part.material_on(latch, Material::plastic(Vec3::splat(0.02), 0.6));
        part.add(
            slot_m,
            &cuboid(Vec3::new(-0.6 * MM, y + t + 0.25 * MM, z1 - 37.5 * MM), Vec3::new(0.6 * MM, y + t + 0.3 * MM, z1 - 32.5 * MM)),
        );
        part.hull_on(
            latch,
            hull::cuboid(Vec3::new(-19.0 * MM, y - 3.0 * MM, z1 - 78.0 * MM), Vec3::new(19.0 * MM, y + t + 0.3 * MM, z1 - 22.0 * MM)),
        );
        part
    }
}

pub fn top_cover(rng: &mut Rng) -> Part {
    TopCover::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct FrontBezel {
    pub units: u32,
    pub width: f32,
    pub depth: f32,
    pub light_bar: Option<bool>,
    pub cell: f32,
}

impl FrontBezel {
    pub fn sample(rng: &mut Rng) -> Self {
        let units = *rng.choose(&[1, 1, 2, 2, 4]);
        Self::new(units, rng)
    }

    pub fn new(units: u32, rng: &mut Rng) -> Self {
        Self {
            units,
            width: 432.0 * MM,
            depth: rng.range(&(18.0..26.0)) * MM,
            light_bar: rng.chance(0.4).then(|| rng.chance(0.5)),
            cell: rng.range(&(4.0..7.0)) * MM,
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let h = self.units as f32 * U - 1.5 * MM;
        let (hw, d) = (0.5 * self.width, self.depth);
        let mut part = Part::new(
            "front_bezel",
            format!("{}U server front bezel, honeycomb, {}", self.units, if self.light_bar.is_some() { "light bar" } else { "lock" }),
        );
        let body = part.material(black_plastic(rng));
        let z0 = 0.5 * MM;
        let border = 8.0 * MM;
        let lock_w = 34.0 * MM;
        let (g0, g1) = (Vec2::new(-hw + border, 0.4 * MM + border.min(0.2 * h)), Vec2::new(hw - lock_w, h - border.min(0.2 * h)));
        let frame = prism(
            &rounded_rect(Vec2::new(2.0 * hw, h), 3.0 * MM).iter().map(|p| *p + Vec2::new(0.0, 0.5 * h + 0.4 * MM)).collect::<Vec<_>>(),
            &[rect(g0, g1)],
            z0 + d - 4.0 * MM,
            z0 + d,
            1.0 * MM,
        );
        part.add(body, &frame);
        part.add(body, &honeycomb(g0, g1, self.cell, 0.9 * MM, z0 + d - 3.4 * MM, z0 + d - 0.6 * MM));
        for s in [-1.0f32, 1.0] {
            let (x0, x1) = (s * hw, s * (hw - 2.5 * MM));
            part.add(body, &cuboid(Vec3::new(x0.min(x1), 0.4 * MM, z0), Vec3::new(x0.max(x1), h + 0.4 * MM, z0 + d - 3.0 * MM)));
        }
        part.add(body, &cuboid(Vec3::new(-hw, 0.4 * MM, z0), Vec3::new(hw, 2.4 * MM, z0 + d - 3.0 * MM)));
        part.add(body, &cuboid(Vec3::new(-hw, h - 1.6 * MM, z0), Vec3::new(hw, h + 0.4 * MM, z0 + d - 3.0 * MM)));
        let chrome = part.material(finish::chrome(rng));
        let lc = Vec3::new(hw - 0.5 * lock_w, 0.5 * h, z0 + d);
        part.add(
            chrome,
            &cylinder(6.0 * MM, -MM, 1.2 * MM, 0.5 * MM, 32)
                .transformed(Affine3A::from_translation(lc) * Affine3A::from_rotation_x(FRAC_PI_2)),
        );
        let key = part.material(Material::plastic(Vec3::splat(0.01), 0.7));
        part.add(key, &cuboid(lc + Vec3::new(-0.6 * MM, -3.0 * MM, 1.2 * MM), lc + Vec3::new(0.6 * MM, 3.0 * MM, 1.25 * MM)));
        if let Some(lit) = self.light_bar {
            let c = status_color(rng);
            let bar = part.material(light_pipe(rng, if lit { Vec3::new(0.15, 0.35, 1.0) } else { c }, lit));
            let y = 0.4 * MM + 0.5 * border.min(0.2 * h);
            part.add(
                bar,
                &cuboid(Vec3::new(-0.6 * hw, y - 0.8 * MM, z0 + d - 0.2 * MM), Vec3::new(0.4 * hw, y + 0.8 * MM, z0 + d + 0.3 * MM)),
            );
        }
        part.hull(hull::cuboid(Vec3::new(-hw, 0.4 * MM, z0), Vec3::new(hw, h + 0.4 * MM, z0 + d + 1.2 * MM)));
        part
    }
}

pub fn front_bezel(rng: &mut Rng) -> Part {
    FrontBezel::new(*rng.choose(&[1, 1, 2, 2, 4]), rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EarStyle {
    ControlPanel,
    Handle,
    Folding,
}

#[derive(Clone, Debug)]
pub struct RackEar {
    pub left: bool,
    pub units: u32,
    pub chassis_width: f32,
    pub style: EarStyle,
    pub finish: SheetFinish,
}

impl RackEar {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::new(*rng.choose(&[1, 1, 2, 2, 4]), rng.chance(0.5), 434.0 * MM, rng)
    }

    pub fn new(units: u32, left: bool, chassis_width: f32, rng: &mut Rng) -> Self {
        let style = match rng.below(3) {
            0 => EarStyle::ControlPanel,
            1 if units >= 2 => EarStyle::Folding,
            _ => EarStyle::Handle,
        };
        Self { left, units, chassis_width, style, finish: if rng.chance(0.7) { SheetFinish::Black } else { SheetFinish::Zinc } }
    }

    pub fn flange_z() -> f32 {
        -20.0 * MM
    }

    pub fn screws(&self) -> Vec<Vec3> {
        (0..self.units).map(|u| Vec3::new(0.5 * HOLE_SPACING, u as f32 * U + U_HOLES[1], Self::flange_z())).collect()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let h = self.units as f32 * U - 0.8 * MM;
        let x0 = 0.5 * self.chassis_width;
        let x1 = 0.5 * PANEL_WIDTH;
        let fz = Self::flange_z();
        let t = 2.0 * MM;
        let style = match self.style {
            EarStyle::ControlPanel => "control panel",
            EarStyle::Handle => "pull handle",
            EarStyle::Folding => "folding handle",
        };
        let mut part = Part::new(
            "rack_ear",
            format!("{} {}U rack ear, {style}, {}", if self.left { "Left" } else { "Right" }, self.units, self.finish.name()),
        );
        let steel = part.material(self.finish.material(rng));
        let slots: Vec<Vec<Vec2>> =
            self.screws().iter().map(|s| slot(Vec2::new(s.x - 1.5 * MM, s.y), Vec2::new(s.x + 1.5 * MM, s.y), 3.4 * MM, 6)).collect();
        part.add(steel, &prism(&rect(Vec2::new(x0, 0.4 * MM), Vec2::new(x1, h + 0.4 * MM)), &slots, fz, fz + t, 0.0));
        part.add(steel, &cuboid(Vec3::new(x0, 0.4 * MM, fz - 30.0 * MM), Vec3::new(x0 + 1.5 * MM, h + 0.4 * MM, fz + t)));
        let screw = part.material(finish::nickel(rng));
        for s in self.screws() {
            let at = Affine3A::from_translation(Vec3::new(s.x, s.y, fz + t)) * Affine3A::from_rotation_x(FRAC_PI_2);
            part.add(
                screw,
                &radial(4, 36, false, |a, i| {
                    let r = 4.8 * MM + if (a * 18.0 / PI).round() as i32 % 2 == 0 { 0.25 * MM } else { 0.0 };
                    [Vec2::new(0.0, 0.0), Vec2::new(r, 0.0), Vec2::new(r, 7.0 * MM), Vec2::new(0.0, 7.0 * MM)][i]
                })
                .transformed(at),
            );
            part.add(screw, &cylinder(2.5 * MM, -9.0 * MM, 0.0, 0.3 * MM, 16).transformed(at));
        }
        let cover = part.material(black_plastic(rng));
        let (cx0, cx1) = (x0 + 0.5 * MM, 0.5 * HOLE_SPACING - 6.0 * MM);
        part.add(cover, &rounded_box(Vec3::new(cx0, 0.6 * MM, fz + t), Vec3::new(cx1, h + 0.2 * MM, 1.0 * MM), 1.5 * MM));
        part.hull(hull::cuboid(Vec3::new(x0, 0.4 * MM, fz - 30.0 * MM), Vec3::new(x1, h + 0.4 * MM, 1.0 * MM)));
        match self.style {
            EarStyle::ControlPanel => {
                let fy = |k: f32| h - 6.0 * MM - k * (h - 12.0 * MM).min(30.0 * MM) / 3.0;
                let xc = 0.5 * (cx0 + cx1);
                let (c, lit) = (Vec3::new(0.1, 0.9, 0.15), rng.chance(0.7));
                let power = part.material(light_pipe(rng, c, lit));
                part.add(
                    power,
                    &cylinder(3.2 * MM, 0.0, 1.5 * MM, 0.5 * MM, 24)
                        .transformed(Affine3A::from_translation(Vec3::new(xc, fy(0.0), 1.0 * MM)) * Affine3A::from_rotation_x(FRAC_PI_2)),
                );
                let (c2, lit2) = (status_color(rng), rng.chance(0.3));
                let id = part.material(light_pipe(rng, c2, lit2));
                part.add(
                    id,
                    &cylinder(2.4 * MM, 0.0, 1.0 * MM, 0.4 * MM, 20)
                        .transformed(Affine3A::from_translation(Vec3::new(xc, fy(1.0), 1.0 * MM)) * Affine3A::from_rotation_x(FRAC_PI_2)),
                );
                let (c3, lit3) = (status_color(rng), rng.chance(0.5));
                let leds = part.material(light_pipe(rng, c3, lit3));
                for k in 0..3 {
                    let x = xc + (k as f32 - 1.0) * 2.5 * MM;
                    part.add(
                        leds,
                        &cuboid(
                            Vec3::new(x - 0.7 * MM, fy(2.0) - 0.7 * MM, 1.0 * MM),
                            Vec3::new(x + 0.7 * MM, fy(2.0) + 0.7 * MM, 1.3 * MM),
                        ),
                    );
                }
                if h > 40.0 * MM {
                    let usb = part.material(Material::plastic(Vec3::splat(0.008), 0.6));
                    let y = fy(3.0).max(4.0 * MM);
                    part.add(
                        usb,
                        &cuboid(Vec3::new(xc - 6.0 * MM, y - 2.4 * MM, 0.9 * MM), Vec3::new(xc + 6.0 * MM, y + 2.4 * MM, 1.05 * MM)),
                    );
                }
            }
            EarStyle::Handle => {
                let grip = part.material(black_plastic(rng));
                let (y0, y1) = (0.15 * h + 2.0 * MM, 0.85 * h - 2.0 * MM);
                let xc = 0.5 * (cx0 + cx1);
                let path =
                    [Vec3::new(xc, y0, 1.0 * MM), Vec3::new(xc, y0, 16.0 * MM), Vec3::new(xc, y1, 16.0 * MM), Vec3::new(xc, y1, 1.0 * MM)];
                let bent = crate::mesh::bent(&path.iter().map(|p| Vec2::new(p.z, p.y)).collect::<Vec<_>>(), 4.0 * MM);
                let path3: Vec<Vec3> = bent.iter().map(|p| Vec3::new(xc, p.y, p.x)).collect();
                part.add(grip, &crate::mesh::sweep(&path3, &rounded_rect(Vec2::new(6.0 * MM, 8.0 * MM), 2.0 * MM), false, true, Vec3::X));
                part.hull(hull::cuboid(
                    Vec3::new(xc - 4.0 * MM, y0 - 4.0 * MM, 1.0 * MM),
                    Vec3::new(xc + 4.0 * MM, y1 + 4.0 * MM, 20.0 * MM),
                ));
            }
            EarStyle::Folding => {
                let pivot = Vec3::new(cx0 + 2.0 * MM, 0.5 * h, 3.0 * MM);
                let link = part.joint("handle", Joint::revolute("handle", 0, 0, Vec3::Y, pivot, 0.0..FRAC_PI_2).spread(0.3));
                let m = part.material_on(link, finish::chrome(rng));
                let (y0, y1) = (0.2 * h, 0.8 * h);
                let path = [
                    Vec3::new(pivot.x, y0, pivot.z),
                    Vec3::new(cx1 - 2.0 * MM, y0, pivot.z),
                    Vec3::new(cx1 - 2.0 * MM, y1, pivot.z),
                    Vec3::new(pivot.x, y1, pivot.z),
                ];
                let bent = crate::mesh::bent(&path.iter().map(|p| Vec2::new(p.x, p.y)).collect::<Vec<_>>(), 3.0 * MM);
                let path3: Vec<Vec3> = bent.iter().map(|p| Vec3::new(p.x, p.y, pivot.z)).collect();
                part.add(m, &crate::mesh::sweep(&path3, &circle(2.0 * MM, 12), false, true, Vec3::Z));
                part.hull_on(
                    link,
                    hull::cuboid(
                        Vec3::new(pivot.x - 2.0 * MM, y0 - 2.0 * MM, pivot.z - 2.0 * MM),
                        Vec3::new(cx1, y1 + 2.0 * MM, pivot.z + 2.0 * MM),
                    ),
                );
            }
        }
        if self.left {
            part.transform(Affine3A::from_scale(Vec3::new(-1.0, 1.0, 1.0)));
        }
        part
    }
}

pub fn rack_ear(rng: &mut Rng) -> Part {
    RackEar::sample(rng).build(rng)
}
