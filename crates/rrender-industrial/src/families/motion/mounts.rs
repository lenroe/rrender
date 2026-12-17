use std::f32::consts::{FRAC_PI_2, PI};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::{Finish, MotorFlange, mesh};
use crate::families::housings::build::{Frame, Sheet};
use crate::finish::Grain;
use crate::hole::Block;
use crate::hull::{self, Hull};
use crate::mesh::{Corner, Shape, circle_at, prism, rounded, slot};
use crate::metric::{self, Fit, MM, Metric};
use crate::sdf::{Axis, Sdf, Sdf2};
use crate::{Part, hull::transformed};

fn head_radius(screw: &Metric) -> f32 {
    0.5 * screw.socket_head * MM + 0.5 * MM
}

pub fn motor_plate(rng: &mut Rng) -> Part {
    MotorPlate::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct MotorPlate {
    pub flange: MotorFlange,
    pub height: f32,
    pub width: f32,
    pub thickness: f32,
    pub bore: f32,
    pub mount: Vec<Vec2>,
    pub mount_screw: f32,
    pub mount_slot: f32,
    pub finish: Finish,
}

impl MotorPlate {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::for_flange(MotorFlange::sample(rng), rng)
    }

    pub fn for_flange(flange: MotorFlange, rng: &mut Rng) -> Self {
        let s = flange.square;
        let thickness = metric::half_mm((s * rng.range(&(0.1..0.2))).clamp(4.0 * MM, 16.0 * MM));
        let screw = metric::at_most((thickness / MM * 0.7).clamp(3.0, 8.0).min(flange.screw / MM + 1.0));
        let (cd, _) = screw.counterbore();
        let motor_head = if flange.tapped { head_radius(flange.metric()) } else { 0.6 * flange.screw };
        let max_bore = 2.0 * (flange.hole_radius() - motor_head - 1.5 * MM);
        let pilot_fit = flange.pilot + 0.1 * MM;
        let bore = if rng.chance(0.7) && pilot_fit < max_bore {
            pilot_fit
        } else {
            metric::half_mm((flange.shaft + rng.range(&(4.0..14.0)) * MM).min(0.8 * flange.pilot))
        };
        let inner = 0.5 * bore.max(if bore < flange.pilot { flange.pilot + 0.1 * MM } else { 0.0 }) + 0.5 * cd + 1.5 * MM;
        let edge = 0.5 * s - 0.5 * cd - 1.5 * MM;
        let (height, width, mount, mount_slot) = if inner < edge && rng.chance(0.55) {
            let r = 0.5 * (inner + edge);
            let w = metric::half_mm(s + rng.range(&(0.0..4.0)) * MM);
            (w, w, vec![Vec2::new(r, 0.0), Vec2::new(0.0, r), Vec2::new(-r, 0.0), Vec2::new(0.0, -r)], 0.0)
        } else {
            let slot = if rng.chance(0.4) { metric::half_mm(rng.range(&(4.0..12.0)) * MM) } else { 0.0 };
            let ear = cd + 5.0 * MM + slot;
            let height = metric::half_mm(s + 2.0 * ear + rng.range(&(0.0..6.0)) * MM);
            let width = metric::half_mm(s + rng.range(&(0.0..8.0)) * MM);
            let y = 0.5 * height - 0.5 * ear;
            let zs: Vec<f32> = if rng.chance(0.6) {
                let z = 0.5 * width - 0.5 * cd - 3.0 * MM;
                vec![-z, z]
            } else {
                vec![0.0]
            };
            let mount = [-y, y].iter().flat_map(|&y| zs.iter().map(move |&z| Vec2::new(y, z))).collect();
            (height, width, mount, slot)
        };
        Self { flange, height, width, thickness, bore, mount, mount_screw: screw.d * MM, mount_slot, finish: Finish::aluminium(rng) }
    }

    pub fn motor_holes(&self) -> [Vec3; 4] {
        self.flange.holes
    }

    pub fn screw_seat(&self) -> Option<f32> {
        self.flange.tapped.then(|| self.thickness - self.motor_counterbore().unwrap_or(0.0))
    }

    fn motor_counterbore(&self) -> Option<f32> {
        let m = self.flange.metric();
        (self.flange.tapped && self.thickness >= m.counterbore().1 + 2.5 * MM).then(|| m.counterbore().1.min(self.thickness - 1.0 * MM))
    }

    pub fn mount_holes(&self) -> (Vec<Vec3>, &'static Metric, f32) {
        let m = Metric::of(self.mount_screw / MM);
        let seat = if self.mount_slot > 0.0 { 0.0 } else { m.counterbore().1.min(self.thickness - 1.0 * MM) };
        (self.mount.iter().map(|p| Vec3::new(self.thickness, p.x, p.y)).collect(), m, seat)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let f = &self.flange;
        let t = self.thickness;
        let mut part = Part::new(
            "motor_plate",
            format!("Motor plate {} {:.0}×{:.0}×{:.0}, {}", f.name, self.height / MM, self.width / MM, t / MM, self.finish.name()),
        );
        let m = part.material(self.finish.material(rng, Grain::V));
        let chamfer = rng.range(&(0.3..1.0)) * MM;
        let mut plate = Block::between(
            Vec3::new(0.0, -0.5 * self.height, -0.5 * self.width),
            Vec3::new(t, 0.5 * self.height, 0.5 * self.width),
            chamfer,
        );
        if self.bore + 0.05 * MM < f.pilot {
            plate.seat(1, Vec3::ZERO, 0.5 * f.pilot + 0.05 * MM, f.pilot_height + 0.5 * MM, 0.5 * self.bore);
        } else {
            plate.drill(1, Vec3::ZERO, self.bore);
        }
        let motor_screw = f.metric();
        for &h in &f.holes {
            match (f.tapped, self.motor_counterbore()) {
                (true, Some(_)) => plate.counterbore(0, h + Vec3::X * t, motor_screw),
                (true, None) => plate.clearance(0, h + Vec3::X * t, motor_screw),
                (false, _) => plate.tap(1, h, motor_screw, None),
            }
        }
        let (_, mount_screw, _) = self.mount_holes();
        for p in &self.mount {
            let at = Vec3::new(0.0, p.x, p.y);
            if self.mount_slot > 0.0 {
                let half = Vec3::Y * 0.5 * self.mount_slot;
                plate.slot(1, at - half, at + half, mount_screw.clearance_hole(Fit::Medium));
            } else {
                plate.counterbore(1, at, mount_screw);
            }
        }
        part.add(m, &plate.shape());
        part.hull(plate.hull());
        let square = (self.height - self.width).abs() < 1e-5 && self.mount.len() == 4 && self.mount_slot == 0.0;
        part.symmetry(Symmetry::cyclic(Vec3::X, if square { 4 } else { 2 }));
        part
    }
}

pub fn motor_bracket(rng: &mut Rng) -> Part {
    MotorBracket::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct MotorBracket {
    pub flange: MotorFlange,
    pub sheet: bool,
    pub thickness: f32,
    pub foot_thickness: f32,
    pub width: f32,
    pub height: f32,
    pub axis_height: f32,
    pub foot: f32,
    pub gussets: bool,
    pub motor_slot: f32,
    pub foot_screw: f32,
    pub foot_holes: u32,
    pub foot_slot: f32,
    pub finish: Finish,
}

impl MotorBracket {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::for_flange(MotorFlange::sample(rng), rng)
    }

    pub fn for_flange(flange: MotorFlange, rng: &mut Rng) -> Self {
        let s = flange.square;
        let sheet = s < 70.0 * MM && rng.chance(0.5);
        let thickness = if sheet {
            *rng.choose(if s < 45.0 * MM { &[2.0, 2.5, 3.0][..] } else { &[3.0, 4.0][..] }) * MM
        } else {
            metric::half_mm((s * rng.range(&(0.12..0.2))).clamp(5.0 * MM, 15.0 * MM))
        };
        let foot_thickness = if sheet { thickness } else { metric::half_mm(thickness * rng.range(&(0.9..1.3))) };
        let under = rng.chance(0.3);
        let gussets = !sheet && !under && rng.chance(0.7);
        let gusset = if gussets { 0.8 * thickness } else { 0.0 };
        let width = metric::half_mm(s + 2.0 * gusset + rng.range(&(0.0..8.0)) * MM);
        let foot_screw = metric::at_most((s / MM * 0.1).clamp(3.0, 8.0)).d * MM;
        let head = head_radius(Metric::of(foot_screw / MM));
        let spacing = flange.hole_radius() / 2f32.sqrt();
        let motor_head = if flange.tapped { head_radius(flange.metric()) } else { 0.6 * flange.screw };
        let bend = if sheet { 2.0 * thickness } else { foot_thickness + 1.0 * MM };
        let lowest = Self::lowest_axis(&flange, sheet, thickness, foot_thickness, under);
        let axis_height = metric::half_mm(lowest + rng.range(&(0.0..12.0)) * MM);
        let height = metric::half_mm(
            axis_height + (0.5 * s + rng.range(&(-2.0..6.0)) * MM).max(spacing + motor_head + 1.5 * MM).max(0.5 * flange.pilot + 3.0 * MM),
        );
        let foot_slot = if rng.chance(0.5) { metric::half_mm(rng.range(&(4.0..12.0)) * MM) } else { 0.0 };
        let foot_holes = if rng.chance(0.5) { 4 } else { 2 };
        let reach = bend + 2.0 * head + foot_slot + 4.0 * MM + if foot_holes == 4 { 2.0 * head + 4.0 * MM } else { 0.0 };
        let reach = metric::half_mm(reach.max(s * rng.range(&(0.6..1.1))));
        let foot = if under { -reach } else { thickness + reach };
        let motor_slot = if sheet && !under && rng.chance(0.3) { metric::half_mm(rng.range(&(3.0..8.0)) * MM) } else { 0.0 };
        let finish = if sheet { Finish::sheet(rng) } else { Finish::aluminium(rng) };
        Self {
            flange,
            sheet,
            thickness,
            foot_thickness,
            width,
            height,
            axis_height,
            foot,
            gussets,
            motor_slot,
            foot_screw,
            foot_holes,
            foot_slot,
            finish,
        }
    }

    pub fn axis_height(&self) -> f32 {
        self.axis_height
    }

    fn lowest_axis(flange: &MotorFlange, sheet: bool, thickness: f32, foot_thickness: f32, under: bool) -> f32 {
        let s = flange.square;
        let spacing = flange.hole_radius() / 2f32.sqrt();
        let motor_head = if flange.tapped { head_radius(flange.metric()) } else { 0.6 * flange.screw };
        let bend = if sheet { 2.0 * thickness } else { foot_thickness + 1.0 * MM };
        let axis = (0.5 * s).max(bend + spacing + motor_head + 1.0 * MM).max(bend + 0.5 * flange.pilot + 2.0 * MM);
        if under { axis.max(0.5 * s + foot_thickness + 2.0 * MM) } else { axis }
    }

    pub fn min_axis_height(&self) -> f32 {
        Self::lowest_axis(&self.flange, self.sheet, self.thickness, self.foot_thickness, self.foot < 0.0)
    }

    pub fn set_axis_height(&mut self, height: f32) {
        let height = height.max(self.min_axis_height());
        self.height += height - self.axis_height;
        self.axis_height = height;
    }

    pub fn motor_holes(&self) -> [Vec3; 4] {
        self.flange.holes.map(|h| h + Vec3::Y * self.axis_height)
    }

    fn reach(&self) -> f32 {
        if self.foot > 0.0 { self.foot } else { self.thickness - self.foot }
    }

    fn foot_xz(&self) -> Vec<Vec2> {
        let head = head_radius(Metric::of(self.foot_screw / MM));
        let start = if self.sheet { 3.0 * self.thickness } else { self.thickness + 1.0 * MM } + head + 0.5 * self.foot_slot + 1.0 * MM;
        let end = self.reach() - head - 0.5 * self.foot_slot - 2.0 * MM;
        let xs = if self.foot_holes == 4 { vec![start, end.max(start)] } else { vec![0.5 * (start + end)] };
        let gusset = if self.gussets { 0.8 * self.thickness } else { 0.0 };
        let z = 0.5 * self.width - gusset - head - 1.5 * MM;
        xs.iter().flat_map(|&x| [Vec2::new(x, -z), Vec2::new(x, z)]).collect()
    }

    fn placed(&self) -> Affine3A {
        if self.foot > 0.0 {
            Affine3A::IDENTITY
        } else {
            Affine3A::from_translation(Vec3::X * self.thickness) * Affine3A::from_rotation_y(PI)
        }
    }

    pub fn foot_holes(&self) -> (Vec<Vec3>, &'static Metric, f32) {
        let m = Metric::of(self.foot_screw / MM);
        let t = self.placed();
        let seat = if self.counterbored_foot() { self.foot_thickness - m.counterbore().1 } else { self.foot_thickness };
        (self.foot_xz().iter().map(|p| t.transform_point3(Vec3::new(p.x, 0.0, p.y))).collect(), m, seat)
    }

    fn counterbored_foot(&self) -> bool {
        !self.sheet && self.foot_slot == 0.0 && self.foot_thickness >= Metric::of(self.foot_screw / MM).counterbore().1 + 2.0 * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let f = &self.flange;
        let mut part = Part::new(
            "motor_bracket",
            format!(
                "Motor bracket {}, {} {:.1} mm{}, {}",
                f.name,
                if self.sheet { "bent sheet" } else { "machined" },
                self.thickness / MM,
                if self.gussets { ", gusseted" } else { "" },
                self.finish.name()
            ),
        );
        let m = part.material(self.finish.material(rng, Grain::V));
        let place = self.placed();
        let (shape, hulls) = if self.sheet { self.sheet_shape() } else { self.machined_shape() };
        part.add(m, &shape.transformed(place));
        part.hulls(hulls.iter().map(|h| transformed(h, place)));
        part
    }

    fn plate_holes(&self, center: Vec2) -> Vec<Vec<Vec2>> {
        let f = &self.flange;
        let hole = |c: Vec2, r: f32| -> Vec<Vec2> {
            if self.motor_slot > 0.0 {
                let h = Vec2::new(0.5 * self.motor_slot, 0.0);
                slot(c - h, c + h, r, 12)
            } else {
                circle_at(c, r, 32)
            }
        };
        let screw = if f.tapped || self.sheet { 0.5 * f.metric().clearance_hole(Fit::Medium) } else { 0.5 * f.screw };
        let mut holes = vec![hole(center, 0.5 * f.pilot + 1.0 * MM)];
        holes.extend(f.holes.iter().map(|h| hole(center + Vec2::new(h.y, h.z), screw)));
        holes
    }

    fn sheet_shape(&self) -> (Shape, Vec<Hull>) {
        let t = self.thickness;
        let r = t;
        let w = self.width;
        let mut sheet = Sheet::new(t, r);
        let foot_frame = Frame::flat(Vec3::new(r + t, 0.0, 0.0));
        let lf = self.reach() - (r + t);
        let rc = (0.15 * w).min(6.0 * MM);
        let foot_outline = rounded(
            &[Vec2::new(0.0, -0.5 * w), Vec2::new(lf, -0.5 * w), Vec2::new(lf, 0.5 * w), Vec2::new(0.0, 0.5 * w)],
            &[Corner::Sharp, Corner::Fillet(rc), Corner::Fillet(rc), Corner::Sharp],
            true,
        );
        let clearance = 0.5 * Metric::of(self.foot_screw / MM).clearance_hole(Fit::Medium);
        let foot_holes: Vec<Vec<Vec2>> = self
            .foot_xz()
            .iter()
            .map(|p| {
                let c = Vec2::new(p.x - (r + t), -p.y);
                if self.foot_slot > 0.0 {
                    let h = Vec2::new(0.5 * self.foot_slot, 0.0);
                    slot(c - h, c + h, clearance, 12)
                } else {
                    circle_at(c, clearance, 24)
                }
            })
            .collect();
        sheet.flange(&foot_frame, &foot_outline, &foot_holes);
        let plate_frame = sheet.bend(&foot_frame, Vec2::new(0.0, 0.5 * w), Vec2::new(0.0, -0.5 * w), FRAC_PI_2);
        let hp = self.height - (r + t);
        let corner = Corner::Fillet(rc);
        let plate_outline = rounded(
            &[Vec2::new(0.0, w), Vec2::new(0.0, 0.0), Vec2::new(hp, 0.0), Vec2::new(hp, w)],
            &[Corner::Sharp, Corner::Sharp, corner, corner],
            true,
        );
        let center = Vec2::new(self.axis_height - (r + t), 0.5 * w);
        let holes: Vec<Vec<Vec2>> = self.plate_holes(Vec2::ZERO).into_iter().map(|h| h.into_iter().map(|p| p + center).collect()).collect();
        sheet.flange(&plate_frame, &plate_outline, &holes);
        (sheet.shape, sheet.hulls)
    }

    fn machined_shape(&self) -> (Shape, Vec<Hull>) {
        let (t, tf, w, h) = (self.thickness, self.foot_thickness, self.width, self.height);
        let f = &self.flange;
        let chamfer = 0.6 * MM;
        let mut plate = Block::between(Vec3::new(0.0, 0.0, -0.5 * w), Vec3::new(t, h, 0.5 * w), chamfer);
        let axis = Vec3::Y * self.axis_height;
        plate.drill(1, axis, f.pilot + 0.2 * MM);
        let (motor_face, motor_x, far_face, far_x) = if self.foot > 0.0 { (1, 0.0, 0, t) } else { (0, t, 1, 0.0) };
        let screw = f.metric();
        for &hole in &f.holes {
            let p = axis + hole;
            if !f.tapped {
                plate.tap(motor_face, p + Vec3::X * motor_x, screw, None);
            } else if t >= screw.counterbore().1 + 2.5 * MM {
                plate.counterbore(far_face, p + Vec3::X * far_x, screw);
            } else {
                plate.clearance(far_face, p + Vec3::X * far_x, screw);
            }
        }
        let reach = self.reach();
        let mut foot = Block::between(Vec3::new(0.5 * t, 0.0, -0.5 * w), Vec3::new(reach, tf, 0.5 * w), chamfer);
        let foot_screw = Metric::of(self.foot_screw / MM);
        for p in self.foot_xz() {
            let at = Vec3::new(p.x, tf, p.y);
            if self.foot_slot > 0.0 {
                let half = Vec3::X * 0.5 * self.foot_slot;
                foot.slot(2, at - half, at + half, foot_screw.clearance_hole(Fit::Medium));
            } else if self.counterbored_foot() {
                foot.counterbore(2, at, foot_screw);
            } else {
                foot.clearance(2, at, foot_screw);
            }
        }
        let mut shape = plate.shape();
        shape.append(&foot.shape());
        let mut hulls = vec![plate.hull(), foot.hull()];
        let rf = 0.6 * t.min(tf);
        let mut fillet = vec![Vec2::new(t - 0.2 * MM, tf - 0.2 * MM), Vec2::new(t + rf, tf - 0.2 * MM)];
        fillet.extend((0..=8).map(|k| {
            let a = -FRAC_PI_2 - FRAC_PI_2 * k as f32 / 8.0;
            Vec2::new(t + rf, tf + rf) + Vec2::from_angle(a) * rf
        }));
        fillet.push(Vec2::new(t - 0.2 * MM, tf + rf));
        let gusset = 0.8 * t;
        let span = if self.gussets { 0.5 * w - gusset } else { 0.5 * w };
        shape.append(&prism(&fillet, &[], -span, span, 0.0));
        if self.gussets {
            let lg = 0.75 * (reach - t);
            let hg = (0.75 * (h - tf)).min(1.3 * lg);
            let tri = [Vec2::new(t - 0.5 * MM, tf - 0.5 * MM), Vec2::new(t + lg, tf - 0.5 * MM), Vec2::new(t - 0.5 * MM, tf + hg)];
            for z in [0.5 * w - gusset, -0.5 * w] {
                shape.append(&prism(&tri, &[], z, z + gusset, 0.4 * MM));
                hulls.push(hull::prism(&tri, z, z + gusset));
            }
        }
        (shape, hulls)
    }
}

pub fn coupling_housing(rng: &mut Rng) -> Part {
    CouplingHousing::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct CouplingHousing {
    pub motor: MotorFlange,
    pub bell: bool,
    pub square: f32,
    pub axis_square: f32,
    pub length: f32,
    pub bore: f32,
    pub body: f32,
    pub flange: f32,
    pub windows: u32,
    pub axis_spacing: f32,
    pub axis_screw: f32,
    pub spigot: f32,
    pub finish: Finish,
}

impl CouplingHousing {
    pub fn sample(rng: &mut Rng) -> Self {
        let flange = MotorFlange::sample(rng);
        let coupling = (2.2 * flange.shaft + 8.0 * MM).min(0.55 * flange.square);
        Self::for_flange(flange, coupling, 1.4 * coupling, rng)
    }

    pub fn for_flange(motor: MotorFlange, coupling: f32, coupling_length: f32, rng: &mut Rng) -> Self {
        let s = motor.square;
        let bell = motor.tapped || rng.chance(0.4);
        let screw = metric::at_most((s / MM * 0.1).clamp(3.0, 8.0));
        let bore = metric::half_mm(coupling + rng.range(&(3.0..6.0)) * MM);
        let length = metric::half_mm(coupling_length + rng.range(&(10.0..24.0)) * MM);
        let finish = Finish::aluminium(rng);
        let spigot = if rng.chance(0.5) { metric::half_mm(bore + rng.range(&(6.0..12.0)) * MM) } else { 0.0 };
        if bell {
            let motor_head = if motor.tapped { head_radius(motor.metric()) } else { 0.0 };
            let wall = (0.1 * bore).max(3.0 * MM);
            let body = if motor.tapped { (motor.hole_radius() - motor_head).max(0.5 * bore + wall) } else { 0.5 * bore + wall + 1.0 * MM };
            let axis_r = body + head_radius(screw) + rng.range(&(0.5..3.0)) * MM;
            let axis_spacing = metric::half_mm(2.0 * axis_r / 2f32.sqrt());
            let axis_square =
                metric::half_mm((axis_spacing + 2.0 * (0.5 * screw.clearance_hole(Fit::Medium) + 4.0 * MM)).max(2.0 * body + 2.0 * MM));
            let flange = metric::half_mm((0.14 * s).clamp(5.0 * MM, 12.0 * MM));
            let windows = *rng.choose(&[2, 2, 4]);
            Self {
                motor,
                bell,
                square: metric::half_mm(s),
                axis_square,
                length: length.max(2.0 * flange + 2.0 * bore.min(30.0 * MM)),
                bore,
                body,
                flange,
                windows,
                axis_spacing,
                axis_screw: screw.d * MM,
                spigot: spigot.min(2.0 * body - 2.0 * MM),
                finish,
            }
        } else {
            let sink = 0.6 * motor.screw;
            let bore = bore.min(2.0 * (motor.hole_radius() - sink - 2.0 * MM)).min(s - 10.0 * MM);
            let square = metric::half_mm(s + rng.range(&(0.0..4.0)) * MM);
            let r = 0.5 * (0.5 * bore + 0.6 * screw.d * MM + 1.5 * MM + 0.5 * square - 0.6 * screw.d * MM - 2.0 * MM);
            Self {
                motor,
                bell,
                square,
                axis_square: square,
                length,
                bore,
                body: 0.5 * square,
                flange: 0.0,
                windows: if rng.chance(0.7) { 2 } else { 1 },
                axis_spacing: metric::half_mm(2.0 * r / 2f32.sqrt()),
                axis_screw: screw.d * MM,
                spigot: spigot.min(square - 4.0 * MM),
                finish,
            }
        }
    }

    pub fn length(&self) -> f32 {
        self.length
    }

    pub fn motor_screws(&self) -> [Vec3; 4] {
        self.motor.holes
    }

    pub fn axis_screws(&self) -> (Vec<Vec3>, &'static Metric) {
        let c = 0.5 * self.axis_spacing;
        let at = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)].iter().map(|&(y, z)| Vec3::new(self.length, y * c, z * c)).collect();
        (at, Metric::of(self.axis_screw / MM))
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (l, s, d) = (self.length, self.square, self.bore);
        let f = &self.motor;
        let mut part = Part::new(
            "coupling_housing",
            format!(
                "{} {} bore {:.0} L{:.0}, {}",
                if self.bell { "Bell housing" } else { "Motor block" },
                f.name,
                d / MM,
                l / MM,
                self.finish.name()
            ),
        );
        let m = part.material(self.finish.material(rng, Grain::U));
        let mut threads = Shape::new();
        let edge = 0.8 * MM;
        let mut body = if self.bell {
            let (fm, sa) = (self.flange, self.axis_square);
            Sdf::cylinder(Vec3::X * (0.5 * fm), Vec3::X * (l - 0.5 * fm), self.body).smooth_union(
                Sdf::rounded_box(Vec3::new(0.5 * fm, 0.0, 0.0), Vec3::new(fm, s, s), edge)
                    | Sdf::rounded_box(Vec3::new(l - 0.5 * fm, 0.0, 0.0), Vec3::new(fm, sa, sa), edge),
                2.0 * MM,
            )
        } else {
            Sdf::rounded_box(Vec3::new(0.5 * l, 0.0, 0.0), Vec3::new(l, s, s), edge)
        };
        if self.spigot > 0.0 {
            body = body | Sdf::cylinder(Vec3::X * (l - 0.5 * MM), Vec3::X * (l + 2.5 * MM), 0.5 * self.spigot);
        }
        let mut cut = vec![Sdf::cylinder(Vec3::X * -MM, Vec3::X * (l + 3.0 * MM), 0.5 * d)];
        if d < f.pilot + 0.1 * MM {
            cut.push(Sdf::cylinder(Vec3::X * -MM, Vec3::X * (f.pilot_height + 0.5 * MM), 0.5 * f.pilot + 0.05 * MM));
        }
        let margin = if self.bell { self.flange + 3.0 * MM } else { 0.18 * l };
        let rw = (0.32 * d).min(0.5 * (l - 2.0 * margin) - 0.5 * MM);
        let window = Sdf2::slot(Vec2::new(margin + rw, 0.0), Vec2::new(l - margin - rw, 0.0), rw);
        let reach = 0.5 * s.max(self.axis_square) + MM;
        cut.push(Sdf::extrude(window.clone(), Axis::Z, if self.windows == 1 { 0.0 } else { -reach }, reach));
        if self.windows == 4 {
            let across = Sdf2::slot(Vec2::new(margin + rw, 0.0), Vec2::new(l - margin - rw, 0.0), rw);
            cut.push(Sdf::extrude(across, Axis::Z, -reach, reach).rotate(glam::Quat::from_rotation_x(FRAC_PI_2)));
        }
        let motor_screw = f.metric();
        for &h in &f.holes {
            if f.tapped {
                cut.push(Sdf::cylinder(h - Vec3::X * MM, h + Vec3::X * (self.flange + MM), 0.5 * motor_screw.clearance_hole(Fit::Medium)));
            } else {
                let depth = if self.bell { self.flange - 0.3 * MM } else { (2.0 * f.screw).min(0.4 * l) };
                let (void, thread) = metric::tapped_void(h, Vec3::X, motor_screw, depth);
                cut.push(void);
                threads.append(&thread);
            }
        }
        let (axis, axis_screw) = self.axis_screws();
        for p in axis {
            if self.bell {
                cut.push(Sdf::cylinder(p + Vec3::X * MM, p - Vec3::X * (self.flange + MM), 0.5 * axis_screw.clearance_hole(Fit::Medium)));
            } else {
                let (void, thread) = metric::tapped_void(p, Vec3::NEG_X, axis_screw, (2.0 * axis_screw.d * MM).min(0.35 * l));
                cut.push(void);
                threads.append(&thread);
            }
        }
        let sdf = body - Sdf::union_all(cut);
        part.add(m, &mesh(&sdf, s.max(l)));
        if !threads.is_empty() {
            let t = part.material(self.finish.material(rng, Grain::U));
            part.add(t, &threads);
        }
        let to_x = Affine3A::from_rotation_z(-FRAC_PI_2);
        if self.bell {
            for h in hull::ring(0.5 * d, self.body, 0.0, l, 6) {
                part.hull(transformed(&h, to_x));
            }
            for (x0, x1, sq) in [(0.0, self.flange, s), (l - self.flange, l, self.axis_square)] {
                part.hulls(frame_hulls(x0, x1, sq, self.body));
            }
        } else {
            part.hulls(frame_hulls(0.0, l, s, 0.5 * d));
        }
        let symmetric = match (self.bell, self.windows) {
            (_, 1) => 1,
            (true, 4) => 4,
            _ => 2,
        };
        if symmetric > 1 {
            part.symmetry(Symmetry::cyclic(Vec3::X, symmetric));
        }
        part
    }
}

fn frame_hulls(x0: f32, x1: f32, square: f32, inner: f32) -> Vec<Hull> {
    let (h, i) = (0.5 * square, inner.min(0.5 * square - 0.5 * MM));
    vec![
        hull::cuboid(Vec3::new(x0, i, -h), Vec3::new(x1, h, h)),
        hull::cuboid(Vec3::new(x0, -h, -h), Vec3::new(x1, -i, h)),
        hull::cuboid(Vec3::new(x0, -i, i), Vec3::new(x1, i, h)),
        hull::cuboid(Vec3::new(x0, -i, -h), Vec3::new(x1, i, -i)),
    ]
}

pub fn fold_back_housing(rng: &mut Rng) -> Part {
    FoldBackHousing::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct FoldBackHousing {
    pub motor: MotorFlange,
    pub center_distance: f32,
    pub room: f32,
    pub depth: f32,
    pub wall: f32,
    pub floor: f32,
    pub screw_bore: f32,
    pub axis_spacing: f32,
    pub axis_screw: f32,
    pub cover_thickness: f32,
    pub cover_screw: f32,
    pub cover: bool,
    pub finish: Finish,
}

impl FoldBackHousing {
    pub fn sample(rng: &mut Rng) -> Self {
        let motor = MotorFlange::sample(rng);
        let pulley = (motor.shaft * rng.range(&(2.5..4.5))).max(14.0 * MM);
        let center = pulley * rng.range(&(1.6..3.0));
        let width = metric::half_mm(pulley * rng.range(&(0.5..0.9)));
        let mut s = Self::for_drive(motor, pulley, pulley, center, width, rng);
        s.cover = rng.chance(0.3);
        s
    }

    pub fn for_drive(motor: MotorFlange, screw_pulley: f32, motor_pulley: f32, center: f32, belt_width: f32, rng: &mut Rng) -> Self {
        let axis_screw = metric::at_most((motor.square / MM * 0.08).clamp(3.0, 6.0));
        let screw_bore = metric::half_mm(0.6 * screw_pulley);
        let axis_r = 0.5 * screw_bore + head_radius(axis_screw) + 1.5 * MM;
        let motor_head = if motor.tapped { head_radius(motor.metric()) } else { 0.0 };
        let room = (0.5 * screw_pulley.max(motor_pulley) + 4.0 * MM)
            .max(motor.hole_radius() + motor_head + 1.0 * MM)
            .max(axis_r + head_radius(axis_screw) + 1.0 * MM)
            .max(0.5 * motor.pilot + 3.0 * MM);
        let cover_screw = if room > 30.0 * MM { 4.0 } else { 3.0 } * MM;
        Self {
            motor,
            center_distance: center.max(0.5 * (screw_pulley + motor_pulley) + 3.0 * MM),
            room: metric::half_mm(room),
            depth: metric::half_mm(belt_width + rng.range(&(6.0..12.0)) * MM),
            wall: metric::half_mm((2.0 * cover_screw + rng.range(&(1.0..3.0)) * MM).max(5.0 * MM)),
            floor: metric::half_mm(rng.range(&(6.0..10.0)) * MM),
            screw_bore,
            axis_spacing: metric::half_mm(2.0 * axis_r / 2f32.sqrt()),
            axis_screw: axis_screw.d * MM,
            cover_thickness: metric::half_mm(rng.range(&(3.0..5.0)) * MM),
            cover_screw,
            cover: false,
            finish: Finish::aluminium(rng),
        }
    }

    pub fn motor_axis(&self) -> Vec3 {
        Vec3::new(0.0, -self.center_distance, 0.0)
    }

    pub fn rim(&self) -> f32 {
        self.floor + self.depth
    }

    pub fn cover_screws(&self) -> Vec<Vec3> {
        let (c, r) = (self.center_distance, self.room + 0.5 * self.wall);
        let x = self.rim();
        let mut at = vec![Vec3::new(x, r, 0.0), Vec3::new(x, -c - r, 0.0)];
        for y in [0.0, -c] {
            at.extend([Vec3::new(x, y, r), Vec3::new(x, y, -r)]);
        }
        if c > 3.0 * r {
            at.extend([Vec3::new(x, -0.5 * c, r), Vec3::new(x, -0.5 * c, -r)]);
        }
        at
    }

    pub fn axis_screws(&self) -> (Vec<Vec3>, &'static Metric) {
        let c = 0.5 * self.axis_spacing;
        let at = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)].iter().map(|&(y, z)| Vec3::new(0.0, y * c, z * c)).collect();
        (at, Metric::of(self.axis_screw / MM))
    }

    pub fn motor_screws(&self) -> [Vec3; 4] {
        self.motor.holes.map(|h| h + self.motor_axis())
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (c, r, w) = (self.center_distance, self.room, self.wall);
        let e = 1.0 * MM;
        let outline = |r: f32| Sdf2::slot(Vec2::ZERO, Vec2::new(-c, 0.0), r);
        let rim = self.rim();
        let mut part = Part::new(
            "fold_back_housing",
            format!(
                "Belt fold-back {} {}, {:.0} mm centers, {}",
                if self.cover { "cover" } else { "housing" },
                self.motor.name,
                c / MM,
                self.finish.name()
            ),
        );
        let m = part.material(self.finish.material(rng, Grain::U));
        let size = 2.0 * (r + w) + c;
        let center = Vec3::new(0.0, -0.5 * c, 0.0);
        if self.cover {
            let ct = self.cover_thickness;
            let plate = Sdf::extrude(outline(r + w - e), Axis::X, rim + e, rim + ct - e).offset(e);
            let screw = Metric::of(self.cover_screw / MM);
            let holes = self.cover_screws().into_iter().map(|p| {
                Sdf::cylinder(p - Vec3::X * MM, p + Vec3::X * (ct + MM), 0.5 * screw.clearance_hole(Fit::Medium))
                    | Sdf::cone(
                        p + Vec3::X * (ct - 0.4 * MM),
                        p + Vec3::X * (ct + 0.01 * MM),
                        0.5 * screw.clearance_hole(Fit::Medium),
                        0.5 * screw.clearance_hole(Fit::Medium) + 0.45 * MM,
                    )
            });
            part.add(m, &mesh(&(plate - Sdf::union_all(holes)), size));
            part.hull(hull::prism(&stadium(c, r + w), rim, rim + ct).iter().map(|p| Vec3::new(p.z, p.y, p.x)).collect());
            part.symmetry(
                Symmetry::dihedral(Vec3::X, 2, Vec3::Z).transformed(Affine3A::from_translation(center + Vec3::X * (rim + 0.5 * ct))),
            );
            return part;
        }
        let shell = Sdf::extrude(outline(r + w - e), Axis::X, e, rim - e).offset(e);
        let inside = Sdf::extrude(outline(r), Axis::X, self.floor, rim + MM);
        let mut body = shell.smooth_subtract(inside, 1.5 * MM);
        let mut cut = Vec::new();
        let mut threads = Shape::new();
        let through = |at: Vec3, d: f32| Sdf::cylinder(at - Vec3::X * MM, at + Vec3::X * (self.floor + MM), 0.5 * d);
        let motor = self.motor_axis();
        cut.push(through(motor, self.motor.pilot + 0.3 * MM));
        cut.push(through(Vec3::ZERO, self.screw_bore));
        let ms = self.motor.metric();
        for h in self.motor_screws() {
            if self.motor.tapped {
                cut.push(through(h, ms.clearance_hole(Fit::Medium)));
            } else {
                let (void, thread) = metric::tapped_void(h, Vec3::X, ms, self.floor - 0.6 * MM);
                cut.push(void);
                threads.append(&thread);
            }
        }
        let (axis, screw) = self.axis_screws();
        let (cd, ct) = screw.counterbore();
        let ct = ct.min(self.floor - 2.0 * MM);
        for p in axis {
            cut.push(through(p, screw.clearance_hole(Fit::Medium)));
            cut.push(Sdf::cylinder(p + Vec3::X * (self.floor - ct), p + Vec3::X * (self.floor + MM), 0.5 * cd));
        }
        let cs = Metric::of(self.cover_screw / MM);
        for p in self.cover_screws() {
            let (void, thread) = metric::tapped_void(p, Vec3::NEG_X, cs, (2.2 * cs.d * MM).min(self.depth - 3.0 * MM));
            cut.push(void);
            threads.append(&thread);
        }
        body = body - Sdf::union_all(cut);
        part.add(m, &mesh(&body, size));
        let tm = part.material(self.finish.material(rng, Grain::U));
        part.add(tm, &threads);
        let to_part = |h: Hull| -> Hull { h.iter().map(|p| Vec3::new(p.z, p.y, p.x)).collect() };
        part.hull(to_part(hull::prism(&stadium(c, r + w), 0.0, self.floor)));
        for piece in stadium_wall(c, r, r + w) {
            part.hull(to_part(hull::prism(&piece, self.floor, rim)));
        }
        part
    }
}

fn stadium(c: f32, r: f32) -> Vec<Vec2> {
    let mut pts = Vec::new();
    for k in 0..=8 {
        let a = PI * k as f32 / 8.0;
        pts.push(Vec2::new(r * a.cos(), r * a.sin()));
    }
    for k in 0..=8 {
        let a = PI + PI * k as f32 / 8.0;
        pts.push(Vec2::new(r * a.cos(), -c + r * a.sin()));
    }
    pts
}

fn stadium_wall(c: f32, r0: f32, r1: f32) -> Vec<Vec<Vec2>> {
    let mut pieces = Vec::new();
    for (y, a0) in [(0.0, 0.0), (-c, PI)] {
        for k in 0..3 {
            let (a, b) = (a0 + PI * k as f32 / 3.0, a0 + PI * (k + 1) as f32 / 3.0);
            let mut p = Vec::new();
            for j in 0..=3 {
                let t = a + (b - a) * j as f32 / 3.0;
                p.push(Vec2::new(r1 * t.cos(), y + r1 * t.sin()));
            }
            for j in (0..=3).rev() {
                let t = a + (b - a) * j as f32 / 3.0;
                p.push(Vec2::new(r0 * t.cos(), y + r0 * t.sin()));
            }
            pieces.push(p);
        }
    }
    for s in [-1.0f32, 1.0] {
        pieces.push(vec![Vec2::new(s * r0, 0.0), Vec2::new(s * r1, 0.0), Vec2::new(s * r1, -c), Vec2::new(s * r0, -c)]);
    }
    pieces
}
