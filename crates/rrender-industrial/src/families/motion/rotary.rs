use std::f32::consts::{FRAC_PI_2, PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::{Finish, MotorFlange, mesh};
use crate::families::bearings::toolkit::polar;
use crate::families::molded::split;
use crate::finish::{self, Grain};
use crate::mesh::{Shape, gcd};
use crate::metric::{self, Fit, MM, Metric};
use crate::sdf::{Axis, Sdf, Sdf2};
use crate::{Part, hull};

const GRID_PITCHES: [f32; 4] = [20.0, 25.0, 40.0, 50.0];
const TRIANGLE_BUDGET: f32 = 285_000.0;

const T_SLOTS: [(f32, f32, f32, f32); 5] =
    [(8.0, 14.5, 6.0, 16.0), (10.0, 16.0, 7.0, 18.0), (12.0, 20.0, 8.0, 22.0), (14.0, 23.0, 9.0, 25.0), (18.0, 30.0, 12.0, 32.0)];

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TableTop {
    RadialSlots(u32),
    ParallelSlots(u32),
    Grid,
    Circles,
}

pub fn turntable(rng: &mut Rng) -> Part {
    Turntable::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct Turntable {
    pub diameter: f32,
    pub thickness: f32,
    pub top: TableTop,
    pub slot: usize,
    pub thread: f32,
    pub pitch: f32,
    pub center_bore: f32,
    pub hub_screws: u32,
    pub hub_pcd: f32,
    pub hub_screw: f32,
    pub finish: Finish,
}

impl Turntable {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::new(metric::half_mm(rng.range(&(100.0..340.0)) * MM), rng)
    }

    pub fn new(diameter: f32, rng: &mut Rng) -> Self {
        let top = match rng.below(8) {
            0..=2 => TableTop::RadialSlots(*rng.choose(if diameter < 0.18 { &[3, 4][..] } else { &[4, 6, 8][..] })),
            3 | 4 => TableTop::ParallelSlots(if diameter < 0.2 { 2 } else { *rng.choose(&[2, 4]) }),
            5 | 6 => TableTop::Grid,
            _ => TableTop::Circles,
        };
        let slot = if diameter < 0.16 {
            rng.below(2)
        } else if diameter < 0.26 {
            1 + rng.below(2)
        } else {
            2 + rng.below(2)
        };
        let slotted = matches!(top, TableTop::RadialSlots(_) | TableTop::ParallelSlots(_));
        let thickness = metric::half_mm(if slotted {
            T_SLOTS[slot].3 * MM + rng.range(&(5.0..12.0)) * MM
        } else {
            (0.08 * diameter).clamp(12.0 * MM, 30.0 * MM)
        });
        let thread = *rng.choose(if diameter < 0.2 { &[5.0, 6.0][..] } else { &[6.0, 8.0, 10.0][..] }) * MM;
        let pitch = *rng.choose(if diameter < 0.2 { &[20.0, 25.0][..] } else { &[25.0, 40.0, 50.0][..] }) * MM;
        let pitch = if top == TableTop::Circles { 6.0 * thread } else { pitch };
        let center_bore = metric::half_mm(diameter * rng.range(&(0.1..0.25)));
        let hub_screw = metric::at_most((diameter / MM * 0.035).clamp(4.0, 10.0)).d * MM;
        let hub_pcd = metric::half_mm(center_bore + 2.0 * (Metric::of(hub_screw / MM).counterbore().0 + rng.range(&(3.0..10.0)) * MM));
        let hub_screws = *rng.choose(&[6, 8, 8, 12]);
        let finish = match rng.below(5) {
            0 | 1 => Finish::Steel,
            2 => Finish::BlackOxide,
            3 => Finish::Aluminium,
            _ => Finish::aluminium(rng),
        };
        let mut table = Self { diameter, thickness, top, slot, thread, pitch, center_bore, hub_screws, hub_pcd, hub_screw, finish };
        table.check_top();
        table
    }

    pub fn for_hub(diameter: f32, pcd: f32, screws: u32, screw: f32, bore: f32, rng: &mut Rng) -> Self {
        let mut table = Self::new(diameter, rng);
        (table.hub_pcd, table.hub_screws, table.hub_screw, table.center_bore) = (pcd, screws, screw, bore);
        table.check_top();
        table
    }

    fn check_top(&mut self) {
        let table = &*self;
        let diameter = table.diameter;
        self.top = match table.top {
            TableTop::ParallelSlots(n) if !table.fits(n) => {
                if table.fits(2) {
                    TableTop::ParallelSlots(2)
                } else {
                    TableTop::Grid
                }
            }
            TableTop::RadialSlots(n) if table.radial_start(n) > 0.7 * 0.5 * diameter => TableTop::Grid,
            top => top,
        };
        while self.expected_triangles() > TRIANGLE_BUDGET {
            self.pitch = match self.top {
                TableTop::Grid => GRID_PITCHES.iter().map(|p| p * MM).find(|&p| p > self.pitch + 1e-6).unwrap_or(self.pitch + 25.0 * MM),
                _ => 1.25 * self.pitch,
            };
        }
    }

    fn tapped_depth(&self) -> f32 {
        (1.5 * self.thread).min(self.thickness - 4.0 * MM)
    }

    fn expected_triangles(&self) -> f32 {
        let holes = self.top_holes().len() as f32;
        if holes == 0.0 {
            return 0.0;
        }
        let screw = Metric::of(self.thread / MM);
        let (_, thread) = metric::tapped_void(Vec3::ZERO, Vec3::NEG_Y, screw, self.tapped_depth());
        40_000.0 + 100.0 * self.diameter / MM + holes * (thread.triangle_count() as f32 + 130.0 * screw.d)
    }

    fn radial_start(&self, n: u32) -> f32 {
        let b = T_SLOTS[self.slot].1 * MM;
        let (cd, _) = Metric::of(self.hub_screw / MM).counterbore();
        (0.5 * self.hub_pcd + 0.5 * cd + 0.5 * b + 2.0 * MM)
            .max(0.5 * self.center_bore + 0.5 * b + 6.0 * MM)
            .max(0.5 * b / (0.85 * PI / n as f32).sin())
    }

    pub fn hub_screw_seats(&self) -> (Vec<Vec3>, &'static Metric) {
        let m = Metric::of(self.hub_screw / MM);
        let y = self.thickness - m.counterbore().1;
        let phase = self.hub_phase();
        let at = (0..self.hub_screws).map(|k| polar(0.5 * self.hub_pcd, phase + TAU * k as f32 / self.hub_screws as f32, y)).collect();
        (at, m)
    }

    fn hub_phase(&self) -> f32 {
        match self.top {
            TableTop::RadialSlots(n) => PI / n as f32,
            TableTop::ParallelSlots(_) => PI / self.hub_screws as f32,
            _ => 0.0,
        }
    }

    fn parallel(&self, n: u32) -> Vec<f32> {
        let b = T_SLOTS[self.slot].1 * MM;
        let (cd, _) = Metric::of(self.hub_screw / MM).counterbore();
        let inner = 0.5 * self.hub_pcd + 0.5 * cd + 0.5 * b + 2.0 * MM;
        let spacing = (0.7 * self.diameter / n as f32).max(2.0 * inner);
        (0..n).map(|k| (k as f32 - 0.5 * (n - 1) as f32) * spacing).collect()
    }

    fn fits(&self, n: u32) -> bool {
        let b = T_SLOTS[self.slot].1 * MM;
        self.parallel(n).iter().all(|z| z.abs() + 0.5 * b + 8.0 * MM < 0.5 * self.diameter)
    }

    pub fn top_holes(&self) -> Vec<Vec3> {
        let r = 0.5 * self.diameter;
        let t = self.thickness;
        let (cb, _) = Metric::of(self.hub_screw / MM).counterbore();
        let clear = 0.5 * self.hub_pcd + 0.5 * cb + 0.6 * self.thread + 3.0 * MM;
        let edge = r - 0.6 * self.thread - 5.0 * MM;
        match self.top {
            TableTop::Grid => {
                let n = (edge / self.pitch).floor() as i32;
                let mut at = Vec::new();
                for i in -n..=n {
                    for k in -n..=n {
                        let p = Vec2::new(i as f32, k as f32) * self.pitch;
                        if p.length() < edge && p.length() > clear {
                            at.push(Vec3::new(p.x, t, p.y));
                        }
                    }
                }
                at
            }
            TableTop::Circles => {
                let mut at = Vec::new();
                let (r0, r1) = (clear + 0.3 * (edge - clear), edge);
                for (radius, n) in
                    [(r0, 6u32.max((TAU * r0 / self.pitch) as u32 / 2 * 2)), (r1, 8u32.max((TAU * r1 / self.pitch) as u32 / 4 * 4))]
                {
                    if radius < clear {
                        continue;
                    }
                    for k in 0..n {
                        at.push(polar(radius, PI / n as f32 + TAU * k as f32 / n as f32, t));
                    }
                }
                at
            }
            _ => Vec::new(),
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (r, t) = (0.5 * self.diameter, self.thickness);
        let top = match self.top {
            TableTop::RadialSlots(n) => format!("{n} radial T-slots {}", T_SLOTS[self.slot].0),
            TableTop::ParallelSlots(n) => format!("{n} T-slots {}", T_SLOTS[self.slot].0),
            TableTop::Grid => format!("M{:.0} grid {:.0}", self.thread / MM, self.pitch / MM),
            TableTop::Circles => format!("M{:.0} bolt circles", self.thread / MM),
        };
        let mut part = Part::new("turntable", format!("Turntable Ø{:.0}×{:.0}, {top}, {}", self.diameter / MM, t / MM, self.finish.name()));
        let m = part.material(self.finish.material(rng, Grain::U));
        let c = (0.04 * t).clamp(0.8 * MM, 2.0 * MM);
        let disc = Sdf::revolve(Sdf2::polygon(&[
            Vec2::new(0.0, 0.0),
            Vec2::new(r - c, 0.0),
            Vec2::new(r, c),
            Vec2::new(r, t - c),
            Vec2::new(r - c, t),
            Vec2::new(0.0, t),
        ]));
        let mut cut = Vec::new();
        let mut threads = Shape::new();
        let rb = 0.5 * self.center_bore;
        cut.push(Sdf::cylinder(Vec3::Y * -MM, Vec3::Y * (t + MM), rb));
        cut.push(Sdf::cylinder(Vec3::Y * (t - 3.0 * MM), Vec3::Y * (t + MM), rb + 0.12 * rb.max(10.0 * MM)));
        let (seats, hub) = self.hub_screw_seats();
        let (cd, _) = hub.counterbore();
        for s in seats {
            let p = Vec3::new(s.x, 0.0, s.z);
            cut.push(Sdf::cylinder(p - Vec3::Y * MM, p + Vec3::Y * (t + MM), 0.5 * hub.clearance_hole(Fit::Medium)));
            cut.push(Sdf::cylinder(Vec3::new(p.x, s.y, p.z), Vec3::new(p.x, t + MM, p.z), 0.5 * cd));
        }
        let (a, b, cu, h) = T_SLOTS[self.slot];
        let (a, b, cu, h) = (a * MM, b * MM, cu * MM, h * MM);
        let t_slot = |from: Vec2, to: Vec2| {
            Sdf::extrude(Sdf2::slot(from, to, 0.5 * a), Axis::Y, t - h + cu - 0.1 * MM, t + MM)
                | Sdf::extrude(Sdf2::slot(from, to, 0.5 * b), Axis::Y, t - h, t - h + cu)
        };
        match self.top {
            TableTop::RadialSlots(n) => {
                let r_in = self.radial_start(n);
                cut.push(t_slot(Vec2::new(r_in, 0.0), Vec2::new(r + b, 0.0)).polar(n));
            }
            TableTop::ParallelSlots(n) => {
                for z in self.parallel(n) {
                    cut.push(t_slot(Vec2::new(-r - b, z), Vec2::new(r + b, z)));
                }
            }
            _ => {
                let screw = Metric::of(self.thread / MM);
                for p in self.top_holes() {
                    let (void, thread) = metric::tapped_void(p, Vec3::NEG_Y, screw, self.tapped_depth());
                    cut.push(void);
                    threads.append(&thread);
                }
            }
        }
        let sdf = disc.smooth_subtract(Sdf::union_all(cut), 0.4 * MM);
        part.add(m, &mesh(&sdf, self.diameter));
        if !threads.is_empty() {
            let tm = part.material(self.finish.material(rng, Grain::U));
            part.add(tm, &threads);
        }
        part.hull(hull::cylinder(r, 0.0, t));
        let n = match self.top {
            TableTop::RadialSlots(n) => gcd(n, self.hub_screws),
            TableTop::ParallelSlots(_) => 2,
            TableTop::Grid => gcd(4, self.hub_screws),
            TableTop::Circles => {
                let holes = self.top_holes().len() as u32;
                gcd(gcd(holes, self.hub_screws), 2)
            }
        };
        if n > 1 {
            part.symmetry(Symmetry::cyclic(Vec3::Y, n));
        }
        part
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RotaryDrive {
    Worm,
    Belt,
}

pub fn rotary_table_housing(rng: &mut Rng) -> Part {
    RotaryTableHousing::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct RotaryTableHousing {
    pub width: f32,
    pub height: f32,
    pub round: bool,
    pub flange: f32,
    pub flange_thickness: f32,
    pub seat: f32,
    pub seat_depth: f32,
    pub bore: f32,
    pub drive: RotaryDrive,
    pub center_distance: f32,
    pub worm_bore: f32,
    pub worm_height: f32,
    pub motor: MotorFlange,
    pub mount_screw: f32,
    pub top_holes: u32,
    pub top_pcd: f32,
    pub top_screw: f32,
    pub finish: Finish,
}

impl RotaryTableHousing {
    pub fn sample(rng: &mut Rng) -> Self {
        let seat = metric::half_mm(rng.range(&(60.0..180.0)) * MM);
        let drive = if rng.chance(0.65) { RotaryDrive::Worm } else { RotaryDrive::Belt };
        let motor = MotorFlange::nema(*rng.choose(if seat < 0.1 { &[14, 17, 17][..] } else { &[17, 23, 23, 34][..] }));
        Self::for_bearing(seat, drive, motor, rng)
    }

    pub fn for_bearing(seat: f32, drive: RotaryDrive, motor: MotorFlange, rng: &mut Rng) -> Self {
        let top_screw = metric::at_most((seat / MM * 0.05).clamp(4.0, 8.0));
        let top_pcd = metric::half_mm(seat + 2.0 * (0.6 * top_screw.d * MM + rng.range(&(2.5..5.0)) * MM));
        let wall = (0.6 * top_screw.d * MM + 4.0 * MM).max(6.0 * MM);
        let worm_bore = metric::half_mm((0.25 * seat).clamp(18.0 * MM, 42.0 * MM).max(motor.pilot + 0.1 * MM));
        let center_distance = match drive {
            RotaryDrive::Worm => metric::half_mm(0.38 * seat + 0.5 * worm_bore),
            RotaryDrive::Belt => metric::half_mm(0.5 * top_pcd + 0.5 * motor.square + rng.range(&(8.0..20.0)) * MM),
        };
        let width = match drive {
            RotaryDrive::Worm => (top_pcd + 2.0 * wall).max(2.0 * (center_distance + 0.5 * worm_bore + wall)),
            RotaryDrive::Belt => top_pcd + 2.0 * wall,
        };
        let width = metric::half_mm(width + rng.range(&(0.0..12.0)) * MM).max(motor.square + 4.0 * MM);
        let seat_depth = metric::half_mm(rng.range(&(8.0..16.0)) * MM);
        let floor = rng.range(&(8.0..14.0)) * MM;
        let worm_height = metric::half_mm(floor + 0.5 * worm_bore + 4.0 * MM);
        let height = metric::half_mm((worm_height + 0.5 * worm_bore + seat_depth + 6.0 * MM).max(0.35 * width));
        let mount_screw = metric::at_most((width / MM * 0.05).clamp(5.0, 10.0));
        let flange = metric::half_mm(width + 2.0 * (Metric::of(mount_screw.d).counterbore().0 + 4.0 * MM));
        let finish = if rng.chance(0.5) { Finish::Painted(finish::machine_color(rng)) } else { Finish::aluminium(rng) };
        Self {
            width,
            height,
            round: drive == RotaryDrive::Belt && rng.chance(0.5),
            flange,
            flange_thickness: metric::half_mm(rng.range(&(8.0..14.0)) * MM),
            seat,
            seat_depth,
            bore: metric::half_mm(seat * rng.range(&(0.25..0.45))),
            drive,
            center_distance,
            worm_bore,
            worm_height,
            motor,
            mount_screw: mount_screw.d * MM,
            top_holes: *rng.choose(&[6, 8, 12]),
            top_pcd,
            top_screw: top_screw.d * MM,
            finish,
        }
    }

    pub fn seat(&self) -> (f32, f32, f32) {
        (self.height, self.seat, self.seat_depth)
    }

    fn lobe(&self) -> (f32, f32) {
        (0.5 * self.motor.square + 4.0 * MM, (0.6 * self.height).max(self.flange_thickness + 15.0 * MM))
    }

    pub fn motor_frame(&self) -> Affine3A {
        match self.drive {
            RotaryDrive::Worm => {
                Affine3A::from_translation(Vec3::new(0.5 * self.width + 2.0 * MM, self.worm_height, self.center_distance))
                    * Affine3A::from_rotation_y(PI)
            }
            RotaryDrive::Belt => {
                Affine3A::from_translation(Vec3::new(0.0, self.lobe().1, self.center_distance)) * Affine3A::from_rotation_z(-FRAC_PI_2)
            }
        }
    }

    pub fn worm_axis(&self) -> (Vec3, Vec3) {
        (Vec3::new(-0.5 * self.width, self.worm_height, self.center_distance), Vec3::X)
    }

    pub fn top_screws(&self) -> (Vec<Vec3>, &'static Metric) {
        let n = self.top_holes;
        let at = (0..n).map(|k| polar(0.5 * self.top_pcd, PI / n as f32 + TAU * k as f32 / n as f32, self.height)).collect();
        (at, Metric::of(self.top_screw / MM))
    }

    pub fn mount_screws(&self) -> (Vec<Vec3>, &'static Metric) {
        let m = Metric::of(self.mount_screw / MM);
        let e = 0.5 * self.flange - 0.5 * m.counterbore().0 - 3.0 * MM;
        let y = self.flange_thickness - m.counterbore().1;
        (vec![Vec3::new(e, y, e), Vec3::new(-e, y, e), Vec3::new(-e, y, -e), Vec3::new(e, y, -e)], m)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (w, h) = (self.width, self.height);
        let mut part = Part::new(
            "rotary_table_housing",
            format!(
                "Rotary table housing {:.0}×{:.0}, bearing seat Ø{:.0}, {} drive {}, {}",
                w / MM,
                h / MM,
                self.seat / MM,
                if self.drive == RotaryDrive::Worm { "worm" } else { "belt" },
                self.motor.name,
                self.finish.name()
            ),
        );
        let e = 1.0 * MM;
        let column = |width: f32, y0: f32, y1: f32, corner: f32| {
            Sdf::extrude(Sdf2::rect(Vec2::ZERO, Vec2::splat(width - 2.0 * e), (corner - e).max(0.5 * MM)), Axis::Y, y0 + e, y1 - e)
                .offset(e)
        };
        let mid = 0.5 * self.flange_thickness;
        let body = if self.round {
            Sdf::cylinder(Vec3::Y * (mid + e), Vec3::Y * (h - e), 0.5 * w - e).offset(e)
        } else {
            column(w, mid, h, 0.12 * w)
        };
        let base = column(self.flange, 0.0, self.flange_thickness, 0.08 * self.flange);
        let mut solid = body.smooth_union(base, 3.0 * MM);
        let cd = self.center_distance;
        let (lobe_r, lobe_h) = self.lobe();
        match self.drive {
            RotaryDrive::Worm => {
                let pad = 0.5 * self.motor.square + 2.0 * MM;
                let at = Vec3::new(0.0, self.worm_height, cd);
                solid = solid.smooth_union(
                    Sdf::rounded_box(at + Vec3::X * (0.5 * w - 2.0 * MM), Vec3::new(8.0 * MM, 2.0 * pad, 2.0 * pad), 1.5 * MM)
                        | Sdf::cylinder(
                            at - Vec3::X * (0.5 * w + 2.0 * MM),
                            at - Vec3::X * (0.5 * w - 6.0 * MM),
                            0.5 * self.worm_bore + 7.0 * MM,
                        ),
                    2.5 * MM,
                );
            }
            RotaryDrive::Belt => {
                solid = solid.smooth_union(
                    Sdf::cylinder(Vec3::new(0.0, mid + e, cd), Vec3::new(0.0, lobe_h - e, cd), lobe_r - e).offset(e)
                        | Sdf::extrude(
                            Sdf2::rect(Vec2::new(0.0, 0.5 * cd), Vec2::new(2.0 * lobe_r - 2.0 * e, cd), 0.0),
                            Axis::Y,
                            mid + e,
                            lobe_h - e,
                        )
                        .offset(e),
                    3.0 * MM,
                );
            }
        }
        let mut cut = Vec::new();
        let mut threads = Shape::new();
        let top = h;
        cut.push(Sdf::cylinder(Vec3::Y * (top - self.seat_depth), Vec3::Y * (top + MM), 0.5 * self.seat));
        cut.push(Sdf::cylinder(Vec3::Y * -MM, Vec3::Y * (top + MM), 0.5 * self.bore));
        let cavity = match self.drive {
            RotaryDrive::Worm => (cd - 0.25 * self.worm_bore).min(0.5 * self.seat - 2.0 * MM),
            RotaryDrive::Belt => 0.5 * self.seat - 4.0 * MM,
        };
        let floor = self.worm_height - 0.5 * self.worm_bore - 4.0 * MM;
        cut.push(Sdf::cylinder(Vec3::Y * floor.max(self.flange_thickness * 0.6), Vec3::Y * (top - self.seat_depth + 0.1 * MM), cavity));
        match self.drive {
            RotaryDrive::Worm => {
                let at = Vec3::new(0.0, self.worm_height, cd);
                cut.push(Sdf::cylinder(at - Vec3::X * (w + MM), at + Vec3::X * (w + MM), 0.5 * self.worm_bore));
                cut.push(Sdf::cylinder(
                    at - Vec3::X * (0.5 * w + 3.0 * MM),
                    at - Vec3::X * (0.5 * w - 10.0 * MM),
                    0.5 * self.worm_bore + 3.0 * MM,
                ));
            }
            RotaryDrive::Belt => {
                cut.push(Sdf::extrude(
                    Sdf2::slot(Vec2::ZERO, Vec2::new(0.0, cd), lobe_r - 6.0 * MM),
                    Axis::Y,
                    floor.max(self.flange_thickness * 0.6),
                    lobe_h - 6.0 * MM,
                ));
            }
        }
        let frame = self.motor_frame();
        let shaft_dir = frame.transform_vector3(Vec3::X);
        let face = frame.transform_point3(Vec3::ZERO);
        cut.push(Sdf::cylinder(face - shaft_dir * MM, face + shaft_dir * 10.0 * MM, 0.5 * self.motor.pilot + 0.1 * MM));
        let ms = self.motor.metric();
        for hole in self.motor.holes {
            let p = frame.transform_point3(hole);
            if self.motor.tapped {
                cut.push(Sdf::cylinder(p - shaft_dir * MM, p + shaft_dir * 6.0 * MM, 0.5 * ms.clearance_hole(Fit::Medium)));
            } else {
                let (void, thread) = metric::tapped_void(p, shaft_dir, ms, 2.0 * ms.d * MM);
                cut.push(void);
                threads.append(&thread);
            }
        }
        let (holes, screw) = self.top_screws();
        for p in holes {
            let (void, thread) = metric::tapped_void(p, Vec3::NEG_Y, screw, (1.6 * screw.d * MM).min(self.seat_depth + 6.0 * MM));
            cut.push(void);
            threads.append(&thread);
        }
        let (seats, mount) = self.mount_screws();
        let (cb, _) = mount.counterbore();
        for s in seats {
            cut.push(Sdf::cylinder(
                Vec3::new(s.x, -MM, s.z),
                Vec3::new(s.x, self.flange_thickness + MM, s.z),
                0.5 * mount.clearance_hole(Fit::Medium),
            ));
            cut.push(Sdf::cylinder(s, Vec3::new(s.x, h, s.z), 0.5 * cb));
        }
        let sdf = solid - Sdf::union_all(cut);
        let shape = mesh(&sdf, self.flange.max(h));
        let (seat_r, bore_r) = (0.5 * self.seat, 0.5 * self.bore);
        let worm_at = Vec3::new(0.0, self.worm_height, cd);
        let machined = |p: Vec3| {
            let r = Vec2::new(p.x, p.z).length();
            p.y > h - 0.05 * MM
                || (r < seat_r + 0.05 * MM && p.y > h - self.seat_depth - 0.1 * MM)
                || r < bore_r + 0.05 * MM
                || p.y < 0.05 * MM
                || (self.drive == RotaryDrive::Worm
                    && Vec2::new(p.y - worm_at.y, p.z - worm_at.z).length() < 0.5 * self.worm_bore + 3.1 * MM)
                || (self.drive == RotaryDrive::Worm && p.x > 0.5 * w + 1.9 * MM)
        };
        let painted = matches!(self.finish, Finish::Painted(_));
        let skin = part.material(self.finish.material(rng, Grain::V));
        if painted {
            let bright = part.material(finish::machined_cast_iron(rng, Grain::U));
            let (cast, cut_faces) = split(&shape, machined);
            part.add(skin, &cast);
            part.add(bright, &cut_faces);
            part.add(bright, &threads);
        } else {
            part.add(skin, &shape);
            part.add(skin, &threads);
        }
        let (fh, fl) = (0.5 * self.flange, self.flange_thickness);
        part.hull(hull::cuboid(Vec3::new(-fh, 0.0, -fh), Vec3::new(fh, fl, fh)));
        let (hw, sr) = (0.5 * w, (0.5 * self.seat).min(0.5 * w - 2.0 * MM));
        for (min, max) in [
            (Vec3::new(-hw, fl, sr), Vec3::new(hw, h, hw)),
            (Vec3::new(-hw, fl, -hw), Vec3::new(hw, h, -sr)),
            (Vec3::new(sr, fl, -sr), Vec3::new(hw, h, sr)),
            (Vec3::new(-hw, fl, -sr), Vec3::new(-sr, h, sr)),
        ] {
            part.hull(hull::cuboid(min, max));
        }
        if self.drive == RotaryDrive::Belt {
            part.hull(hull::cylinder(lobe_r, 0.0, lobe_h).iter().map(|p| *p + Vec3::Z * cd).collect());
        }
        part
    }
}
