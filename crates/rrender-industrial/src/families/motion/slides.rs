use std::f32::consts::{FRAC_PI_2, PI, TAU};

use glam::{Affine3A, Mat3, Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::{Finish, MotorFlange, screw_for};
use crate::families::bearings::toolkit::{BarHole, bar};
use crate::families::bearings::{GuideCarriage, GuideRail};
use crate::families::transmission::{BallNut, GT2, LeadScrewNut, NutStyle, TIMING, TimingProfile};
use crate::finish::{self, Grain};
use crate::hole::{Block, Bore, Feature};
use crate::mesh::{Corner, along, circle, circle_at, convex_hull, cuboid, cylinder, prism, rounded};
use crate::metric::{self, Fit, MM, Metric};
use crate::{Joint, Part, hull};

pub fn carriage_plate(rng: &mut Rng) -> Part {
    CarriagePlate::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct CarriagePlate {
    pub width: f32,
    pub length: f32,
    pub thickness: f32,
    pub carriages: Vec<Vec2>,
    pub pattern: Vec<Vec2>,
    pub carriage_screw: f32,
    pub from_below: bool,
    pub nut: Vec<Vec2>,
    pub nut_screw: f32,
    pub grid: Option<(f32, f32)>,
    pub dowels: bool,
    pub tapped: Vec<Vec2>,
    pub tapped_screw: f32,
    pub flag_holes: bool,
    pub finish: Finish,
}

impl CarriagePlate {
    pub fn sample(rng: &mut Rng) -> Self {
        let rail = loop {
            let rail = GuideRail::sample(rng);
            if rail.size != 35 {
                break rail;
            }
        };
        let carriage = GuideCarriage::for_rail(&rail, rng).expect("a carriage for the rail");
        let (w, _) = rail.section();
        let rails: Vec<f32> = if rng.chance(0.7) {
            let s = metric::half_mm(carriage.width() + w + rng.range(&(0.4..2.5)) * carriage.width());
            vec![-0.5 * s, 0.5 * s]
        } else {
            vec![0.0]
        };
        let zs: Vec<f32> = if rng.chance(0.6) {
            let s = metric::half_mm(carriage.length() * rng.range(&(1.1..1.8)));
            vec![-0.5 * s, 0.5 * s]
        } else {
            vec![0.0]
        };
        Self::for_carriages(&carriage, &rails, &zs, rng)
    }

    pub fn for_carriages(carriage: &GuideCarriage, rails: &[f32], zs: &[f32], rng: &mut Rng) -> Self {
        let (holes, thread) = carriage.holes();
        let pattern: Vec<Vec2> = holes.iter().map(|h| Vec2::new(h.x, h.z)).collect();
        let carriages: Vec<Vec2> = rails.iter().flat_map(|&x| zs.iter().map(move |&z| Vec2::new(x, z))).collect();
        let (x0, x1) = rails.iter().fold((f32::MAX, f32::MIN), |(a, b), &x| (a.min(x), b.max(x)));
        let (z0, z1) = zs.iter().fold((f32::MAX, f32::MIN), |(a, b), &z| (a.min(z), b.max(z)));
        let width = metric::half_mm(x1 - x0 + carriage.width() + rng.range(&(0.0..0.6)) * carriage.width());
        let length = metric::half_mm(z1 - z0 + carriage.length() * rng.range(&(0.85..1.3)));
        let screw = Metric::of(thread / MM);
        let thickness = metric::half_mm((screw.counterbore().1 + rng.range(&(4.0..12.0)) * MM).max(0.2 * carriage.width()).max(8.0 * MM));
        let nut_screw = metric::at_most((thickness / MM * 0.5).clamp(4.0, 8.0));
        let gap = if rails.len() > 1 { x1 - x0 - carriage.width() } else { 0.0 };
        let nut = if rails.len() > 1 && gap > 3.0 * nut_screw.counterbore().0 {
            let (dx, dz) = (metric::half_mm(0.3 * gap), metric::half_mm(rng.range(&(0.3..0.6)) * carriage.length()));
            let cx = 0.5 * (x0 + x1);
            [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
                .iter()
                .map(|&(sx, sz)| Vec2::new(cx + sx * 0.5 * dx, sz * 0.5 * dz))
                .collect()
        } else {
            Vec::new()
        };
        let grid = rng.chance(0.6).then(|| {
            let t = *rng.choose(&[4.0, 5.0, 6.0, 6.0, 8.0]);
            let mut pitch = if t < 6.0 { *rng.choose(&[12.5, 15.0, 20.0, 25.0]) } else { *rng.choose(&[25.0, 25.0, 50.0]) } * MM;
            while (width / pitch) * (length / pitch) > 24.0 {
                pitch *= 2.0;
            }
            (pitch, t * MM)
        });
        Self {
            width,
            length,
            thickness,
            carriages,
            pattern,
            carriage_screw: thread,
            from_below: carriage.flanged,
            nut,
            nut_screw: nut_screw.d * MM,
            grid,
            dowels: rng.chance(0.5),
            tapped: Vec::new(),
            tapped_screw: 6.0 * MM,
            flag_holes: rng.chance(0.5),
            finish: Finish::aluminium(rng),
        }
    }

    pub fn carriage_screws(&self) -> (Vec<Vec3>, &'static Metric) {
        let m = Metric::of(self.carriage_screw / MM);
        let y = if self.from_below { 0.0 } else { self.thickness - m.counterbore().1 };
        let at = self.carriages.iter().flat_map(|c| self.pattern.iter().map(move |p| Vec3::new(c.x + p.x, y, c.y + p.y))).collect();
        (at, m)
    }

    pub fn nut_screws(&self) -> (Vec<Vec3>, &'static Metric) {
        let m = Metric::of(self.nut_screw / MM);
        let y = self.thickness - m.counterbore().1;
        (self.nut.iter().map(|p| Vec3::new(p.x, y, p.y)).collect(), m)
    }

    pub fn grid_holes(&self) -> Vec<Vec3> {
        let Some((pitch, thread)) = self.grid else { return Vec::new() };
        let m = Metric::of(thread / MM);
        let keep = 0.5 * m.d * MM + 0.55 * m.d * MM + 1.5 * MM;
        let (cb, _) = Metric::of(self.carriage_screw / MM).counterbore();
        let (ncb, _) = Metric::of(self.nut_screw / MM).counterbore();
        let taken: Vec<(Vec2, f32)> = self
            .carriages
            .iter()
            .flat_map(|c| self.pattern.iter().map(move |p| (*c + *p, 0.5 * cb)))
            .chain(self.nut.iter().map(|p| (*p, 0.5 * ncb)))
            .chain(self.tapped.iter().map(|p| (*p, self.tapped_screw)))
            .chain(self.dowel_holes().into_iter().map(|p| (p, 4.0 * MM)))
            .collect();
        let (nx, nz) = (((self.width - 2.0 * keep) / pitch).floor() as i32, ((self.length - 2.0 * keep) / pitch).floor() as i32);
        let mut at = Vec::new();
        for i in 0..=nx {
            for k in 0..=nz {
                let p = Vec2::new((i as f32 - 0.5 * nx as f32) * pitch, (k as f32 - 0.5 * nz as f32) * pitch);
                if taken.iter().all(|(q, r)| p.distance(*q) > r + 0.6 * m.d * MM + 1.5 * MM) {
                    at.push(Vec3::new(p.x, self.thickness, p.y));
                }
            }
        }
        at
    }

    fn dowel_holes(&self) -> Vec<Vec2> {
        if !self.dowels {
            return Vec::new();
        }
        let e = Vec2::new(0.5 * self.width - 8.0 * MM, 0.5 * self.length - 8.0 * MM);
        let (cb, _) = Metric::of(self.carriage_screw / MM).counterbore();
        let clear = |p: Vec2| {
            self.carriages
                .iter()
                .flat_map(|c| self.pattern.iter().map(move |q| *c + *q))
                .chain(self.nut.iter().copied())
                .all(|q| q.distance(p) > 0.5 * cb + 6.0 * MM)
        };
        if clear(e) && clear(-e) { vec![-e, e] } else { Vec::new() }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (w, l, t) = (self.width, self.length, self.thickness);
        let mut part =
            Part::new("carriage_plate", format!("Carriage plate {:.0}×{:.0}×{:.0}, {}", w / MM, l / MM, t / MM, self.finish.name()));
        let m = part.material(self.finish.material(rng, Grain::V));
        let mut plate = Block::between(Vec3::new(-0.5 * w, 0.0, -0.5 * l), Vec3::new(0.5 * w, t, 0.5 * l), rng.range(&(0.4..1.2)) * MM);
        let (screws, screw) = self.carriage_screws();
        for s in screws {
            if self.from_below {
                plate.tap(3, s, screw, Some((1.5 * screw.d * MM).min(t - 3.0 * MM)));
            } else {
                plate.counterbore(2, Vec3::new(s.x, t, s.z), screw);
            }
        }
        let (nut, nut_screw) = self.nut_screws();
        for s in nut {
            plate.counterbore(2, Vec3::new(s.x, t, s.z), nut_screw);
        }
        if let Some((_, thread)) = self.grid {
            let g = Metric::of(thread / MM);
            for p in self.grid_holes() {
                plate.tap(2, p, g, Some((1.6 * g.d * MM).min(t - 3.0 * MM)));
            }
        }
        if !self.tapped.is_empty() {
            let m = Metric::of(self.tapped_screw / MM);
            for p in &self.tapped {
                plate.tap(2, Vec3::new(p.x, t, p.y), m, Some((1.6 * m.d * MM).min(t - 3.0 * MM)));
            }
        }
        for p in self.dowel_holes() {
            let r = 3.0 * MM;
            plate.bore(2, Vec3::new(p.x, t, p.y), &Bore::through(r, t, 0.3 * MM));
        }
        if self.flag_holes {
            let flag = Metric::of(4.0);
            let reach = 0.5 * w - 12.0 * MM;
            let tops: Vec<Vec3> = self.carriage_screws().0.into_iter().chain(self.nut_screws().0).chain(self.grid_holes()).collect();
            for z in [-0.25 * l, 0.25 * l] {
                if tops.iter().all(|p| p.x < reach - 6.0 * MM || (p.z - z).abs() > 9.0 * MM) {
                    plate.tap(0, Vec3::new(0.5 * w, 0.5 * t, z), flag, Some(6.0 * MM));
                }
            }
        }
        part.add(m, &plate.shape());
        part.hull(plate.hull());
        part
    }
}

pub fn nut_housing(rng: &mut Rng) -> Part {
    NutHousing::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct NutHousing {
    pub bore: Vec<Vec2>,
    pub flange_holes: Vec<Vec2>,
    pub flange_screw: f32,
    pub width: f32,
    pub length: f32,
    pub top: f32,
    pub bottom: f32,
    pub top_holes: Vec<Vec2>,
    pub top_screw: f32,
    pub flag_holes: bool,
    pub finish: Finish,
}

impl NutHousing {
    pub fn sample(rng: &mut Rng) -> Self {
        if rng.chance(0.6) {
            let nut = BallNut::sample(rng);
            let top = nut.flange().0 * rng.range(&(0.6..1.0));
            Self::for_ball_nut(&nut, top, rng)
        } else {
            let nut = LeadScrewNut::sample(rng);
            let top = 0.5 * nut.body * MM * rng.range(&(1.4..2.2));
            Self::for_lead_nut(&nut, top, rng)
        }
    }

    pub fn for_ball_nut(nut: &BallNut, top: f32, rng: &mut Rng) -> Self {
        let (_, hole_r, centres) = nut.bolt_holes();
        let screw = metric::SIZES.iter().rev().find(|m| m.clearance_hole(Fit::Medium) <= 2.0 * hole_r + 1e-5).unwrap_or(&metric::SIZES[2]);
        let r = nut.body_radius() + 0.05 * MM;
        let length = (nut.length * MM - nut.flange().1) * rng.range(&(0.6..1.0));
        Self::around(circle(r, 64), r, centres.iter().map(|c| Vec2::new(c.x, c.y)).collect(), screw, length, top, rng)
    }

    pub fn for_lead_nut(nut: &LeadScrewNut, top: f32, rng: &mut Rng) -> Self {
        let r = 0.5 * nut.body * MM + 0.05 * MM;
        let outline = if nut.style == NutStyle::Hexagon {
            let flat = 0.93 * r;
            (0..6).map(|k| Vec2::from_angle(TAU * k as f32 / 6.0) * (flat / (PI / 6.0).cos())).collect()
        } else {
            circle(r, 64)
        };
        let (holes, screw) = match nut.bolt_holes() {
            Some((_, hole_r, centres)) => {
                let screw =
                    metric::SIZES.iter().rev().find(|m| m.clearance_hole(Fit::Medium) <= 2.0 * hole_r + 1e-5).unwrap_or(&metric::SIZES[2]);
                (centres, screw)
            }
            None => (Vec::new(), Metric::of(4.0)),
        };
        let flange_t = nut.flange().map_or(0.0, |f| f.1);
        let length = (nut.length * MM - flange_t) * rng.range(&(0.7..1.0));
        Self::around(outline, r, holes, screw, length, top, rng)
    }

    fn around(bore: Vec<Vec2>, r: f32, flange_holes: Vec<Vec2>, screw: &Metric, length: f32, top: f32, rng: &mut Rng) -> Self {
        let sink = 0.6 * screw.d * MM + 2.0 * MM;
        let reach = flange_holes.iter().fold(Vec2::ZERO, |m, p| m.max(p.abs())) + Vec2::splat(sink);
        let wall = (0.25 * r).max(4.0 * MM);
        let width = metric::half_mm((2.0 * reach.x).max(2.0 * (r + wall)) + rng.range(&(0.0..12.0)) * MM);
        let top_screw = screw_for(rng, (0.5 * width).min(16.0 * MM));
        let x_top = 0.5 * width - (0.6 * top_screw.d * MM + 3.5 * MM);
        let tap =
            if x_top - 0.6 * top_screw.d * MM - 1.5 * MM > r { wall } else { (1.5 * top_screw.d + 3.0 * top_screw.pitch) * MM + 3.0 * MM };

        let top = top.max(reach.y).max(r + wall).max(r + tap);
        let bottom = metric::half_mm(reach.y.max(r + wall) + rng.range(&(0.0..4.0)) * MM);
        let length = metric::half_mm(length.max(15.0 * MM));
        let e = 0.6 * top_screw.d * MM + 3.5 * MM;
        let x = 0.5 * width - e;
        let zs = if length > 4.0 * e && rng.chance(0.6) { vec![-e, -(length - e)] } else { vec![-0.5 * length] };
        let top_holes = zs.iter().flat_map(|&z| [Vec2::new(-x, z), Vec2::new(x, z)]).collect();
        Self {
            bore,
            flange_holes,
            flange_screw: screw.d * MM,
            width,
            length,
            top: metric::half_mm(top),
            bottom,
            top_holes,
            top_screw: top_screw.d * MM,
            flag_holes: rng.chance(0.4),
            finish: if rng.chance(0.8) { Finish::aluminium(rng) } else { Finish::steel(rng) },
        }
    }

    pub fn top(&self) -> f32 {
        self.top
    }

    pub fn top_screws(&self) -> (Vec<Vec3>, &'static Metric) {
        (self.top_holes.iter().map(|p| Vec3::new(p.x, self.top, p.y)).collect(), Metric::of(self.top_screw / MM))
    }

    pub fn flange_screws(&self) -> (Vec<Vec3>, &'static Metric) {
        (self.flange_holes.iter().map(|p| Vec3::new(p.x, p.y, 0.0)).collect(), Metric::of(self.flange_screw / MM))
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (w, l) = (self.width, self.length);
        let mut part = Part::new(
            "nut_housing",
            format!("Nut housing {:.0}×{:.0}×{:.0}, {}", w / MM, (self.top + self.bottom) / MM, l / MM, self.finish.name()),
        );
        let m = part.material(self.finish.material(rng, Grain::V));
        let mut block =
            Block::between(Vec3::new(-0.5 * w, -self.bottom, -l), Vec3::new(0.5 * w, self.top, 0.0), rng.range(&(0.4..1.0)) * MM);
        block.add(4, Feature::through(&self.bore, l));
        let (holes, screw) = self.flange_screws();
        for p in holes {
            block.tap(4, p, screw, Some((1.8 * screw.d * MM).min(0.8 * l)));
        }
        let (holes, screw) = self.top_screws();
        for p in holes {
            let beside = p.x.abs() - 0.6 * screw.d * MM - 1.5 * MM > self.bore_radius();
            let room =
                if beside { self.top + self.bottom - 4.0 * MM } else { self.top - self.bore_radius() - 2.0 * MM - 3.0 * screw.pitch * MM };
            block.tap(2, p, screw, Some((1.5 * screw.d * MM).min(room)));
        }
        let (y, r) = (-0.5 * self.bottom, self.bore_radius());
        let depth = (0.5 * w - (r * r - y * y).max(0.0).sqrt() - 4.5 * MM).min(6.0 * MM);
        if self.flag_holes && depth > 3.0 * MM {
            let flag = Metric::of(4.0);
            for z in [-0.25 * l, -0.75 * l] {
                block.tap(0, Vec3::new(0.5 * w, y, z), flag, Some(depth));
            }
        }
        part.add(m, &block.shape());
        let r = self.bore_radius();
        let (x, y0, y1) = (0.5 * w, -self.bottom, self.top);
        part.hulls([
            hull::cuboid(Vec3::new(-x, r, -l), Vec3::new(x, y1, 0.0)),
            hull::cuboid(Vec3::new(-x, y0, -l), Vec3::new(x, -r, 0.0)),
            hull::cuboid(Vec3::new(r, -r, -l), Vec3::new(x, r, 0.0)),
            hull::cuboid(Vec3::new(-x, -r, -l), Vec3::new(-r, r, 0.0)),
        ]);
        part
    }

    fn bore_radius(&self) -> f32 {
        self.bore.iter().map(|p| p.length()).fold(0.0, f32::max)
    }
}

pub fn axis_end_plate(rng: &mut Rng) -> Part {
    AxisEndPlate::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct AxisEndPlate {
    pub width: f32,
    pub height: f32,
    pub thickness: f32,
    pub axis_height: f32,
    pub bore: f32,
    pub seat: Option<(f32, f32)>,
    pub motor: Option<MotorFlange>,
    pub mount: Vec<Vec2>,
    pub mount_screw: f32,
    pub cover_holes: bool,
    pub bottom: Vec<Vec2>,
    pub bottom_screw: f32,
    pub finish: Finish,
}

impl AxisEndPlate {
    pub fn sample(rng: &mut Rng) -> Self {
        let screw_d = *rng.choose(&[8.0, 10.0, 12.0, 16.0, 20.0]) * MM;
        let (seat, motor) = match rng.below(3) {
            0 => {
                let journal: f32 = *rng.choose(&[6.0, 8.0, 10.0, 12.0, 15.0]);
                let b = crate::families::bearings::DeepGroove::with_bore(journal.min(screw_d / MM), rng)
                    .map(|b| (b.size.outer * MM, b.size.width * MM));
                (b, None)
            }
            1 => (None, Some(MotorFlange::sample(rng))),
            _ => (None, None),
        };
        let bore = match (&seat, &motor) {
            (Some((outside, _)), _) => metric::half_mm(0.6 * outside),
            (_, Some(f)) => metric::half_mm((2.2 * f.shaft + 8.0 * MM).max(f.pilot + 0.1 * MM)),
            _ => metric::half_mm(screw_d + rng.range(&(1.0..4.0)) * MM),
        };
        let reach =
            motor.as_ref().map_or(0.0, |f| 0.5 * f.square).max(seat.map_or(0.0, |s| 0.5 * s.0 + 6.0 * MM)).max(0.5 * bore + 8.0 * MM);
        let base = rng.range(&(10.0..25.0)) * MM;
        let mount_screw = metric::at_most((base / MM * 0.5).clamp(4.0, 8.0));
        let cb = mount_screw.counterbore().0;
        let y = metric::half_mm((0.5 * base).max(0.5 * cb + 2.0 * MM));
        let axis_height = metric::half_mm(base.max(y + 0.5 * cb + 3.0 * MM) + reach + rng.range(&(0.0..10.0)) * MM);
        let height = metric::half_mm(axis_height + reach + rng.range(&(3.0..12.0)) * MM);
        let width = metric::half_mm((2.0 * reach + rng.range(&(10.0..40.0)) * MM).max(height * 0.8).max(4.0 * cb + 4.0 * MM));
        let thickness = metric::half_mm(seat.map_or(0.0, |s| s.1 + 4.0 * MM).max(rng.range(&(10.0..20.0)) * MM));
        let x = metric::half_mm(0.5 * width - cb);
        let mount = if rng.chance(0.5) {
            vec![Vec2::new(-x, y), Vec2::new(x, y)]
        } else {
            vec![Vec2::new(-x, y), Vec2::new(0.0, y), Vec2::new(x, y)]
        };
        let cover_holes = rng.chance(0.5) && motor.is_none();
        Self {
            width,
            height,
            thickness,
            axis_height,
            bore,
            seat,
            motor,
            mount,
            mount_screw: mount_screw.d * MM,
            cover_holes,
            bottom: Vec::new(),
            bottom_screw: 5.0 * MM,
            finish: Finish::aluminium(rng),
        }
    }

    pub fn axis(&self) -> Vec3 {
        Vec3::new(0.0, self.axis_height, 0.0)
    }

    pub fn mount_holes(&self) -> (Vec<Vec3>, &'static Metric, f32) {
        let m = Metric::of(self.mount_screw / MM);
        (self.mount.iter().map(|p| Vec3::new(p.x, p.y, 0.0)).collect(), m, -self.thickness + m.counterbore().1)
    }

    pub fn motor_frame(&self) -> Option<Affine3A> {
        self.motor
            .as_ref()
            .map(|_| Affine3A::from_translation(Vec3::new(0.0, self.axis_height, -self.thickness)) * Affine3A::from_rotation_y(-FRAC_PI_2))
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (w, h, t) = (self.width, self.height, self.thickness);
        let kind = match (&self.seat, &self.motor) {
            (Some(_), _) => "bearing",
            (_, Some(_)) => "motor",
            _ => "plain",
        };
        let mut part = Part::new(
            "axis_end_plate",
            format!("Axis end plate, {kind}, {:.0}×{:.0}×{:.0}, {}", w / MM, h / MM, t / MM, self.finish.name()),
        );
        let m = part.material(self.finish.material(rng, Grain::V));
        let mut plate = Block::between(Vec3::new(-0.5 * w, 0.0, -t), Vec3::new(0.5 * w, h, 0.0), rng.range(&(0.4..1.2)) * MM);
        let axis = self.axis();
        match self.seat {
            Some((outside, width)) => plate.seat(4, axis, 0.5 * outside, width + 0.2 * MM, 0.5 * self.bore),
            None => plate.drill(4, axis, self.bore),
        }
        if let (Some(f), Some(frame)) = (&self.motor, self.motor_frame()) {
            let screw = f.metric();
            for hole in f.holes {
                let p = frame.transform_point3(hole);
                if f.tapped {
                    plate.counterbore(4, Vec3::new(p.x, p.y, 0.0), screw);
                } else {
                    plate.tap(5, p, screw, Some((2.0 * screw.d * MM).min(t - 4.0 * MM)));
                }
            }
        }
        let (mount, screw, _) = self.mount_holes();
        for p in mount {
            plate.counterbore(5, Vec3::new(p.x, p.y, -t), screw);
        }
        if !self.bottom.is_empty() {
            let m = Metric::of(self.bottom_screw / MM);
            let room = self.axis_height - 0.5 * self.seat.map_or(self.bore, |s| s.0) - 3.0 * MM;
            for p in &self.bottom {
                plate.tap(3, Vec3::new(p.x, 0.0, p.y), m, Some((1.8 * m.d * MM).min(room - 3.0 * m.pitch * MM).max(3.0 * MM)));
            }
        }
        if self.cover_holes {
            let s = Metric::of(4.0);
            for x in [-0.3 * w, 0.3 * w] {
                plate.tap(
                    2,
                    Vec3::new(x, h, -0.5 * t),
                    s,
                    Some((h - self.axis_height - 0.5 * self.bore - 6.0 * MM).clamp(4.0 * MM, 8.0 * MM)),
                );
            }
        }
        part.add(m, &plate.shape());
        part.hull(plate.hull());
        part
    }
}

pub fn belt_clamp(rng: &mut Rng) -> Part {
    BeltClamp::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct BeltClamp {
    pub profile: &'static TimingProfile,
    pub belt_width: f32,
    pub belt_thickness: f32,
    pub length: f32,
    pub width: f32,
    pub thickness: f32,
    pub screws: u32,
    pub screw: f32,
    pub finish: Finish,
}

fn belt_thickness(profile: &TimingProfile) -> f32 {
    match profile.name {
        "2GT" => 1.38,
        "3M" => 2.4,
        "5M" => 3.8,
        "8M" => 5.6,
        "T5" => 2.2,
        "AT5" => 2.7,
        _ => 4.5,
    }
}

impl BeltClamp {
    pub fn sample(rng: &mut Rng) -> Self {
        let profile = if rng.chance(0.3) { &GT2 } else { rng.choose(&TIMING) };
        let width = *rng.choose(match profile.pitch as u32 {
            2 => &[6.0, 9.0, 10.0][..],
            3 => &[9.0, 15.0][..],
            5 => &[10.0, 16.0, 25.0][..],
            _ => &[20.0, 25.0, 32.0][..],
        }) * MM;
        Self::for_belt(profile, width, rng)
    }

    pub fn for_belt(profile: &'static TimingProfile, belt_width: f32, rng: &mut Rng) -> Self {
        let p = profile.pitch * MM;
        let screw = metric::at_most((belt_width / MM * 0.3).clamp(3.0, 8.0));
        let teeth = rng.count(&(5..12)).max((15.0 * MM / p).ceil() as u32);
        let length = metric::half_mm(teeth as f32 * p + 2.0 * (screw.d * MM).max(3.0 * MM));
        let bar = (screw.counterbore().0 + 3.0 * MM).max(2.2 * screw.d * MM);
        Self {
            profile,
            belt_width,
            belt_thickness: belt_thickness(profile) * MM,
            length,
            width: metric::half_mm(belt_width + 1.0 * MM + 2.0 * bar),
            thickness: metric::half_mm((screw.counterbore().1 + rng.range(&(1.5..4.0)) * MM).max(4.0 * MM)),
            screws: if length > 4.0 * bar && rng.chance(0.6) { 4 } else { 2 },
            screw: screw.d * MM,
            finish: if rng.chance(0.6) { Finish::aluminium(rng) } else { Finish::steel(rng) },
        }
    }

    pub fn channel(&self) -> (f32, f32) {
        (self.belt_width + 1.0 * MM, self.belt_thickness - 0.1 * MM)
    }

    pub fn screw_seats(&self) -> (Vec<Vec3>, &'static Metric) {
        let m = Metric::of(self.screw / MM);
        let (cw, ch) = self.channel();
        let x = 0.25 * (cw + self.width);
        let y = ch + self.thickness - m.counterbore().1;
        let zs = if self.screws == 4 { vec![-0.3 * self.length, 0.3 * self.length] } else { vec![0.0] };
        (zs.iter().flat_map(|&z| [Vec3::new(-x, y, z), Vec3::new(x, y, z)]).collect(), m)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (cw, ch) = self.channel();
        let (w, l, t) = (self.width, self.length, self.thickness);
        let pr = self.profile;
        let mut part = Part::new("belt_clamp", format!("Belt clamp {} {:.0} mm, {}", pr.name, self.belt_width / MM, self.finish.name()));
        let m = part.material(self.finish.material(rng, Grain::V));
        let (top, c) = (ch + t, 0.4 * MM);
        let section = rounded(
            &[
                Vec2::new(-0.5 * w, 0.0),
                Vec2::new(-0.5 * cw, 0.0),
                Vec2::new(-0.5 * cw, ch),
                Vec2::new(0.5 * cw, ch),
                Vec2::new(0.5 * cw, 0.0),
                Vec2::new(0.5 * w, 0.0),
                Vec2::new(0.5 * w, top),
                Vec2::new(-0.5 * w, top),
            ],
            &[
                Corner::Chamfer(c),
                Corner::Chamfer(0.5 * c),
                Corner::Sharp,
                Corner::Sharp,
                Corner::Chamfer(0.5 * c),
                Corner::Chamfer(c),
                Corner::Chamfer(c),
                Corner::Chamfer(c),
            ],
            true,
        );
        let (seats, screw) = self.screw_seats();
        let (cd, ct) = screw.counterbore();
        let holes: Vec<BarHole> = seats
            .iter()
            .map(|s| {
                BarHole::counterbored(Vec2::new(s.x, s.z), top, 0.0, (0.5 * cd, ct), 0.5 * screw.clearance_hole(Fit::Medium), 0.3 * MM)
            })
            .collect();
        let mut shape = bar(&section, &[], -0.5 * l, 0.5 * l, &holes);
        let pitch = pr.pitch * MM;
        let depth = pr.depth * MM;
        let groove = pr.groove * MM;
        let n = (l / pitch).floor() as i32;
        let land = ch - depth;
        let mut side = vec![Vec2::new(-0.5 * l, ch + 0.5 * MM), Vec2::new(-0.5 * l, land)];
        for k in 0..n {
            let zc = (k as f32 + 0.5 - 0.5 * n as f32) * pitch;
            let g = 0.5 * groove;
            if pr.round {
                for j in 0..=8 {
                    let a = PI - PI * j as f32 / 8.0;
                    side.push(Vec2::new(zc + g * a.cos(), land + depth.min(g * 1.2) * a.sin()));
                }
            } else {
                let top_half = (g - depth * 20f32.to_radians().tan()).max(0.3 * g);
                side.extend([Vec2::new(zc - g, land), Vec2::new(zc - top_half, ch), Vec2::new(zc + top_half, ch), Vec2::new(zc + g, land)]);
            }
        }
        side.extend([Vec2::new(0.5 * l, land), Vec2::new(0.5 * l, ch + 0.5 * MM)]);
        side.dedup_by(|a, b| a.distance(*b) < 1e-6);
        let across = Affine3A::from_mat3(Mat3::from_cols(Vec3::NEG_Z, Vec3::Y, Vec3::X));
        shape.append(&prism(&side, &[], -0.5 * cw - 0.3 * MM, 0.5 * cw + 0.3 * MM, 0.0).transformed(across));
        part.add(m, &shape);
        part.hulls([
            hull::cuboid(Vec3::new(-0.5 * w, ch, -0.5 * l), Vec3::new(0.5 * w, top, 0.5 * l)),
            hull::cuboid(Vec3::new(-0.5 * w, 0.0, -0.5 * l), Vec3::new(-0.5 * cw, ch, 0.5 * l)),
            hull::cuboid(Vec3::new(0.5 * cw, 0.0, -0.5 * l), Vec3::new(0.5 * w, ch, 0.5 * l)),
        ]);
        part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
        part
    }
}

pub fn rail_clamp(rng: &mut Rng) -> Part {
    RailClamp::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct RailClamp {
    pub rail_width: f32,
    pub rail_height: f32,
    pub height: f32,
    pub width: f32,
    pub length: f32,
    pub holes: Vec<Vec2>,
    pub thread: f32,
    pub lever: f32,
    pub left: bool,
    pub finish: Finish,
    pub lever_color: Vec3,
}

impl RailClamp {
    pub fn sample(rng: &mut Rng) -> Self {
        loop {
            let rail = GuideRail::sample(rng);
            if let Some(mut carriage) = GuideCarriage::for_rail(&rail, rng) {
                carriage.flanged = false;
                return Self::for_rail(&rail, &carriage, rng);
            }
        }
    }

    pub fn for_rail(rail: &GuideRail, carriage: &GuideCarriage, rng: &mut Rng) -> Self {
        let (rw, rh) = rail.section();
        let mut block = carriage.clone();
        block.flanged = false;
        let (holes, thread) = block.holes();
        let holes: Vec<Vec2> = holes.iter().map(|h| Vec2::new(h.x, h.z)).collect();
        let reach = holes.iter().fold(Vec2::ZERO, |m, h| m.max(h.abs()));
        let edge = 0.6 * thread + 2.5 * MM;
        let width = metric::half_mm((2.0 * (reach.x + edge)).max(block.width()) * rng.range(&(1.0..1.08)));
        let length = metric::half_mm((2.0 * (reach.y + edge)).max(0.55 * block.length()) * rng.range(&(1.0..1.2)));
        let height = block.height();
        let lever = metric::half_mm((height * rng.range(&(1.6..2.4))).max(30.0 * MM));
        let lever_color = *rng.choose(&[
            Vec3::splat(0.02),
            Vec3::splat(0.02),
            Vec3::new(0.12, 0.13, 0.14),
            Vec3::new(0.55, 0.03, 0.02),
            Vec3::new(0.7, 0.32, 0.02),
            Vec3::new(0.03, 0.1, 0.35),
        ]);
        let finish = match rng.below(4) {
            0 | 1 => Finish::BLACK,
            2 => Finish::Anodized(None),
            _ => Finish::BlackOxide,
        };
        Self { rail_width: rw, rail_height: rh, height, width, length, holes, thread, lever, left: rng.chance(0.4), finish, lever_color }
    }

    pub fn top_holes(&self) -> (Vec<Vec3>, &'static Metric) {
        (self.holes.iter().map(|p| Vec3::new(p.x, self.height, p.y)).collect(), Metric::of(self.thread / MM))
    }

    pub fn lever_axis(&self) -> (Vec3, Vec3) {
        let s = if self.left { -1.0 } else { 1.0 };
        let y = self.bottom() + 0.5 * (self.height - self.bottom());
        (Vec3::new(s * 0.5 * self.width, y, 0.0), Vec3::X * s)
    }

    fn bottom(&self) -> f32 {
        (0.15 * self.height).clamp(2.0 * MM, self.rail_height - 3.0 * MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (w, h, l) = (self.width, self.height, self.length);
        let (rw, rh) = (self.rail_width, self.rail_height);
        let mut part =
            Part::new("rail_clamp", format!("Manual rail clamp for rail {:.0}, H{:.0}, {}", rw / MM, h / MM, self.finish.name()));
        let body = part.material(self.finish.material(rng, Grain::U));
        let yb = self.bottom();
        let (cw, ct) = (0.5 * rw + 0.4 * MM, rh + 0.4 * MM);
        let c = 0.6 * MM;
        let section = rounded(
            &[
                Vec2::new(-0.5 * w, yb),
                Vec2::new(-cw, yb),
                Vec2::new(-cw, ct),
                Vec2::new(cw, ct),
                Vec2::new(cw, yb),
                Vec2::new(0.5 * w, yb),
                Vec2::new(0.5 * w, h),
                Vec2::new(-0.5 * w, h),
            ],
            &[
                Corner::Chamfer(c),
                Corner::Chamfer(0.3 * c),
                Corner::Sharp,
                Corner::Sharp,
                Corner::Chamfer(0.3 * c),
                Corner::Chamfer(c),
                Corner::Chamfer(c),
                Corner::Chamfer(c),
            ],
            true,
        );
        let screw = Metric::of(self.thread / MM);
        let (major, pitch) = (screw.d * MM, screw.pitch * MM);
        let minor = metric::internal_minor(major, pitch);
        let depth = (1.6 * major).min(h - ct - 2.0 * MM);
        let holes: Vec<BarHole> = self.holes.iter().map(|p| BarHole::tapped(p.x, p.y, h, minor, 0.5 * major, depth)).collect();
        part.add(body, &bar(&section, &[], -0.5 * l, 0.5 * l, &holes));
        let jaw = part.material(if rng.chance(0.5) { finish::brass(rng, Grain::U) } else { finish::ground_steel(rng, Grain::U) });
        for s in [-1.0f32, 1.0] {
            let x0 = s * (0.5 * rw + 0.05 * MM);
            let x1 = s * (cw + 0.2 * MM);
            part.add(
                jaw,
                &cuboid(Vec3::new(x0.min(x1), 0.5 * rh, -0.5 * l + 1.5 * MM), Vec3::new(x0.max(x1), 0.85 * rh, 0.5 * l - 1.5 * MM)),
            );
        }
        let (hub_at, out) = self.lever_axis();
        let side = along(hub_at, out) * Affine3A::from_rotation_y(-FRAC_PI_2);
        let hub_r = (0.28 * (h - yb)).clamp(5.0 * MM, 14.0 * MM);
        let boss = part.material(self.finish.material(rng, Grain::U));
        part.add(boss, &cylinder(0.85 * hub_r, -0.5 * MM, 2.0 * MM, 0.4 * MM, 48).transformed(side));
        let reach = |room: f32| (room / self.lever).clamp(0.15, 1.0).asin();
        let (down, up) = (reach(hub_at.y), reach(h - hub_at.y));
        let limits = if self.left { -down..up } else { -up..down };
        let joint = Joint::revolute("lever", 0, 0, out, hub_at, limits).held();
        let link = part.joint("lever", joint);
        let grip = part.material_on(link, finish::molded(rng, self.lever_color).clearcoat(0.2, 0.3));
        let metal = part.material_on(link, finish::zinc_plated(rng));
        let lt = (0.7 * hub_r).clamp(6.0 * MM, 12.0 * MM);
        let tip_r = 0.55 * hub_r;
        let mut pts = circle(hub_r, 32);
        pts.extend(circle_at(Vec2::new(self.lever, 0.0), tip_r, 24));
        let arm = convex_hull(&pts);
        let lift = Affine3A::from_translation(Vec3::Y * 2.0 * MM);
        let plane = Affine3A::from_rotation_x(-FRAC_PI_2);
        let crank = 0.08;
        let shape = prism(&arm, &[], 0.0, lt, 0.4 * lt).transformed(plane).deform(|p| Vec3::new(p.x, p.y + crank * p.x.max(0.0), p.z));
        part.add(grip, &shape.transformed(side * lift));
        part.add(metal, &cylinder(0.45 * hub_r, 0.0, lt + 1.5 * MM, 0.3 * MM, 32).transformed(side * lift));
        part.hull_on(
            link,
            hull::transformed(
                &hull::cuboid(Vec3::new(-hub_r, 0.0, -hub_r), Vec3::new(self.lever + tip_r, lt + crank * self.lever + 1.5 * MM, hub_r)),
                side * lift,
            ),
        );
        part.hulls([
            hull::cuboid(Vec3::new(-0.5 * w, ct, -0.5 * l), Vec3::new(0.5 * w, h, 0.5 * l)),
            hull::cuboid(Vec3::new(-0.5 * w, yb, -0.5 * l), Vec3::new(-cw, ct, 0.5 * l)),
            hull::cuboid(Vec3::new(cw, yb, -0.5 * l), Vec3::new(0.5 * w, ct, 0.5 * l)),
        ]);
        part
    }
}
