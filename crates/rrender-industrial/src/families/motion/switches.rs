use std::f32::consts::{FRAC_PI_2, PI};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::{Finish, mesh};
use crate::families::bearings::toolkit::{BarHole, bar};
use crate::families::electrical::{CARRIER_SIZES, CableCarrier};
use crate::families::housings::build::{Frame, Sheet};
use crate::finish::{self, Grain};
use crate::hole::Block;
use crate::mesh::{Corner, Shape, arc, circle_at, cylinder, plate_xz, prism, rounded, rounded_rect, slot};
use crate::metric::{self, Fit, MM, Metric};
use crate::sdf::Sdf;
use crate::{Part, hull};

fn dog_ramp(height: f32, length: f32) -> f32 {
    (1.7 * height).min(0.25 * length)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum FlagStyle {
    Vane,
    Dog,
    Target,
}

pub fn switch_flag(rng: &mut Rng) -> Part {
    SwitchFlag::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct SwitchFlag {
    pub style: FlagStyle,
    pub length: f32,
    pub height: f32,
    pub thickness: f32,
    pub foot: f32,
    pub screw: f32,
    pub slot: f32,
    pub hole_x: f32,
    pub finish: Finish,
}

impl SwitchFlag {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = *rng.choose(&[FlagStyle::Vane, FlagStyle::Vane, FlagStyle::Dog, FlagStyle::Target]);
        let screw = *rng.choose(&[3.0, 4.0, 4.0, 5.0]) * MM;
        let slot = if style != FlagStyle::Dog && rng.chance(0.6) { metric::half_mm(rng.range(&(5.0..15.0)) * MM) } else { 0.0 };
        let mut length = metric::half_mm((rng.range(&(20.0..80.0)) * MM).max(2.0 * slot + 6.0 * screw));
        let (height, thickness, foot, finish) = match style {
            FlagStyle::Vane => (
                metric::half_mm(rng.range(&(12.0..35.0)) * MM),
                *rng.choose(&[1.0, 1.5, 2.0]) * MM,
                metric::half_mm(3.0 * screw + rng.range(&(0.0..6.0)) * MM),
                Finish::sheet(rng),
            ),
            FlagStyle::Dog => {
                (metric::half_mm(rng.range(&(8.0..20.0)) * MM), 0.0, metric::half_mm(rng.range(&(12.0..25.0)) * MM), Finish::steel(rng))
            }
            FlagStyle::Target => {
                let t = *rng.choose(&[2.0, 3.0, 4.0]) * MM;
                (t, t, metric::half_mm(rng.range(&(12.0..30.0)) * MM), if rng.chance(0.6) { Finish::ZincPlated } else { Finish::Steel })
            }
        };
        let cd = Metric::of(screw / MM).counterbore().0;
        while style == FlagStyle::Dog && 0.5 * length - dog_ramp(height, length) < 2.0 * cd + 2.0 * MM {
            length += 2.0 * MM;
        }
        Self { style, length, height, thickness, foot, screw, slot, hole_x: 0.0, finish }
    }

    pub fn screws(&self) -> (Vec<Vec3>, &'static Metric) {
        let x = match self.style {
            FlagStyle::Vane => 3.0 * self.thickness + 0.5 * (self.foot - 3.0 * self.thickness),
            FlagStyle::Target => self.hole_x,
            FlagStyle::Dog => 0.0,
        };
        let z = match self.style {
            FlagStyle::Dog => 0.5 * (0.5 * self.length - dog_ramp(self.height, self.length)),
            _ => 0.5 * self.length - 0.5 * self.slot - 1.6 * self.screw,
        };
        (vec![Vec3::new(x, 0.0, -z), Vec3::new(x, 0.0, z)], Metric::of(self.screw / MM))
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let name = match self.style {
            FlagStyle::Vane => "Switch flag (vane)",
            FlagStyle::Dog => "Trip dog",
            FlagStyle::Target => "Sensor target plate",
        };
        let mut part = Part::new("switch_flag", format!("{name} {:.0} mm, {}", self.length / MM, self.finish.name()));
        let m = part.material(self.finish.material(rng, Grain::V));
        let (screws, screw) = self.screws();
        let clearance = 0.5 * screw.clearance_hole(Fit::Medium);
        let l = self.length;
        match self.style {
            FlagStyle::Vane => {
                let (t, r) = (self.thickness, self.thickness);
                let mut sheet = Sheet::new(t, r);
                let frame = Frame::flat(Vec3::new(r + t, 0.0, 0.0));
                let lf = self.foot - (r + t);
                let holes: Vec<Vec<Vec2>> = screws
                    .iter()
                    .map(|p| {
                        let c = Vec2::new(p.x - (r + t), -p.z);
                        if self.slot > 0.0 {
                            let h = Vec2::new(0.0, 0.5 * self.slot);
                            slot(c - h, c + h, clearance, 10)
                        } else {
                            circle_at(c, clearance, 20)
                        }
                    })
                    .collect();
                let foot = rounded(
                    &[Vec2::new(0.0, -0.5 * l), Vec2::new(lf, -0.5 * l), Vec2::new(lf, 0.5 * l), Vec2::new(0.0, 0.5 * l)],
                    &[Corner::Sharp, Corner::Fillet(2.0 * MM), Corner::Fillet(2.0 * MM), Corner::Sharp],
                    true,
                );
                sheet.flange(&frame, &foot, &holes);
                let up = sheet.bend(&frame, Vec2::new(0.0, 0.5 * l), Vec2::new(0.0, -0.5 * l), FRAC_PI_2);
                let hv = self.height - (r + t);
                let c = (0.25 * hv).min(0.15 * l);
                let vane = rounded(
                    &[Vec2::new(0.0, l), Vec2::new(0.0, 0.0), Vec2::new(hv, 0.0), Vec2::new(hv, l)],
                    &[Corner::Sharp, Corner::Sharp, Corner::Chamfer(c), Corner::Chamfer(c)],
                    true,
                );
                sheet.flange(&up, &vane, &[]);
                part.add(m, &sheet.shape);
                part.hulls(sheet.hulls);
            }
            FlagStyle::Dog => {
                let (h, w) = (self.height, self.foot);
                let ramp = dog_ramp(h, l);
                let c = 0.5 * MM;
                let section = rounded(
                    &[
                        Vec2::new(-0.5 * l, 0.0),
                        Vec2::new(0.5 * l, 0.0),
                        Vec2::new(0.5 * l, 0.15 * h),
                        Vec2::new(0.5 * l - ramp, h),
                        Vec2::new(-0.5 * l + ramp, h),
                        Vec2::new(-0.5 * l, 0.15 * h),
                    ],
                    &[
                        Corner::Chamfer(c),
                        Corner::Chamfer(c),
                        Corner::Fillet(1.0 * MM),
                        Corner::Fillet(2.0 * MM),
                        Corner::Fillet(2.0 * MM),
                        Corner::Fillet(1.0 * MM),
                    ],
                    true,
                );
                let (cd, ct) = screw.counterbore();
                let holes: Vec<BarHole> = screws
                    .iter()
                    .map(|p| BarHole::counterbored(Vec2::new(p.z, 0.0), h, 0.0, (0.5 * cd, ct.min(0.6 * h)), clearance, 0.3 * MM))
                    .collect();
                let along = Affine3A::from_rotation_y(-FRAC_PI_2);
                part.add(m, &bar(&section, &[], -0.5 * w, 0.5 * w, &holes).transformed(along));
                part.hull(hull::transformed(&hull::prism(&section, -0.5 * w, 0.5 * w), along));
                part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
            }
            FlagStyle::Target => {
                let t = self.thickness;
                let mut plate =
                    Block::between(Vec3::new(-0.5 * self.foot, 0.0, -0.5 * l), Vec3::new(0.5 * self.foot, t, 0.5 * l), 0.3 * MM);
                for p in &screws {
                    let at = Vec3::new(p.x, t, p.z);
                    if self.slot > 0.0 {
                        let h = Vec3::Z * 0.5 * self.slot;
                        plate.slot(2, at - h, at + h, 2.0 * clearance);
                    } else {
                        plate.drill(2, at, 2.0 * clearance);
                    }
                }
                part.add(m, &plate.shape());
                part.hull(plate.hull());
                let mid = Affine3A::from_translation(Vec3::Y * 0.5 * t);
                part.symmetry(
                    if self.hole_x == 0.0 { Symmetry::dihedral(Vec3::Y, 2, Vec3::X) } else { Symmetry::cyclic(Vec3::X, 2) }
                        .transformed(mid),
                );
            }
        }
        part
    }
}

pub fn sensor_bracket(rng: &mut Rng) -> Part {
    SensorBracket::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct SensorBracket {
    pub thread: f32,
    pub clamp: bool,
    pub thickness: f32,
    pub width: f32,
    pub axis_height: f32,
    pub foot: f32,
    pub sensor_slot: f32,
    pub screw: f32,
    pub foot_slot: f32,
    pub finish: Finish,
}

impl SensorBracket {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::for_thread(*rng.choose(&[8.0, 12.0, 12.0, 18.0, 30.0]) * MM, rng)
    }

    pub fn for_thread(thread: f32, rng: &mut Rng) -> Self {
        let clamp = rng.chance(0.35);
        let screw = metric::at_most((thread / MM * 0.35).clamp(3.0, 6.0)).d * MM;
        let width = metric::half_mm(thread + rng.range(&(8.0..20.0)) * MM).max(4.0 * screw + 6.0 * MM);
        let thickness =
            if clamp { metric::half_mm(thread * rng.range(&(1.0..1.6)) + 6.0 * MM) } else { *rng.choose(&[2.0, 2.5, 3.0]) * MM };
        let axis_height = metric::half_mm(0.5 * thread + rng.range(&(6.0..25.0)) * MM).max(if clamp {
            0.5 * thread + 1.5 * screw + 6.0 * MM
        } else {
            0.75 * thread + 4.0 * MM
        });
        let foot = metric::half_mm(if clamp { thickness } else { 3.0 * thickness + 3.0 * screw + rng.range(&(4.0..14.0)) * MM });
        Self {
            thread,
            clamp,
            thickness,
            width,
            axis_height,
            foot,
            sensor_slot: if !clamp && rng.chance(0.3) { metric::half_mm(rng.range(&(4.0..10.0)) * MM) } else { 0.0 },
            screw,
            foot_slot: if !clamp && rng.chance(0.5) { metric::half_mm(rng.range(&(3.0..8.0)) * MM) } else { 0.0 },
            finish: if clamp { Finish::aluminium(rng) } else { Finish::sheet(rng) },
        }
    }

    pub fn sensor_axis(&self) -> (Vec3, Vec3) {
        (Vec3::new(0.0, self.axis_height, 0.0), Vec3::NEG_X)
    }

    pub fn screws(&self) -> (Vec<Vec3>, &'static Metric) {
        let m = Metric::of(self.screw / MM);
        let z = 0.5 * self.width - 0.6 * self.screw - 3.0 * MM;
        let x = if self.clamp { 0.5 * self.thickness } else { 3.0 * self.thickness + 0.5 * (self.foot - 3.0 * self.thickness) };
        (vec![Vec3::new(x, 0.0, -z), Vec3::new(x, 0.0, z)], m)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let d = self.thread;
        let mut part = Part::new(
            "sensor_bracket",
            format!("Sensor {} M{:.0}, {}", if self.clamp { "clamp block" } else { "bracket" }, d / MM, self.finish.name()),
        );
        let m = part.material(self.finish.material(rng, Grain::V));
        let (screws, screw) = self.screws();
        if self.clamp {
            let cs = metric::at_most((d / MM * 0.25).clamp(3.0, 6.0));
            let cheek = (0.3 * d).max(2.4 * cs.clearance_hole(Fit::Medium));
            let (l, w, h) = (self.thickness, self.width, self.axis_height + 0.5 * d + cheek);
            let e = 0.6 * MM;
            let block = Sdf::rounded_box(Vec3::new(0.5 * l, 0.5 * h, 0.0), Vec3::new(l, h, w), e);
            let axis = Vec3::Y * self.axis_height;
            let bore = Sdf::cylinder(axis - Vec3::X * MM, axis + Vec3::X * (l + MM), 0.5 * d + 0.1 * MM);
            let slit = Sdf::cuboid(Vec3::new(-MM, self.axis_height, -0.6 * MM), Vec3::new(l + MM, h + MM, 0.6 * MM));
            let ys = self.axis_height + 0.5 * d + 0.5 * cheek;
            let at = Vec3::new(0.5 * l, ys, 0.0);
            let (cd, ct) = cs.counterbore();
            let mut cut = vec![
                bore,
                slit,
                Sdf::cylinder(at, at + Vec3::Z * (0.5 * w + MM), 0.5 * cs.clearance_hole(Fit::Medium)),
                Sdf::cylinder(at + Vec3::Z * (0.5 * w - ct), at + Vec3::Z * (0.5 * w + MM), 0.5 * cd),
            ];
            let (void, mut threads) = metric::tapped_void(at - Vec3::Z * 0.6 * MM, Vec3::NEG_Z, cs, 0.5 * w - 1.5 * MM);
            cut.push(void);
            for p in &screws {
                let (void, thread) =
                    metric::tapped_void(*p, Vec3::Y, screw, (1.5 * screw.d * MM).min(self.axis_height - 0.5 * d - 3.0 * MM));
                cut.push(void);
                threads.append(&thread);
            }
            let sdf = block - Sdf::union_all(cut);
            part.add(m, &mesh(&sdf, w.max(h)));
            let tm = part.material(self.finish.material(rng, Grain::U));
            part.add(tm, &threads);
            let r = 0.5 * d;
            part.hulls([
                hull::cuboid(Vec3::new(0.0, 0.0, -0.5 * w), Vec3::new(l, self.axis_height - r, 0.5 * w)),
                hull::cuboid(Vec3::new(0.0, self.axis_height - r, -0.5 * w), Vec3::new(l, h, -r)),
                hull::cuboid(Vec3::new(0.0, self.axis_height - r, r), Vec3::new(l, h, 0.5 * w)),
                hull::cuboid(Vec3::new(0.0, self.axis_height + r, -r), Vec3::new(l, h, r)),
            ]);
            return part;
        }
        let (t, r, w) = (self.thickness, self.thickness, self.width);
        let mut sheet = Sheet::new(t, r);
        let frame = Frame::flat(Vec3::new(r + t, 0.0, 0.0));
        let lf = self.foot - (r + t);
        let clearance = 0.5 * screw.clearance_hole(Fit::Medium);
        let holes: Vec<Vec<Vec2>> = screws
            .iter()
            .map(|p| {
                let c = Vec2::new(p.x - (r + t), -p.z);
                if self.foot_slot > 0.0 {
                    let h = Vec2::new(0.5 * self.foot_slot, 0.0);
                    slot(c - h, c + h, clearance, 10)
                } else {
                    circle_at(c, clearance, 20)
                }
            })
            .collect();
        let rc = (0.15 * w).min(4.0 * MM);
        let foot = rounded(
            &[Vec2::new(0.0, -0.5 * w), Vec2::new(lf, -0.5 * w), Vec2::new(lf, 0.5 * w), Vec2::new(0.0, 0.5 * w)],
            &[Corner::Sharp, Corner::Fillet(rc), Corner::Fillet(rc), Corner::Sharp],
            true,
        );
        sheet.flange(&frame, &foot, &holes);
        let up = sheet.bend(&frame, Vec2::new(0.0, 0.5 * w), Vec2::new(0.0, -0.5 * w), FRAC_PI_2);
        let top = self.axis_height + 0.5 * self.sensor_slot + 0.5 * w;
        let hu = top - (r + t);
        let upright = rounded(
            &[Vec2::new(0.0, w), Vec2::new(0.0, 0.0), Vec2::new(hu, 0.0), Vec2::new(hu, w)],
            &[Corner::Sharp, Corner::Sharp, Corner::Fillet(0.499 * w), Corner::Fillet(0.499 * w)],
            true,
        );
        let c = Vec2::new(self.axis_height - (r + t), 0.5 * w);
        let rh = 0.5 * d + 0.3 * MM;
        let hole = if self.sensor_slot > 0.0 {
            let h = Vec2::new(0.5 * self.sensor_slot, 0.0);
            slot(c - h, c + h, rh, 16)
        } else {
            circle_at(c, rh, 48)
        };
        sheet.flange(&up, &upright, &[hole]);
        part.add(m, &sheet.shape);
        part.hulls(sheet.hulls);
        part
    }
}

pub fn cable_chain_bracket(rng: &mut Rng) -> Part {
    CableChainBracket::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct CableChainBracket {
    pub size: usize,
    pub inner_width: f32,
    pub under: bool,
    pub screw: f32,
    pub plastic: Option<Vec3>,
}

impl CableChainBracket {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::for_carrier(&CableCarrier::sample(rng), rng)
    }

    pub fn for_carrier(carrier: &CableCarrier, rng: &mut Rng) -> Self {
        let h = CARRIER_SIZES[carrier.size].0;
        Self {
            size: carrier.size,
            inner_width: carrier.inner_width,
            under: rng.chance(0.6),
            screw: metric::at_most((h * 0.25).clamp(3.0, 6.0)).d * MM,
            plastic: rng.chance(0.7).then_some(carrier.color),
        }
    }

    fn link(&self) -> (f32, f32) {
        let h = CARRIER_SIZES[self.size].0 * MM;
        let t = (0.12 * h).clamp(1.8 * MM, 4.0 * MM);
        (t, 0.5 * (h + 2.0 * t + 3.5 * MM))
    }

    fn flange_thickness(&self) -> f32 {
        (1.3 * self.link().0).max(2.5 * MM)
    }

    fn back(&self) -> f32 {
        let (t, re) = self.link();
        re + 3.0 * t
    }

    pub fn footprint(&self) -> (Vec2, Vec2, f32, f32) {
        let (t, re) = self.link();
        let zw = 0.5 * self.inner_width + 2.0 * t;
        let x1 = -self.back() - 3.2 * self.screw - 4.0 * MM;
        let ft = self.flange_thickness();
        (Vec2::new(x1, -zw), Vec2::new(-self.back() + 2.0 * t, zw), 1.3 * re + ft, ft)
    }

    pub fn screws(&self) -> (Vec<Vec3>, &'static Metric) {
        let (t, re) = self.link();
        let zw = 0.5 * self.inner_width + 2.0 * t;
        let m = Metric::of(self.screw / MM);
        let ft = self.flange_thickness();
        let at = if self.under {
            let (x, z) = (-self.back() - 1.6 * self.screw - 2.0 * MM, zw - 0.6 * self.screw - 1.5 * MM);
            vec![Vec3::new(x, -1.3 * re - ft, -z), Vec3::new(x, -1.3 * re - ft, z)]
        } else {
            let z = zw + 1.2 * self.screw + 2.0 * MM;
            vec![Vec3::new(-self.back() - ft, 0.0, -z), Vec3::new(-self.back() - ft, 0.0, z)]
        };
        (at, m)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (t, re) = self.link();
        let zi = 0.5 * self.inner_width;
        let pin_r = 0.33 * re;
        let mut part = Part::new(
            "cable_chain_bracket",
            format!(
                "Cable chain end bracket {:.0}×{:.0}, {}{}",
                CARRIER_SIZES[self.size].0,
                self.inner_width / MM,
                if self.under { "flange under" } else { "flange behind" },
                if self.plastic.is_some() { ", PA" } else { ", zinc die-cast" }
            ),
        );
        let m = part.material(match self.plastic {
            Some(c) => finish::molded(rng, c),
            None => finish::zinc_plated(rng),
        });
        let back = self.back();
        let edge = 0.3 * t;
        let mut lug = arc(Vec2::ZERO, re - 0.2 * MM, -0.5 * PI, 0.5 * PI, 14);
        lug.extend([Vec2::new(-back + MM, re - 0.2 * MM), Vec2::new(-back + MM, -re + 0.2 * MM)]);
        let mut shape = Shape::new();
        for s in [-1.0f32, 1.0] {
            let (z0, z1) = if s > 0.0 { (zi + 0.1 * MM, zi + t - 0.1 * MM) } else { (-zi - t + 0.1 * MM, -zi - 0.1 * MM) };
            shape.append(&prism(&lug, &[], z0, z1, edge));
            let (p0, p1) =
                if s > 0.0 { (zi + t - 0.3 * MM, zi + 2.0 * t - 0.25 * MM) } else { (-zi - 2.0 * t + 0.25 * MM, -zi - t + 0.3 * MM) };
            shape.append(&cylinder(pin_r, p0, p1, 0.15 * pin_r, 24).transformed(Affine3A::from_rotation_x(FRAC_PI_2)));
        }
        let zw = zi + 2.0 * t;
        let bridge: Vec<Vec2> =
            rounded_rect(Vec2::new(2.0 * t, 2.0 * re), 0.5 * t).iter().map(|p| *p + Vec2::new(-back + t, 0.0)).collect();
        shape.append(&prism(&bridge, &[], -zw, zw, edge));
        let (screws, screw) = self.screws();
        let clearance = 0.5 * screw.clearance_hole(Fit::Medium);
        let ft = self.flange_thickness();
        let mut hulls = vec![hull::cuboid(Vec3::new(-back, -re, -zw), Vec3::new(re, re, zw))];
        if self.under {
            let y = -1.3 * re;
            let x1 = -back - 3.2 * self.screw - 4.0 * MM;
            let outline = rounded(
                &[Vec2::new(x1, -zw), Vec2::new(-back + 2.0 * t, -zw), Vec2::new(-back + 2.0 * t, zw), Vec2::new(x1, zw)],
                &[Corner::Fillet(2.0 * MM), Corner::Sharp, Corner::Sharp, Corner::Fillet(2.0 * MM)],
                true,
            );
            let holes: Vec<Vec<Vec2>> = screws.iter().map(|p| circle_at(Vec2::new(p.x, p.z), clearance, 20)).collect();
            shape.append(&plate_xz(&outline, &holes, y - ft, y, edge));
            let web: Vec<Vec2> = rounded_rect(Vec2::new(2.0 * t, 0.3 * re + 1.0 * MM), 0.3 * t)
                .iter()
                .map(|p| *p + Vec2::new(-back + t, -1.15 * re))
                .collect();
            shape.append(&prism(&web, &[], -zw, zw, edge));
            hulls.push(hull::cuboid(Vec3::new(x1, y - ft, -zw), Vec3::new(-back + 2.0 * t, -re, zw)));
        } else {
            let hw = zw + 2.4 * self.screw + 4.0 * MM;
            let hh = 1.3 * re;
            let outline = rounded_rect(Vec2::new(2.0 * hw, 2.0 * hh), 2.0 * MM);
            let holes: Vec<Vec<Vec2>> = screws.iter().map(|p| circle_at(Vec2::new(-p.z, p.y), clearance, 20)).collect();
            let face = Affine3A::from_mat3(glam::Mat3::from_cols(Vec3::NEG_Z, Vec3::Y, Vec3::X));
            shape.append(&prism(&outline, &holes, -back - ft, -back + 0.5 * MM, edge).transformed(face));
            hulls.push(hull::cuboid(Vec3::new(-back - ft, -hh, -hw), Vec3::new(-back, hh, hw)));
        }
        part.add(m, &shape);
        part.hulls(hulls);
        part
    }
}
