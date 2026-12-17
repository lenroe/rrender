use std::f32::consts::PI;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::tapped;
use crate::detail::Detail;
use crate::families::screws::CapScrew;
use crate::finish::{self, Grain};
use crate::hole::{Block, Bore, Feature};
use crate::mesh::{Shape, cuboid, cylinder, prism, rounded_rect, segments_for};
use crate::metric::MM;
use crate::{Joint, Part, hull, metric};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JawPattern {
    pub length: f32,
    pub width: f32,
    pub screw: f32,
    pub spacing: f32,
    pub pin: f32,
}

impl JawPattern {
    pub fn holes(&self) -> [Vec2; 2] {
        [Vec2::new(0.0, -0.5 * self.spacing), Vec2::new(0.0, 0.5 * self.spacing)]
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GripperDrive {
    Pneumatic,
    Electric,
}

const SIZES: [(f32, f32, f32); 6] =
    [(40.0, 3.0, 3.0), (50.0, 4.0, 3.0), (64.0, 6.0, 4.0), (80.0, 8.0, 5.0), (100.0, 10.0, 6.0), (125.0, 13.0, 8.0)];

fn body_material(drive: GripperDrive, rng: &mut Rng) -> (&'static str, Material) {
    match drive {
        GripperDrive::Pneumatic => finish::anodized_named(rng),
        GripperDrive::Electric => {
            let c = *rng.choose(&[
                Vec3::new(0.6, 0.62, 0.62),
                Vec3::new(0.18, 0.19, 0.2),
                Vec3::new(0.05, 0.2, 0.45),
                Vec3::new(0.78, 0.78, 0.76),
            ]);
            ("painted", finish::paint(rng, c))
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct ParallelGripper {
    pub length: f32,
    pub width: f32,
    pub height: f32,
    pub stroke: f32,
    pub drive: GripperDrive,
    jaw_screw: f32,
}

impl ParallelGripper {
    pub fn sample(rng: &mut Rng) -> Self {
        let drive = if rng.chance(0.3) { GripperDrive::Electric } else { GripperDrive::Pneumatic };
        let i = match drive {
            GripperDrive::Pneumatic => rng.below(SIZES.len()),
            GripperDrive::Electric => rng.below(4),
        };
        Self::of_size(SIZES[i].0, drive, rng)
    }

    pub fn of_size(length: f32, drive: GripperDrive, rng: &mut Rng) -> Self {
        let (l, stroke, jaw_screw) = *SIZES.iter().find(|s| (s.0 - length).abs() < 0.5).expect("a gripper size of the series");
        let long = rng.chance(0.2);
        let (length, stroke) = if long { (1.5 * l, 2.5 * stroke) } else { (l, stroke) };
        let height = l * match drive {
            GripperDrive::Pneumatic => rng.range(&(0.55..0.75)),
            GripperDrive::Electric => rng.range(&(1.0..1.4)),
        };
        Self { length: length * MM, width: l * rng.range(&(0.72..0.85)) * MM, height: height * MM, stroke: stroke * MM, drive, jaw_screw }
    }

    pub fn jaw_pattern(&self) -> JawPattern {
        let width = 0.44 * self.width;
        let screw = self.jaw_screw;
        let m = metric::Metric::of(screw);
        JawPattern {
            length: 0.24 * self.length.min(1.6 * self.width),
            width,
            screw,
            spacing: width - 2.0 * (0.5 * m.socket_head * MM + 1.0 * MM),
            pin: if screw >= 5.0 { 4.0 } else { 3.0 },
        }
    }

    fn guide_depth(&self) -> f32 {
        0.12 * self.length.min(1.6 * self.width)
    }

    pub fn jaw_height(&self) -> f32 {
        0.11 * self.length.min(1.6 * self.width)
    }

    pub fn jaw_at(&self, side: usize) -> Affine3A {
        let x = self.jaw_open_x();
        let top = self.height + self.jaw_height();
        if side == 0 {
            Affine3A::from_translation(Vec3::new(-x, top, 0.0))
        } else {
            Affine3A::from_translation(Vec3::new(x, top, 0.0)) * Affine3A::from_rotation_y(PI)
        }
    }

    fn jaw_open_x(&self) -> f32 {
        let jaw = self.jaw_pattern();
        0.5 * self.length - 0.5 * jaw.length - 1.5 * MM
    }

    pub fn through_holes(&self) -> ([Vec2; 4], f32) {
        let guide = 0.5 * (self.jaw_pattern().width + 0.4 * MM);
        let room = 0.5 * self.width - guide;
        let screw = [6.0f32, 5.0, 4.0, 3.0, 2.5]
            .into_iter()
            .find(|&d| 2.0 * Bore::counterbore_mouth(metric::Metric::of(d)) + 2.5 * MM <= room)
            .unwrap_or(2.5);
        let cb = Bore::counterbore_mouth(metric::Metric::of(screw));
        let (x, z) = (0.32 * self.length, guide + cb + 1.0 * MM);
        ([Vec2::new(x, z), Vec2::new(-x, z), Vec2::new(-x, -z), Vec2::new(x, -z)], screw)
    }

    pub fn mount_pattern(&self) -> (f32, f32) {
        let screw = if self.width > 0.075 {
            6.0
        } else if self.width > 0.05 {
            5.0
        } else {
            4.0
        };
        (0.55 * self.width, screw)
    }

    pub fn air_ports(&self) -> Vec<(Vec3, Vec3)> {
        match self.drive {
            GripperDrive::Pneumatic => {
                [-0.22, 0.22].map(|s| (Vec3::new(0.5 * self.length, 0.35 * self.height, s * self.width), Vec3::X)).to_vec()
            }
            GripperDrive::Electric => Vec::new(),
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (l, w, h) = (self.length, self.width, self.height);
        let jaw = self.jaw_pattern();
        let depth = self.guide_depth();
        let (material, body_m) = body_material(self.drive, rng);
        let kind = match self.drive {
            GripperDrive::Pneumatic => "pneumatic",
            GripperDrive::Electric => "electric",
        };
        let mut part = Part::new(
            "parallel_gripper",
            format!("Parallel gripper {kind} {:.0}, stroke {:.0} per jaw, {material}", l / MM, self.stroke / MM),
        );
        let body = part.material(body_m);
        let mut block = Block::new(Vec3::new(l, h, w), (0.02 * w).max(0.6 * MM));
        let gw = jaw.width + 0.4 * MM;
        block.add(2, Feature::pocket(&rounded_rect(Vec2::new(l - 3.0 * MM, gw), 0.6 * MM), depth, 0.5 * MM));
        for face in [4usize, 5] {
            let y = -0.5 * h + 0.3 * h.min(0.6 * l);
            block.add(
                face,
                Feature::pocket(
                    &rounded_rect(Vec2::new(0.8 * l, 3.2 * MM), 1.5 * MM).iter().map(|p| *p + Vec2::new(0.0, y)).collect::<Vec<_>>(),
                    2.5 * MM,
                    0.4 * MM,
                ),
            );
        }
        let (side, screw) = self.mount_pattern();
        let mount = tapped(screw, 1.6 * screw * MM);
        for (sx, sz) in [(1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)] {
            block.add(3, Feature::bore(&mount, Vec2::new(sx * 0.5 * side, sz * 0.5 * side), 20));
        }
        let dowel = Bore::blind(if screw >= 6.0 { 3.0 } else { 2.0 } * MM, 6.0 * MM, 0.2 * MM);
        for sx in [-1.0, 1.0] {
            block.add(3, Feature::bore(&dowel, Vec2::new(sx * 0.32 * side, 0.0), 20));
        }
        let (through, through_screw) = self.through_holes();
        let bore = Bore::counterbored(metric::Metric::of(through_screw), h);
        for p in through {
            block.add(2, Feature::bore(&bore, Vec2::new(p.x, -p.y), 20));
        }
        let accents = part.material(finish::anodized(rng, Some(Vec3::splat(0.03))));
        match self.drive {
            GripperDrive::Pneumatic => {
                let port = Bore::tapped(5.0 * MM, 0.8 * MM, 6.0 * MM);
                for (at, _) in self.air_ports() {
                    block.add(0, Feature::bore(&port, Vec2::new(-at.z, at.y - 0.5 * h), 20));
                }
            }
            GripperDrive::Electric => {
                let r = 4.5 * MM;
                let at = Affine3A::from_translation(Vec3::new(0.5 * l - 0.2 * MM, 0.35 * h, 0.0)) * Affine3A::from_rotation_z(-0.5 * PI);
                let nickel = part.material(finish::nickel(rng));
                part.add(nickel, &cylinder(r, 0.0, 9.0 * MM, 0.4 * MM, 32).transformed(at));
                part.add(accents, &cylinder(1.3 * r, -0.2 * MM, 2.5 * MM, 0.4 * MM, 32).transformed(at));
                let light = part.material(Material::plastic(Vec3::new(0.2, 0.6, 0.25), 0.2).clearcoat(1.0, 0.05));
                part.add(
                    light,
                    &cuboid(Vec3::new(0.5 * l - 0.5 * MM, 0.62 * h, -0.2 * w), Vec3::new(0.5 * l + 0.4 * MM, 0.62 * h + 2.0 * MM, 0.2 * w)),
                );
                part.hull(hull::cuboid(
                    Vec3::new(0.5 * l, 0.35 * h - 1.3 * r, -1.3 * r),
                    Vec3::new(0.5 * l + 9.0 * MM, 0.35 * h + 1.3 * r, 1.3 * r),
                ));
            }
        }
        part.add(body, &block.shape().transformed(Affine3A::from_translation(Vec3::new(0.0, 0.5 * h, 0.0))));
        let screw_head = CapScrew::black(metric::Metric::of(if w > 0.06 { 4.0 } else { 3.0 }), 1.0).shape(Detail::Plain, rng);
        for sx in [-1.0f32, 1.0] {
            for z in [-0.35 * w, 0.35 * w] {
                let at = Affine3A::from_translation(Vec3::new(sx * (0.5 * l - 0.05 * MM), 0.75 * h, z))
                    * Affine3A::from_rotation_z(-sx * 0.5 * PI);
                part.add(accents, &screw_head.clone().transformed(at));
            }
        }
        part.hull(hull::cuboid(Vec3::new(-0.5 * l, 0.0, -0.5 * w), Vec3::new(0.5 * l, h, 0.5 * w)));
        let x = self.jaw_open_x();
        let jaw_m = finish::machined_steel(rng, Grain::U);
        let jaw_h = depth + self.jaw_height() - 0.3 * MM;
        let jaw_shape = base_jaw(&jaw, jaw_h);
        let a = part.joint("jaw_a", Joint::prismatic("jaw_a", 0, 0, Vec3::X, 0.0..self.stroke));
        let b = part.joint("jaw_b", Joint::prismatic("jaw_b", 0, 0, Vec3::NEG_X, 0.0..self.stroke).mimic(a - 1, 1.0, 0.0));
        for (link, sx) in [(a, -1.0f32), (b, 1.0)] {
            let slot = part.material_on(link, jaw_m.clone());
            let y0 = h - depth + 0.3 * MM;
            part.add(slot, &jaw_shape.clone().transformed(Affine3A::from_translation(Vec3::new(sx * x, y0, 0.0))));
            part.hull_on(
                link,
                hull::cuboid(
                    Vec3::new(sx * x - 0.5 * jaw.length, y0, -0.5 * jaw.width),
                    Vec3::new(sx * x + 0.5 * jaw.length, y0 + jaw_h, 0.5 * jaw.width),
                ),
            );
        }
        part.symmetry(Symmetry::none());
        part
    }
}

fn base_jaw(pattern: &JawPattern, height: f32) -> Shape {
    let mut jaw = Block::new(Vec3::new(pattern.length, height, pattern.width), 0.4 * MM);
    let thread = tapped(pattern.screw, (1.5 * pattern.screw * MM).min(0.8 * height));
    for p in pattern.holes() {
        jaw.add(2, Feature::bore(&thread, Vec2::new(p.x, -p.y), 16));
    }
    jaw.add(2, Feature::bore(&Bore::blind(0.5 * pattern.pin * MM, (0.6 * height).min(6.0 * MM), 0.2 * MM), Vec2::ZERO, 16));
    jaw.shape().transformed(Affine3A::from_translation(Vec3::new(0.0, 0.5 * height, 0.0)))
}

pub fn parallel_gripper(rng: &mut Rng) -> Part {
    ParallelGripper::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug)]
pub struct AngularGripper {
    pub length: f32,
    pub width: f32,
    pub height: f32,
    pub opening: f32,
}

impl AngularGripper {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::of_size(*rng.choose(&[20.0f32, 25.0, 32.0, 40.0, 50.0]), rng)
    }

    pub fn of_size(length: f32, rng: &mut Rng) -> Self {
        let l = length * MM;
        Self {
            length: l,
            width: l * rng.range(&(0.7..0.9)),
            height: l * rng.range(&(1.2..1.7)),
            opening: rng.range(&(15f32..30.0)).to_radians(),
        }
    }

    pub fn jaw_pattern(&self) -> JawPattern {
        let width = 0.6 * self.width;
        let screw = if self.length > 0.035 { 4.0 } else { 3.0 };
        let m = metric::Metric::of(screw);
        JawPattern {
            length: 0.32 * self.length,
            width,
            screw,
            spacing: (width - 2.0 * (0.5 * m.socket_head * MM + 0.8 * MM)).max(m.socket_head * MM + 1.0 * MM),
            pin: 3.0,
        }
    }

    fn pivot(&self) -> (f32, f32) {
        (0.22 * self.length, self.height + 0.18 * self.length)
    }

    fn jaw_top(&self) -> f32 {
        self.height + 0.75 * self.length
    }

    pub fn jaw_at(&self, side: usize) -> Affine3A {
        let x = 0.5 * self.length - 0.5 * self.jaw_pattern().length;
        if side == 0 {
            Affine3A::from_translation(Vec3::new(-x, self.jaw_top(), 0.0))
        } else {
            Affine3A::from_translation(Vec3::new(x, self.jaw_top(), 0.0)) * Affine3A::from_rotation_y(PI)
        }
    }

    pub fn mount_pattern(&self) -> (f32, f32) {
        (0.5 * self.width, if self.width > 0.03 { 4.0 } else { 3.0 })
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (l, w, h) = (self.length, self.width, self.height);
        let (material, body_m) = finish::anodized_named(rng);
        let mut part =
            Part::new("angular_gripper", format!("Angular gripper {:.0}, {:.0}° per jaw, {material}", l / MM, self.opening.to_degrees()));
        let body = part.material(body_m);
        let mut block = Block::new(Vec3::new(l, h, w), (0.03 * w).max(0.5 * MM));
        let port = Bore::tapped(5.0 * MM, 0.8 * MM, 5.0 * MM);
        let (side, screw) = self.mount_pattern();
        let mount = tapped(screw, 1.5 * screw * MM);
        for (sx, sz) in [(1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)] {
            block.add(3, Feature::bore(&mount, Vec2::new(sx * 0.5 * side, sz * 0.4 * side), 16));
        }
        if w > 0.02 {
            for y in [-0.15 * h, 0.15 * h] {
                block.add(4, Feature::bore(&port, Vec2::new(0.0, y), 16));
            }
        }
        part.add(body, &block.shape().transformed(Affine3A::from_translation(Vec3::new(0.0, 0.5 * h, 0.0))));
        let (px, py) = self.pivot();
        let cheek = 0.16 * w;
        let jaw_w = w - 2.0 * cheek - 0.6 * MM;
        let outline = rounded_rect(Vec2::new(l, 0.42 * l), 0.12 * l);
        let lift = Affine3A::from_translation(Vec3::new(0.0, h + 0.21 * l - 0.5 * MM, 0.0));
        for sz in [-1.0f32, 1.0] {
            let (z0, z1) = if sz > 0.0 { (0.5 * w - cheek, 0.5 * w) } else { (-0.5 * w, -0.5 * w + cheek) };
            part.add(body, &prism(&outline, &[], z0, z1, 0.4 * MM).transformed(lift));
        }
        part.hull(hull::cuboid(Vec3::new(-0.5 * l, 0.0, -0.5 * w), Vec3::new(0.5 * l, h + 0.42 * l, 0.5 * w)));
        let pins = part.material(finish::ground_steel(rng, Grain::U));
        let pin_r = 0.07 * l;
        for sx in [-1.0f32, 1.0] {
            let at = Affine3A::from_translation(Vec3::new(sx * px, py, 0.0)) * Affine3A::from_rotation_x(0.5 * PI);
            part.add(pins, &cylinder(pin_r, -0.5 * w - 0.4 * MM, 0.5 * w + 0.4 * MM, 0.2 * MM, segments_for(pin_r)).transformed(at));
        }
        let jaw = self.jaw_pattern();
        let top = self.jaw_top();
        let jaw_m = finish::machined_steel(rng, Grain::U);
        let a = part.joint("jaw_a", Joint::revolute("jaw_a", 0, 0, Vec3::Z, Vec3::new(-px, py, 0.0), 0.0..self.opening));
        let b = part
            .joint("jaw_b", Joint::revolute("jaw_b", 0, 0, Vec3::NEG_Z, Vec3::new(px, py, 0.0), 0.0..self.opening).mimic(a - 1, 1.0, 0.0));
        let x = 0.5 * l - 0.5 * jaw.length;
        for (link, sx) in [(a, -1.0f32), (b, 1.0)] {
            let slot = part.material_on(link, jaw_m.clone());
            let lever = order_ccw(&[
                Vec2::new(sx * px - 0.13 * l, py - 0.1 * l),
                Vec2::new(sx * px + 0.13 * l, py - 0.1 * l),
                Vec2::new(sx * x + 0.5 * jaw.length, top - 0.25 * l + 0.3 * MM),
                Vec2::new(sx * x - 0.5 * jaw.length, top - 0.25 * l + 0.3 * MM),
            ]);
            part.add(slot, &prism(&lever, &[], -0.5 * jaw_w, 0.5 * jaw_w, 0.3 * MM));
            let jaw_block = base_jaw(&JawPattern { width: jaw_w, ..jaw }, 0.25 * l + 0.3 * MM);
            part.add(slot, &jaw_block.transformed(Affine3A::from_translation(Vec3::new(sx * x, top - 0.25 * l - 0.3 * MM, 0.0))));
            part.hull_on(
                link,
                hull::cuboid(
                    Vec3::new(sx * x - 0.5 * jaw.length, top - 0.25 * l, -0.5 * jaw_w),
                    Vec3::new(sx * x + 0.5 * jaw.length, top, 0.5 * jaw_w),
                ),
            );
            part.hull_on(link, hull::of(&prism(&lever, &[], -0.5 * jaw_w, 0.5 * jaw_w, 0.0)));
        }
        part
    }
}

fn order_ccw(points: &[Vec2]) -> Vec<Vec2> {
    let c = points.iter().sum::<Vec2>() / points.len() as f32;
    let mut p = points.to_vec();
    p.sort_by(|a, b| (*a - c).to_angle().total_cmp(&(*b - c).to_angle()));
    p
}

pub fn angular_gripper(rng: &mut Rng) -> Part {
    AngularGripper::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FingerTip {
    Straight,
    Stepped,
    Prism,
    Padded,
}

#[derive(Clone, Copy, Debug)]
pub struct GripperFinger {
    pub jaw: JawPattern,
    pub length: f32,
    pub thickness: f32,
    pub width: f32,
    pub tip: FingerTip,
    pub material: u32,
}

impl GripperFinger {
    pub fn sample(rng: &mut Rng) -> Self {
        let g = ParallelGripper::sample(rng);
        Self::for_jaw(g.jaw_pattern(), rng)
    }

    pub fn for_jaw(jaw: JawPattern, rng: &mut Rng) -> Self {
        let tip = match rng.below(6) {
            0 | 1 => FingerTip::Straight,
            2 => FingerTip::Stepped,
            3 | 4 => FingerTip::Prism,
            _ => FingerTip::Padded,
        };
        Self {
            jaw,
            length: jaw.width * rng.range(&(1.2..2.8)),
            thickness: jaw.length * rng.range(&(0.3..0.45)),
            width: jaw.width * rng.range(&(0.7..1.0)),
            tip,
            material: match rng.below(10) {
                0..=5 => 0,
                6 | 7 => 1,
                _ => 2,
            },
        }
    }

    pub fn base_height(&self) -> f32 {
        let m = metric::Metric::of(self.jaw.screw);
        (m.socket_height * MM + 3.0 * MM).max(0.5 * self.jaw.length)
    }

    pub fn grip_x(&self) -> f32 {
        0.5 * self.jaw.length
            + if self.tip == FingerTip::Stepped { 0.6 * self.thickness } else { 0.0 }
            + if self.tip == FingerTip::Padded { 2.0 * MM } else { 0.0 }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let jaw = self.jaw;
        let (a, base) = (0.5 * jaw.length, self.base_height());
        let t = self.thickness;
        let (name, m) = match self.material {
            0 => {
                let (n, m) = if rng.chance(0.5) { ("aluminium", finish::aluminium(rng, Grain::U)) } else { finish::anodized_named(rng) };
                (n, m)
            }
            1 => ("steel, hardened", finish::ground_steel(rng, Grain::U)),
            _ => {
                let c = *rng.choose(&[Vec3::splat(0.03), Vec3::splat(0.5), Vec3::new(0.8, 0.79, 0.76), Vec3::new(0.05, 0.15, 0.45)]);
                ("PA12, printed", Material::plastic(c, rng.range(&(0.6..0.8))))
            }
        };
        let tip = match self.tip {
            FingerTip::Straight => "straight",
            FingerTip::Stepped => "stepped",
            FingerTip::Prism => "prism",
            FingerTip::Padded => "padded",
        };
        let mut part =
            Part::new("gripper_finger", format!("Gripper finger {tip} {:.0} mm for M{} jaw, {name}", self.length / MM, jaw.screw));
        let slot = part.material(m);
        let w = jaw.width;
        let mut block = Block::new(Vec3::new(jaw.length, base, w), 0.5 * MM);
        let size = metric::Metric::of(jaw.screw);
        for p in jaw.holes() {
            block.add(2, Feature::bore(&Bore::counterbored(size, base), Vec2::new(p.x, -p.y), 20));
        }
        block.add(3, Feature::bore(&Bore::blind(0.5 * jaw.pin * MM, 0.5 * base, 0.2 * MM), Vec2::ZERO, 16));
        part.add(slot, &block.shape().transformed(Affine3A::from_translation(Vec3::new(0.0, 0.5 * base, 0.0))));
        let bw = self.width;
        let blade = |x0: f32, x1: f32, y0: f32, y1: f32| -> Shape {
            prism(
                &rounded_rect(Vec2::new(x1 - x0, y1 - y0), 0.3 * MM)
                    .iter()
                    .map(|p| *p + Vec2::new(0.5 * (x0 + x1), 0.5 * (y0 + y1)))
                    .collect::<Vec<_>>(),
                &[],
                -0.5 * bw,
                0.5 * bw,
                0.4 * MM,
            )
        };
        let x0 = a - t;
        let l = self.length;
        match self.tip {
            FingerTip::Straight | FingerTip::Padded => part.add(slot, &blade(x0, a, base - 0.5 * MM, l)),
            FingerTip::Stepped => {
                let knee = base + 0.6 * (l - base);
                part.add(slot, &blade(x0, a, base - 0.5 * MM, knee + 0.5 * MM));
                part.add(slot, &blade(x0, a + 0.6 * t, knee, l));
            }
            FingerTip::Prism => {
                let half = 0.5 * bw;
                let v = (0.35 * bw).min(0.8 * t);
                let section = [
                    Vec2::new(x0, -half),
                    Vec2::new(a, -half),
                    Vec2::new(a, -v),
                    Vec2::new(a - 0.7 * v, 0.0),
                    Vec2::new(a, v),
                    Vec2::new(a, half),
                    Vec2::new(x0, half),
                ];
                let s = prism(&section, &[], base - 0.5 * MM, l, 0.3 * MM);
                part.add(slot, &s.deform(|p| Vec3::new(p.x, p.z, p.y)).flipped());
            }
        }
        if self.tip == FingerTip::Padded {
            let color = *rng.choose(&[Vec3::new(0.55, 0.3, 0.05), Vec3::new(0.05, 0.15, 0.45), Vec3::splat(0.03)]);
            let pad = part.material(finish::rubber(rng, color));
            let ph = 0.45 * (l - base);
            part.add(pad, &blade(a - 0.3 * MM, a + 2.0 * MM, l - ph - 1.0 * MM, l - 1.0 * MM));
        }
        let reach = self.grip_x();
        part.hulls([
            hull::cuboid(Vec3::new(-a, 0.0, -0.5 * w), Vec3::new(a, base, 0.5 * w)),
            hull::cuboid(Vec3::new(x0, base, -0.5 * bw), Vec3::new(reach, l, 0.5 * bw)),
        ]);
        part
    }
}

pub fn gripper_finger(rng: &mut Rng) -> Part {
    GripperFinger::sample(rng).build(rng)
}
