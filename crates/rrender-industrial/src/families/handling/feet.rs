use std::f32::consts::{FRAC_PI_2, PI};

use glam::{Affine3A, Vec2, Vec3, Vec3A};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::shapes::{ChamferedHole, Finish, hex_prism, plate, stud, tapped_hole, thread_travel};
use crate::detail::Detail;
use crate::finish::{self, Grain};
use crate::mesh::{Corner, LAY_FLAT, circle, circle_at, convex_hull, revolve, revolve_closed, rounded, segments_for, sphere};
use crate::metric::{self, MM, Metric};
use crate::{Joint, Part, hull};

#[derive(Clone, Debug)]
pub struct LevellingFoot {
    pub size: &'static Metric,
    pub base_diameter: f32,
    pub length: f32,
    pub base: Finish,
    pub plastic_base: bool,
    pub spindle: Finish,
    pub pad: bool,
    base_scale: f32,
}

impl LevellingFoot {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = metric::sample_size(rng, 8.0, 24.0);
        let base_diameter = *rng.choose(Self::bases(size.d));
        let length = *rng.choose(&Self::lengths(size.d));
        let (base, plastic_base, stainless): (Finish, bool, bool) = match rng.below(10) {
            0..=4 => (("zinc plated steel", finish::zinc_plated(rng)).into(), false, false),
            5..=6 => (("stainless steel", finish::stainless(rng, Grain::U)).into(), false, true),
            _ => (("PA", Material::plastic(Vec3::splat(rng.range(&(0.015..0.035))), rng.range(&(0.4..0.6)))).into(), true, false),
        };
        let spindle =
            if stainless { ("stainless", finish::stainless(rng, Grain::None)) } else { ("zinc plated", finish::zinc_plated(rng)) }.into();
        let pad = rng.chance(0.6);
        Self { size, base_diameter, length, base, plastic_base, spindle, pad, base_scale: rng.range(&(0.9..1.1)) }
    }

    pub fn with_thread(d: f32, rng: &mut Rng) -> Option<Self> {
        let size = Self::thread(d)?;
        let mut foot = Self::sample(rng);
        foot.size = size;
        foot.base_diameter = *rng.choose(Self::bases(d));
        foot.length = *rng.choose(&Self::lengths(d));
        Some(foot)
    }

    pub fn with_size(d: f32, base_diameter: f32, length: f32, pad: bool, rng: &mut Rng) -> Option<Self> {
        let size = Self::thread(d)?;
        Some(Self { size, base_diameter, length, pad, base_scale: 1.0, ..Self::sample(rng) })
    }

    pub fn bases(d: f32) -> &'static [f32] {
        match d as u32 {
            0..=8 => &[30.0, 40.0, 50.0],
            9..=10 => &[40.0, 50.0, 60.0],
            11..=12 => &[50.0, 60.0, 80.0],
            13..=16 => &[60.0, 80.0, 100.0],
            _ => &[80.0, 100.0, 125.0],
        }
    }

    pub fn lengths(d: f32) -> Vec<f32> {
        metric::lengths(4.0 * d, (12.0 * d).min(200.0))
    }

    fn stack(&self) -> (f32, f32, f32, f32) {
        Self::stack_of(self.size, self.base_diameter, self.pad, self.base_scale)
    }

    fn stack_of(size: &Metric, base_diameter: f32, pad: bool, base_scale: f32) -> (f32, f32, f32, f32) {
        let tp = if pad { (0.04 * base_diameter + 1.0).min(5.0) * MM } else { 0.0 };
        let ball_r = 0.75 * size.d * MM + 2.0 * MM;
        let base_h = (0.12 * base_diameter + 0.8 * size.d) * MM * base_scale;
        (tp, base_h, ball_r, tp + base_h + 0.4 * ball_r)
    }

    pub fn collar(&self) -> (f32, f32) {
        Self::collar_of(self.size, self.stack())
    }

    fn collar_of(size: &Metric, (_, _, ball_r, ball_y): (f32, f32, f32, f32)) -> (f32, f32) {
        let hex_y = ball_y + 0.75 * ball_r;
        (hex_y, hex_y + 0.7 * size.nut * MM)
    }

    pub fn sized_collar(d: f32, base_diameter: f32, pad: bool) -> Option<(f32, f32)> {
        let size = Self::thread(d)?;
        Some(Self::collar_of(size, Self::stack_of(size, base_diameter, pad, 1.0)))
    }

    fn thread(d: f32) -> Option<&'static Metric> {
        metric::size(d).filter(|s| (8.0..=24.0).contains(&s.d))
    }

    pub fn top(&self) -> f32 {
        self.collar().1 + self.length * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        self.build_with(Detail::ambient(), rng)
    }

    pub fn build_with(&self, detail: Detail, rng: &mut Rng) -> Part {
        let size = self.size;
        let pitch = size.pitch * MM;
        let (base_d, length) = (self.base_diameter, self.length);
        let (base_name, spindle_name) = (self.base.name, self.spindle.name);
        let (base_material, spindle_material) = (self.base.material.clone(), self.spindle.material.clone());
        let pad = self.pad;
        let pad_name = if pad { ", NBR pad" } else { "" };
        let mut part = Part::new(
            "levelling_foot",
            format!("Levelling foot D{base_d:.0} {}×{length:.0}, base {base_name}, spindle {spindle_name}{pad_name}", size.name()),
        );

        let r = 0.5 * base_d * MM;
        let d = size.d * MM;
        let plastic = self.plastic_base;
        let (tp, base_h, ball_r, ball_y) = self.stack();
        let center = Vec3::new(0.0, ball_y, 0.0);
        let tilt = 15f32.to_radians();
        let ball = part.joint("ball", Joint::revolute("tilt_x", 0, 0, Vec3::X, center, -tilt..tilt).held());
        let foot = part.joint("base", Joint::revolute("tilt_z", ball, 0, Vec3::Z, center, -tilt..tilt).held());
        let base = part.material_on(foot, base_material);
        let spindle = part.material(spindle_material.clone());
        if pad {
            let m = part.material_on(foot, finish::black_rubber(rng));
            let pr = r * rng.range(&(0.9..0.98));
            part.add(
                m,
                &revolve(
                    &rounded(
                        &[Vec2::new(0.0, 0.0), Vec2::new(pr, 0.0), Vec2::new(pr, tp + 0.2 * MM), Vec2::new(0.0, tp + 0.2 * MM)],
                        &[Corner::Sharp, Corner::Fillet(0.3 * tp)],
                        false,
                    ),
                    segments_for(pr),
                ),
            );
        }
        let socket_r = ball_r * 1.25;
        let rim_h = if plastic { 0.35 * base_h } else { 0.15 * base_h };
        let thickness = if plastic { 0.0 } else { (0.03 * base_d).clamp(1.5, 3.0) * MM };
        let mut pts = vec![Vec2::new(0.0, tp), Vec2::new(r, tp), Vec2::new(r, tp + rim_h)];
        let mut corners = vec![Corner::Sharp, Corner::Fillet(0.3 * rim_h.max(thickness)), Corner::Fillet(0.4 * base_h)];
        pts.extend([Vec2::new(socket_r, tp + base_h), Vec2::new(0.0, tp + base_h)]);
        corners.extend([Corner::Fillet(0.3 * base_h), Corner::Sharp]);
        if thickness > 0.0 {
            pts.splice(
                0..2,
                [
                    Vec2::new(0.0, tp + base_h - 1.6 * thickness),
                    Vec2::new(socket_r - thickness, tp + base_h - 1.6 * thickness),
                    Vec2::new(r - thickness, tp + rim_h - thickness),
                    Vec2::new(r - thickness, tp),
                    Vec2::new(r, tp),
                ],
            );
            corners.splice(0..2, [Corner::Sharp, Corner::Fillet(0.3 * base_h), Corner::Fillet(0.3 * base_h), Corner::Sharp, Corner::Sharp]);
        }
        let round = if detail.coarse() { 32 } else { segments_for(r).max(64) };
        part.add(base, &revolve(&rounded(&pts, &corners, false), round));
        let top = tp + base_h;
        let collar_h = 0.45 * ball_r;
        part.add(
            base,
            &revolve(
                &rounded(
                    &[
                        Vec2::new(0.0, top - 0.5 * MM),
                        Vec2::new(socket_r, top - 0.5 * MM),
                        Vec2::new(socket_r, top + 0.5 * collar_h),
                        Vec2::new(0.8 * ball_r, top + collar_h),
                        Vec2::new(0.0, top + collar_h),
                    ],
                    &[Corner::Sharp, Corner::Sharp, Corner::Fillet(0.3 * collar_h)],
                    false,
                ),
                64,
            ),
        );
        let ball_slot = part.material_on(ball, spindle_material.clone());
        part.add(ball_slot, &sphere(ball_r, 48).transformed(Affine3A::from_translation(Vec3::new(0.0, ball_y, 0.0))));
        let hex_y = ball_y + 0.75 * ball_r;
        let hex_h = 0.7 * size.nut * MM;
        let s = size.hex * MM;
        part.add(spindle, &hex_prism(s, hex_h, 0.0, true, true).transformed(Affine3A::from_translation(Vec3::new(0.0, hex_y, 0.0))));
        part.add(
            spindle,
            &revolve(
                &[
                    Vec2::new(0.0, ball_y),
                    Vec2::new(0.45 * d, ball_y),
                    Vec2::new(0.45 * d, hex_y + 0.2 * hex_h),
                    Vec2::new(0.0, hex_y + 0.2 * hex_h),
                ],
                32,
            ),
        );
        let thread_y = hex_y + hex_h;
        let l = length * MM;
        let spindle_top = thread_y + l;
        part.add(
            spindle,
            &if detail.coarse() { crate::mesh::cylinder(0.5 * d, -l, 0.3 * hex_h, 0.1 * d, 16) } else { stud(d, pitch, l, 0.3 * hex_h) }
                .transformed(Affine3A::from_rotation_x(PI) * Affine3A::from_translation(Vec3::new(0.0, -thread_y, 0.0))),
        );
        let nut_y = thread_y + (l - size.nut * MM) * rng.range(&(0.05..0.6));
        let nut_turn = rng.range(&(0.0..std::f32::consts::FRAC_PI_3));
        let nut_h = size.nut * MM;
        let travel = (thread_y + 0.2 * MM - nut_y)..(spindle_top - nut_h - 1.0 * MM - nut_y);
        let nut = part.joint("nut", thread_travel("nut", 0, Vec3::Y, Vec3::new(0.0, nut_y, 0.0), pitch, travel));
        let nut_slot = part.material_on(nut, spindle_material);
        part.add(
            nut_slot,
            &hex_prism(s, size.nut * MM, metric::external_minor(d, pitch), true, true)
                .transformed(Affine3A::from_translation(Vec3::new(0.0, nut_y, 0.0)) * Affine3A::from_rotation_y(nut_turn)),
        );

        part.hull_on(foot, hull::frustum(r, 0.0, socket_r, top));
        part.hull_on(foot, hull::cylinder(socket_r, top, top + collar_h));
        part.hull_on(ball, hull::cylinder(ball_r, ball_y - 0.5 * ball_r, ball_y + ball_r));
        part.hull(hull::cylinder(s / 3f32.sqrt(), hex_y, hex_y + hex_h));
        part.hull(hull::cylinder(0.5 * d, thread_y, spindle_top));
        part.hull_on(nut, hull::cylinder(s / 3f32.sqrt(), nut_y, nut_y + nut_h));
        part.symmetry(Symmetry::cyclic(Vec3::Y, 6));
        part
    }
}

pub fn levelling_foot(rng: &mut Rng) -> Part {
    LevellingFoot::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MountEnd {
    Stud,
    Female,
    Buffer,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MountType {
    A,
    B,
    C,
    D,
    E,
}

impl MountType {
    pub fn ends(self) -> (MountEnd, MountEnd) {
        match self {
            MountType::A => (MountEnd::Stud, MountEnd::Stud),
            MountType::B => (MountEnd::Female, MountEnd::Stud),
            MountType::C => (MountEnd::Female, MountEnd::Female),
            MountType::D => (MountEnd::Stud, MountEnd::Buffer),
            MountType::E => (MountEnd::Female, MountEnd::Buffer),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MountShape {
    Cylindrical,
    Waisted,
    Conical,
    Domed,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MountSize {
    pub diameter: f32,
    pub height: f32,
    pub thread: f32,
    pub stud: f32,
}

const fn mount(diameter: f32, height: f32, thread: f32, stud: f32) -> MountSize {
    MountSize { diameter, height, thread, stud }
}

pub const RUBBER_MOUNT_SIZES: &[MountSize] = &[
    mount(10.0, 10.0, 4.0, 10.0),
    mount(15.0, 15.0, 4.0, 10.0),
    mount(20.0, 15.0, 6.0, 15.0),
    mount(20.0, 20.0, 6.0, 15.0),
    mount(25.0, 20.0, 6.0, 18.0),
    mount(25.0, 25.0, 6.0, 18.0),
    mount(30.0, 20.0, 8.0, 20.0),
    mount(30.0, 30.0, 8.0, 20.0),
    mount(40.0, 30.0, 8.0, 23.0),
    mount(40.0, 40.0, 8.0, 23.0),
    mount(50.0, 30.0, 10.0, 28.0),
    mount(50.0, 45.0, 10.0, 28.0),
    mount(75.0, 55.0, 12.0, 37.0),
    mount(100.0, 55.0, 16.0, 45.0),
];

#[derive(Clone, Debug)]
pub struct RubberMount {
    pub size: &'static MountSize,
    pub kind: MountType,
    pub shape: MountShape,
    pub metal: Finish,
}

impl RubberMount {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = &RUBBER_MOUNT_SIZES[rng.below(RUBBER_MOUNT_SIZES.len())];
        let kind = *rng.choose(&[MountType::A, MountType::A, MountType::B, MountType::C, MountType::D, MountType::D, MountType::E]);
        let shape = if kind.ends().1 == MountEnd::Buffer {
            *rng.choose(&[MountShape::Cylindrical, MountShape::Conical, MountShape::Domed])
        } else {
            *rng.choose(&[MountShape::Cylindrical, MountShape::Cylindrical, MountShape::Waisted])
        };
        let metal = match rng.below(10) {
            0..=6 => ("zinc plated", finish::zinc_plated(rng)),
            7..=8 => ("yellow zinc", finish::yellow_zinc(rng)),
            _ => ("stainless", finish::stainless(rng, Grain::U)),
        }
        .into();
        Self { size, kind, shape, metal }
    }

    pub fn thread(&self) -> &'static Metric {
        Metric::of(self.size.thread)
    }

    pub fn height(&self) -> f32 {
        self.size.height * MM
    }

    pub fn stud_length(&self) -> f32 {
        self.size.stud * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let MountSize { diameter: dia, height, stud: stud_l, .. } = *self.size;
        let (bottom, top) = self.kind.ends();
        let kind = format!("{:?}", self.kind);
        let shape = match self.shape {
            MountShape::Cylindrical => "cylindrical",
            MountShape::Waisted => "waisted",
            MountShape::Conical => "conical",
            MountShape::Domed => "domed",
        };
        let size = self.thread();
        let what = if top == MountEnd::Buffer { "Rubber buffer" } else { "Anti-vibration mount" };
        let mut part = Part::new(
            "rubber_mount",
            format!("{what} type {kind} {dia:.0}×{height:.0} {}, {shape}, NR 55 Shore A, {}", size.name(), self.metal.name),
        );
        let rubber = part.material(finish::black_rubber(rng));
        let metal = part.material(self.metal.material.clone());

        let (r, h) = (0.5 * dia * MM, height * MM);
        let d = size.d * MM;
        let pitch = size.pitch * MM;
        let plate_t = (0.04 * dia + 0.8).clamp(1.2, 4.0) * MM;
        let plate_r = r * rng.range(&(0.9..0.98));
        let boss_r = (0.5 * d + 0.25 * d + 1.0 * MM).min(0.8 * r);
        let boss_h = (1.4 * d).min(0.4 * h);
        let segments = segments_for(r).max(64);
        let end_plate = |end: MountEnd| {
            let mouth = 0.5 * d * 1.1;
            let mut pts = Vec::new();
            let mut corners = Vec::new();
            match end {
                MountEnd::Female => {
                    pts.extend([
                        Vec2::new(mouth, 0.0),
                        Vec2::new(plate_r, 0.0),
                        Vec2::new(plate_r, plate_t),
                        Vec2::new(boss_r, plate_t),
                        Vec2::new(boss_r, plate_t + boss_h),
                        Vec2::new(0.0, plate_t + boss_h),
                    ]);
                    corners.extend([
                        Corner::Sharp,
                        Corner::Chamfer(0.25 * plate_t),
                        Corner::Sharp,
                        Corner::Sharp,
                        Corner::Chamfer(0.3 * MM),
                    ]);
                }
                _ => {
                    pts.extend([Vec2::new(0.0, 0.0), Vec2::new(plate_r, 0.0), Vec2::new(plate_r, plate_t), Vec2::new(0.0, plate_t)]);
                    corners.extend([Corner::Sharp, Corner::Chamfer(0.25 * plate_t)]);
                }
            }
            let mut s = revolve(&rounded(&pts, &corners, false), segments);
            match end {
                MountEnd::Female => {
                    s.append(&tapped_hole(d, pitch, plate_t + boss_h - 0.6 * metric::internal_minor(d, pitch) - 0.5 * MM, mouth))
                }
                MountEnd::Stud => s.append(&stud(d, pitch, stud_l * MM, plate_t + 0.4 * boss_h)),
                MountEnd::Buffer => {}
            }
            s
        };
        let mut profile = Vec::new();
        let mut corners = Vec::new();
        let y0 = if bottom == MountEnd::Buffer { 0.0 } else { plate_t };
        if bottom == MountEnd::Female {
            profile.extend([Vec2::new(0.0, plate_t + boss_h), Vec2::new(boss_r, plate_t + boss_h), Vec2::new(boss_r, y0)]);
            corners.extend([Corner::Sharp, Corner::Sharp, Corner::Sharp]);
        } else {
            profile.push(Vec2::new(0.0, y0));
            corners.push(Corner::Sharp);
        }
        let top_y = if top == MountEnd::Buffer { h } else { h - plate_t };
        let edge = 0.06 * r;
        match shape {
            "waisted" => {
                let waist = r * rng.range(&(0.72..0.85));
                profile.extend([Vec2::new(r, y0), Vec2::new(r, y0 + 0.12 * h)]);
                corners.extend([Corner::Fillet(edge), Corner::Sharp]);
                let n = 10;
                for k in 1..n {
                    let t = k as f32 / n as f32;
                    let y = y0 + 0.12 * h + (top_y - y0 - 0.24 * h) * t;
                    profile.push(Vec2::new(r - (r - waist) * (PI * t).sin(), y));
                    corners.push(Corner::Sharp);
                }
                profile.extend([Vec2::new(r, top_y - 0.12 * h), Vec2::new(r, top_y)]);
                corners.extend([Corner::Sharp, Corner::Fillet(edge)]);
            }
            "conical" => {
                let top_r = r * rng.range(&(0.45..0.65));
                profile.extend([Vec2::new(r, y0), Vec2::new(r, y0 + 0.08 * h), Vec2::new(top_r, top_y)]);
                corners.extend([Corner::Fillet(edge), Corner::Fillet(0.1 * h), Corner::Fillet(0.15 * top_r)]);
            }
            "domed" => {
                let start = y0 + (top_y - y0) * rng.range(&(0.25..0.5));
                profile.extend([Vec2::new(r, y0), Vec2::new(r, start)]);
                corners.extend([Corner::Fillet(edge), Corner::Sharp]);
                let n = 12;
                for k in 1..n {
                    let a = FRAC_PI_2 * k as f32 / n as f32;
                    profile.push(Vec2::new(r * a.cos(), start + (top_y - start) * a.sin()));
                    corners.push(Corner::Sharp);
                }
            }
            _ => {
                profile.extend([Vec2::new(r, y0), Vec2::new(r, top_y)]);
                corners.extend([Corner::Fillet(edge), Corner::Fillet(if top == MountEnd::Buffer { 0.15 * r } else { edge })]);
            }
        }
        if top == MountEnd::Female {
            profile.extend([Vec2::new(boss_r, top_y), Vec2::new(boss_r, top_y - boss_h), Vec2::new(0.0, top_y - boss_h)]);
        } else {
            profile.push(Vec2::new(0.0, top_y));
        }
        corners.resize(profile.len(), Corner::Sharp);
        part.add(rubber, &revolve(&rounded(&profile, &corners, false), segments));
        if bottom != MountEnd::Buffer {
            part.add(metal, &end_plate(bottom));
        }
        let flip = Affine3A::from_translation(Vec3::new(0.0, h, 0.0)) * Affine3A::from_rotation_x(PI);
        if top != MountEnd::Buffer {
            part.add(metal, &end_plate(top).transformed(flip));
        }

        part.hull(hull::cylinder(r, 0.0, h));
        if bottom == MountEnd::Stud {
            part.hull(hull::cylinder(0.5 * d, -stud_l * MM, 0.0));
        }
        if top == MountEnd::Stud {
            part.hull(hull::cylinder(0.5 * d, h, h + stud_l * MM));
        }
        let same_ends = bottom == top && shape != "conical";
        part.symmetry(if same_ends {
            Symmetry::revolution_flip(Vec3::Y, Vec3::X).transformed(Affine3A::from_translation(Vec3::new(0.0, 0.5 * h, 0.0)))
        } else {
            Symmetry::revolution(Vec3::Y)
        });
        part
    }
}

pub fn rubber_mount(rng: &mut Rng) -> Part {
    RubberMount::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Tread {
    Rubber,
    Polyurethane,
    Solid,
}

#[derive(Clone, Debug)]
pub struct CastorWheel {
    pub tread: Tread,
    pub name: &'static str,
    pub tyre: Material,
    pub center: Material,
}

impl CastorWheel {
    pub fn sample(rng: &mut Rng) -> Self {
        let center_pa = |rng: &mut Rng| {
            let c = if rng.chance(0.6) { Vec3::new(0.8, 0.8, 0.77) } else { Vec3::splat(0.025) };
            Material::plastic(c, rng.range(&(0.35..0.55)))
        };
        let (tread, name, tyre, center) = match rng.below(10) {
            0..=2 => {
                let gray = rng.chance(0.5);
                let shade = if gray { rng.range(&(0.12..0.2)) } else { rng.range(&(0.015..0.03)) };
                let tyre = finish::rubber(rng, Vec3::splat(shade));
                let center = if rng.chance(0.6) { center_pa(rng) } else { finish::zinc_plated(rng) };
                (Tread::Rubber, if gray { "gray rubber" } else { "black rubber" }, tyre, center)
            }
            3..=5 => {
                let c = *rng.choose(&[
                    Vec3::new(0.35, 0.06, 0.02),
                    Vec3::new(0.03, 0.12, 0.45),
                    Vec3::new(0.6, 0.38, 0.05),
                    Vec3::new(0.08, 0.3, 0.12),
                ]);
                let tyre = Material::plastic(c, rng.range(&(0.3..0.5)));
                let center = if rng.chance(0.6) { center_pa(rng) } else { finish::cast_aluminium(rng) };
                (Tread::Polyurethane, "polyurethane", tyre, center)
            }
            6..=7 => {
                let center = center_pa(rng);
                (Tread::Solid, "PA", center.clone(), center)
            }
            _ => {
                let tyre = finish::black_rubber(rng);
                (Tread::Rubber, "elastic rubber", tyre, finish::cast_aluminium(rng))
            }
        };
        Self { tread, name, tyre, center }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CastorMount {
    Plate { slots: bool },
    Stem { length: f32 },
}

#[derive(Clone, Debug)]
pub struct Castor {
    pub diameter: f32,
    pub width: f32,
    pub swivel: bool,
    pub brake: bool,
    pub mount: CastorMount,
    pub wheel: CastorWheel,
    pub fork: Finish,
    lead: f32,
}

impl Castor {
    pub fn sample(rng: &mut Rng) -> Self {
        let diameter = *rng.choose(&[50.0f32, 75.0, 80.0, 100.0, 100.0, 125.0, 125.0, 160.0, 200.0]);
        let width = (0.17 * diameter + 12.0).round() * rng.range(&(0.9..1.1));
        let swivel = rng.chance(0.65);
        let stem = swivel && rng.chance(0.3);
        let brake = swivel && rng.chance(0.4);
        let wheel = CastorWheel::sample(rng);
        let fork = match rng.below(10) {
            0..=6 => ("zinc plated", finish::zinc_plated(rng)),
            7 => ("stainless", finish::stainless(rng, Grain::None)),
            8 => ("black", finish::black_paint(rng)),
            _ => ("blue", finish::paint(rng, Vec3::new(0.02, 0.1, 0.32))),
        }
        .into();
        let mount = if stem {
            CastorMount::Stem { length: *rng.choose(&[15.0f32, 20.0, 25.0, 30.0, 40.0]) }
        } else {
            CastorMount::Plate { slots: rng.chance(0.35) }
        };
        Self { diameter, width, swivel, brake, mount, wheel, fork, lead: rng.range(&(0.3..0.45)) }
    }

    pub fn with_diameter(diameter: f32, rng: &mut Rng) -> Self {
        let mut castor = Self::sample(rng);
        castor.width *= (0.17 * diameter + 12.0).round() / (0.17 * castor.diameter + 12.0).round();
        castor.diameter = diameter;
        castor
    }

    fn fork_top(&self) -> (f32, f32) {
        let t = (0.016 * self.diameter + 1.2).clamp(2.0, 5.0) * MM;
        let clearance = (0.04 * self.diameter + 3.0) * MM;
        (t, self.diameter * MM + clearance)
    }

    fn head_top(&self) -> f32 {
        let (t, top) = self.fork_top();
        let race = if self.swivel { (0.05 * self.diameter + 5.0) * MM } else { 0.0 };
        top + t + race
    }

    fn plate(&self) -> (f32, f32, f32) {
        let d = self.diameter;
        ((0.6 * d + 30.0) * MM, (0.5 * d + 25.0) * MM, (0.012 * d + 2.0).clamp(2.5, 5.0) * MM)
    }

    pub fn stem_thread(&self) -> &'static Metric {
        let d = if self.diameter <= 80.0 {
            10.0
        } else if self.diameter <= 125.0 {
            12.0
        } else {
            16.0
        };
        Metric::of(d)
    }

    pub fn mount_height(&self) -> f32 {
        let y = self.head_top();
        match self.mount {
            CastorMount::Plate { .. } => y - 0.1 * MM + self.plate().2,
            CastorMount::Stem { .. } => y + 0.6 * self.stem_thread().nut * MM,
        }
    }

    pub fn plate_size(&self) -> Vec2 {
        let (l, w, _) = self.plate();
        Vec2::new(l, w)
    }

    pub fn hole_diameter(&self) -> f32 {
        2.0 * self.hole_radius()
    }

    fn hole_radius(&self) -> f32 {
        (if self.diameter <= 80.0 {
            4.5
        } else if self.diameter <= 125.0 {
            5.5
        } else {
            6.5
        }) * MM
    }

    pub fn holes(&self) -> [Vec3; 4] {
        let (l, w, _) = self.plate();
        let e = 0.13 * w;
        let y = self.mount_height();
        [(-1.0f32, -1.0f32), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)].map(|(sx, sz)| Vec3::new(sx * (0.5 * l - e), y, sz * (0.5 * w - e)))
    }

    pub fn axle(&self) -> Vec3 {
        let r = 0.5 * self.diameter * MM;
        Vec3::new(0.0, r, if self.swivel { -(r * self.lead + 5.0 * MM) } else { 0.0 })
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (diameter, width, swivel, brake) = (self.diameter, self.width, self.swivel, self.brake);
        let stem = matches!(self.mount, CastorMount::Stem { .. });
        let tyre_name = self.wheel.name;
        let (fork_name, fork_material) = (self.fork.name, self.fork.material.clone());
        let (tyre_material, center_material) = (self.wheel.tyre.clone(), self.wheel.center.clone());
        let kind = match (swivel, brake) {
            (false, _) => "Fixed castor",
            (true, false) => "Swivel castor",
            (true, true) => "Swivel castor with brake",
        };
        let mount = if stem { "threaded stem" } else { "top plate" };
        let mut part = Part::new("castor", format!("{kind} {diameter:.0}×{width:.0}, {tyre_name} wheel, {mount}, {fork_name}"));
        let swivel_link = if swivel { part.joint("fork", Joint::revolute("swivel", 0, 0, Vec3::Y, Vec3::ZERO, -PI..PI)) } else { 0 };
        let tyre = part.material_on(swivel_link, tyre_material);
        let center = part.material_on(swivel_link, center_material);
        let fork = part.material_on(swivel_link, fork_material.clone());
        let steel_material = finish::zinc_plated(rng);
        let steel = part.material_on(swivel_link, steel_material.clone());
        let (head, head_steel) = if swivel { (part.material(fork_material.clone()), part.material(steel_material)) } else { (fork, steel) };

        let big_r = 0.5 * diameter * MM;
        let w = width * MM;
        let polyurethane = self.wheel.tread == Tread::Polyurethane;
        let solid = self.wheel.tread == Tread::Solid;
        let tyre_t = big_r * if polyurethane { rng.range(&(0.12..0.18)) } else { rng.range(&(0.22..0.32)) };
        let rim_r = big_r - tyre_t;
        let lead = -self.axle().z;
        let axle_d = if diameter <= 80.0 {
            8.0
        } else if diameter <= 125.0 {
            10.0
        } else {
            12.0
        };
        let axle = Metric::of(axle_d);
        let hub_r = (0.16 * diameter + 6.0) * MM;
        let hub_w = w + 4.0 * MM;
        let wheel_at = Affine3A::from_translation(Vec3::new(0.0, big_r, -lead)) * Affine3A::from_rotation_z(-FRAC_PI_2);
        let segments = segments_for(big_r).max(96);
        let hw = 0.5 * w;
        if !solid {
            let crown = if polyurethane { 0.18 } else { 0.4 };
            let section = rounded(
                &[Vec2::new(rim_r, -hw), Vec2::new(big_r, -hw), Vec2::new(big_r, hw), Vec2::new(rim_r, hw)],
                &[Corner::Sharp, Corner::Fillet(crown * w), Corner::Fillet(crown * w), Corner::Sharp],
                true,
            );
            part.add(tyre, &revolve_closed(&section, segments).transformed(wheel_at));
        }
        let outer = if solid { big_r } else { rim_r + 0.5 * MM };
        let web = 0.3 * w;
        let flange_w = if solid { w } else { 0.9 * w };
        let rim_depth = if solid { 0.25 * (big_r - hub_r) } else { 0.12 * (rim_r - hub_r) };
        let bore = 0.5 * axle.d * MM * 1.6;
        let edge = 0.08 * web;
        let center_shape = revolve_closed(
            &rounded(
                &[
                    Vec2::new(bore, -0.5 * hub_w),
                    Vec2::new(hub_r, -0.5 * hub_w),
                    Vec2::new(hub_r, -0.5 * web),
                    Vec2::new(outer - rim_depth, -0.5 * web),
                    Vec2::new(outer - rim_depth, -0.5 * flange_w),
                    Vec2::new(outer, -0.5 * flange_w),
                    Vec2::new(outer, 0.5 * flange_w),
                    Vec2::new(outer - rim_depth, 0.5 * flange_w),
                    Vec2::new(outer - rim_depth, 0.5 * web),
                    Vec2::new(hub_r, 0.5 * web),
                    Vec2::new(hub_r, 0.5 * hub_w),
                    Vec2::new(bore, 0.5 * hub_w),
                ],
                &[
                    Corner::Chamfer(edge),
                    Corner::Fillet(2.0 * edge),
                    Corner::Fillet(3.0 * edge),
                    Corner::Fillet(3.0 * edge),
                    Corner::Fillet(edge),
                    Corner::Fillet(if solid { 0.3 * w } else { edge }),
                    Corner::Fillet(if solid { 0.3 * w } else { edge }),
                    Corner::Fillet(edge),
                    Corner::Fillet(3.0 * edge),
                    Corner::Fillet(3.0 * edge),
                    Corner::Fillet(2.0 * edge),
                    Corner::Chamfer(edge),
                ],
                true,
            ),
            segments,
        );
        part.add(center, &center_shape.transformed(wheel_at));
        let to_x = Affine3A::from_rotation_z(-FRAC_PI_2);
        let axle_at = Affine3A::from_translation(Vec3::new(0.0, big_r, -lead));

        let (t, top) = self.fork_top();
        let leg_x = 0.5 * hub_w + 1.0 * MM + 0.5 * t;
        let depth = (0.5 * diameter + 25.0) * MM * if swivel { 0.85 } else { 1.0 };
        let half_depth = 0.5 * depth;
        let (xi, xo) = (leg_x - 0.5 * t, leg_x + 0.5 * t);
        let below = top - 2.0 * t;
        let u = rounded(
            &[
                Vec2::new(xo, below),
                Vec2::new(xo, top + t),
                Vec2::new(-xo, top + t),
                Vec2::new(-xo, below),
                Vec2::new(-xi, below),
                Vec2::new(-xi, top),
                Vec2::new(xi, top),
                Vec2::new(xi, below),
            ],
            &[
                Corner::Sharp,
                Corner::Fillet(1.5 * t),
                Corner::Fillet(1.5 * t),
                Corner::Sharp,
                Corner::Sharp,
                Corner::Fillet(0.5 * t),
                Corner::Fillet(0.5 * t),
                Corner::Sharp,
            ],
            true,
        );
        part.add(fork, &plate(&u, &[], -half_depth, half_depth, 0.0, 0.0));
        let eye = (0.11 * diameter + 7.0) * MM;
        let mut leg_points = vec![Vec2::new(-half_depth, below), Vec2::new(half_depth, below)];
        leg_points.extend(circle(eye, 32).into_iter().map(|p| p + Vec2::new(-lead, big_r)));
        let leg = convex_hull(&leg_points);
        let leg_frame = |x: f32| Affine3A::from_cols(Vec3A::Z, Vec3A::Y, Vec3A::X, Vec3A::new(x, 0.0, 0.0));
        let leg_shape = plate(&leg, &[], -0.5 * t, 0.5 * t, 0.2 * t, 0.2 * t);
        for side in [-1.0f32, 1.0] {
            part.add(fork, &leg_shape.clone().transformed(leg_frame(side * leg_x)));
            part.hull_on(swivel_link, hull::transformed(&hull::prism(&leg, -0.5 * t, 0.5 * t), leg_frame(side * leg_x)));
        }
        part.hull_on(swivel_link, hull::cuboid(Vec3::new(-xo, below, -half_depth), Vec3::new(xo, top + t, half_depth)));

        let ad = axle.d * MM;
        let s = axle.hex * MM;
        let head_k = axle.hex_head * MM;
        let nut_m = axle.nut * MM;
        let shaft_end = xo + nut_m + 1.5 * ad * 0.5;
        part.add(
            steel,
            &revolve(
                &[
                    Vec2::new(0.0, -xo),
                    Vec2::new(0.5 * ad, -xo),
                    Vec2::new(0.5 * ad, shaft_end - 0.1 * ad),
                    Vec2::new(0.4 * ad, shaft_end),
                    Vec2::new(0.0, shaft_end),
                ],
                32,
            )
            .transformed(axle_at * to_x),
        );
        part.add(
            steel,
            &hex_prism(s, head_k, 0.0, false, true)
                .transformed(axle_at * Affine3A::from_rotation_z(FRAC_PI_2) * Affine3A::from_translation(Vec3::new(0.0, xo, 0.0))),
        );
        part.add(
            steel,
            &hex_prism(s, nut_m, 0.45 * ad, true, true).transformed(axle_at * to_x * Affine3A::from_translation(Vec3::new(0.0, xo, 0.0))),
        );
        part.add(
            steel,
            &revolve(
                &[
                    Vec2::new(0.5 * ad, -0.5 * hub_w - 0.6 * MM),
                    Vec2::new(1.5 * ad, -0.5 * hub_w - 0.6 * MM),
                    Vec2::new(1.5 * ad, 0.5 * hub_w + 0.6 * MM),
                    Vec2::new(0.5 * ad, 0.5 * hub_w + 0.6 * MM),
                ],
                48,
            )
            .transformed(axle_at * to_x),
        );
        part.hull_on(swivel_link, hull::transformed(&hull::cylinder(s / 3f32.sqrt(), -xo - head_k, shaft_end), axle_at * to_x));

        let tyre_hulls = hull::ring(if solid { hub_r } else { rim_r }, big_r, -hw, hw, 6);
        for h in &tyre_hulls {
            part.hull_on(swivel_link, hull::transformed(h, wheel_at));
        }
        part.hull_on(swivel_link, hull::transformed(&hull::cylinder(hub_r, -0.5 * hub_w, 0.5 * hub_w), wheel_at));

        let mut y = top + t;
        if swivel {
            let race_r = (0.5 * depth).min(0.5 * (0.5 * diameter + 25.0) * MM);
            let race_h = (0.05 * diameter + 5.0) * MM;
            let race = revolve(
                &rounded(
                    &[
                        Vec2::new(0.0, y - 0.3 * MM),
                        Vec2::new(race_r, y - 0.3 * MM),
                        Vec2::new(race_r, y + 0.25 * race_h),
                        Vec2::new(0.8 * race_r, y + 0.5 * race_h),
                        Vec2::new(race_r, y + 0.75 * race_h),
                        Vec2::new(race_r, y + race_h),
                        Vec2::new(0.0, y + race_h),
                    ],
                    &[
                        Corner::Sharp,
                        Corner::Fillet(0.2 * race_h),
                        Corner::Fillet(0.15 * race_h),
                        Corner::Fillet(0.3 * race_h),
                        Corner::Fillet(0.15 * race_h),
                        Corner::Fillet(0.2 * race_h),
                    ],
                    false,
                ),
                segments_for(race_r).max(64),
            );
            part.add(head, &race);
            part.hull(hull::cylinder(race_r, y, y + race_h));
            let pin_r = (0.06 * diameter + 4.0) * MM;
            part.add(
                head_steel,
                &revolve(
                    &[
                        Vec2::new(0.0, top - 0.5 * pin_r),
                        Vec2::new(0.5 * pin_r, top - 0.45 * pin_r),
                        Vec2::new(pin_r, top - 0.2 * pin_r),
                        Vec2::new(pin_r, top + 0.2 * MM),
                        Vec2::new(0.0, top + 0.2 * MM),
                    ],
                    32,
                ),
            );
            y += race_h;
        }
        match self.mount {
            CastorMount::Stem { length } => {
                let stem_size = self.stem_thread();
                let sd = stem_size.d * MM;
                let stem_l = length * MM;
                let collar = hex_prism(stem_size.hex * MM, 0.6 * stem_size.nut * MM, 0.0, false, true);
                part.add(head_steel, &collar.transformed(Affine3A::from_translation(Vec3::new(0.0, y - 0.2 * MM, 0.0))));
                let base = y + 0.6 * stem_size.nut * MM;
                part.add(
                    head_steel,
                    &stud(sd, stem_size.pitch * MM, stem_l, 0.3 * MM)
                        .transformed(Affine3A::from_translation(Vec3::new(0.0, base, 0.0)) * Affine3A::from_rotation_x(PI)),
                );
                part.hull(hull::cylinder(stem_size.hex * MM / 3f32.sqrt(), y, base));
                part.hull(hull::cylinder(0.5 * sd, base, base + stem_l));
            }
            CastorMount::Plate { slots } => {
                let (lp, wp, tp) = self.plate();
                let e = 0.13 * wp;
                let hole_r = self.hole_radius();
                let holes: Vec<ChamferedHole> = [(-1.0f32, -1.0f32), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
                    .into_iter()
                    .map(|(sx, sz)| {
                        let c = Vec2::new(sx * (0.5 * lp - e), sz * (0.5 * wp - e));
                        if slots {
                            let along = Vec2::new(0.0, 0.6 * hole_r);
                            let outline: Vec<Vec2> =
                                circle(hole_r, 24).into_iter().map(|p| if p.y > 0.0 { p + c + along } else { p + c - along }).collect();
                            ChamferedHole { outline, bottom: 0.15 * tp, top: 0.15 * tp }
                        } else {
                            ChamferedHole::round(c, hole_r, 0.15 * tp)
                        }
                    })
                    .collect();
                let outline = crate::mesh::rounded_rect(Vec2::new(lp, wp), 0.12 * wp);
                let up = Affine3A::from_translation(Vec3::new(0.0, y - 0.1 * MM, 0.0)) * LAY_FLAT;
                part.add(head, &plate(&outline, &holes, 0.0, tp, 0.2 * tp, 0.25 * tp).transformed(up));
                part.hull(hull::cuboid(Vec3::new(-0.5 * lp, y, -0.5 * wp), Vec3::new(0.5 * lp, y + tp, 0.5 * wp)));
                if swivel {
                    let pin_r = (0.05 * diameter + 4.0) * MM;
                    part.add(
                        head_steel,
                        &revolve(
                            &[
                                Vec2::new(0.0, y + tp - 0.2 * MM),
                                Vec2::new(pin_r, y + tp - 0.2 * MM),
                                Vec2::new(pin_r, y + tp),
                                Vec2::new(0.6 * pin_r, y + tp + 0.3 * pin_r),
                                Vec2::new(0.0, y + tp + 0.4 * pin_r),
                            ],
                            32,
                        ),
                    );
                }
            }
        }

        if brake {
            let axle_zy = Vec2::new(-lead, big_r);
            let brake =
                part.joint("brake", Joint::revolute("brake", swivel_link, 0, Vec3::NEG_X, Vec3::new(0.0, big_r, -lead), 0.0..0.4).held());
            let pedal = part.material_on(brake, fork_material);
            let arm_t = 0.8 * t;
            let bar_at = axle_zy + Vec2::new(-0.95, 0.35).normalize() * (big_r + 0.75 * eye + 1.0 * MM);
            let (back, pedal_y) = (bar_at.x, bar_at.y);
            let arm = convex_hull(
                &[circle_at(Vec2::new(-lead, big_r), 0.7 * eye, 16), circle_at(Vec2::new(back, pedal_y), 0.5 * eye, 16)].concat(),
            );
            let arm_shape = plate(&arm, &[], -0.5 * arm_t, 0.5 * arm_t, 0.2 * arm_t, 0.2 * arm_t);
            for side in [-1.0f32, 1.0] {
                let x = side * (xo + 0.5 * arm_t + 0.3 * MM);
                part.add(pedal, &arm_shape.clone().transformed(leg_frame(x)));
                part.hull_on(brake, hull::transformed(&hull::prism(&arm, -0.5 * arm_t, 0.5 * arm_t), leg_frame(x)));
            }
            let bar_x = xo + arm_t;
            part.add(
                pedal,
                &crate::mesh::cuboid(
                    Vec3::new(-bar_x, pedal_y - 0.5 * eye, back - 0.5 * eye),
                    Vec3::new(bar_x, pedal_y + 0.5 * eye, back + 0.3 * eye),
                ),
            );
            let pad_color = *rng.choose(&[Vec3::new(0.5, 0.03, 0.02), Vec3::splat(0.025), Vec3::new(0.25, 0.27, 0.28)]);
            let pad_material = Material::plastic(pad_color, rng.range(&(0.35..0.55)));
            let pad = part.material_on(brake, pad_material);
            let pad_len = 1.6 * eye + 8.0 * MM;
            let pad_outline = crate::mesh::rounded_rect(Vec2::new(2.0 * bar_x + 6.0 * MM, pad_len), 0.25 * pad_len);
            let pad_h = 0.6 * eye;
            let pad_at = Affine3A::from_translation(Vec3::new(0.0, pedal_y + 0.5 * eye - 0.2 * pad_h, back - 0.5 * pad_len)) * LAY_FLAT;
            part.add(pad, &plate(&pad_outline, &[], 0.0, pad_h, 0.15 * pad_h, 0.35 * pad_h).transformed(pad_at));
            part.hull_on(
                brake,
                hull::cuboid(
                    Vec3::new(-bar_x - 3.0 * MM, pedal_y - 0.5 * eye, back - pad_len),
                    Vec3::new(bar_x + 3.0 * MM, pedal_y + 0.5 * eye + 0.8 * pad_h, back + 0.3 * eye),
                ),
            );
        }

        part.symmetry(Symmetry::none());
        part
    }
}

pub fn castor(rng: &mut Rng) -> Part {
    Castor::sample(rng).build(rng)
}
