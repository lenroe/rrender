use std::f32::consts::{PI, TAU};

use glam::{Affine3A, Quat, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use super::{CouplerThread, meshed};
use crate::families::electrical::knurled_ring;
use crate::finish::{self, Grain};
use crate::mesh::{densify, helix, radial, sweep, tube};
use crate::metric::MM;
use crate::sdf::Sdf;
use crate::{Joint, Part, hull};

const HOLE: f32 = 15.5 * MM;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ExtruderStyle {
    Lever,
    DualGearLever,
    Geared,
}

#[derive(Clone, Copy, Debug)]
pub struct Extruder {
    pub style: ExtruderStyle,
    pub bowden: bool,
    pub color: Option<Vec3>,
    pub with_gear: bool,
    pub with_couplers: bool,
}

impl Extruder {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = *rng.choose(&[
            ExtruderStyle::Lever,
            ExtruderStyle::Lever,
            ExtruderStyle::DualGearLever,
            ExtruderStyle::Geared,
            ExtruderStyle::Geared,
        ]);
        Self::new(style, style != ExtruderStyle::Geared || rng.chance(0.3), rng)
    }

    pub fn new(style: ExtruderStyle, bowden: bool, rng: &mut Rng) -> Self {
        let color = match style {
            ExtruderStyle::Geared => Some(if rng.chance(0.7) { Vec3::splat(0.025) } else { Vec3::new(0.5, 0.03, 0.03) }),
            _ => match rng.below(5) {
                0 | 1 => Some(Vec3::new(0.5, 0.03, 0.03)),
                2 => None,
                3 => Some(Vec3::splat(0.03)),
                _ => Some(Vec3::new(0.03, 0.12, 0.5)),
            },
        };
        Self { style, bowden: bowden || style != ExtruderStyle::Geared, color, with_gear: true, with_couplers: true }
    }

    pub fn gear(&self) -> (ExtruderGear, Affine3A) {
        let gear = ExtruderGear::new(self.style != ExtruderStyle::Lever, 5.0 * MM);
        let at = Affine3A::from_rotation_translation(Quat::from_rotation_z(-PI / 2.0), Vec3::new(self.path().x, 0.0, 0.0));
        (gear, at)
    }

    pub fn path(&self) -> Vec3 {
        match self.style {
            ExtruderStyle::Geared => Vec3::new(16.0 * MM, 0.0, 9.0 * MM),
            _ => Vec3::new(8.5 * MM, 0.0, 4.5 * MM),
        }
    }

    pub fn couplers(&self) -> Vec<(CouplerThread, Affine3A)> {
        let p = self.path();
        let half = 21.0 * MM;
        let coupler = CouplerThread::M6;
        let mut out = vec![(coupler, Affine3A::from_translation(Vec3::new(p.x, half, p.z)))];
        if self.bowden {
            out.push((coupler, Affine3A::from_rotation_translation(Quat::from_rotation_x(PI), Vec3::new(p.x, -half, p.z))));
        }
        out
    }

    pub fn outlet(&self) -> Vec3 {
        let p = self.path();
        Vec3::new(p.x, -21.0 * MM, p.z)
    }

    pub fn depth(&self) -> f32 {
        if self.style == ExtruderStyle::Geared { 32.0 * MM } else { 15.0 * MM }
    }

    pub fn screws(&self) -> Vec<(Vec3, f32)> {
        let corners = [(1.0, 1.0), (1.0, -1.0), (-1.0, -1.0), (-1.0, 1.0)];
        match self.style {
            ExtruderStyle::Geared => corners.iter().map(|&(y, z)| (Vec3::new(self.depth(), y * HOLE, z * HOLE), self.depth())).collect(),
            _ => corners
                .iter()
                .map(|&(y, z)| {
                    let grip = if (y, z) == (-1.0, 1.0) { 13.5 * MM } else { 3.0 * MM };
                    (Vec3::new(grip, y * HOLE, z * HOLE), grip)
                })
                .collect(),
        }
    }

    pub fn lever(&self) -> (Vec3, std::ops::Range<f32>) {
        match self.style {
            ExtruderStyle::Geared => (Vec3::new(0.0, -12.0 * MM, 19.0 * MM), 0.0..0.15),
            _ => (Vec3::new(0.0, -HOLE, HOLE), 0.0..0.2),
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let what = match self.style {
            ExtruderStyle::Lever => "Lever extruder, aluminium",
            ExtruderStyle::DualGearLever => "Dual-gear lever extruder, aluminium",
            ExtruderStyle::Geared => "Geared dual-gear extruder 3:1",
        };
        let color = match self.color {
            None => "clear",
            Some(c) if c.x > 0.3 => "red",
            Some(c) if c.z > 0.3 => "blue",
            Some(_) => "black",
        };
        let mut part =
            Part::new("extruder", format!("{what}, {color}, {}, NEMA 17, 1.75 mm", if self.bowden { "bowden" } else { "direct" }));
        let (pivot, range) = self.lever();
        let lever = part.joint("lever", Joint::revolute("lever", 0, 0, Vec3::X, pivot, range).spread(0.3).held());
        match self.style {
            ExtruderStyle::Geared => self.geared(&mut part, lever, rng),
            _ => self.lever_extruder(&mut part, lever, rng),
        }
        if self.with_gear {
            let (gear, at) = self.gear();
            let g = gear.build(rng);
            part.append(&g, at, 0);
        }
        if self.with_couplers {
            for (c, at) in self.couplers() {
                let p = c.coupler(rng).build(rng);
                part.append(&p, at, 0);
            }
        }
        part
    }

    fn lever_extruder(&self, part: &mut Part, lever: usize, rng: &mut Rng) {
        let anodize = finish::anodized(rng, self.color);
        let base_m = part.material(anodize.clone());
        let lever_m = part.material_on(lever, anodize);
        let p = self.path();
        let f = 1.75 * MM;
        let half = 21.0 * MM;
        let plate = Sdf::rounded_box(Vec3::new(1.5 * MM, 0.0, 0.0), Vec3::new(3.0 * MM, 2.0 * half, 2.0 * half), 1.0 * MM).smooth_union(
            Sdf::rounded_box(Vec3::new(1.5 * MM, 9.0 * MM, 23.5 * MM), Vec3::new(3.0 * MM, 8.0 * MM, 5.0 * MM), 1.0 * MM),
            1.0 * MM,
        );
        let blocks =
            Sdf::union_all([-1.0f32, 1.0].map(|s| {
                Sdf::rounded_box(Vec3::new(9.0 * MM, s * 14.0 * MM, 4.5 * MM), Vec3::new(12.0 * MM, 14.0 * MM, 11.0 * MM), 1.0 * MM)
            }));
        let post = Sdf::rounded_box(Vec3::new(7.5 * MM, 9.0 * MM, 24.5 * MM), Vec3::new(9.0 * MM, 8.0 * MM, 3.0 * MM), 1.0 * MM);
        let holes = Sdf::union_all(
            [(1.0f32, 1.0f32), (1.0, -1.0), (-1.0, -1.0), (-1.0, 1.0)]
                .map(|(y, z)| Sdf::cylinder(Vec3::new(-MM, y * HOLE, z * HOLE), Vec3::new(16.0 * MM, y * HOLE, z * HOLE), 1.7 * MM)),
        );
        let opening = Sdf::cylinder(Vec3::new(-MM, 0.0, 0.0), Vec3::new(16.0 * MM, 0.0, 0.0), 11.5 * MM);
        let gear_room = Sdf::cylinder(Vec3::new(2.0 * MM, 0.0, 0.0), Vec3::new(16.0 * MM, 0.0, 0.0), 6.0 * MM);
        let filament = Sdf::cylinder(Vec3::new(p.x, -half - MM, p.z), Vec3::new(p.x, half + MM, p.z), 1.0 * MM);
        let threads = Sdf::union_all(
            [-1.0f32, 1.0]
                .map(|s| Sdf::cylinder(Vec3::new(p.x, s * (half - 5.0 * MM), p.z), Vec3::new(p.x, s * (half + MM), p.z), 3.0 * MM)),
        );
        let screw_hole = Sdf::cylinder(Vec3::new(7.5 * MM, 9.0 * MM, 22.0 * MM), Vec3::new(7.5 * MM, 9.0 * MM, 27.0 * MM), 1.25 * MM);
        let base = (plate.smooth_union(blocks, 1.0 * MM) | post)
            - holes
            - opening.intersect(Sdf::cylinder(Vec3::new(-MM, 0.0, 0.0), Vec3::new(4.0 * MM, 0.0, 0.0), 11.5 * MM))
            - gear_room
            - filament
            - threads
            - screw_hole;
        part.add(base_m, &meshed(&base, 0.5 * MM));
        part.hull(hull::cuboid(Vec3::new(0.0, -half, -half), Vec3::new(3.0 * MM, half, half)));
        part.hull(hull::cuboid(Vec3::new(3.0 * MM, -half, -MM), Vec3::new(15.0 * MM, -7.0 * MM, 10.0 * MM)));
        part.hull(hull::cuboid(Vec3::new(3.0 * MM, 7.0 * MM, -MM), Vec3::new(15.0 * MM, half, 10.0 * MM)));
        let idler = match self.style {
            ExtruderStyle::DualGearLever => Vec3::new(p.x, 0.0, p.z + 0.5 * f + 3.65 * MM),
            _ => Vec3::new(p.x, 0.0, p.z + 0.5 * f + 4.85 * MM),
        };
        let pv = self.lever().0;
        let arm = Sdf::capsule(Vec3::new(8.5 * MM, pv.y, pv.z), Vec3::new(8.5 * MM, 9.0 * MM, pv.z), 4.5 * MM)
            & Sdf::cuboid(Vec3::new(3.5 * MM, -half, 10.8 * MM), Vec3::new(13.5 * MM, half, half));
        let boss = Sdf::cylinder(Vec3::new(3.5 * MM, pv.y, pv.z), Vec3::new(13.5 * MM, pv.y, pv.z), 5.0 * MM);
        let pocket = Sdf::cylinder(idler - Vec3::X * 2.6 * MM, idler + Vec3::X * 2.6 * MM, 5.8 * MM);
        let axle = Sdf::cylinder(idler.with_x(3.0 * MM), idler.with_x(14.0 * MM), 1.6 * MM);
        let pivot_hole = Sdf::cylinder(Vec3::new(2.0 * MM, pv.y, pv.z), Vec3::new(15.0 * MM, pv.y, pv.z), 1.7 * MM);
        let lever_sdf = (arm.smooth_union(boss, 1.5 * MM) - pocket - axle - pivot_hole)
            & Sdf::cuboid(Vec3::new(3.5 * MM, -half, 10.8 * MM), Vec3::new(13.5 * MM, 13.0 * MM, half));
        part.add(lever_m, &meshed(&lever_sdf, 0.5 * MM));
        part.hull_on(
            lever,
            hull::cuboid(Vec3::new(3.5 * MM, pv.y - 5.0 * MM, 10.8 * MM), Vec3::new(13.5 * MM, 13.0 * MM, pv.z + 5.0 * MM)),
        );
        let steel = part.material_on(lever, finish::ground_steel(rng, Grain::U));
        if self.style == ExtruderStyle::DualGearLever {
            let g = ExtruderGear::new(true, 3.0 * MM).build(rng);
            let at = Affine3A::from_rotation_translation(Quat::from_rotation_z(-PI / 2.0), idler);
            part.append(&g, at, lever);
        } else {
            let to_x = Affine3A::from_rotation_translation(Quat::from_rotation_z(-PI / 2.0), idler);
            part.add(steel, &tube(1.5 * MM, 5.0 * MM, -2.0 * MM, 2.0 * MM, 0.3 * MM, 48).transformed(to_x));
        }
        let to_x = |at: Vec3| Affine3A::from_rotation_translation(Quat::from_rotation_z(-PI / 2.0), at);
        part.add(steel, &crate::mesh::cylinder(1.5 * MM, -5.4 * MM, 5.4 * MM, 0.2 * MM, 16).transformed(to_x(idler)));
        let spring_m = part.material(finish::spring_steel(rng, Grain::U));
        let coil: Vec<Vec3> = helix(2.6 * MM, 1.4 * MM, 0.0, 4.5 / 1.4 * 1.0, 16)
            .into_iter()
            .map(|q| Vec3::new(7.5 * MM + q.x, 9.0 * MM + q.z, 20.5 * MM + q.y))
            .collect();
        part.add(spring_m, &sweep(&coil, &crate::mesh::circle(0.4 * MM, 8), false, true, Vec3::X));
        let screw_m = part.material(finish::black_oxide(rng));
        let to_z = |at: Vec3| Affine3A::from_rotation_translation(Quat::from_rotation_x(PI / 2.0), at);
        part.add(
            screw_m,
            &crate::mesh::cylinder(1.5 * MM, 0.0, 9.0 * MM, 0.2 * MM, 16).transformed(to_z(Vec3::new(7.5 * MM, 9.0 * MM, 18.5 * MM))),
        );
        part.add(
            screw_m,
            &crate::mesh::cylinder(2.75 * MM, 0.0, 1.6 * MM, 0.4 * MM, 24).transformed(to_z(Vec3::new(7.5 * MM, 9.0 * MM, 26.0 * MM))),
        );
        part.hull(hull::cuboid(Vec3::new(0.0, 5.0 * MM, half), Vec3::new(12.0 * MM, 13.0 * MM, 27.6 * MM)));
    }

    fn geared(&self, part: &mut Part, lever: usize, rng: &mut Rng) {
        let color = self.color.unwrap_or(Vec3::splat(0.025));
        let resin = crate::families::molded::Resin {
            name: "PA6 GF30",
            color: crate::families::molded::Color { name: "black", rgb: color, translucent: false },
            filled: true,
        };
        let body_m = part.material(resin.textured(rng));
        let arm_m = part.material_on(lever, resin.polished(rng));
        let half = 21.0 * MM;
        let d = self.depth();
        let p = self.path();
        let body = Sdf::rounded_box(Vec3::new(0.5 * d, 0.0, -2.0 * MM), Vec3::new(d, 2.0 * half, 2.0 * half - 4.0 * MM), 2.5 * MM);
        let gear_cover = Sdf::cylinder(Vec3::new(10.0 * MM, -4.0 * MM, -6.0 * MM), Vec3::new(d, -4.0 * MM, -6.0 * MM), 17.5 * MM);
        let parting = Sdf::cuboid(Vec3::new(17.8 * MM, -half - MM, -half - MM), Vec3::new(18.2 * MM, half + MM, half + MM)).intersect(
            Sdf::rounded_box(Vec3::new(0.5 * d, 0.0, -2.0 * MM), Vec3::new(d + MM, 2.0 * half + MM, 2.0 * half - 3.0 * MM), 2.5 * MM)
                .shell(0.5 * MM),
        );
        let front_screws = Sdf::union_all([(1.0f32, 1.0f32), (1.0, -1.0), (-1.0, -1.0)].map(|(y, z)| {
            let c = Vec3::new(d, y * HOLE, z * HOLE);
            Sdf::cylinder(c - Vec3::X * 25.0 * MM, c + Vec3::X * MM, 1.7 * MM)
                | Sdf::cone(c - Vec3::X * 1.7 * MM, c + Vec3::X * 0.01 * MM, 1.7 * MM, 3.3 * MM)
        }));
        let bearing_boss =
            Sdf::cylinder(Vec3::new(d - 0.5 * MM, -4.0 * MM, -6.0 * MM), Vec3::new(d + 1.0 * MM, -4.0 * MM, -6.0 * MM), 6.0 * MM);
        let inlet = Sdf::cylinder(Vec3::new(p.x, half - 5.0 * MM, p.z), Vec3::new(p.x, half + MM, p.z), 3.0 * MM)
            | Sdf::cylinder(Vec3::new(p.x, -half - MM, p.z), Vec3::new(p.x, half, p.z), 1.0 * MM);
        let outlet = if self.bowden {
            Sdf::cylinder(Vec3::new(p.x, -half - MM, p.z), Vec3::new(p.x, -half + 5.0 * MM, p.z), 3.0 * MM)
        } else {
            Sdf::cylinder(Vec3::new(p.x, -half - MM, p.z), Vec3::new(p.x, -half + 4.0 * MM, p.z), 2.1 * MM)
        };
        let arm_room = Sdf::cuboid(Vec3::new(4.0 * MM, -14.0 * MM, 13.5 * MM), Vec3::new(30.0 * MM, 18.0 * MM, half));
        let housing = ((body | gear_cover).smooth_union(bearing_boss, 1.0 * MM)) - parting - front_screws - inlet - outlet - arm_room;
        part.add(body_m, &meshed(&housing, 0.45 * MM));
        part.hull(hull::cuboid(Vec3::new(0.0, -half, -half), Vec3::new(d, half, 13.5 * MM)));
        part.hull(
            hull::cylinder(17.5 * MM, 0.0, 1.0)
                .into_iter()
                .map(|q| Vec3::new(10.0 * MM + q.y * (d - 10.0 * MM), -4.0 * MM + q.x, -6.0 * MM - q.z))
                .collect(),
        );
        let screw_m = part.material(finish::black_oxide(rng));
        for (y, z) in [(1.0f32, 1.0f32), (1.0, -1.0), (-1.0, -1.0)] {
            let c = Vec3::new(d - 1.7 * MM, y * HOLE, z * HOLE);
            let head = crate::mesh::revolve(
                &[Vec2::new(0.0, 0.0), Vec2::new(1.5 * MM, 0.0), Vec2::new(3.0 * MM, 1.6 * MM), Vec2::new(0.0, 1.6 * MM)],
                24,
            );
            part.add(screw_m, &head.transformed(Affine3A::from_rotation_translation(Quat::from_rotation_z(-PI / 2.0), c)));
        }
        let (pv, _) = self.lever();
        let arm = Sdf::rounded_box(Vec3::new(17.0 * MM, 2.0 * MM, 18.5 * MM), Vec3::new(24.0 * MM, 30.0 * MM, 9.0 * MM), 2.0 * MM);
        let knuckle = Sdf::cylinder(Vec3::new(5.0 * MM, pv.y, pv.z), Vec3::new(29.0 * MM, pv.y, pv.z), 3.5 * MM);
        let grip = Sdf::cuboid(Vec3::new(6.0 * MM, 4.0 * MM, 22.5 * MM), Vec3::new(28.0 * MM, 14.0 * MM, 24.0 * MM)).repeat(Vec3::ZERO, 1);
        let ribs = Sdf::cuboid(Vec3::new(6.0 * MM, 2.0 * MM, 22.6 * MM), Vec3::new(28.0 * MM, 2.8 * MM, 24.0 * MM))
            .repeat(Vec3::new(0.0, 2.4 * MM, 0.0), 5);
        let arm_sdf = arm.smooth_union(knuckle, 1.0 * MM)
            - (grip - ribs).intersect(Sdf::cuboid(Vec3::new(6.0 * MM, 2.0 * MM, 23.2 * MM), Vec3::new(28.0 * MM, 14.0 * MM, 24.0 * MM)));
        part.add(arm_m, &meshed(&arm_sdf, 0.45 * MM));
        part.hull_on(lever, hull::cuboid(Vec3::new(5.0 * MM, pv.y - 3.5 * MM, 14.0 * MM), Vec3::new(29.0 * MM, 17.0 * MM, 23.0 * MM)));
        let knob_m = part.material(crate::finish::molded(rng, Vec3::splat(0.03)));
        let knob = knurled_ring(1.5 * MM, 4.5 * MM, 0.0, 6.0 * MM, 24, 0.4 * MM);
        part.add(knob_m, &knob.transformed(Affine3A::from_translation(Vec3::new(17.0 * MM, half + 2.0 * MM, 18.5 * MM))));
        let steel = part.material(finish::zinc_plated(rng));
        part.add(
            steel,
            &crate::mesh::cylinder(1.5 * MM, 15.0 * MM, half + 2.5 * MM, 0.2 * MM, 16).transformed(Affine3A::from_translation(Vec3::new(
                17.0 * MM,
                0.0,
                18.5 * MM,
            ))),
        );
        part.hull(hull::cylinder(4.5 * MM, half, half + 8.0 * MM).into_iter().map(|q| q + Vec3::new(17.0 * MM, 0.0, 18.5 * MM)).collect());
    }
}

#[derive(Clone, Copy, Debug)]
pub struct ExtruderGear {
    pub dual: bool,
    pub bore: f32,
    pub teeth: u32,
    pub black: bool,
}

impl ExtruderGear {
    pub fn new(dual: bool, bore: f32) -> Self {
        Self { dual, bore, teeth: if dual { 36 } else { 40 }, black: false }
    }

    pub fn sample(rng: &mut Rng) -> Self {
        let dual = rng.chance(0.5);
        let teeth = if dual { *rng.choose(&[30, 34, 36, 40]) } else { *rng.choose(&[26, 36, 40, 40]) };
        Self { dual, bore: if rng.chance(0.8) { 5.0 * MM } else { 3.0 * MM }, teeth, black: rng.chance(0.4) }
    }

    pub fn size(&self) -> (f32, f32) {
        if self.dual { (5.6 * MM, 12.0 * MM) } else { (4.5 * MM, 11.0 * MM) }
    }

    pub fn grip_radius(&self) -> f32 {
        3.65 * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (r, l) = self.size();
        let mut part = Part::new(
            "extruder_gear",
            format!(
                "{} {}-tooth extruder gear, {} mm bore, hardened steel{}",
                if self.dual { "Dual-drive" } else { "Hobbed" },
                self.teeth,
                (self.bore / MM).round(),
                if self.black { ", black oxide" } else { "" }
            ),
        );
        let steel = part.material(if self.black { finish::black_oxide(rng) } else { finish::ground_steel(rng, Grain::U) });
        let bore = 0.5 * self.bore;
        let groove_r = self.grip_radius();
        let teeth = self.teeth;
        let (y0, y1) = if self.dual { (-3.0 * MM, l - 3.0 * MM) } else { (-0.5 * l, 0.5 * l) };
        let groove_half = 1.2 * MM;
        let profile = densify(
            &[
                Vec2::new(bore, y0),
                Vec2::new(r - 0.4 * MM, y0),
                Vec2::new(r, y0 + 0.4 * MM),
                Vec2::new(r, -groove_half - 1.0 * MM),
                Vec2::new(groove_r, -0.3 * MM),
                Vec2::new(groove_r, 0.3 * MM),
                Vec2::new(r, groove_half + 1.0 * MM),
                Vec2::new(r, y1 - 0.4 * MM),
                Vec2::new(r - 0.4 * MM, y1),
                Vec2::new(bore, y1),
            ],
            0.4 * MM,
            false,
        );
        let n = profile.len();
        let spur = |y: f32| self.dual && y > groove_half + 2.0 * MM;
        let shape = radial(n, teeth * 4, true, |theta, i| {
            let p = profile[i];
            if i == 0 || i == n - 1 || p.x < 0.9 * r && p.y.abs() >= groove_half + 1.0 * MM {
                return p;
            }
            let phase = (theta * teeth as f32 / TAU).fract();
            let tooth = (1.0 - (phase * 2.0 - 1.0).abs()).min(0.7) / 0.7;
            let depth = if spur(p.y) { 0.6 * MM } else { 0.35 * MM };
            Vec2::new(p.x - depth * (1.0 - tooth), p.y)
        });
        part.add(steel, &shape);
        let dark = part.material(Material::plastic(Vec3::splat(0.01), 0.6));
        let collar_y = if self.dual { y0 + 1.5 * MM } else { y0 + 1.8 * MM };
        part.add(
            dark,
            &crate::mesh::cylinder(1.25 * MM, 0.0, 0.15 * MM, 0.0, 16).transformed(Affine3A::from_rotation_translation(
                Quat::from_rotation_z(-PI / 2.0),
                Vec3::new(r - 0.35 * MM, collar_y, 0.0),
            )),
        );
        part.hulls(hull::ring(bore, r, y0, y1, 6));
        part
    }
}

pub fn extruder(rng: &mut Rng) -> Part {
    Extruder::sample(rng).build(rng)
}

pub fn extruder_gear(rng: &mut Rng) -> Part {
    ExtruderGear::sample(rng).build(rng)
}
