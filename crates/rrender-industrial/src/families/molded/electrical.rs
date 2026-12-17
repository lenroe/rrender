use std::f32::consts::{FRAC_PI_2, TAU};

use glam::{Affine3A, Quat, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;
use rrender_model::articulation::Joint;

use super::{Color, MM, Resin, add_split, ejector_mark, mesh};
use crate::finish::{self, Grain};
use crate::mesh::{circle_at, cuboid, cylinder, prism};
use crate::metric::{annulus, external_minor, external_thread, thread_insert};
use crate::sdf::{Axis, Sdf, Sdf2};
use crate::{Part, hull};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Plating {
    Tin,
    Gold,
    Brass,
}

impl Plating {
    pub fn sample(rng: &mut Rng) -> Self {
        [Self::Tin, Self::Tin, Self::Gold, Self::Brass][rng.below(4)]
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Tin => "tinned",
            Self::Gold => "gold",
            Self::Brass => "brass",
        }
    }

    pub fn material(self, rng: &mut Rng) -> Material {
        match self {
            Self::Tin => finish::tin(rng),
            Self::Gold => Material::metal(finish::f0::GOLD * 0.95, rng.range(&(0.15..0.3))),
            Self::Brass => finish::brass(rng, Grain::None),
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct PlugHousing {
    pub resin: Resin,
    pub pitch: f32,
    pub cols: u32,
    pub rows: u32,
    pub socket: bool,
    pub margin: f32,
    pub height: f32,
    pub floor: f32,
    pub plating: Plating,
}

impl PlugHousing {
    pub fn sample(rng: &mut Rng) -> Self {
        let resin = Resin { color: Color::mostly(rng, 0.45, "natural", Vec3::new(0.86, 0.85, 0.8)), ..Resin::electrical(rng) };
        let pitch = *rng.choose(&[2.54f32, 3.0, 3.96, 4.2, 5.0, 5.08]) * MM;
        let cols = rng.count(&(2..if pitch > 4.5 * MM { 7 } else { 11 }));
        let rows = if rng.chance(0.35) { 2 } else { 1 };
        let socket = rng.chance(0.4);
        let margin = rng.range(&(1.0..2.0)) * MM;
        let height = (rng.range(&(2.5..5.0)) * pitch).clamp(7.0 * MM, 25.0 * MM);
        let floor = rng.range(&(0.3..0.5)) * height;
        let plating = Plating::sample(rng);
        Self { resin, pitch, cols, rows, socket, margin, height, floor, plating }
    }

    pub fn size(&self) -> Vec2 {
        Vec2::new(self.cols as f32, self.rows as f32) * self.pitch + Vec2::splat(2.0 * self.margin)
    }

    pub fn contacts(&self) -> Vec<Vec3> {
        let first = Vec3::new(-0.5 * (self.cols - 1) as f32 * self.pitch, self.height, -0.5 * (self.rows - 1) as f32 * self.pitch);
        (0..self.rows)
            .flat_map(|j| (0..self.cols).map(move |i| (i, j)))
            .map(|(i, j)| first + Vec3::new(i as f32, 0.0, j as f32) * self.pitch)
            .collect()
    }

    pub fn pin(&self) -> f32 {
        if self.pitch < 3.5 * MM { 0.64 * MM } else { 1.14 * MM }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let PlugHousing { resin, pitch, cols, rows, socket, margin, height: h, floor, plating } = *self;
        let Vec2 { x: w, y: d } = self.size();
        let mut sdf = Sdf::rounded_box(Vec3::new(0.0, 0.5 * h, 0.0), Vec3::new(w, h, d), 0.5 * MM);
        let first = Vec3::new(-0.5 * (cols - 1) as f32 * pitch, 0.0, -0.5 * (rows - 1) as f32 * pitch);
        let field = |s: Sdf| s.translate(first).repeat(Vec3::X * pitch, cols).repeat(Vec3::Z * pitch, rows);
        let wall = 0.9 * margin.max(1.2 * MM);
        let mut part = Part::new("plug_housing", String::new());
        let body = part.material(resin.textured(rng));
        let metal_name = plating.name();
        let metal = part.material(plating.material(rng));
        let pin = self.pin();
        if socket {
            let pocket = Sdf::rounded_box(Vec3::new(0.0, floor + 0.5 * h, 0.0), Vec3::new(w - 2.0 * wall, h, d - 2.0 * wall), 0.3 * MM);
            sdf = sdf - pocket;
            sdf = sdf
                - Sdf::cuboid(Vec3::new(-0.15 * w, h - 3.5 * MM, 0.5 * d - 2.0 * wall), Vec3::new(0.15 * w, h - 1.5 * MM, 0.5 * d + MM));
            sdf = sdf
                - Sdf::cuboid(
                    Vec3::new(0.3 * w - 0.6 * MM, floor + MM, -0.5 * d - MM),
                    Vec3::new(0.3 * w + 0.6 * MM, h + MM, -0.5 * d + wall + 0.1 * MM),
                );
            let blade = cuboid(Vec3::new(-0.5 * pin, -2.0 * MM - 0.4 * h, -0.5 * pin), Vec3::new(0.5 * pin, h - 1.0 * MM, 0.5 * pin))
                .deform(|p| if p.y > h - 1.4 * MM { Vec3::new(p.x * 0.6, p.y, p.z * 0.6) } else { p });
            for i in 0..cols {
                for j in 0..rows {
                    part.add(
                        metal,
                        &blade.clone().transformed(Affine3A::from_translation(first + Vec3::new(i as f32 * pitch, 0.0, j as f32 * pitch))),
                    );
                }
            }
        } else {
            let hole = rng.range(&(0.55..0.7)) * pitch;
            let cavity = Sdf::rounded_box(Vec3::new(0.0, 0.5 * h, 0.0), Vec3::new(hole, h + 2.0 * MM, hole), 0.15 * MM);
            let lead = Sdf::extrude_drafted(
                Sdf2::rect(Vec2::ZERO, Vec2::splat(hole + 0.8 * MM), 0.2 * MM),
                Axis::Y,
                h + 0.01 * MM,
                h - 0.4 * MM,
                std::f32::consts::FRAC_PI_4,
            );
            sdf = sdf - field(cavity | lead);
            let (lw, lz) = ((0.35 * w).clamp(3.0 * MM, 8.0 * MM), 0.5 * d);
            let ramp = Sdf::extrude(
                Sdf2::polygon(&[
                    Vec2::new(0.35 * h, lz - 0.1 * MM),
                    Vec2::new(0.75 * h, lz + 1.2 * MM),
                    Vec2::new(0.8 * h, lz + 1.2 * MM),
                    Vec2::new(0.8 * h, lz - 0.1 * MM),
                ]),
                Axis::X,
                -0.5 * lw,
                0.5 * lw,
            );
            let guard = Sdf::cuboid(
                Vec3::new(0.5 * lw + 0.5 * MM, 0.2 * h, lz - 0.2 * MM),
                Vec3::new(0.5 * lw + 1.3 * MM, h - 0.5 * MM, lz + 1.6 * MM),
            );
            sdf = sdf | ramp | guard.mirror(Vec3::X);
            let rib = Sdf::cuboid(Vec3::new(-0.4 * MM, 0.1 * h, -0.5 * d - 0.8 * MM), Vec3::new(0.4 * MM, 0.9 * h, -0.5 * d + 0.2 * MM));
            sdf = sdf | rib.translate(Vec3::X * (rng.range(&(-0.4..0.4)) * w));
        }
        let size = w.max(h);
        part.add(body, &mesh(&sdf, size, wall));
        part.name = format!(
            "{} housing {}×{} pitch {:.2}, {} contacts, {}",
            if socket { "socket" } else { "plug" },
            rows,
            cols,
            pitch / MM,
            metal_name,
            resin.designation()
        );
        part.hulls(sdf.hulls(8));
        if socket {
            let field = first.abs() + Vec3::splat(pin);
            part.hull(hull::cuboid(Vec3::new(-field.x, -2.0 * MM - 0.4 * h, -field.z), Vec3::new(field.x, 0.0, field.z)));
        }
        part.symmetry(Symmetry::none());
        part
    }
}

pub fn plug_housing(rng: &mut Rng) -> Part {
    PlugHousing::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug)]
pub struct RockerSwitch {
    pub resin: Resin,
    pub bezel_width: f32,
    pub bezel_depth: f32,
    pub flange: f32,
    pub cutout: Vec2,
    pub depth: f32,
    pub on: bool,
    pub lit: bool,
    pub rocker: Resin,
    pub blade: f32,
    pub terminals: u32,
}

impl RockerSwitch {
    pub fn sample(rng: &mut Rng) -> Self {
        let resin = Resin { color: Color::mostly(rng, 0.7, "black", Vec3::splat(0.02)), ..Resin::electrical(rng) };
        let (bezel_width, bezel_depth) = (rng.range(&(19.0..32.0)) * MM, rng.range(&(12.0..24.0)) * MM);
        let flange = rng.range(&(1.8..3.0)) * MM;
        let cutout = Vec2::new(bezel_width - rng.range(&(2.5..4.0)) * MM, bezel_depth - rng.range(&(2.5..4.0)) * MM);
        let depth = rng.range(&(14.0..22.0)) * MM;
        let on = rng.chance(0.5);
        let lit = rng.chance(0.25);
        let rocker = if lit {
            Resin {
                name: "PC",
                color: Color { name: "red translucent", rgb: Vec3::new(0.85, 0.08, 0.04), translucent: true },
                filled: false,
            }
        } else {
            Resin { name: "PA66", color: Color::mostly(rng, 0.6, "black", Vec3::splat(0.02)), filled: false }
        };
        let blade = if rng.chance(0.6) { 6.3 * MM } else { 4.8 * MM };
        let terminals = *rng.choose(&[2u32, 3]);
        Self { resin, bezel_width, bezel_depth, flange, cutout, depth, on, lit, rocker, blade, terminals }
    }

    pub fn panel_thickness(&self) -> std::ops::Range<f32> {
        1.6 * MM..0.4 * self.depth
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let RockerSwitch { resin, bezel_width: bw, bezel_depth: bd, flange: flange_t, depth, lit, rocker: rocker_resin, terminals, .. } =
            *self;
        let (cw, cd) = (self.cutout.x, self.cutout.y);
        let flange = super::housings::plate(Vec2::new(bw, bd), rng.range(&(0.5..2.5)) * MM, 0.6 * MM, flange_t);
        let body = Sdf::rounded_box(
            Vec3::new(0.0, -0.5 * depth + 0.5 * flange_t, 0.0),
            Vec3::new(cw - 0.6 * MM, depth + flange_t, cd - 0.6 * MM),
            0.6 * MM,
        );
        let (rw, rd) = (bw - rng.range(&(3.0..5.0)) * MM, bd - rng.range(&(3.0..5.0)) * MM);
        let well = Sdf::rounded_box(Vec3::new(0.0, flange_t, 0.0), Vec3::new(rw + 0.6 * MM, 6.0 * MM, rd + 0.6 * MM), 0.5 * MM);
        let clip = |z: f32| {
            let gap = Sdf::cuboid(Vec3::new(-0.3 * cw, -0.7 * depth, z - 0.6 * MM), Vec3::new(0.3 * cw, -1.5 * MM, z + 0.6 * MM));
            let tongue = Sdf::cuboid(
                Vec3::new(-0.3 * cw + 0.7 * MM, -0.7 * depth + 1.0 * MM, z - 0.6 * MM),
                Vec3::new(0.3 * cw - 0.7 * MM, -1.5 * MM, z + 0.4 * MM),
            );
            let barb = Sdf::extrude(
                Sdf2::polygon(&[
                    Vec2::new(-0.55 * depth, z),
                    Vec2::new(-2.0 * MM, z + 1.3 * MM),
                    Vec2::new(-1.6 * MM, z + 1.3 * MM),
                    Vec2::new(-1.6 * MM, z),
                ]),
                Axis::X,
                -0.3 * cw + 0.7 * MM,
                0.3 * cw - 0.7 * MM,
            );
            (gap, tongue | barb)
        };
        let (g1, t1) = clip(0.5 * cd - 1.1 * MM);
        let mut housing = flange | body;
        housing = (housing - well - g1.mirror(Vec3::Z)) | t1.mirror(Vec3::Z);
        let tilt = rng.range(&(8.0f32..12.0)).to_radians() * if self.on { -1.0 } else { 1.0 };
        let curve = rng.range(&(25.0..60.0)) * MM;
        let crown = rng.range(&(2.5..4.5)) * MM;
        let block = Sdf::rounded_box(Vec3::new(0.0, flange_t - 1.5 * MM, 0.0), Vec3::new(rw, 2.0 * crown + 3.0 * MM, rd), 0.6 * MM);
        let top = if rng.chance(0.5) {
            block
                - Sdf::cylinder(
                    Vec3::new(0.0, flange_t + crown + curve, -rd),
                    Vec3::new(0.0, flange_t + crown + curve, rd),
                    curve + 0.4 * crown,
                )
        } else {
            block & Sdf::cylinder(Vec3::new(0.0, flange_t + crown - curve, -rd), Vec3::new(0.0, flange_t + crown - curve, rd), curve)
        };
        let rocker = top.rotate(Quat::from_rotation_z(tilt)).translate(Vec3::new(0.0, 0.0, 0.0));
        let mut part = Part::new(
            "rocker_switch",
            format!("rocker switch {:.0}×{:.0}{}, {}", bw / MM, bd / MM, if lit { ", illuminated" } else { "" }, resin.designation()),
        );
        let housing_m = part.material(resin.textured(rng));
        let face_m = part.material(resin.polished(rng));
        let pivot =
            Joint::revolute("rocker", 0, 0, Vec3::Z, Vec3::ZERO, if tilt > 0.0 { -2.0 * tilt..0.0 } else { 0.0..-2.0 * tilt }).held();
        let rocker_link = part.joint("rocker", pivot);
        let rocker_m = part.material_on(rocker_link, rocker_resin.polished(rng));
        let blade_m = part.material(finish::tin(rng));
        add_split(&mut part, &housing, bw, 1.2 * MM, housing_m, face_m, |c| c.y > flange_t - 0.2 * MM);
        part.add(rocker_m, &mesh(&rocker, bw, 1.2 * MM));
        let mark_m = part.material_on(rocker_link, Material::plastic(Vec3::splat(0.85), 0.4));
        let place = Affine3A::from_rotation_z(tilt);
        let at = |x: f32| rocker.eval(Vec3::new(x, flange_t + crown + 2.0 * MM, 0.0));
        let surface = |x: f32| flange_t + crown + 2.0 * MM - at(x);
        let x = 0.3 * rw;
        part.add(
            mark_m,
            &cuboid(Vec3::new(-0.15 * MM, -0.4 * MM, -0.22 * rd), Vec3::new(0.15 * MM, 0.12 * MM, 0.22 * rd))
                .transformed(Affine3A::from_translation(Vec3::new(x, surface(x), 0.0)) * place),
        );
        part.add(
            mark_m,
            &crate::mesh::tube(0.12 * rd, 0.17 * rd, -0.4 * MM, 0.12 * MM, 0.0, 32)
                .transformed(Affine3A::from_translation(Vec3::new(-x, surface(-x), 0.0)) * place),
        );
        let blade_w = self.blade;
        for k in 0..terminals {
            let x = (k as f32 - 0.5 * (terminals - 1) as f32) * (cw - blade_w) / (terminals.max(2) - 1) as f32;
            let blade = Sdf::extrude(
                Sdf2::rect(Vec2::new(x, -depth - 4.0 * MM), Vec2::new(blade_w, 12.0 * MM), 0.4 * MM)
                    .subtract(Sdf2::circle(Vec2::new(x, -depth - 6.5 * MM), 0.75 * MM)),
                Axis::Z,
                -0.4 * MM,
                0.4 * MM,
            );
            part.add(blade_m, &mesh(&blade, 12.0 * MM, 0.8 * MM));
        }
        part.hulls(housing.hulls(8));
        part.hull(hull::cuboid(Vec3::new(-0.5 * cw, -depth - 10.0 * MM, -0.4 * MM), Vec3::new(0.5 * cw, -depth, 0.4 * MM)));
        for h in rocker.hulls(1) {
            part.hull_on(rocker_link, h);
        }
        part.symmetry(Symmetry::none());
        part
    }
}

pub fn rocker_switch(rng: &mut Rng) -> Part {
    RockerSwitch::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug)]
pub struct TerminalCover {
    pub resin: Resin,
    pub poles: u32,
    pub pitch: f32,
    pub width: f32,
    pub depth: f32,
    pub height: f32,
    pub wall: f32,
    pub ribs: bool,
}

impl TerminalCover {
    pub fn sample(rng: &mut Rng) -> Self {
        let resin = Resin::electrical(rng);
        let poles = rng.count(&(2..13));
        let pitch = *rng.choose(&[5.0f32, 6.2, 7.5, 10.0, 12.0]) * MM;
        Self::for_terminals(poles, pitch, resin, rng)
    }

    pub fn for_terminals(poles: u32, pitch: f32, resin: Resin, rng: &mut Rng) -> Self {
        let width = poles as f32 * pitch + rng.range(&(4.0..10.0)) * MM;
        let depth = rng.range(&(15.0..35.0)) * MM;
        let height = rng.range(&(10.0..22.0)) * MM;
        let wall = rng.range(&(1.2..2.0)) * MM;
        let ribs = rng.chance(0.6);
        Self { resin, poles, pitch, width, depth, height, wall, ribs }
    }

    pub fn poles_x(&self) -> Vec<f32> {
        (0..self.poles).map(|k| (k as f32 - 0.5 * (self.poles - 1) as f32) * self.pitch).collect()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let TerminalCover { resin, poles, pitch, width: w, depth: d, height: h, wall: t, ribs } = *self;
        let body = Sdf::rounded_box(Vec3::new(0.0, 0.5 * h + MM, 0.0), Vec3::new(w, h + 2.0 * MM, d), rng.range(&(1.0..3.0)) * MM);
        let mut sdf = body.clone().shell(t) - Sdf::half_space(Vec3::Y, 0.0);
        if ribs && poles > 1 {
            let rib = Sdf::rounded_box(
                Vec3::new(-0.5 * (poles - 2) as f32 * pitch, h + MM, 0.0),
                Vec3::new(0.8 * t, 2.0 * MM, 0.75 * d),
                0.3 * MM,
            );
            sdf = sdf.smooth_union(rib.repeat(Vec3::X * pitch, poles - 1), 0.4 * t);
        }
        let slot_w = rng.range(&(0.45..0.65)) * pitch;
        let slot_h = rng.range(&(0.4..0.7)) * h;
        let slot = Sdf::rounded_box(
            Vec3::new(-0.5 * (poles - 1) as f32 * pitch, 0.0, 0.5 * d),
            Vec3::new(slot_w, 2.0 * slot_h, 4.0 * t),
            0.4 * slot_w,
        );
        sdf = sdf - slot.repeat(Vec3::X * pitch, poles);
        let foot = Sdf::extrude(
            Sdf2::polygon(&[
                Vec2::new(0.5 * w - t, 1.0 * MM),
                Vec2::new(0.5 * w - 0.1 * MM, 1.0 * MM),
                Vec2::new(0.5 * w - 0.1 * MM, -4.0 * MM),
                Vec2::new(0.5 * w - t - 1.2 * MM, -3.0 * MM),
                Vec2::new(0.5 * w - t, -2.0 * MM),
            ]),
            Axis::Z,
            -0.2 * d,
            0.2 * d,
        );
        sdf = sdf | foot.mirror(Vec3::X);
        sdf = sdf - Sdf::rounded_box(Vec3::new(0.0, h + 2.0 * MM, -0.25 * d), Vec3::new(0.6 * w, 0.6 * MM, 0.25 * d), 0.5 * MM);
        sdf = sdf - ejector_mark(Vec3::new(0.0, h - t + MM, 0.0), Vec3::NEG_Y, 2.5 * MM, 0.12 * MM).repeat(Vec3::X * 0.3 * w, 2);
        let mut part = Part::new(
            "terminal_cover",
            format!("terminal cover {} poles {:.1} mm, {:.0}×{:.0}, {}", poles, pitch / MM, w / MM, d / MM, resin.designation()),
        );
        let outer = part.material(resin.textured(rng));
        let inner = part.material(resin.polished(rng));
        let cavity = body.offset(-t);
        add_split(&mut part, &sdf, w, t, outer, inner, |c| cavity.eval(c) < 0.1 * MM);
        part.hulls(sdf.hulls(10));
        part.symmetry(Symmetry::none());
        part
    }
}

pub fn terminal_cover(rng: &mut Rng) -> Part {
    TerminalCover::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug)]
pub struct FuseHolder {
    pub resin: Resin,
    pub large: bool,
    pub flange_radius: f32,
    pub flange: f32,
    pub cap_radius: f32,
    pub cap_height: f32,
    pub thread_length: f32,
    pub rear: f32,
    pub slotted: bool,
    pub nut: f32,
}

impl FuseHolder {
    pub fn sample(rng: &mut Rng) -> Self {
        let resin = Resin { color: Color::mostly(rng, 0.8, "black", Vec3::splat(0.02)), ..Resin::electrical(rng) };
        Self::for_fuse(rng.chance(0.35), resin, rng)
    }

    pub fn for_fuse(large: bool, resin: Resin, rng: &mut Rng) -> Self {
        let d = if large { 16.0 * MM } else { 12.0 * MM };
        let flange_radius = 0.5 * d + rng.range(&(2.5..4.5)) * MM;
        let flange = rng.range(&(2.0..3.5)) * MM;
        let cap_radius = 0.5 * d + rng.range(&(0.5..1.5)) * MM;
        let cap_height = rng.range(&(10.0..16.0)) * MM;
        let thread_length = rng.range(&(10.0..16.0)) * MM;
        let rear = rng.range(&(10.0..18.0)) * MM;
        let slotted = rng.chance(0.6);
        let nut = d + rng.range(&(4.0..6.0)) * MM;
        Self { resin, large, flange_radius, flange, cap_radius, cap_height, thread_length, rear, slotted, nut }
    }

    pub fn thread(&self) -> (f32, f32) {
        if self.large { (16.0 * MM, 1.0 * MM) } else { (12.0 * MM, 0.75 * MM) }
    }

    pub fn panel_thickness(&self) -> std::ops::Range<f32> {
        MM..(self.thread_length - 0.5 * self.thread().0).max(MM)
    }

    pub fn nut_value(&self, panel: f32) -> f32 {
        let (d, pitch) = self.thread();
        let top = -0.55 * self.thread_length + 0.25 * d;
        (-panel - top) / pitch * TAU
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let FuseHolder {
            resin,
            large: big,
            flange_radius: flange_r,
            flange: flange_t,
            cap_radius: cap_r,
            cap_height: cap_h,
            thread_length: thread_len,
            rear,
            slotted,
            nut: nut_s,
        } = *self;
        let (d, pitch) = self.thread();
        let minor = external_minor(d, pitch);
        let flange = Sdf::revolve(Sdf2::rect(Vec2::new(0.0, 0.5 * flange_t), Vec2::new(2.0 * flange_r, flange_t), 0.8 * MM));
        let core = Sdf::cylinder(Vec3::new(0.0, -thread_len - rear, 0.0), Vec3::new(0.0, 0.5 * flange_t, 0.0), minor - 0.05 * MM);
        let mut body = flange.smooth_union(core, 0.6 * MM);
        body = body
            - Sdf::cuboid(Vec3::new(-0.5 * d, -thread_len - rear - MM, -0.3 * d), Vec3::new(-0.38 * d, -thread_len - 2.0 * MM, 0.3 * d));
        let flutes = rng.count(&(16..30));
        let flute = Sdf::cylinder(
            Vec3::new(cap_r + 0.15 * MM, flange_t + 2.0 * MM, 0.0),
            Vec3::new(cap_r + 0.15 * MM, flange_t + cap_h + MM, 0.0),
            0.5 * MM,
        );
        let mut cap =
            Sdf::revolve(Sdf2::rect(Vec2::new(0.0, flange_t + 0.5 * cap_h), Vec2::new(2.0 * cap_r, cap_h), 1.0 * MM)) - flute.polar(flutes);
        if slotted {
            cap = cap
                - Sdf::cuboid(
                    Vec3::new(-0.6 * cap_r, flange_t + cap_h - 1.6 * MM, -0.6 * MM),
                    Vec3::new(0.6 * cap_r, flange_t + cap_h + MM, 0.6 * MM),
                );
        }
        let mut part = Part::new(
            "fuse_holder",
            format!(
                "panel fuse holder {} M{:.0}×{:.2}{}, {}",
                if big { "6.3×32" } else { "5×20" },
                d / MM,
                pitch / MM,
                if slotted { ", slotted cap" } else { "" },
                resin.designation()
            ),
        );
        let body_m = part.material(resin.textured(rng));
        let cap_pitch = if big { 2.0 * MM } else { 1.5 * MM };
        let cap_link = part.joint("cap", Joint::screw("cap", 0, 0, Vec3::Y, Vec3::ZERO, cap_pitch, 0.0..2.0 * TAU).held());
        let cap_m = part.material_on(cap_link, resin.polished(rng));
        let tag_m = part.material(finish::tin(rng));
        part.add(body_m, &mesh(&body, 2.0 * flange_r, 1.5 * MM));
        part.add(cap_m, &mesh(&cap, 2.0 * cap_r, 1.5 * MM));
        let (y0, y1) = (-thread_len, -0.2 * MM);
        let mut thread = external_thread(d, pitch, y0, y1, |r, _| r);
        thread.append(&annulus(0.0, 0.5 * d, y0, false, 48));
        thread.append(&annulus(0.0, 0.5 * d, y1, true, 48));
        part.add(body_m, &thread);
        let hex: Vec<Vec2> = (0..6).map(|k| Vec2::from_angle(TAU * k as f32 / 6.0) * (0.5 * nut_s / (TAU / 12.0).cos())).collect();
        let nut = Sdf::extrude(Sdf2::polygon(&hex), Axis::Y, -0.55 * thread_len, -0.55 * thread_len + 0.25 * d).intersect(Sdf::revolve(
            Sdf2::rect(Vec2::new(0.0, -0.55 * thread_len + 0.125 * d), Vec2::new(nut_s * 1.07, 0.25 * d), 0.6 * MM),
        )) - Sdf::cylinder(Vec3::new(0.0, -thread_len - MM, 0.0), Vec3::new(0.0, 0.0, 0.0), 0.5 * d - 0.3 * pitch);
        let (down, up) = ((0.45 * thread_len - 0.25 * d).max(0.0), (0.55 * thread_len - 0.25 * d - MM).max(0.0));
        let travel = -down / pitch * TAU..up.max(0.1 * pitch) / pitch * TAU;
        let nut_link = part.joint("nut", Joint::screw("nut", 0, 0, Vec3::Y, Vec3::ZERO, pitch, travel).held());
        let nut_m = part.material_on(nut_link, resin.textured(rng));
        part.add(nut_m, &mesh(&nut, nut_s, 1.5 * MM));
        let tag = |len: f32| {
            prism(
                &[
                    Vec2::new(-1.5 * MM, 0.0),
                    Vec2::new(1.5 * MM, 0.0),
                    Vec2::new(1.5 * MM, -len),
                    Vec2::new(0.0, -len - 1.5 * MM),
                    Vec2::new(-1.5 * MM, -len),
                ],
                &[circle_at(Vec2::new(0.0, -len + 0.5 * MM), 0.6 * MM, 12)],
                -0.2 * MM,
                0.2 * MM,
                0.0,
            )
        };
        let base = -thread_len - rear;
        part.add(tag_m, &tag(7.0 * MM).transformed(Affine3A::from_translation(Vec3::new(0.0, base + MM, 0.0))));
        part.add(
            tag_m,
            &tag(8.0 * MM).transformed(
                Affine3A::from_translation(Vec3::new(minor - 0.5 * MM, base + 6.0 * MM, 0.0))
                    * Affine3A::from_rotation_y(FRAC_PI_2)
                    * Affine3A::from_rotation_x(0.0),
            ),
        );
        part.hull(hull::cylinder(flange_r, 0.0, flange_t));
        part.hull_on(cap_link, hull::cylinder(cap_r, flange_t, flange_t + cap_h));
        part.hull(hull::cylinder(0.5 * d, base, 0.0));
        part.hull_on(nut_link, hull::cylinder(0.5 * nut_s / (TAU / 12.0).cos(), -0.55 * thread_len, -0.55 * thread_len + 0.25 * d));
        part.hull(hull::cuboid(Vec3::new(-1.5 * MM, base - 7.0 * MM, -0.2 * MM), Vec3::new(1.5 * MM, base, 0.2 * MM)));
        part.symmetry(Symmetry::none());
        part
    }
}

pub fn fuse_holder(rng: &mut Rng) -> Part {
    FuseHolder::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug)]
pub struct LampHolder {
    pub resin: Resin,
    pub e27: bool,
    pub radius: f32,
    pub height: f32,
    pub collar: f32,
    pub bore_depth: f32,
    pub ribs: u32,
    pub metal_shell: bool,
}

impl LampHolder {
    pub const ENTRY: f32 = 10.0 * MM;
    pub const SHADE_PITCH: f32 = 2.0 * MM;

    pub fn sample(rng: &mut Rng) -> Self {
        let resin = Resin { color: Color::mostly(rng, 0.6, "black", Vec3::splat(0.02)), ..Resin::electrical(rng) };
        Self::for_base(rng.chance(0.6), resin, rng)
    }

    pub fn for_base(e27: bool, resin: Resin, rng: &mut Rng) -> Self {
        let edison = if e27 { 26.5 * MM } else { 13.9 * MM };
        let radius = 0.5 * edison + rng.range(&(5.0..8.0)) * MM;
        let height = rng.range(&(1.6..2.2)) * radius + 15.0 * MM;
        let collar = rng.range(&(0.35..0.5)) * height;
        let bore_depth = rng.range(&(0.55..0.7)) * height;
        let ribs = rng.count(&(12..24));
        let metal_shell = rng.chance(0.5);
        Self { resin, e27, radius, height, collar, bore_depth, ribs, metal_shell }
    }

    pub fn edison(&self) -> (f32, f32) {
        if self.e27 { (26.5 * MM, 3.629 * MM) } else { (13.9 * MM, 2.822 * MM) }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let LampHolder { resin, e27, radius: r, height: h, collar, bore_depth, ribs, metal_shell } = *self;
        let (edison, e_pitch) = self.edison();
        let shade_pitch = Self::SHADE_PITCH;
        let shade_minor = external_minor(2.0 * r, shade_pitch);
        let lower = Sdf::revolve(Sdf2::rect(Vec2::new(0.0, 0.5 * (h - collar)), Vec2::new(2.0 * r, h - collar), 1.5 * MM));
        let upper = Sdf::cylinder(Vec3::new(0.0, h - collar - MM, 0.0), Vec3::new(0.0, h, 0.0), shade_minor - 0.05 * MM);
        let rib = Sdf::rounded_box(Vec3::new(r, 0.45 * (h - collar), 0.0), Vec3::new(1.6 * MM, 0.6 * (h - collar), 1.4 * MM), 0.5 * MM);
        let mut body = lower.smooth_union(upper, 0.8 * MM) | rib.polar(ribs);
        let bore_r = 0.5 * edison;
        body = body
            - Sdf::cylinder(Vec3::new(0.0, h - bore_depth, 0.0), Vec3::new(0.0, h + MM, 0.0), bore_r)
            - Sdf::cone(Vec3::new(0.0, h - 1.0 * MM, 0.0), Vec3::new(0.0, h + 0.01 * MM, 0.0), bore_r, bore_r + 1.0 * MM)
            - Sdf::cylinder(Vec3::new(0.0, -MM, 0.0), Vec3::new(0.0, 8.0 * MM, 0.0), 0.5 * Self::ENTRY);
        let mut part = Part::new(
            "lamp_holder",
            format!(
                "lamp holder {} with shade ring thread{}, {}",
                if e27 { "E27" } else { "E14" },
                if metal_shell { ", nickel shell" } else { "" },
                resin.designation()
            ),
        );
        let body_m = part.material(resin.textured(rng));
        let thread_m = if metal_shell { part.material(finish::nickel(rng)) } else { part.material(resin.polished(rng)) };
        let contact_m = part.material(finish::brass(rng, Grain::None));
        part.add(body_m, &mesh(&body, 2.0 * r, 2.0 * MM));
        let (s0, s1) = (h - collar + 1.5 * MM, h - 0.8 * MM);
        let mut shade = external_thread(2.0 * r, shade_pitch, s0, s1, |rr, _| rr);
        shade.append(&annulus(0.0, r, s0, false, 96));
        shade.append(&annulus(0.0, r, s1, true, 96));
        part.add(body_m, &shade);
        let (e0, e1) = (h - bore_depth + 4.0 * MM, h - 1.5 * MM);
        let thread = thread_insert(edison, e_pitch, e0, e1, 0.3 * MM);
        part.add(thread_m, &thread);
        part.add(contact_m, &cylinder(0.25 * bore_r, h - bore_depth - 0.5 * MM, h - bore_depth + 1.2 * MM, 0.3 * MM, 24));
        part.hull(hull::cylinder(r + 1.6 * MM, 0.0, h - collar));
        part.hull(hull::cylinder(r, h - collar, h));
        part.symmetry(Symmetry::cyclic(Vec3::Y, ribs));
        part
    }
}

pub fn lamp_holder(rng: &mut Rng) -> Part {
    LampHolder::sample(rng).build(rng)
}
