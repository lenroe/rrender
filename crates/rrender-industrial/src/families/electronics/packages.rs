use std::f32::consts::{FRAC_PI_2, PI};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use super::{LEAD_BELOW, OnBoard, epoxy, gull_wing, laser_mark, lead, molded_body, package_body, type_marking};
use crate::mesh::{Shape, circle, cuboid, cylinder, prism, rounded_box, sphere};
use crate::metric::MM;
use crate::text::marking;
use crate::{Part, finish, hull};

pub(super) fn face(normal: Vec3, up: Vec3, center: Vec3) -> Affine3A {
    let right = up.cross(normal);
    Affine3A::from_cols(right.into(), normal.into(), (-up).into(), center.into())
}

fn dimple(diameter: f32, y: f32, at: Vec2) -> Shape {
    cylinder(0.5 * diameter, y - 0.03 * MM, y + 0.004 * MM, 0.0, 20).transformed(Affine3A::from_translation(Vec3::new(at.x, 0.0, at.y)))
}

fn outward(center: Vec2, out: Vec2) -> Affine3A {
    let theta = out.x.atan2(out.y);
    let u = center.dot(Vec2::new(theta.cos(), -theta.sin()));
    Affine3A::from_rotation_y(theta) * Affine3A::from_translation(Vec3::X * u)
}

fn polished() -> Material {
    Material::plastic(Vec3::splat(0.03), 0.12)
}

fn text_height(lines: &[String], size: Vec2) -> f32 {
    let chars = lines.iter().map(|l| l.chars().count()).max().unwrap_or(1).max(1) as f32;
    (0.85 * size.x / (chars * 6.0 / 7.0)).min(0.75 * size.y / (lines.len() as f32 * 1.3)).min(1.0 * MM)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GullWingRow {
    pub name: &'static str,
    pub length: f32,
    pub width: f32,
    pub span: f32,
    pub span_x: f32,
    pub height: f32,
    pub standoff: f32,
    pub pitch: f32,
    pub per_row: u32,
    pub per_end: u32,
    pub lead_width: f32,
    pub lead_thickness: f32,
    pub foot: f32,
    pub j_lead: bool,
}

#[allow(clippy::too_many_arguments)]
const fn so(name: &'static str, length: f32, width: f32, span: f32, height: f32, pitch: f32, leads: u32, b: f32, foot: f32) -> GullWingRow {
    let c = if pitch > 1.0 { 0.22 } else { 0.15 };
    let standoff = if height > 1.4 { 0.15 } else { 0.08 };
    GullWingRow {
        name,
        length,
        width,
        span,
        span_x: length,
        height,
        standoff,
        pitch,
        per_row: leads / 2,
        per_end: 0,
        lead_width: b,
        lead_thickness: c,
        foot,
        j_lead: false,
    }
}

const fn qfp(name: &'static str, body: (f32, f32), span: (f32, f32), height: f32, pitch: f32, per_side: (u32, u32), b: f32) -> GullWingRow {
    GullWingRow {
        name,
        length: body.0,
        width: body.1,
        span: span.1,
        span_x: span.0,
        height,
        standoff: 0.1,
        pitch,
        per_row: per_side.0,
        per_end: per_side.1,
        lead_width: b,
        lead_thickness: 0.15,
        foot: 0.6,
        j_lead: false,
    }
}

const fn plcc(name: &'static str, body: (f32, f32), span: (f32, f32), per_side: (u32, u32)) -> GullWingRow {
    GullWingRow {
        name,
        length: body.0,
        width: body.1,
        span: span.1,
        span_x: span.0,
        height: 4.4,
        standoff: 0.65,
        pitch: 1.27,
        per_row: per_side.0,
        per_end: per_side.1,
        lead_width: 0.43,
        lead_thickness: 0.25,
        foot: 0.9,
        j_lead: true,
    }
}

pub const GULL_WING: [GullWingRow; 33] = [
    so("SOIC-8", 4.9, 3.9, 6.0, 1.5, 1.27, 8, 0.42, 0.65),
    so("SOIC-14", 8.65, 3.9, 6.0, 1.5, 1.27, 14, 0.42, 0.65),
    so("SOIC-16", 9.9, 3.9, 6.0, 1.5, 1.27, 16, 0.42, 0.65),
    so("SOIC-16W", 10.3, 7.5, 10.3, 2.35, 1.27, 16, 0.42, 0.8),
    so("SOIC-20W", 12.8, 7.5, 10.3, 2.35, 1.27, 20, 0.42, 0.8),
    so("SOIC-28W", 17.9, 7.5, 10.3, 2.35, 1.27, 28, 0.42, 0.8),
    so("MSOP-8", 3.0, 3.0, 4.9, 1.0, 0.65, 8, 0.3, 0.55),
    so("MSOP-10", 3.0, 3.0, 4.9, 1.0, 0.5, 10, 0.23, 0.55),
    so("SSOP-16", 6.2, 5.3, 7.8, 1.75, 0.65, 16, 0.3, 0.75),
    so("SSOP-20", 7.2, 5.3, 7.8, 1.75, 0.65, 20, 0.3, 0.75),
    so("SSOP-28", 10.2, 5.3, 7.8, 1.75, 0.65, 28, 0.3, 0.75),
    so("TSSOP-8", 3.0, 4.4, 6.4, 1.1, 0.65, 8, 0.25, 0.6),
    so("TSSOP-14", 5.0, 4.4, 6.4, 1.1, 0.65, 14, 0.25, 0.6),
    so("TSSOP-16", 5.0, 4.4, 6.4, 1.1, 0.65, 16, 0.25, 0.6),
    so("TSSOP-20", 6.5, 4.4, 6.4, 1.1, 0.65, 20, 0.25, 0.6),
    so("TSSOP-28", 9.7, 4.4, 6.4, 1.1, 0.65, 28, 0.25, 0.6),
    so("TSOP-II-44", 18.41, 10.16, 11.76, 1.2, 0.8, 44, 0.35, 0.5),
    so("TSOP-II-54", 22.22, 10.16, 11.76, 1.2, 0.8, 54, 0.32, 0.5),
    qfp("TSOP-I-48", (18.4, 12.0), (20.0, 12.0), 1.2, 0.5, (0, 24), 0.22),
    qfp("LQFP-32", (7.0, 7.0), (9.0, 9.0), 1.6, 0.8, (8, 8), 0.37),
    qfp("TQFP-44", (10.0, 10.0), (12.0, 12.0), 1.2, 0.8, (11, 11), 0.37),
    qfp("LQFP-48", (7.0, 7.0), (9.0, 9.0), 1.6, 0.5, (12, 12), 0.22),
    qfp("LQFP-64", (10.0, 10.0), (12.0, 12.0), 1.6, 0.5, (16, 16), 0.22),
    qfp("LQFP-100", (14.0, 14.0), (16.0, 16.0), 1.6, 0.5, (25, 25), 0.22),
    qfp("LQFP-144", (20.0, 20.0), (22.0, 22.0), 1.6, 0.5, (36, 36), 0.22),
    qfp("LQFP-176", (24.0, 24.0), (26.0, 26.0), 1.6, 0.5, (44, 44), 0.22),
    qfp("PQFP-80", (20.0, 14.0), (23.2, 17.2), 3.0, 0.8, (24, 16), 0.35),
    plcc("PLCC-20", (8.97, 8.97), (9.91, 9.91), (5, 5)),
    plcc("PLCC-28", (11.51, 11.51), (12.45, 12.45), (7, 7)),
    plcc("PLCC-32", (13.97, 11.43), (14.99, 12.45), (9, 7)),
    plcc("PLCC-44", (16.59, 16.59), (17.53, 17.53), (11, 11)),
    plcc("PLCC-68", (24.21, 24.21), (25.15, 25.15), (17, 17)),
    plcc("PLCC-84", (29.29, 29.29), (30.23, 30.23), (21, 21)),
];

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PackageOutline {
    pub body: Vec2,
    pub span: Vec2,
    pub height: f32,
    pub standoff: f32,
}

fn j_lead(exit: f32, tip: f32, y: f32, b: f32, c: f32) -> Shape {
    let x = tip - 0.5 * c;
    lead(
        &[
            Vec2::new(exit - 0.25 * MM, y),
            Vec2::new(x, y),
            Vec2::new(x, 0.5 * c),
            Vec2::new(x - 0.8 * MM, 0.5 * c),
            Vec2::new(x - 0.95 * MM, 0.5 * MM),
        ],
        b,
        c,
        0.35 * MM,
    )
}

fn find<T: Copy>(rows: &[T], name: &str, of: impl Fn(&T) -> &'static str) -> T {
    *rows.iter().find(|r| of(r) == name).unwrap_or_else(|| panic!("no package {name}"))
}

#[derive(Clone, Debug)]
pub struct SmdIc {
    pub package: GullWingRow,
    pub marking: Vec<String>,
    pub dimple: bool,
}

impl SmdIc {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::with(*rng.choose(&GULL_WING), rng)
    }

    pub fn of(name: &str, rng: &mut Rng) -> Self {
        Self::with(find(&GULL_WING, name, |r| r.name), rng)
    }

    pub fn with(package: GullWingRow, rng: &mut Rng) -> Self {
        let chars = (package.length / 1.1).clamp(4.0, 10.0) as usize;
        Self { package, marking: type_marking(rng, chars), dimple: rng.chance(0.7) }
    }

    pub fn body(&self) -> (Vec3, Vec3) {
        let p = &self.package;
        let h = Vec3::new(p.length, 0.0, p.width) * 0.5 * MM;
        (Vec3::new(-h.x, p.standoff * MM, -h.z), Vec3::new(h.x, p.height * MM, h.z))
    }

    pub fn outline(&self) -> PackageOutline {
        let p = &self.package;
        PackageOutline {
            body: Vec2::new(p.length, p.width) * MM,
            span: Vec2::new(p.span_x, p.span) * MM,
            height: p.height * MM,
            standoff: p.standoff * MM,
        }
    }

    fn feet(&self) -> Vec<(Vec2, f32, Vec2)> {
        let p = &self.package;
        let mut feet = Vec::new();
        let row = |n: u32, k: u32| (k as f32 - 0.5 * (n as f32 - 1.0)) * p.pitch * MM;
        let tip_z = 0.5 * p.span * MM;
        let tip_x = 0.5 * p.span_x * MM;
        let foot = p.foot * MM;
        for k in 0..p.per_row {
            feet.push((Vec2::new(row(p.per_row, k), -tip_z + 0.5 * foot), foot, -Vec2::Y));
        }
        for k in 0..p.per_end {
            feet.push((Vec2::new(tip_x - 0.5 * foot, row(p.per_end, k)), foot, Vec2::X));
        }
        for k in 0..p.per_row {
            feet.push((Vec2::new(-row(p.per_row, k), tip_z - 0.5 * foot), foot, Vec2::Y));
        }
        for k in 0..p.per_end {
            feet.push((Vec2::new(-tip_x + 0.5 * foot, -row(p.per_end, k)), foot, -Vec2::X));
        }
        feet
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let p = self.package;
        let mut part = Part::new("smd_ic", format!("IC {}, {} mm pitch, {}", p.name, p.pitch, self.marking[0]));
        let body_m = part.material(epoxy(rng));
        let lead_m = part.material(finish::tin(rng));
        let mark_m = part.material(laser_mark());
        let (lo, hi) = self.body();
        let size = Vec2::new(hi.x - lo.x, hi.z - lo.z);
        let exit_y = lo.y + 0.45 * (hi.y - lo.y);
        part.add(body_m, &package_body(size, lo.y, exit_y, hi.y, 0.05 * MM));
        let (b, c) = (p.lead_width * MM, p.lead_thickness * MM);
        let mut leads = Shape::new();
        let side = |exit: f32, tip: f32| {
            if p.j_lead { j_lead(exit - 0.02 * MM, tip, exit_y, b, c) } else { gull_wing(exit - 0.02 * MM, tip, exit_y, p.foot * MM, b, c) }
        };
        let (row_lead, end_lead) = (side(0.5 * size.y, 0.5 * p.span * MM), side(0.5 * size.x, 0.5 * p.span_x * MM));
        for (center, _, out) in self.feet() {
            leads.append_at(if out.x.abs() > 0.5 { &end_lead } else { &row_lead }, outward(center, out));
        }
        part.add(lead_m, &leads);
        let pin1 = Vec2::new(lo.x + 0.12 * size.x.min(size.y) + 0.4 * MM, lo.z + 0.12 * size.x.min(size.y) + 0.4 * MM);
        let dot = (0.18 * size.min_element()).clamp(0.5 * MM, 1.2 * MM);
        if self.dimple {
            let dimple_m = part.material(polished());
            part.add(dimple_m, &dimple(dot, hi.y, pin1));
            if size.min_element() > 3.5 * MM {
                let ejector = (1.6 * dot).min(2.2 * MM);
                let inset = (pin1 - Vec2::new(lo.x, lo.z)).max(Vec2::splat(0.5 * ejector + 0.4 * MM));
                part.add(dimple_m, &dimple(ejector, hi.y, Vec2::new(hi.x, hi.z) - inset));
            }
        } else {
            part.add(
                mark_m,
                &cylinder(0.25 * dot, hi.y - 0.006 * MM, hi.y + 0.006 * MM, 0.0, 16)
                    .transformed(Affine3A::from_translation(Vec3::new(pin1.x, 0.0, pin1.y))),
            );
        }
        let text_area = Vec2::new(size.x - 0.6 * MM, size.y - 2.0 * dot);
        let th = text_height(&self.marking, text_area);
        part.add(mark_m, &marking(&self.marking, th, Affine3A::from_translation(Vec3::new(0.0, hi.y, 0.3 * dot))));
        let (elo, ehi) = self.extent();
        part.hull(hull::cuboid(Vec3::new(elo.x, 0.0, elo.y), Vec3::new(ehi.x, hi.y, ehi.y)));
        part
    }
}

impl OnBoard for SmdIc {
    fn extent(&self) -> (Vec2, Vec2) {
        let h = 0.5 * Vec2::new(self.package.span_x, self.package.span) * MM;
        (-h, h)
    }
    fn height(&self) -> f32 {
        self.package.height * MM
    }
    fn pads(&self) -> Vec<(Vec2, Vec2)> {
        let b = self.package.lead_width * MM;
        self.feet()
            .into_iter()
            .map(|(c, len, out)| {
                let land = len + 0.5 * MM;
                (c + out * 0.2 * MM, if out.x.abs() > 0.5 { Vec2::new(land, b + 0.1 * MM) } else { Vec2::new(b + 0.1 * MM, land) })
            })
            .collect()
    }
}

pub fn smd_ic(rng: &mut Rng) -> Part {
    SmdIc::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LeadlessRow {
    pub name: &'static str,
    pub length: f32,
    pub width: f32,
    pub height: f32,
    pub pitch: f32,
    pub per_row: u32,
    pub per_end: u32,
    pub terminal: f32,
    pub terminal_width: f32,
    pub pad: (f32, f32),
}

const fn qfn(name: &'static str, size: f32, height: f32, pitch: f32, per_side: u32, quad: bool, pad: f32) -> LeadlessRow {
    LeadlessRow {
        name,
        length: size,
        width: size,
        height,
        pitch,
        per_row: per_side,
        per_end: if quad { per_side } else { 0 },
        terminal: 0.4,
        terminal_width: if pitch > 0.6 {
            0.3
        } else if pitch > 0.45 {
            0.25
        } else {
            0.2
        },
        pad: (pad, if quad { pad } else { pad * 1.6 }),
    }
}

pub const LEADLESS: [LeadlessRow; 13] = [
    qfn("DFN-6 2×2", 2.0, 0.75, 0.65, 3, false, 0.9),
    qfn("DFN-8 3×3", 3.0, 0.75, 0.65, 4, false, 1.5),
    qfn("DFN-10 3×3", 3.0, 0.75, 0.5, 5, false, 1.5),
    qfn("QFN-16 3×3", 3.0, 0.85, 0.5, 4, true, 1.7),
    qfn("QFN-20 4×4", 4.0, 0.85, 0.5, 5, true, 2.6),
    qfn("QFN-24 4×4", 4.0, 0.85, 0.5, 6, true, 2.6),
    qfn("QFN-28 5×5", 5.0, 0.85, 0.5, 7, true, 3.2),
    qfn("QFN-32 5×5", 5.0, 0.85, 0.5, 8, true, 3.5),
    qfn("QFN-40 6×6", 6.0, 0.85, 0.5, 10, true, 4.2),
    qfn("QFN-48 7×7", 7.0, 0.85, 0.5, 12, true, 5.2),
    qfn("QFN-56 8×8", 8.0, 0.85, 0.5, 14, true, 6.0),
    qfn("QFN-64 9×9", 9.0, 0.85, 0.5, 16, true, 7.2),
    qfn("QFN-68 8×8", 8.0, 0.9, 0.4, 17, true, 6.2),
];

#[derive(Clone, Debug)]
pub struct LeadlessIc {
    pub package: LeadlessRow,
    pub marking: Vec<String>,
}

impl LeadlessIc {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::with(LEADLESS[1 + rng.below(LEADLESS.len() - 1)], rng)
    }

    pub fn of(name: &str, rng: &mut Rng) -> Self {
        Self::with(find(&LEADLESS, name, |r| r.name), rng)
    }

    pub fn with(package: LeadlessRow, rng: &mut Rng) -> Self {
        let mut marking = type_marking(rng, (package.length * 1.6) as usize);
        if package.length < 4.0 {
            marking.truncate(1);
            marking[0].truncate(4);
        }
        Self { package, marking }
    }

    pub fn body(&self) -> (Vec3, Vec3) {
        let p = &self.package;
        let h = Vec3::new(p.length, 0.0, p.width) * 0.5 * MM;
        (Vec3::new(-h.x, 0.0, -h.z), Vec3::new(h.x, p.height * MM, h.z))
    }

    pub fn outline(&self) -> PackageOutline {
        let p = &self.package;
        let body = Vec2::new(p.length, p.width) * MM;
        PackageOutline { body, span: body, height: p.height * MM, standoff: 0.0 }
    }

    fn terminals(&self) -> Vec<(Vec2, Vec2)> {
        let p = &self.package;
        let row = |n: u32, k: u32| (k as f32 - 0.5 * (n as f32 - 1.0)) * p.pitch * MM;
        let (hx, hz) = (0.5 * p.length * MM, 0.5 * p.width * MM);
        let mut t = Vec::new();
        t.extend((0..p.per_row).map(|k| (Vec2::new(row(p.per_row, k), -hz), -Vec2::Y)));
        t.extend((0..p.per_end).map(|k| (Vec2::new(hx, row(p.per_end, k)), Vec2::X)));
        t.extend((0..p.per_row).map(|k| (Vec2::new(-row(p.per_row, k), hz), Vec2::Y)));
        t.extend((0..p.per_end).map(|k| (Vec2::new(-hx, -row(p.per_end, k)), -Vec2::X)));
        t
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let p = self.package;
        let mut part = Part::new("qfn_ic", format!("IC {}, {} mm pitch, {}", p.name, p.pitch, self.marking[0]));
        let body_m = part.material(epoxy(rng));
        let tin_m = part.material(finish::tin(rng));
        let mark_m = part.material(laser_mark());
        let (lo, hi) = self.body();
        part.add(body_m, &cuboid(lo + Vec3::Y * 0.02 * MM, hi));
        let (len, w, t) = (p.terminal * MM, p.terminal_width * MM, 0.2 * MM);
        let mut frame = Shape::new();
        for (c, out) in self.terminals() {
            let inward = c - out * len;
            let (a, b) = (c.min(inward), c.max(inward));
            let across = Vec2::new(out.y.abs(), out.x.abs()) * 0.5 * w;
            let (a, b) = (a - across + out * 0.004 * MM, b + across + out * 0.004 * MM);
            frame.append(&cuboid(Vec3::new(a.x, 0.0, a.y), Vec3::new(b.x, t, b.y)));
        }
        let pad = Vec2::new(p.pad.0, p.pad.1) * 0.5 * MM;
        frame.append(&cuboid(Vec3::new(-pad.x, 0.0, -pad.y), Vec3::new(pad.x, 0.03 * MM, pad.y)));
        for (sx, sz) in [(1.0, 1.0), (-1.0, 1.0), (1.0, -1.0), (-1.0, -1.0)] {
            let c = Vec3::new(sx * (hi.x - 0.07 * MM), 0.0, sz * (hi.z - 0.07 * MM));
            frame.append(&cuboid(c - Vec3::new(0.075, 0.0, 0.075) * MM, c + Vec3::new(0.075, 0.1, 0.075) * MM));
        }
        part.add(tin_m, &frame);
        let size = Vec2::new(hi.x - lo.x, hi.z - lo.z);
        let dot = (0.12 * size.min_element()).clamp(0.3 * MM, 0.7 * MM);
        let pin1 = Vec2::new(lo.x + 0.6 * dot + 0.2 * MM, lo.z + 0.6 * dot + 0.2 * MM);
        part.add(
            mark_m,
            &cylinder(0.5 * dot, hi.y - 0.006 * MM, hi.y + 0.006 * MM, 0.0, 16)
                .transformed(Affine3A::from_translation(Vec3::new(pin1.x, 0.0, pin1.y))),
        );
        let th = text_height(&self.marking, Vec2::new(size.x - 0.5 * MM, size.y - 2.5 * dot));
        part.add(mark_m, &marking(&self.marking, th, Affine3A::from_translation(Vec3::new(0.0, hi.y, 0.4 * dot))));
        part.hull(hull::cuboid(lo, hi));
        part
    }
}

impl OnBoard for LeadlessIc {
    fn extent(&self) -> (Vec2, Vec2) {
        let (lo, hi) = self.body();
        (Vec2::new(lo.x, lo.z), Vec2::new(hi.x, hi.z))
    }
    fn height(&self) -> f32 {
        self.package.height * MM
    }
    fn pads(&self) -> Vec<(Vec2, Vec2)> {
        let p = &self.package;
        let (len, w) = ((p.terminal + 0.3) * MM, (p.terminal_width + 0.05) * MM);
        let mut pads: Vec<(Vec2, Vec2)> = self
            .terminals()
            .into_iter()
            .map(|(c, out)| {
                (c + out * (0.15 * MM - 0.5 * p.terminal * MM), if out.x.abs() > 0.5 { Vec2::new(len, w) } else { Vec2::new(w, len) })
            })
            .collect();
        pads.push((Vec2::ZERO, Vec2::new(p.pad.0, p.pad.1) * MM));
        pads
    }
}

pub fn qfn_ic(rng: &mut Rng) -> Part {
    LeadlessIc::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BgaRow {
    pub name: &'static str,
    pub size: (f32, f32),
    pub pitch: f32,
    pub columns: u32,
    pub rows: u32,
    pub rings: u32,
    pub gap: u32,
    pub ball: f32,
    pub substrate: f32,
    pub height: f32,
    pub lid: bool,
}

#[allow(clippy::too_many_arguments)]
const fn bga(name: &'static str, size: (f32, f32), pitch: f32, grid: (u32, u32), rings: u32, gap: u32, height: f32, lid: bool) -> BgaRow {
    let ball = if pitch >= 1.0 {
        0.6
    } else if pitch >= 0.8 {
        0.45
    } else {
        0.3
    };
    BgaRow { name, size, pitch, columns: grid.0, rows: grid.1, rings, gap, ball, substrate: if lid { 1.1 } else { 0.36 }, height, lid }
}

pub const BGA: [BgaRow; 10] = [
    bga("FBGA-96 7.5×13", (7.5, 13.0), 0.8, (9, 16), 0, 3, 1.2, false),
    bga("CSPBGA-100 9×9", (9.0, 9.0), 0.8, (10, 10), 0, 0, 1.2, false),
    bga("BGA-144 13×13", (13.0, 13.0), 1.0, (12, 12), 0, 0, 1.5, false),
    bga("BGA-208 17×17", (17.0, 17.0), 1.0, (16, 16), 4, 0, 1.7, false),
    bga("BGA-256 17×17", (17.0, 17.0), 1.0, (16, 16), 0, 0, 1.7, false),
    bga("BGA-324 19×19", (19.0, 19.0), 1.0, (18, 18), 0, 0, 1.8, false),
    bga("BGA-484 23×23", (23.0, 23.0), 1.0, (22, 22), 0, 0, 2.0, false),
    bga("BGA-676 27×27", (27.0, 27.0), 1.0, (26, 26), 5, 0, 2.2, false),
    bga("FCBGA-900 31×31", (31.0, 31.0), 1.0, (30, 30), 0, 0, 3.0, true),
    bga("FCBGA-1156 35×35", (35.0, 35.0), 1.0, (34, 34), 0, 0, 3.2, true),
];

const SUBSTRATES: [Vec3; 4] =
    [Vec3::new(0.05, 0.08, 0.02), Vec3::new(0.015, 0.06, 0.025), Vec3::new(0.06, 0.035, 0.015), Vec3::new(0.012, 0.012, 0.012)];

#[derive(Clone, Debug)]
pub struct BgaIc {
    pub package: BgaRow,
    pub marking: Vec<String>,
    pub substrate: Vec3,
    pub center_cap: bool,
}

impl BgaIc {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::with(*rng.choose(&BGA), rng)
    }

    pub fn of(name: &str, rng: &mut Rng) -> Self {
        Self::with(find(&BGA, name, |r| r.name), rng)
    }

    pub fn with(package: BgaRow, rng: &mut Rng) -> Self {
        let marking = type_marking(rng, (package.size.0 * 0.7).clamp(4.0, 12.0) as usize);
        Self { package, marking, substrate: *rng.choose(&SUBSTRATES), center_cap: package.size.0 >= 17.0 && rng.chance(0.4) }
    }

    pub fn balls(&self) -> Vec<Vec2> {
        let p = &self.package;
        let mut out = Vec::new();
        let gap = (p.columns.saturating_sub(p.gap) / 2, p.columns.saturating_sub(p.gap) / 2 + p.gap);
        for i in 0..p.columns {
            for j in 0..p.rows {
                if p.gap > 0 && i >= gap.0 && i < gap.1 {
                    continue;
                }
                let ring = i.min(j).min(p.columns - 1 - i).min(p.rows - 1 - j);
                if p.rings > 0 && ring >= p.rings {
                    continue;
                }
                let x = (i as f32 - 0.5 * (p.columns as f32 - 1.0)) * p.pitch * MM;
                let z = (j as f32 - 0.5 * (p.rows as f32 - 1.0)) * p.pitch * MM;
                out.push(Vec2::new(x, z));
            }
        }
        out
    }

    pub fn standoff(&self) -> f32 {
        0.8 * self.package.ball * MM
    }

    pub fn outline(&self) -> PackageOutline {
        let p = &self.package;
        let body = Vec2::new(p.size.0, p.size.1) * MM;
        PackageOutline { body, span: body, height: p.height * MM, standoff: self.standoff() }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let p = self.package;
        let balls = self.balls();
        let mut part = Part::new("bga_ic", format!("IC {}, {} balls at {} mm, {}", p.name, balls.len(), p.pitch, self.marking[0]));
        let sub_m = part.material(Material::plastic(self.substrate, 0.3).clearcoat(0.5, 0.15));
        let ball_m = part.material(Material::metal(Vec3::new(0.68, 0.68, 0.66), rng.range(&(0.25..0.4))));
        let size = Vec2::new(p.size.0, p.size.1) * MM;
        let a1 = self.standoff();
        let top_sub = a1 + p.substrate * MM;
        let r = 0.5 * p.ball * MM;
        let ball = sphere(r, 10).transformed(Affine3A::from_scale(Vec3::new(1.0, 0.8, 1.0)));
        let mut solder = Shape::new();
        for b in &balls {
            solder.append_at(&ball, Affine3A::from_translation(Vec3::new(b.x, 0.8 * r, b.y)));
        }
        part.add(ball_m, &solder);
        let mark_m = part.material(laser_mark());
        let gold_m = part.material(crate::finish::gold());
        let tri = [Vec2::new(0.0, 0.0), Vec2::new(1.2 * MM, 0.0), Vec2::new(0.0, -1.2 * MM)];
        let corner = Affine3A::from_translation(Vec3::new(-0.5 * size.x + 0.35 * MM, 0.0, -0.5 * size.y + 0.35 * MM));
        if p.lid {
            part.add(sub_m, &cuboid(Vec3::new(-0.5 * size.x, a1, -0.5 * size.y), Vec3::new(0.5 * size.x, top_sub, 0.5 * size.y)));
            let lid_m = part.material(crate::finish::nickel(rng));
            let lid = 0.78 * size;
            let rr = 1.0 * MM;
            let lid_top = p.height * MM;
            part.add(
                lid_m,
                &molded_body(&[
                    (top_sub, lid, rr),
                    (top_sub + 0.35 * MM, lid, rr),
                    (top_sub + 0.45 * MM, lid - Vec2::splat(2.4 * MM), 0.6 * rr),
                    (lid_top, lid - Vec2::splat(2.8 * MM), 0.4 * rr),
                ]),
            );
            let cap_m = part.material(Material::plastic(Vec3::new(0.4, 0.3, 0.18), 0.45));
            let mut caps = Shape::new();
            let mut ends = Shape::new();
            let reach = 0.5 * (lid + 0.5 * (size - lid));
            for k in 0..rng.count(&(6..14)) {
                let along = rng.range(&(-0.35..0.35));
                let (x, z, turned) = match k % 4 {
                    0 => (along * size.x, reach.y, false),
                    1 => (along * size.x, -reach.y, false),
                    2 => (reach.x, along * size.y, true),
                    _ => (-reach.x, along * size.y, true),
                };
                let at = Affine3A::from_translation(Vec3::new(x, top_sub, z))
                    * if turned { Affine3A::from_rotation_y(FRAC_PI_2) } else { Affine3A::IDENTITY };
                caps.append_at(&cuboid(Vec3::new(-0.3, 0.0, -0.25) * MM, Vec3::new(0.3, 0.5, 0.25) * MM), at);
                for s in [-1.0f32, 1.0] {
                    ends.append_at(
                        &cuboid(Vec3::new(s * 0.3 - 0.2, 0.0, -0.26) * MM, Vec3::new(s * 0.3 + 0.2, 0.52, 0.26) * MM)
                            .transformed(Affine3A::from_translation(Vec3::new(-s * 0.1 * MM, 0.0, 0.0))),
                        at,
                    );
                }
            }
            part.add(cap_m, &caps);
            let tin_m = part.material(finish::tin(rng));
            part.add(tin_m, &ends);
            part.add(
                gold_m,
                &prism(&tri, &[], 0.0, 0.02 * MM, 0.0)
                    .transformed(corner * Affine3A::from_translation(Vec3::Y * top_sub) * Affine3A::from_rotation_x(-FRAC_PI_2)),
            );
            let th = text_height(&self.marking, lid - Vec2::splat(4.0 * MM));
            part.add(mark_m, &marking(&self.marking, th, Affine3A::from_translation(Vec3::Y * lid_top)));
            part.hull(hull::cuboid(Vec3::new(-0.5 * size.x, 0.0, -0.5 * size.y), Vec3::new(0.5 * size.x, top_sub, 0.5 * size.y)));
            part.hull(hull::cuboid(Vec3::new(-0.5 * lid.x, top_sub, -0.5 * lid.y), Vec3::new(0.5 * lid.x, lid_top, 0.5 * lid.y)));
        } else {
            part.add(sub_m, &cuboid(Vec3::new(-0.5 * size.x, a1, -0.5 * size.y), Vec3::new(0.5 * size.x, top_sub, 0.5 * size.y)));
            let cap_m = part.material(epoxy(rng));
            let top = p.height * MM;
            let cap = if self.center_cap { size - Vec2::splat(3.0 * MM) } else { size };
            if self.center_cap {
                part.add(cap_m, &package_body(cap, top_sub, top_sub + 0.01 * MM, top, 0.1 * MM));
                part.add(
                    gold_m,
                    &prism(&tri, &[], 0.0, 0.02 * MM, 0.0)
                        .transformed(corner * Affine3A::from_translation(Vec3::Y * top_sub) * Affine3A::from_rotation_x(-FRAC_PI_2)),
                );
            } else {
                part.add(
                    cap_m,
                    &cuboid(Vec3::new(-0.5 * size.x, top_sub - 0.01 * MM, -0.5 * size.y), Vec3::new(0.5 * size.x, top, 0.5 * size.y)),
                );
            }
            let dot = (0.08 * cap.min_element()).clamp(0.4 * MM, 1.0 * MM);
            let a1_mark = Vec3::new(-0.5 * cap.x + 0.8 * dot + 0.3 * MM, 0.0, -0.5 * cap.y + 0.8 * dot + 0.3 * MM);
            part.add(
                mark_m,
                &cylinder(0.5 * dot, top - 0.006 * MM, top + 0.006 * MM, 0.0, 16).transformed(Affine3A::from_translation(a1_mark)),
            );
            let th = text_height(&self.marking, cap - Vec2::new(1.0 * MM, 3.0 * dot));
            part.add(mark_m, &marking(&self.marking, th, Affine3A::from_translation(Vec3::new(0.0, top, 0.0))));
            part.hull(hull::cuboid(Vec3::new(-0.5 * size.x, 0.0, -0.5 * size.y), Vec3::new(0.5 * size.x, top_sub, 0.5 * size.y)));
            part.hull(hull::cuboid(Vec3::new(-0.5 * cap.x, top_sub, -0.5 * cap.y), Vec3::new(0.5 * cap.x, top, 0.5 * cap.y)));
        }
        part
    }
}

impl OnBoard for BgaIc {
    fn extent(&self) -> (Vec2, Vec2) {
        let h = 0.5 * Vec2::new(self.package.size.0, self.package.size.1) * MM;
        (-h, h)
    }
    fn height(&self) -> f32 {
        self.package.height * MM
    }
    fn pads(&self) -> Vec<(Vec2, Vec2)> {
        let d = 0.85 * self.package.ball * MM;
        self.balls().into_iter().map(|b| (b, Vec2::splat(d))).collect()
    }
}

pub fn bga_ic(rng: &mut Rng) -> Part {
    BgaIc::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DipRow {
    pub pins: u32,
    pub row: f32,
    pub length: f32,
    pub width: f32,
    pub thickness: f32,
}

const fn dip(pins: u32, row: f32, length: f32) -> DipRow {
    let wide = row > 10.0;
    DipRow { pins, row, length, width: if wide { 13.7 } else { 6.35 }, thickness: if wide { 3.9 } else { 3.3 } }
}

pub const DIP: [DipRow; 10] = [
    dip(8, 7.62, 9.27),
    dip(14, 7.62, 19.05),
    dip(16, 7.62, 19.3),
    dip(18, 7.62, 22.86),
    dip(20, 7.62, 26.16),
    dip(24, 7.62, 31.75),
    dip(24, 15.24, 31.75),
    dip(28, 15.24, 36.8),
    dip(32, 15.24, 41.9),
    dip(40, 15.24, 52.3),
];

#[derive(Clone, Debug)]
pub struct DipIc {
    pub package: DipRow,
    pub marking: Vec<String>,
    pub notch: bool,
}

impl DipIc {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::with(*rng.choose(&DIP), rng)
    }

    pub fn pins(pins: u32, row: f32, rng: &mut Rng) -> Self {
        let p = *DIP
            .iter()
            .find(|d| d.pins == pins && (d.row * MM - row).abs() < 0.1 * MM)
            .unwrap_or_else(|| panic!("no DIP-{pins} at {row} m"));
        Self::with(p, rng)
    }

    pub fn with(package: DipRow, rng: &mut Rng) -> Self {
        Self { package, marking: type_marking(rng, (package.length / 2.0).clamp(4.0, 12.0) as usize), notch: rng.chance(0.75) }
    }

    pub fn body_bottom(&self) -> f32 {
        0.6 * MM
    }

    pub fn body(&self) -> (Vec3, Vec3) {
        let p = &self.package;
        let h = Vec3::new(p.length, 0.0, p.width) * 0.5 * MM;
        (Vec3::new(-h.x, self.body_bottom(), -h.z), Vec3::new(h.x, self.body_bottom() + p.thickness * MM, h.z))
    }

    pub fn outline(&self) -> PackageOutline {
        let (lo, hi) = self.body();
        let p = &self.package;
        PackageOutline {
            body: Vec2::new(hi.x - lo.x, hi.z - lo.z),
            span: Vec2::new(p.length, p.row + 0.25) * MM,
            height: hi.y,
            standoff: lo.y,
        }
    }

    pub fn pin_centers(&self) -> Vec<Vec2> {
        let p = &self.package;
        let n = p.pins / 2;
        let x = |k: u32| (k as f32 - 0.5 * (n as f32 - 1.0)) * 2.54 * MM;
        let z = 0.5 * p.row * MM;
        (0..n).map(|k| Vec2::new(x(k), -z)).chain((0..n).map(|k| Vec2::new(-x(k), z))).collect()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let p = self.package;
        let mut part = Part::new("dip_ic", format!("IC DIP-{} ({} mil), {}", p.pins, (p.row / 0.0254).round(), self.marking[0]));
        let body_m = part.material(epoxy(rng));
        let lead_m = part.material(finish::tin(rng));
        let mark_m = part.material(laser_mark());
        let dimple_m = part.material(polished());
        let (lo, hi) = self.body();
        let size = Vec2::new(hi.x - lo.x, hi.z - lo.z);
        let split = lo.y + 0.45 * (hi.y - lo.y);
        let draft = 0.18 * MM;
        let notch_r = (0.12 * size.y).min(1.0 * MM);
        let ring = |y: f32, inset: f32, notch: f32| -> Vec<Vec3> {
            let h = 0.5 * size - Vec2::splat(inset);
            let mut pts = vec![Vec2::new(-h.x, -h.y), Vec2::new(h.x, -h.y), Vec2::new(h.x, h.y), Vec2::new(-h.x, h.y)];
            for k in 0..=8 {
                let a = FRAC_PI_2 - PI * k as f32 / 8.0;
                pts.push(Vec2::new(-h.x + notch * a.cos(), notch_r * a.sin()));
            }
            pts.into_iter().map(|q| Vec3::new(q.x, y, q.y)).collect()
        };
        let n = if self.notch { notch_r } else { 0.0 };
        let rows = vec![
            ring(lo.y, draft, 0.0),
            ring(split - 0.05 * MM, 0.0, 0.0),
            ring(split, 0.0, n),
            ring(hi.y - 0.1 * MM, draft, n),
            ring(hi.y, draft + 0.1 * MM, n),
        ];
        part.add(body_m, &crate::mesh::loft(&rows));
        let d1 = (0.25 * size.y).min(1.4 * MM);
        part.add(dimple_m, &dimple(d1, hi.y, Vec2::new(lo.x + d1 + 0.6 * MM, lo.z + d1 + 0.3 * MM)));
        if p.pins >= 14 {
            part.add(dimple_m, &dimple(1.8 * d1, hi.y, Vec2::new(hi.x - 1.4 * d1 - 0.6 * MM, 0.0)));
        }
        let th = text_height(&self.marking, Vec2::new(size.x - 4.0 * d1, size.y - 1.2 * MM));
        part.add(mark_m, &marking(&self.marking, th, Affine3A::from_translation(Vec3::new(0.3 * d1, hi.y, 0.0))));
        let (b1, b, c) = (if p.row > 10.0 { 1.27 } else { 1.52 } * MM, 0.46 * MM, 0.25 * MM);
        let row = 0.5 * p.row * MM;
        let upper = lead(&[Vec2::new(0.5 * size.y - 0.3 * MM, split), Vec2::new(row, split), Vec2::new(row, 0.0)], b1, c, 0.3 * MM);
        let pin = prism(
            &[
                Vec2::new(-0.5 * b, -LEAD_BELOW + 0.25 * MM),
                Vec2::new(-0.2 * b, -LEAD_BELOW),
                Vec2::new(0.2 * b, -LEAD_BELOW),
                Vec2::new(0.5 * b, -LEAD_BELOW + 0.25 * MM),
                Vec2::new(0.5 * b, 0.0),
                Vec2::new(0.5 * b1, 0.0),
                Vec2::new(0.5 * b1, 0.05 * MM),
                Vec2::new(-0.5 * b1, 0.05 * MM),
                Vec2::new(-0.5 * b1, 0.0),
                Vec2::new(-0.5 * b, 0.0),
            ],
            &[],
            row - 0.5 * c,
            row + 0.5 * c,
            0.0,
        );
        let mut leads = Shape::new();
        for c in self.pin_centers() {
            let flip = if c.y > 0.0 { Affine3A::IDENTITY } else { Affine3A::from_rotation_y(PI) };
            let x = if c.y > 0.0 { c.x } else { -c.x };
            leads.append_at(&upper, flip * Affine3A::from_translation(Vec3::X * x));
            leads.append_at(&pin, flip * Affine3A::from_translation(Vec3::X * x));
        }
        part.add(lead_m, &leads);
        part.hull(hull::cuboid(lo, hi));
        part.hull(hull::cuboid(Vec3::new(lo.x, -LEAD_BELOW, -row - 0.5 * c), Vec3::new(hi.x, lo.y, row + 0.5 * c)));
        part
    }
}

impl OnBoard for DipIc {
    fn extent(&self) -> (Vec2, Vec2) {
        let h = Vec2::new(0.5 * self.package.length, 0.5 * self.package.row + 0.4) * MM;
        (-h, h)
    }
    fn height(&self) -> f32 {
        self.body().1.y
    }
    fn holes(&self) -> Vec<(Vec2, f32)> {
        self.pin_centers().into_iter().map(|c| (c, 0.8 * MM)).collect()
    }
}

pub fn dip_ic(rng: &mut Rng) -> Part {
    DipIc::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PowerStyle {
    To220,
    To220Full,
    To247,
    To263,
    To252,
}

#[derive(Clone, Debug)]
pub struct PowerPackage {
    pub style: PowerStyle,
    pub standoff: f32,
    pub marking: Vec<String>,
}

impl PowerPackage {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = *rng.choose(&[
            PowerStyle::To220,
            PowerStyle::To220,
            PowerStyle::To220Full,
            PowerStyle::To247,
            PowerStyle::To263,
            PowerStyle::To252,
        ]);
        Self::new(style, rng)
    }

    pub fn new(style: PowerStyle, rng: &mut Rng) -> Self {
        let mut marking = type_marking(rng, 6);
        if style == PowerStyle::To252 {
            marking[0].truncate(6);
        }
        Self { style, standoff: rng.range(&(2.0..6.0)) * MM, marking }
    }

    fn through_hole(&self) -> bool {
        matches!(self.style, PowerStyle::To220 | PowerStyle::To220Full | PowerStyle::To247)
    }

    fn body_mm(&self) -> (f32, f32, f32) {
        match self.style {
            PowerStyle::To220 => (10.0, 9.0, 4.5),
            PowerStyle::To220Full => (10.2, 15.8, 4.6),
            PowerStyle::To247 => (15.9, 20.9, 5.0),
            PowerStyle::To263 => (10.0, 9.2, 4.45),
            PowerStyle::To252 => (6.6, 6.1, 2.3),
        }
    }

    fn leads(&self) -> (f32, u32) {
        match self.style {
            PowerStyle::To220 | PowerStyle::To220Full => (2.54 * MM, 3),
            PowerStyle::To247 => (5.45 * MM, 3),
            PowerStyle::To263 => (2.54 * MM, 3),
            PowerStyle::To252 => (2.285 * MM, 3),
        }
    }

    pub fn tab_face(&self) -> f32 {
        if self.through_hole() { 2.5 * MM } else { 0.0 }
    }

    pub fn tab_hole(&self) -> Option<(Vec3, f32)> {
        let s = self.standoff;
        match self.style {
            PowerStyle::To220 => Some((Vec3::new(0.0, s + 12.8 * MM, self.tab_face()), 3.7 * MM)),
            PowerStyle::To220Full => Some((Vec3::new(0.0, s + 12.7 * MM, self.tab_face()), 3.2 * MM)),
            PowerStyle::To247 => Some((Vec3::new(0.0, s + 14.75 * MM, self.tab_face()), 3.6 * MM)),
            _ => None,
        }
    }

    pub fn outline(&self) -> PackageOutline {
        let (w, h, t) = self.body_mm();
        let (lo, hi) = self.extent();
        if self.through_hole() {
            PackageOutline { body: Vec2::new(w, t) * MM, span: hi - lo, height: self.height(), standoff: self.standoff }
        } else {
            PackageOutline { body: Vec2::new(w, h) * MM, span: hi - lo, height: t * MM, standoff: 0.0 }
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let name = match self.style {
            PowerStyle::To220 => "TO-220",
            PowerStyle::To220Full => "TO-220F",
            PowerStyle::To247 => "TO-247",
            PowerStyle::To263 => "TO-263 (D²PAK)",
            PowerStyle::To252 => "TO-252 (DPAK)",
        };
        let mut part = Part::new("power_package", format!("{name}, {}", self.marking[0]));
        let body_m = part.material(epoxy(rng));
        let metal_m = part.material(if rng.chance(0.6) { finish::tin(rng) } else { crate::finish::nickel(rng) });
        let lead_m = part.material(finish::tin(rng));
        let mark_m = part.material(laser_mark());
        let (w, h, t) = self.body_mm();
        let (w, h, t) = (w * MM, h * MM, t * MM);
        let (pitch, n) = self.leads();
        if self.through_hole() {
            let s = self.standoff;
            let back = self.tab_face();
            let front = back - t;
            let tab_t = if self.style == PowerStyle::To247 { 2.0 * MM } else { 1.27 * MM };
            match self.style {
                PowerStyle::To220 => {
                    let plastic = rounded_box(Vec3::new(-0.5 * w, s, front), Vec3::new(0.5 * w, s + h, back - tab_t + 0.05 * MM), 0.3 * MM);
                    part.add(body_m, &plastic);
                    let top = s + 15.6 * MM;
                    let notch = s + h + 1.2 * MM;
                    let outline = [
                        Vec2::new(-0.5 * w, s + 0.4 * MM),
                        Vec2::new(0.5 * w, s + 0.4 * MM),
                        Vec2::new(0.5 * w, notch - 0.6 * MM),
                        Vec2::new(0.5 * w - 0.6 * MM, notch),
                        Vec2::new(0.5 * w, notch + 0.6 * MM),
                        Vec2::new(0.5 * w, top - 0.5 * MM),
                        Vec2::new(0.5 * w - 0.5 * MM, top),
                        Vec2::new(-0.5 * w + 0.5 * MM, top),
                        Vec2::new(-0.5 * w, top - 0.5 * MM),
                        Vec2::new(-0.5 * w, notch + 0.6 * MM),
                        Vec2::new(-0.5 * w + 0.6 * MM, notch),
                        Vec2::new(-0.5 * w, notch - 0.6 * MM),
                    ];
                    let (c, d) = self.tab_hole().unwrap();
                    let hole: Vec<Vec2> = circle(0.5 * d, 28).into_iter().map(|q| q + Vec2::new(c.x, c.y)).collect();
                    part.add(metal_m, &prism(&outline, &[hole], back - tab_t, back, 0.05 * MM));
                    part.hull(hull::cuboid(Vec3::new(-0.5 * w, s, front), Vec3::new(0.5 * w, top, back)));
                }
                PowerStyle::To220Full => {
                    let (c, d) = self.tab_hole().unwrap();
                    let outline = crate::mesh::rounded_rect(Vec2::new(w, h), 0.6 * MM);
                    let outline: Vec<Vec2> = outline.into_iter().map(|q| q + Vec2::new(0.0, s + 0.5 * h)).collect();
                    let hole: Vec<Vec2> = circle(0.5 * d, 28).into_iter().map(|q| q + Vec2::new(c.x, c.y)).collect();
                    part.add(body_m, &prism(&outline, &[hole], front, back, 0.25 * MM));
                    part.hull(hull::cuboid(Vec3::new(-0.5 * w, s, front), Vec3::new(0.5 * w, s + h, back)));
                }
                _ => {
                    let (c, d) = self.tab_hole().unwrap();
                    let outline = crate::mesh::rounded_rect(Vec2::new(w, h), 0.5 * MM);
                    let outline: Vec<Vec2> = outline.into_iter().map(|q| q + Vec2::new(0.0, s + 0.5 * h)).collect();
                    let hole: Vec<Vec2> = circle(0.5 * d, 28).into_iter().map(|q| q + Vec2::new(c.x, c.y)).collect();
                    part.add(body_m, &prism(&outline, std::slice::from_ref(&hole), front, back - 0.4 * MM, 0.3 * MM));
                    let plate = crate::mesh::rounded_rect(Vec2::new(w - 1.0 * MM, h - 1.5 * MM), 0.5 * MM);
                    let plate: Vec<Vec2> = plate.into_iter().map(|q| q + Vec2::new(0.0, s + 0.5 * h - 0.25 * MM)).collect();
                    let ring: Vec<Vec2> = circle(0.5 * d + 1.6 * MM, 28).into_iter().map(|q| q + Vec2::new(c.x, c.y)).collect();
                    part.add(metal_m, &prism(&plate, &[ring], back - 0.5 * MM, back, 0.05 * MM));
                    part.hull(hull::cuboid(Vec3::new(-0.5 * w, s, front), Vec3::new(0.5 * w, s + h, back)));
                }
            }
            let mark_at = face(-Vec3::Z, Vec3::Y, Vec3::new(0.0, s + 0.45 * h, front));
            let th = text_height(&self.marking, Vec2::new(0.8 * w, 0.4 * h));
            part.add(mark_m, &marking(&self.marking, th, mark_at));
            let (b, b1, c) = if self.style == PowerStyle::To247 { (1.2 * MM, 2.0 * MM, 0.6 * MM) } else { (0.8 * MM, 1.3 * MM, 0.5 * MM) };
            let shoulder = (s - 1.0 * MM).max(0.3 * MM);
            let outline = [
                Vec2::new(-0.5 * b, -LEAD_BELOW + 0.3 * MM),
                Vec2::new(-0.25 * b, -LEAD_BELOW),
                Vec2::new(0.25 * b, -LEAD_BELOW),
                Vec2::new(0.5 * b, -LEAD_BELOW + 0.3 * MM),
                Vec2::new(0.5 * b, shoulder),
                Vec2::new(0.5 * b1, shoulder + 0.4 * MM),
                Vec2::new(0.5 * b1, s + 0.5 * MM),
                Vec2::new(-0.5 * b1, s + 0.5 * MM),
                Vec2::new(-0.5 * b1, shoulder + 0.4 * MM),
                Vec2::new(-0.5 * b, shoulder),
            ];
            let one = prism(&outline, &[], -0.5 * c, 0.5 * c, 0.0);
            let mut leads = Shape::new();
            for k in 0..n {
                leads.append_at(&one, Affine3A::from_translation(Vec3::X * (k as f32 - 1.0) * pitch));
            }
            part.add(lead_m, &leads);
            part.hull(hull::cuboid(Vec3::new(-pitch - b1, -LEAD_BELOW, -0.5 * c), Vec3::new(pitch + b1, s, 0.5 * c)));
        } else {
            let (tab_w, tab_out, lead_out) =
                if self.style == PowerStyle::To263 { (8.0 * MM, 1.6 * MM, 4.6 * MM) } else { (5.3 * MM, 1.0 * MM, 2.9 * MM) };
            let total = lead_out + h + tab_out;
            let z0 = -0.5 * total + lead_out;
            let tab_t = if self.style == PowerStyle::To263 { 1.3 * MM } else { 0.5 * MM };
            part.add(
                body_m,
                &package_body(Vec2::new(w, h), tab_t - 0.05 * MM, tab_t, t, 0.15 * MM)
                    .transformed(Affine3A::from_translation(Vec3::Z * (z0 + 0.5 * h))),
            );
            let tab = [
                Vec2::new(-0.5 * tab_w, z0 + 0.6 * MM),
                Vec2::new(0.5 * tab_w, z0 + 0.6 * MM),
                Vec2::new(0.5 * tab_w, z0 + h + tab_out - 0.6 * MM),
                Vec2::new(0.5 * tab_w - 0.6 * MM, z0 + h + tab_out),
                Vec2::new(-0.5 * tab_w + 0.6 * MM, z0 + h + tab_out),
                Vec2::new(-0.5 * tab_w, z0 + h + tab_out - 0.6 * MM),
            ];
            part.add(metal_m, &crate::mesh::plate_xz(&tab, &[], 0.0, tab_t, 0.0));
            let (b, c) = (0.8 * MM, 0.5 * MM);
            let exit_y = 0.55 * tab_t + 0.3 * MM;
            let gull = gull_wing(0.0, lead_out - 0.02 * MM, exit_y, 0.45 * lead_out, b, c);
            let stub = cuboid(Vec3::new(-0.5 * b, exit_y - 0.5 * c, -0.8 * MM), Vec3::new(0.5 * b, exit_y + 0.5 * c, 0.2 * MM));
            let mut leads = Shape::new();
            let flip = Affine3A::from_translation(Vec3::Z * z0) * Affine3A::from_rotation_y(PI);
            for k in [-1.0f32, 1.0] {
                leads.append_at(&gull, flip * Affine3A::from_translation(Vec3::X * k * pitch));
            }
            leads.append_at(&stub, Affine3A::from_translation(Vec3::Z * z0));
            part.add(lead_m, &leads);
            let th = text_height(&self.marking, Vec2::new(0.8 * w, 0.6 * h));
            part.add(mark_m, &marking(&self.marking, th, Affine3A::from_translation(Vec3::new(0.0, t, z0 + 0.5 * h))));
            part.hull(hull::cuboid(Vec3::new(-0.5 * w, 0.0, -0.5 * total), Vec3::new(0.5 * w, t, 0.5 * total)));
        }
        part
    }
}

impl OnBoard for PowerPackage {
    fn extent(&self) -> (Vec2, Vec2) {
        let (w, h, t) = self.body_mm();
        if self.through_hole() {
            (Vec2::new(-0.5 * w * MM, self.tab_face() - t * MM), Vec2::new(0.5 * w * MM, self.tab_face()))
        } else {
            let (tab_out, lead_out) = if self.style == PowerStyle::To263 { (1.6, 4.6) } else { (1.0, 2.9) };
            let total = (h + tab_out + lead_out) * MM;
            (Vec2::new(-0.5 * w * MM, -0.5 * total), Vec2::new(0.5 * w * MM, 0.5 * total))
        }
    }
    fn height(&self) -> f32 {
        match self.style {
            PowerStyle::To220 => self.standoff + 15.6 * MM,
            PowerStyle::To220Full => self.standoff + 15.8 * MM,
            PowerStyle::To247 => self.standoff + 20.9 * MM,
            _ => self.body_mm().2 * MM,
        }
    }
    fn holes(&self) -> Vec<(Vec2, f32)> {
        if !self.through_hole() {
            return Vec::new();
        }
        let (pitch, n) = self.leads();
        let d = if self.style == PowerStyle::To247 { 1.8 * MM } else { 1.2 * MM };
        (0..n).map(|k| (Vec2::new((k as f32 - 1.0) * pitch, 0.0), d)).collect()
    }
}

pub fn power_package(rng: &mut Rng) -> Part {
    PowerPackage::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SmallStyle {
    Sot23(u32),
    Sot89,
    Sot223,
    Sod123,
    Sma(u32),
    To92 { spread: bool },
}

#[derive(Clone, Debug)]
pub struct SmallDiscrete {
    pub style: SmallStyle,
    pub marking: Vec<String>,
    pub standoff: f32,
}

impl SmallDiscrete {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = *rng.choose(&[
            SmallStyle::Sot23(3),
            SmallStyle::Sot23(3),
            SmallStyle::Sot23(5),
            SmallStyle::Sot23(6),
            SmallStyle::Sot89,
            SmallStyle::Sot223,
            SmallStyle::Sod123,
            SmallStyle::Sma(1),
            SmallStyle::Sma(2),
            SmallStyle::Sma(3),
            SmallStyle::To92 { spread: false },
            SmallStyle::To92 { spread: true },
        ]);
        Self::new(style, rng)
    }

    pub fn new(style: SmallStyle, rng: &mut Rng) -> Self {
        let mut marking = type_marking(rng, 4);
        let chars = match style {
            SmallStyle::Sot23(_) | SmallStyle::Sod123 => 3,
            SmallStyle::Sot89 | SmallStyle::Sma(_) => 5,
            _ => 7,
        };
        marking[0].truncate(chars);
        if !matches!(style, SmallStyle::Sot223 | SmallStyle::To92 { .. } | SmallStyle::Sma(3)) {
            marking.truncate(1);
        }
        Self { style, marking, standoff: rng.range(&(2.0..4.0)) * MM }
    }

    fn dims(&self) -> (f32, f32, f32, f32) {
        match self.style {
            SmallStyle::Sot23(3) => (2.9, 1.3, 1.0, 2.4),
            SmallStyle::Sot23(_) => (2.9, 1.6, 1.1, 2.8),
            SmallStyle::Sot89 => (4.5, 2.5, 1.5, 4.1),
            SmallStyle::Sot223 => (6.5, 3.5, 1.65, 7.0),
            SmallStyle::Sod123 => (2.7, 1.6, 1.1, 3.7),
            SmallStyle::Sma(1) => (4.3, 2.6, 2.1, 5.2),
            SmallStyle::Sma(2) => (4.4, 3.6, 2.2, 5.4),
            SmallStyle::Sma(_) => (6.9, 5.9, 2.3, 7.9),
            SmallStyle::To92 { .. } => (4.8, 3.8, 4.8, 4.8),
        }
    }

    pub fn name(&self) -> String {
        match self.style {
            SmallStyle::Sot23(3) => "SOT-23".into(),
            SmallStyle::Sot23(n) => format!("SOT-23-{n}"),
            SmallStyle::Sot89 => "SOT-89".into(),
            SmallStyle::Sot223 => "SOT-223".into(),
            SmallStyle::Sod123 => "SOD-123".into(),
            SmallStyle::Sma(1) => "SMA (DO-214AC)".into(),
            SmallStyle::Sma(2) => "SMB (DO-214AA)".into(),
            SmallStyle::Sma(_) => "SMC (DO-214AB)".into(),
            SmallStyle::To92 { .. } => "TO-92".into(),
        }
    }

    pub fn outline(&self) -> PackageOutline {
        let (l, w, h, _) = self.dims();
        let (lo, hi) = self.extent();
        if matches!(self.style, SmallStyle::To92 { .. }) {
            return PackageOutline { body: Vec2::new(l, w) * MM, span: hi - lo, height: self.height(), standoff: self.standoff };
        }
        PackageOutline { body: Vec2::new(l, w) * MM, span: hi - lo, height: h * MM, standoff: 0.05 * MM }
    }

    fn sot_leads(&self) -> Vec<(f32, bool)> {
        match self.style {
            SmallStyle::Sot23(3) => vec![(-0.95 * MM, true), (0.95 * MM, true), (0.0, false)],
            SmallStyle::Sot23(5) => vec![(-0.95 * MM, true), (0.0, true), (0.95 * MM, true), (0.95 * MM, false), (-0.95 * MM, false)],
            SmallStyle::Sot23(_) => [-0.95, 0.0, 0.95].iter().flat_map(|&x| [(x * MM, true), (x * MM, false)]).collect(),
            SmallStyle::Sot223 => vec![(-2.3 * MM, true), (0.0, true), (2.3 * MM, true), (0.0, false)],
            _ => Vec::new(),
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let mut part = Part::new("small_discrete", format!("{}, marked {}", self.name(), self.marking[0]));
        let body_m = part.material(epoxy(rng));
        let lead_m = part.material(finish::tin(rng));
        let mark_m = part.material(laser_mark());
        let (l, w, h, span) = self.dims();
        let (l, w, h, span) = (l * MM, w * MM, h * MM, span * MM);
        let mut leads = Shape::new();
        match self.style {
            SmallStyle::Sot23(_) | SmallStyle::Sot223 => {
                let standoff = if matches!(self.style, SmallStyle::Sot223) { 0.06 * MM } else { 0.05 * MM };
                let exit = standoff + 0.4 * (h - standoff);
                part.add(body_m, &package_body(Vec2::new(l, w), standoff, exit, h, 0.05 * MM));
                let (c, foot) = if matches!(self.style, SmallStyle::Sot223) { (0.25 * MM, 0.9 * MM) } else { (0.12 * MM, 0.45 * MM) };
                for (x, plus) in self.sot_leads() {
                    let b = match self.style {
                        SmallStyle::Sot223 if !plus => 3.0 * MM,
                        SmallStyle::Sot223 => 0.7 * MM,
                        SmallStyle::Sot23(3) => 0.4 * MM,
                        _ => 0.38 * MM,
                    };
                    let g = gull_wing(0.5 * w - 0.02 * MM, 0.5 * span, exit, foot, b, c);
                    let at = if !plus {
                        Affine3A::from_translation(Vec3::X * x)
                    } else {
                        Affine3A::from_rotation_y(PI) * Affine3A::from_translation(Vec3::X * -x)
                    };
                    leads.append_at(&g, at);
                }
                let th = text_height(&self.marking, Vec2::new(0.8 * l, 0.75 * w));
                part.add(mark_m, &marking(&self.marking, th, Affine3A::from_translation(Vec3::Y * h)));
                part.hull(hull::cuboid(Vec3::new(-0.5 * l, 0.0, -0.5 * span), Vec3::new(0.5 * l, h, 0.5 * span)));
            }
            SmallStyle::Sot89 => {
                let z0 = -0.5 * span + (span - w);
                let body_center = z0 + 0.5 * w - 0.5 * (span - w) + 0.4 * MM;
                part.add(
                    body_m,
                    &package_body(Vec2::new(l, w), 0.4 * MM, 0.45 * MM, h, 0.06 * MM)
                        .transformed(Affine3A::from_translation(Vec3::Z * body_center)),
                );
                let t = 0.4 * MM;
                for (x, b) in [(-1.5 * MM, 0.44 * MM), (1.5 * MM, 0.44 * MM)] {
                    leads.append(&cuboid(Vec3::new(x - 0.5 * b, 0.0, -0.5 * span), Vec3::new(x + 0.5 * b, t, body_center)));
                }
                leads.append(&cuboid(Vec3::new(-0.27 * MM, 0.0, -0.5 * span), Vec3::new(0.27 * MM, t, body_center)));
                leads.append(&cuboid(Vec3::new(-0.85 * MM, 0.0, body_center - 0.4 * w), Vec3::new(0.85 * MM, t, 0.5 * span)));
                let th = text_height(&self.marking, Vec2::new(0.8 * l, 0.7 * w));
                part.add(mark_m, &marking(&self.marking, th, Affine3A::from_translation(Vec3::new(0.0, h, body_center))));
                part.hull(hull::cuboid(Vec3::new(-0.5 * l, 0.0, -0.5 * span), Vec3::new(0.5 * l, h, 0.5 * span)));
            }
            SmallStyle::Sod123 | SmallStyle::Sma(_) => {
                let sma = matches!(self.style, SmallStyle::Sma(_));
                let standoff = 0.05 * MM;
                part.add(body_m, &package_body(Vec2::new(l, w), standoff, standoff + 0.3 * (h - standoff), h, 0.08 * MM));
                let (b, c) = if sma {
                    (
                        match self.style {
                            SmallStyle::Sma(1) => 1.4,
                            SmallStyle::Sma(2) => 2.0,
                            _ => 3.0,
                        } * MM,
                        0.2 * MM,
                    )
                } else {
                    (0.6 * MM, 0.12 * MM)
                };
                let shape = if sma {
                    let tip = 0.5 * span;
                    lead(
                        &[
                            Vec2::new(0.5 * l - 0.3 * MM, 0.5 * h),
                            Vec2::new(tip - 0.5 * c, 0.5 * h),
                            Vec2::new(tip - 0.5 * c, 0.5 * c),
                            Vec2::new(0.5 * l - 0.6 * MM, 0.5 * c),
                        ],
                        b,
                        c,
                        0.25 * MM,
                    )
                } else {
                    gull_wing(0.5 * l - 0.02 * MM, 0.5 * span, 0.45 * h, 0.5 * MM, b, c)
                };
                for s in [-1.0f32, 1.0] {
                    leads.append_at(&shape, Affine3A::from_rotation_y(s * FRAC_PI_2));
                }
                let band = part.material(super::ink(Vec3::splat(0.5)));
                let bx = -0.5 * l + 0.18 * l;
                part.add(
                    band,
                    &cuboid(Vec3::new(bx - 0.08 * l, h - 0.01 * MM, -0.42 * w), Vec3::new(bx + 0.08 * l, h + 0.008 * MM, 0.42 * w)),
                );
                let th = text_height(&self.marking, Vec2::new(0.55 * l, 0.6 * w));
                part.add(mark_m, &marking(&self.marking, th, Affine3A::from_translation(Vec3::new(0.12 * l, h, 0.0))));
                part.hull(hull::cuboid(Vec3::new(-0.5 * span, 0.0, -0.5 * w), Vec3::new(0.5 * span, h, 0.5 * w)));
            }
            SmallStyle::To92 { spread } => {
                let s = self.standoff;
                let r = 0.5 * l;
                let flat = -(w - r);
                let a0 = (flat / r).asin();
                let mut outline: Vec<Vec2> = (0..=24)
                    .map(|k| {
                        let a = a0 + (PI - 2.0 * a0) * k as f32 / 24.0;
                        Vec2::new(r * a.cos(), -r * a.sin())
                    })
                    .collect();
                outline.reverse();
                let outline: Vec<Vec2> = outline.into_iter().map(|p| Vec2::new(p.x, -p.y)).collect();
                part.add(
                    body_m,
                    &crate::mesh::plate_xz(
                        &crate::mesh::rounded(&outline, &[crate::mesh::Corner::Fillet(0.3 * MM); 25], true),
                        &[],
                        s,
                        s + h,
                        0.25 * MM,
                    ),
                );
                let th = text_height(&self.marking, Vec2::new(0.6 * l, 0.5 * h));
                part.add(mark_m, &marking(&self.marking, th, face(-Vec3::Z, Vec3::Y, Vec3::new(0.0, s + 0.55 * h, flat))));
                let (b, c) = (0.45 * MM, 0.4 * MM);
                for k in [-1.0f32, 0.0, 1.0] {
                    let x0 = k * 1.27 * MM;
                    let x1 = if spread { k * 2.54 * MM } else { x0 };
                    let path = [
                        Vec3::new(x0, s + 0.5 * MM, 0.0),
                        Vec3::new(x0, s - 1.2 * MM, 0.0),
                        Vec3::new(x1, s - 2.2 * MM, 0.0),
                        Vec3::new(x1, -LEAD_BELOW, 0.0),
                    ];
                    let sect = [
                        Vec2::new(-0.5 * c, -0.5 * b),
                        Vec2::new(0.5 * c, -0.5 * b),
                        Vec2::new(0.5 * c, 0.5 * b),
                        Vec2::new(-0.5 * c, 0.5 * b),
                    ];
                    leads.append(&crate::mesh::sweep(&path, &sect, false, true, Vec3::Z));
                }
                part.hull(hull::cuboid(Vec3::new(-r, s, flat), Vec3::new(r, s + h, r)));
                let reach = if spread { 2.54 * MM } else { 1.27 * MM } + 0.3 * MM;
                part.hull(hull::cuboid(Vec3::new(-reach, -LEAD_BELOW, -0.3 * MM), Vec3::new(reach, s, 0.3 * MM)));
            }
        }
        part.add(lead_m, &leads);
        part
    }
}

impl OnBoard for SmallDiscrete {
    fn extent(&self) -> (Vec2, Vec2) {
        let (l, w, _, span) = self.dims();
        if let SmallStyle::To92 { spread } = self.style {
            let x = (0.5 * l).max(if spread { 2.54 + 0.25 } else { 0.0 }) * MM;
            return (Vec2::new(-x, (0.5 * l - w) * MM), Vec2::new(x, 0.5 * l * MM));
        }
        let h = match self.style {
            SmallStyle::Sod123 | SmallStyle::Sma(_) => Vec2::new(span, w),
            _ => Vec2::new(l, span),
        } * 0.5
            * MM;
        (-h, h)
    }
    fn height(&self) -> f32 {
        let h = self.dims().2 * MM;
        if matches!(self.style, SmallStyle::To92 { .. }) { self.standoff + h } else { h }
    }
    fn holes(&self) -> Vec<(Vec2, f32)> {
        match self.style {
            SmallStyle::To92 { spread } => {
                let p = if spread { 2.54 } else { 1.27 } * MM;
                [-1.0, 0.0, 1.0].iter().map(|&k| (Vec2::new(k * p, 0.0), 0.8 * MM)).collect()
            }
            _ => Vec::new(),
        }
    }
}

pub fn small_discrete(rng: &mut Rng) -> Part {
    SmallDiscrete::sample(rng).build(rng)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gull_wing_feet_reach_the_span() {
        for row in GULL_WING {
            let ic = SmdIc::with(row, &mut Rng::new(1));
            let part = ic.build(&mut Rng::new(2));
            let b = part.bounds();
            assert!((b.max.z - 0.5 * row.span * MM).abs() < 0.03 * MM, "{}: {} of {}", row.name, b.max.z, 0.5 * row.span * MM);
            assert!((b.max.x - 0.5 * row.span_x * MM).abs() < 0.03 * MM, "{}: {}", row.name, b.max.x);
            assert!(b.min.y.abs() < 1e-5 && (b.max.y - row.height * MM).abs() < 0.05 * MM, "{}: {:?}", row.name, b);
            assert_eq!(ic.pads().len() as u32, 2 * (row.per_row + row.per_end));
        }
    }
}
