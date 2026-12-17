use std::f32::consts::FRAC_PI_2;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use super::optics::resample;
use super::{PANEL_CLEARANCE, PANEL_WIDTH, Port, PortKind, RackFinish, black_plastic, cavity, ear_holes, led, panel_height, print_ink};
use crate::cabling::{CableExit, Outlet};
use crate::mesh::{Corner, circle, cuboid, cylinder, loft, offset, prism, rect, rounded, rounded_box, rounded_rect, slot};
use crate::metric::MM;
use crate::{Part, finish, hull, text};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Coupler {
    C13,
    C14,
    C19,
    C20,
}

impl Coupler {
    pub fn name(self) -> &'static str {
        match self {
            Coupler::C13 => "C13",
            Coupler::C14 => "C14",
            Coupler::C19 => "C19",
            Coupler::C20 => "C20",
        }
    }

    pub fn port(self) -> PortKind {
        match self {
            Coupler::C13 => PortKind::C14,
            Coupler::C14 => PortKind::C13,
            Coupler::C19 => PortKind::C20,
            Coupler::C20 => PortKind::C19,
        }
    }

    pub fn for_port(kind: PortKind) -> Option<Coupler> {
        match kind {
            PortKind::C13 => Some(Coupler::C14),
            PortKind::C14 => Some(Coupler::C13),
            PortKind::C19 => Some(Coupler::C20),
            PortKind::C20 => Some(Coupler::C19),
            _ => None,
        }
    }

    fn small(self) -> bool {
        matches!(self, Coupler::C13 | Coupler::C14)
    }

    pub fn outline(self) -> Vec<Vec2> {
        if self.small() {
            let (w, h, c) = (12.0 * MM, 7.75 * MM, 4.0 * MM);
            rounded(
                &[
                    Vec2::new(-w, -h),
                    Vec2::new(w, -h),
                    Vec2::new(w, h - c),
                    Vec2::new(w - c, h),
                    Vec2::new(-w + c, h),
                    Vec2::new(-w, h - c),
                ],
                &[
                    Corner::Fillet(0.8 * MM),
                    Corner::Fillet(0.8 * MM),
                    Corner::Fillet(0.5 * MM),
                    Corner::Fillet(0.5 * MM),
                    Corner::Fillet(0.5 * MM),
                    Corner::Fillet(0.5 * MM),
                ],
                true,
            )
        } else {
            rounded_rect(Vec2::new(31.0, 18.0) * MM, 1.0 * MM)
        }
    }

    pub fn pins(self) -> Vec<(Vec2, Vec2)> {
        if self.small() {
            vec![
                (Vec2::new(-7.0, -1.6) * MM, Vec2::new(2.0, 4.0) * MM),
                (Vec2::new(7.0, -1.6) * MM, Vec2::new(2.0, 4.0) * MM),
                (Vec2::new(0.0, 2.4) * MM, Vec2::new(2.0, 4.0) * MM),
            ]
        } else {
            vec![
                (Vec2::new(-7.3, -2.6) * MM, Vec2::new(6.3, 1.6) * MM),
                (Vec2::new(7.3, -2.6) * MM, Vec2::new(6.3, 1.6) * MM),
                (Vec2::new(0.0, 3.6) * MM, Vec2::new(1.6, 6.3) * MM),
            ]
        }
    }
}

fn cord_color(rng: &mut Rng) -> Vec3 {
    *rng.choose(&[
        Vec3::splat(0.02),
        Vec3::splat(0.02),
        Vec3::splat(0.02),
        Vec3::new(0.55, 0.02, 0.02),
        Vec3::new(0.02, 0.12, 0.5),
        Vec3::splat(0.35),
        Vec3::splat(0.8),
        Vec3::new(0.02, 0.35, 0.06),
    ])
}

const RELIEF: f32 = 16.0 * MM;

const GLAND: f32 = 18.0 * MM;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Exit {
    Straight,
    Up,
    Down,
    Left,
    Right,
}

impl Exit {
    fn dir(self) -> Vec3 {
        match self {
            Exit::Straight => Vec3::Z,
            Exit::Up => Vec3::Y,
            Exit::Down => Vec3::NEG_Y,
            Exit::Left => Vec3::NEG_X,
            Exit::Right => Vec3::X,
        }
    }
}

#[derive(Clone, Debug)]
pub struct PowerCordEnd {
    pub coupler: Coupler,
    pub exit: Exit,
    pub locking: bool,
    pub color: Vec3,
    pub cable: f32,
}

impl PowerCordEnd {
    pub fn sample(rng: &mut Rng) -> Self {
        let coupler = *rng.choose(&[Coupler::C13, Coupler::C13, Coupler::C14, Coupler::C14, Coupler::C19, Coupler::C20]);
        Self::of(coupler, rng)
    }

    pub fn of(coupler: Coupler, rng: &mut Rng) -> Self {
        let exit = if rng.chance(0.75) { Exit::Straight } else { *rng.choose(&[Exit::Up, Exit::Down, Exit::Left, Exit::Right]) };
        let cable = if coupler.small() { rng.range(&(6.5..8.5)) } else { rng.range(&(9.0..11.0)) } * MM;
        Self { coupler, exit, locking: rng.chance(0.2), color: cord_color(rng), cable }
    }

    pub fn for_port(kind: PortKind, rng: &mut Rng) -> Option<Self> {
        Coupler::for_port(kind).map(|c| Self::of(c, rng))
    }

    fn grip(&self) -> (Vec<Vec2>, f32) {
        let core = self.coupler.outline();
        let face = if matches!(self.coupler, Coupler::C13 | Coupler::C19) { offset(&core, 2.6 * MM) } else { offset(&core, 3.0 * MM) };
        let (lo, hi) = face.iter().fold((Vec2::MAX, Vec2::MIN), |(lo, hi), p| (lo.min(*p), hi.max(*p)));
        let size = hi - lo;
        let length = if self.exit == Exit::Straight { 22.0 * MM } else { 0.5 * size.y.max(size.x) + 6.0 * MM };
        (face, length)
    }

    pub fn cable_exit(&self) -> CableExit {
        let (_, end) = self.relief();
        CableExit::new(end, self.exit.dir(), self.cable)
    }

    fn relief(&self) -> (Vec3, Vec3) {
        let (face, grip_len) = self.grip();
        let (lo, hi) = face.iter().fold((Vec2::MAX, Vec2::MIN), |(lo, hi), p| (lo.min(*p), hi.max(*p)));
        let dir = self.exit.dir();
        let start = match self.exit {
            Exit::Straight => Vec3::new(0.0, 0.0, grip_len),
            _ => {
                let reach = if dir.x != 0.0 { 0.5 * (hi.x - lo.x) } else { 0.5 * (hi.y - lo.y) };
                Vec3::new(0.0, 0.0, 0.5 * grip_len) + dir * (reach - 2.0 * MM)
            }
        };
        (start, start + dir * RELIEF)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let c = self.coupler;
        let exit = match self.exit {
            Exit::Straight => "straight",
            Exit::Up => "angled up",
            Exit::Down => "angled down",
            Exit::Left => "angled left",
            Exit::Right => "angled right",
        };
        let mut part =
            Part::new("power_cord_end", format!("IEC 60320 {} cord end, {exit}{}", c.name(), if self.locking { ", locking" } else { "" },));
        let body = part.material(finish::rubber(rng, self.color).roughness(0.5));
        let dark = part.material(cavity());
        let brass = part.material(finish::nickel(rng));
        let core = c.outline();
        let female = matches!(c, Coupler::C13 | Coupler::C19);
        let nose = 8.5 * MM;
        if female {
            let slots: Vec<Vec<Vec2>> = Coupler::for_port(c.port())
                .map_or(Vec::new(), |m| m.pins())
                .iter()
                .map(|(p, s)| rect(*p - 0.5 * *s - Vec2::splat(0.3 * MM), *p + 0.5 * *s + Vec2::splat(0.3 * MM)))
                .collect();
            part.add(body, &prism(&core, &slots, -nose, -nose + 3.0 * MM, 0.3 * MM));
            part.add(body, &prism(&core, &[], -nose + 3.0 * MM, 0.5 * MM, 0.0));
            for s in &slots {
                part.add(dark, &prism(s, &[], -nose + 2.9 * MM, -nose + 3.05 * MM, 0.0));
            }
        } else {
            let inner: Vec<Vec2> = core.iter().map(|p| *p * 1.02).collect();
            let outer = offset(&inner, 2.4 * MM);
            part.add(body, &prism(&outer, std::slice::from_ref(&inner), -nose, -MM, 0.3 * MM));
            part.add(body, &prism(&outer, &[], -MM, 0.5 * MM, 0.0));
            for (p, s) in c.pins() {
                part.add(brass, &cuboid((p - 0.5 * s).extend(-nose + 0.5 * MM), (p + 0.5 * s).extend(-MM)));
            }
        }
        let (face, grip_len) = self.grip();
        let bounds = face.iter().fold((Vec2::MAX, Vec2::MIN), |(lo, hi), p| (lo.min(*p), hi.max(*p)));
        let size = bounds.1 - bounds.0;
        let r_cord = 0.5 * self.cable;
        let dir = self.exit.dir();
        let (start, end) = self.relief();
        part.add(body, &prism(&face, &[], 0.0, grip_len, 1.2 * MM));
        for k in 0..4 {
            let z = 4.0 * MM + k as f32 * 3.5 * MM;
            if z + 1.5 * MM < grip_len {
                part.add(body, &prism(&offset(&face, 0.5 * MM), &[], z, z + 1.5 * MM, 0.3 * MM));
            }
        }
        let n = 32;
        let section = |size: Vec2, round: f32| -> Vec<Vec2> {
            let a = resample(&rounded_rect(size, 2.0 * MM), n);
            let c = circle(r_cord + 1.5 * MM, n as u32);
            a.iter().zip(&c).map(|(p, q)| p.lerp(*q, round)).collect()
        };
        let frame = match self.exit {
            Exit::Straight => Affine3A::IDENTITY,
            _ => {
                let x = Vec3::Z.cross(dir).normalize_or(Vec3::X);
                crate::mesh::basis(x, dir.cross(x), start)
            }
        };
        let relief = RELIEF;
        let base = if self.exit == Exit::Straight { size * 0.8 } else { Vec2::new(size.x.min(size.y), grip_len - 2.0 * MM) };
        let rows: Vec<Vec<Vec3>> = [(0.0, 0.0, base), (0.4, 0.4, base * 0.85), (1.0, 1.0, Vec2::splat(2.0 * r_cord + 3.0 * MM))]
            .iter()
            .map(|&(t, round, s)| section(s, round).into_iter().map(|p| frame.transform_point3(p.extend(t * relief))).collect())
            .collect();
        if self.exit == Exit::Straight {
            let rows: Vec<Vec<Vec3>> = rows.into_iter().map(|r| r.into_iter().map(|p| p + Vec3::Z * grip_len).collect()).collect();
            part.add(body, &loft(&rows));
        } else {
            part.add(body, &loft(&rows));
        }
        if self.locking {
            let color = *rng.choose(&[Vec3::new(0.6, 0.03, 0.02), Vec3::new(0.85, 0.6, 0.02)]);
            let slider = part.material(finish::molded(rng, color));
            let top = bounds.1.y;
            part.add(
                slider,
                &rounded_box(Vec3::new(-4.0 * MM, top - 0.5 * MM, 2.0 * MM), Vec3::new(4.0 * MM, top + 1.5 * MM, 14.0 * MM), 0.6 * MM),
            );
        }
        part.hull(hull::cuboid(bounds.0.extend(-nose), (bounds.1 + Vec2::Y * if self.locking { 1.5 * MM } else { 0.0 }).extend(grip_len)));
        let r = (Vec3::ONE - dir.abs()) * (r_cord + 2.0 * MM);
        part.hull(hull::cuboid(start.min(end) - r, start.max(end) + r));
        part
    }
}

pub fn power_cord_end(rng: &mut Rng) -> Part {
    let s = PowerCordEnd::sample(rng);
    let mut part = s.build(rng);
    let cord = crate::cabling::Cable::power_cord(s.cable, s.color);
    let cores = crate::cabling::power_cores(3, 0.75);
    part.outlet(Outlet::new(s.cable_exit(), cord).length(0.4..2.0).carried(0.85).mate("power_cord_end").cores(cores));
    part
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PduMount {
    Horizontal { units: u32 },
    Vertical { length: f32 },
}

#[derive(Clone, Debug)]
pub struct Pdu {
    pub mount: PduMount,
    pub c13: u32,
    pub c19: u32,
    pub breakers: u32,
    pub display: bool,
    pub finish: RackFinish,
    pub bank_colors: bool,
    pub cord: f32,
}

impl Pdu {
    pub fn sample(rng: &mut Rng) -> Self {
        if rng.chance(0.5) {
            let units = if rng.chance(0.8) { 1 } else { 2 };
            Self::horizontal(units, rng)
        } else {
            let length = rng.range(&(1.0..1.8));
            Self::vertical(length, rng)
        }
    }

    pub fn horizontal(units: u32, rng: &mut Rng) -> Self {
        let c19 = if rng.chance(0.4) { 2 } else { 0 };
        let c13 = if units == 1 { *rng.choose(&[8, 8, 10, 12]) - c19 } else { *rng.choose(&[16, 20]) };
        Self {
            mount: PduMount::Horizontal { units },
            c13,
            c19,
            breakers: rng.count(&(1..3)),
            display: rng.chance(0.6),
            finish: if rng.chance(0.85) { RackFinish::Black } else { RackFinish::Zinc },
            bank_colors: false,
            cord: rng.range(&(11.0..15.0)) * MM,
        }
    }

    pub fn vertical(length: f32, rng: &mut Rng) -> Self {
        let c19 = *rng.choose(&[0, 3, 6, 6]);
        let breakers = if length > 1.4 { 3 } else { 2 };
        let room = 0.8 * length - 0.06 - breakers as f32 * BREAKER_ROOM - c19 as f32 * 0.042;
        let c13 = ((room / 0.032).floor() as u32 / 3 * 3).clamp(12, 42);
        Self {
            mount: PduMount::Vertical { length },
            c13,
            c19,
            breakers,
            display: rng.chance(0.75),
            finish: if rng.chance(0.85) { RackFinish::Black } else { RackFinish::Gray },
            bank_colors: rng.chance(0.5),
            cord: rng.range(&(11.0..15.0)) * MM,
        }
    }

    pub fn outlets(&self) -> Vec<Port> {
        self.layout()
            .into_iter()
            .map(|(kind, c, turn)| Port { kind, at: Affine3A::from_translation(c) * Affine3A::from_rotation_z(turn) })
            .collect()
    }

    fn layout(&self) -> Vec<(PortKind, Vec3, f32)> {
        let mut out = Vec::new();
        match self.mount {
            PduMount::Horizontal { units } => {
                let rows = if units == 2 { 2 } else { 1 };
                let per_row = (self.c13 + self.c19).div_ceil(rows);
                let h = panel_height(units);
                let z = self.front_t();
                let kinds: Vec<PortKind> = (0..self.c13).map(|_| PortKind::C13).chain((0..self.c19).map(|_| PortKind::C19)).collect();
                for (row, chunk) in kinds.chunks(per_row as usize).enumerate() {
                    let y = 0.5 * PANEL_CLEARANCE + if rows == 2 { h * (0.25 + 0.5 * (1 - row) as f32) } else { 0.5 * h };
                    let mut x = 0.5 * self.width() - 12.0 * MM;
                    for &kind in chunk.iter().rev() {
                        let pitch = if kind == PortKind::C19 { 29.0 * MM } else { 26.0 * MM };
                        out.push((kind, Vec3::new(x - 0.5 * pitch, y, z), FRAC_PI_2));
                        x -= pitch;
                    }
                }
            }
            PduMount::Vertical { length } => {
                let z = self.depth();
                let (start, banks, n) = (self.bank_start(length), self.breakers.max(1), self.c13 + self.c19);
                let per_bank = n.div_ceil(banks);
                let pitch = self.outlet_pitch(length);
                let mut k = 0;
                for (kind, count) in [(PortKind::C13, self.c13), (PortKind::C19, self.c19)] {
                    for _ in 0..count {
                        let bank = k / per_bank;
                        let y = start + (bank + 1) as f32 * BREAKER_ROOM + (k as f32 + 0.5) * pitch;
                        out.push((kind, Vec3::new(0.0, y, z), 0.0));
                        k += 1;
                    }
                }
            }
        }
        out
    }

    fn width(&self) -> f32 {
        match self.mount {
            PduMount::Horizontal { .. } => 440.0 * MM,
            PduMount::Vertical { .. } => 56.0 * MM,
        }
    }

    pub fn depth(&self) -> f32 {
        match self.mount {
            PduMount::Horizontal { .. } => 150.0 * MM,
            PduMount::Vertical { .. } => 52.0 * MM,
        }
    }

    fn front_t(&self) -> f32 {
        1.5 * MM
    }

    fn cord_entry(&self) -> (Vec3, Vec3) {
        match self.mount {
            PduMount::Horizontal { units } => {
                let y = 0.5 * PANEL_CLEARANCE + 0.5 * panel_height(units);
                (Vec3::new(-0.5 * self.width() + 30.0 * MM, y, -self.depth()), Vec3::NEG_Z)
            }
            PduMount::Vertical { length } => (Vec3::new(0.0, length, 0.5 * self.depth()), Vec3::Y),
        }
    }

    pub fn cable_exit(&self) -> CableExit {
        let (at, dir) = self.cord_entry();
        CableExit::new(at + dir * GLAND, dir, self.cord)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let mount = match self.mount {
            PduMount::Horizontal { units } => format!("{units}U horizontal"),
            PduMount::Vertical { length } => format!("0U vertical {:.0} mm", length / MM),
        };
        let mut part = Part::new(
            "rack_pdu",
            format!(
                "Rack PDU {mount}, {} C13{}{}{}",
                self.c13,
                if self.c19 > 0 { format!(" + {} C19", self.c19) } else { String::new() },
                if self.display { ", metered" } else { "" },
                format_args!(", {} breaker{}", self.breakers, if self.breakers == 1 { "" } else { "s" })
            ),
        );
        let body_m = self.finish.material(rng);
        let body = part.material(body_m);
        let dark = part.material(cavity());
        let black = part.material(black_plastic(rng));
        let bank_m: Vec<usize> = if self.bank_colors {
            let colors = if rng.chance(0.5) {
                vec![Vec3::splat(0.02), Vec3::splat(0.55)]
            } else {
                vec![Vec3::new(0.5, 0.02, 0.02), Vec3::splat(0.02), Vec3::new(0.03, 0.12, 0.5)]
            };
            colors.into_iter().map(|c| part.material(finish::molded(rng, c))).collect()
        } else {
            vec![black]
        };
        let ink = part.material(print_ink(if self.finish == RackFinish::Black { Vec3::splat(0.85) } else { Vec3::splat(0.03) }));
        let layout = self.layout();
        let (face_z, recesses): (f32, Vec<Vec<Vec2>>) = {
            let z = match self.mount {
                PduMount::Horizontal { .. } => self.front_t(),
                PduMount::Vertical { .. } => self.depth(),
            };
            (z, layout.iter().map(|(kind, c, turn)| outlet_recess(*kind, *c, *turn)).collect())
        };
        let (lo, hi) = match self.mount {
            PduMount::Horizontal { units } => {
                let y0 = 0.5 * PANEL_CLEARANCE;
                (Vec3::new(-0.5 * self.width(), y0, -self.depth()), Vec3::new(0.5 * self.width(), y0 + panel_height(units), 0.0))
            }
            PduMount::Vertical { length } => {
                (Vec3::new(-0.5 * self.width(), 0.0, 0.0), Vec3::new(0.5 * self.width(), length, self.depth() - 1.5 * MM))
            }
        };
        let wall = 1.5 * MM;
        for (a, b) in [
            (lo, Vec3::new(hi.x, hi.y, lo.z + wall)),
            (lo, Vec3::new(lo.x + wall, hi.y, hi.z)),
            (Vec3::new(hi.x - wall, lo.y, lo.z), hi),
            (lo, Vec3::new(hi.x, lo.y + wall, hi.z)),
            (Vec3::new(lo.x, hi.y - wall, lo.z), hi),
        ] {
            part.add(body, &cuboid(a, b));
        }
        let face_outline = rect(Vec2::new(lo.x, lo.y), Vec2::new(hi.x, hi.y));
        let (breakers, meter) = self.controls();
        let mut holes = recesses.clone();
        holes.extend(breakers.iter().map(|c| rect(*c - Vec2::new(6.5, 9.0) * MM, *c + Vec2::new(6.5, 9.0) * MM)));
        if let Some(m) = meter {
            holes.push(rect(m - Vec2::new(14.0, 7.0) * MM, m + Vec2::new(14.0, 7.0) * MM));
        }
        let face_m = match self.mount {
            PduMount::Horizontal { .. } => body,
            PduMount::Vertical { .. } => part.material(black_plastic(rng)),
        };
        part.add(face_m, &prism(&face_outline, &holes, face_z - 1.5 * MM, face_z, 0.3 * MM));
        if let PduMount::Horizontal { units } = self.mount {
            for side in [-1.0f32, 1.0] {
                let (a, b) = (side * 0.5 * self.width(), side * 0.5 * PANEL_WIDTH);
                let ears: Vec<Vec<Vec2>> = ear_holes(units)
                    .into_iter()
                    .filter(|p| p.x * side > 0.0)
                    .map(|c| slot(c - Vec2::X * 1.8 * MM, c + Vec2::X * 1.8 * MM, 3.3 * MM, 4))
                    .collect();
                part.add(body, &prism(&rect(Vec2::new(a.min(b), lo.y), Vec2::new(a.max(b), hi.y)), &ears, 0.0, self.front_t(), 0.0));
            }
        }
        let depth_in = 10.0 * MM;
        let n_banks = self.breakers.max(1) as usize;
        let per_bank = layout.len().div_ceil(n_banks);
        for (k, ((kind, c, turn), recess)) in layout.iter().zip(&recesses).enumerate() {
            let m = bank_m[(k / per_bank) % bank_m.len()];
            let at = |p: Vec2| -> Vec2 { Vec2::from_angle(*turn).rotate(p) + Vec2::new(c.x, c.y) };
            let coupler = if *kind == PortKind::C13 { Coupler::C13 } else { Coupler::C19 };
            let core: Vec<Vec2> = coupler.outline().into_iter().map(at).collect();
            let sleeve = offset(recess, 1.2 * MM);
            part.add(m, &prism(&sleeve, std::slice::from_ref(recess), face_z - depth_in, face_z - 0.2 * MM, 0.0));
            part.add(dark, &prism(&sleeve, &[], face_z - depth_in - 0.5 * MM, face_z - depth_in, 0.0));
            let slots: Vec<Vec<Vec2>> = Coupler::for_port(*kind)
                .map_or(Vec::new(), |plug| plug.pins())
                .iter()
                .map(|(p, s)| {
                    let (a, b) = (*p - 0.5 * *s - Vec2::splat(0.3 * MM), *p + 0.5 * *s + Vec2::splat(0.3 * MM));
                    rect(a, b).into_iter().map(at).collect()
                })
                .collect();
            part.add(m, &prism(&core, &slots, face_z - 4.0 * MM, face_z - 1.0 * MM, 0.2 * MM));
            part.add(m, &prism(&core, &[], face_z - depth_in, face_z - 4.0 * MM, 0.0));
            for s in &slots {
                part.add(dark, &prism(s, &[], face_z - 4.1 * MM, face_z - 3.9 * MM, 0.0));
            }
        }
        for c in &breakers {
            let frame = rect(*c - Vec2::new(6.5, 9.0) * MM, *c + Vec2::new(6.5, 9.0) * MM);
            let inner = rect(*c - Vec2::new(5.0, 7.5) * MM, *c + Vec2::new(5.0, 7.5) * MM);
            part.add(black, &prism(&frame, std::slice::from_ref(&inner), face_z - 6.0 * MM, face_z + 0.6 * MM, 0.2 * MM));
            let rocker = rounded_box(Vec3::new(-4.8 * MM, -7.3 * MM, -3.0 * MM), Vec3::new(4.8 * MM, 7.3 * MM, 1.5 * MM), 0.8 * MM);
            part.add(
                black,
                &rocker.transformed(
                    Affine3A::from_translation(c.extend(face_z - 1.5 * MM))
                        * Affine3A::from_rotation_x(if rng.chance(0.85) { 0.15 } else { -0.15 }),
                ),
            );
            part.add(ink, &text::marking(&["I".to_string()], 2.0 * MM, face_at(Vec3::new(c.x, c.y + 3.5 * MM, face_z + 1.55 * MM))));
        }
        if let Some(m) = meter {
            let window = Material::plastic(Vec3::splat(0.01), 0.05).clearcoat(1.0, 0.02);
            let window = part.material(window);
            part.add(
                window,
                &prism(&rect(m - Vec2::new(14.0, 7.0) * MM, m + Vec2::new(14.0, 7.0) * MM), &[], face_z - 1.5 * MM, face_z - 0.2 * MM, 0.0),
            );
            let color = *rng.choose(&[Vec3::new(1.0, 0.08, 0.02), Vec3::new(0.1, 0.5, 1.0), Vec3::new(0.1, 1.0, 0.25)]);
            let digits = part.material(led(color, true));
            let reading = format!("{:.1}", rng.range(&(0.3..14.0)));
            part.add(digits, &text::marking(&[reading], 6.0 * MM, face_at(Vec3::new(m.x, m.y, face_z - 0.18 * MM))));
        }
        let gland = part.material(black_plastic(rng));
        let (at, dir) = self.cord_entry();
        let r = 0.5 * self.cord;
        part.add(gland, &cylinder(r + 3.0 * MM, 0.0, GLAND, 1.0 * MM, 24).transformed(crate::mesh::along(at, dir)));
        part.hull(hull::transformed(&hull::cylinder(r + 3.0 * MM, 0.0, GLAND), crate::mesh::along(at, dir)));
        part.hull(hull::cuboid(lo, Vec3::new(hi.x, hi.y, face_z)));
        if let PduMount::Vertical { length } = self.mount {
            let steel = part.material(finish::zinc_plated(rng));
            for y in [0.1 * length, 0.9 * length] {
                let profile = [
                    Vec2::new(0.0, -8.0 * MM),
                    Vec2::new(6.0 * MM, -8.0 * MM),
                    Vec2::new(6.0 * MM, -6.0 * MM),
                    Vec2::new(3.5 * MM, -5.0 * MM),
                    Vec2::new(3.5 * MM, 0.0),
                    Vec2::new(0.0, 0.0),
                ];
                part.add(
                    steel,
                    &crate::mesh::revolve(&profile, 24)
                        .transformed(Affine3A::from_translation(Vec3::new(0.0, y, 0.0)) * Affine3A::from_rotation_x(FRAC_PI_2)),
                );
                part.hull(hull::cuboid(Vec3::new(-6.0 * MM, y - 6.0 * MM, -8.0 * MM), Vec3::new(6.0 * MM, y + 6.0 * MM, 0.0)));
            }
        } else {
            for side in [-1.0f32, 1.0] {
                let (a, b) = (side * 0.5 * self.width(), side * 0.5 * PANEL_WIDTH);
                part.hull(hull::cuboid(Vec3::new(a.min(b), lo.y, 0.0), Vec3::new(a.max(b), hi.y, self.front_t())));
            }
        }
        part
    }

    fn controls(&self) -> (Vec<Vec2>, Option<Vec2>) {
        match self.mount {
            PduMount::Horizontal { units } => {
                let y = 0.5 * PANEL_CLEARANCE + 0.5 * panel_height(units);
                let x0 = -0.5 * self.width() + 20.0 * MM;
                let breakers: Vec<Vec2> = (0..self.breakers).map(|k| Vec2::new(x0 + k as f32 * 18.0 * MM, y)).collect();
                let meter = self.display.then(|| Vec2::new(x0 + self.breakers as f32 * 18.0 * MM + 12.0 * MM, y));
                (breakers, meter)
            }
            PduMount::Vertical { length } => {
                let meter = self.display.then(|| Vec2::new(0.0, 0.12 * length));
                let (start, banks, n) = (self.bank_start(length), self.breakers.max(1), self.c13 + self.c19);
                let per_bank = n.div_ceil(banks);
                let pitch = self.outlet_pitch(length);
                let breakers = (0..banks)
                    .map(|b| Vec2::new(0.0, start + b as f32 * BREAKER_ROOM + (b * per_bank) as f32 * pitch + 0.5 * BREAKER_ROOM))
                    .collect();
                (breakers, meter)
            }
        }
    }

    fn bank_start(&self, length: f32) -> f32 {
        0.2 * length
    }

    fn outlet_pitch(&self, length: f32) -> f32 {
        let span = length - self.bank_start(length) - 0.06 - self.breakers.max(1) as f32 * BREAKER_ROOM;
        span / (self.c13 + self.c19) as f32
    }
}

const BREAKER_ROOM: f32 = 30.0 * MM;

fn face_at(at: Vec3) -> Affine3A {
    Affine3A::from_cols(Vec3::X.into(), Vec3::Z.into(), Vec3::NEG_Y.into(), at.into())
}

fn outlet_recess(kind: PortKind, c: Vec3, turn: f32) -> Vec<Vec2> {
    let coupler = if kind == PortKind::C13 { Coupler::C13 } else { Coupler::C19 };
    let shroud: Vec<Vec2> = coupler.outline().iter().map(|p| *p * 1.02).collect();
    offset(&shroud, 2.8 * MM).into_iter().map(|p| Vec2::from_angle(turn).rotate(p) + Vec2::new(c.x, c.y)).collect()
}

pub fn rack_pdu(rng: &mut Rng) -> Part {
    Pdu::sample(rng).build(rng)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn couplers_mate() {
        for c in [Coupler::C13, Coupler::C14, Coupler::C19, Coupler::C20] {
            assert_eq!(Coupler::for_port(c.port()), Some(c));
        }
        let o = Coupler::C13.outline();
        let (lo, hi) = o.iter().fold((Vec2::MAX, Vec2::MIN), |(l, h), p| (l.min(*p), h.max(*p)));
        assert!(((hi.x - lo.x) / MM - 24.0).abs() < 0.1 && ((hi.y - lo.y) / MM - 15.5).abs() < 0.1);
    }
}
