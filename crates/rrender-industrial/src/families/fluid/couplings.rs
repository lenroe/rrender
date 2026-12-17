use std::f32::consts::PI;

use glam::{Affine3A, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::block::{block_hull, rounded_block};
use super::fittings::{FittingStud, LIGHT};
use super::lathe::{Flats, Lathe, Ribs, Thread, bands, bands_at, nut_lathe, segments, up};
use super::{Finish, NUT_TURN, Pipe, PipeThread, Port, brass_finish, hydraulic_finish, lerp, slot_on};
use crate::cabling::kinds::TubeMaterial;
use crate::cabling::{Cable, CableExit, Outlet};
use crate::families::pneumatics;
use crate::finish::{self, Grain};
use crate::mesh::{along, circle, segments_for, sweep, torus};
use crate::metric::MM;
use crate::{Joint, Part, hull};

pub(super) struct PushIn {
    pub(super) d: f32,
    pub(super) tube: f32,
    pub(super) head: f32,
    pub(super) collet: f32,
    pub(super) lip: f32,
    pub(super) protrude: f32,
}

pub(super) fn tube_exits(ports: &[Port]) -> Vec<CableExit> {
    ports.iter().filter(|p| !p.male && p.name.starts_with("tube")).map(|p| CableExit::new(p.at, p.dir, p.d)).collect()
}

pub(super) struct PushSlots {
    pub(super) body: usize,
    pub(super) collet: usize,
}

impl PushIn {
    pub(super) fn new(d_mm: f32) -> Self {
        let d = d_mm * MM;
        let tube = 0.5 * d;
        let head = tube + 2.4 * MM + 0.12 * d;
        let collet = tube + 0.9 * MM + 0.06 * d;
        let lip = (collet + 1.3 * MM + 0.06 * d).min(head - 0.5 * MM);
        Self { d, tube, head, collet, lip, protrude: 1.8 * MM + 0.1 * d }
    }

    pub(super) fn length(&self) -> f32 {
        1.3 * self.d + 6.0 * MM
    }

    pub(super) fn add(&self, part: &mut Part, s: &PushSlots, y0: f32, y1: f32, t: Affine3A) {
        let link = part.pieces[s.body].link;
        let socket = pneumatics::PushIn { collet: self.collet, lip: self.lip, protrude: self.protrude, ..pneumatics::PushIn::new(self.d) };
        let seat = 2.5 * MM + 0.15 * self.d;
        let depth = socket.depth;
        let segs = segments(self.head);
        let mut arm = Lathe::at(0.0, y0);
        arm.to(self.head, y0)
            .bevel(self.head, y1, 0.5 * MM + 0.03 * self.d)
            .to(self.collet + 0.15 * MM, y1)
            .to(self.collet + 0.15 * MM, y1 - seat)
            .to(self.tube + 0.05 * MM, y1 - seat)
            .to(self.tube + 0.05 * MM, y1 - depth)
            .to(0.65 * self.tube, y1 - depth - 0.3 * self.tube)
            .to(0.65 * self.tube, y0 + 0.2 * self.tube)
            .to(0.0, y0);
        let shape = arm.shape(segs);
        for h in bands_at(&shape, &[y0.max(y1 - self.length()), y1], t) {
            part.hull_on(link, h);
        }
        part.add(s.body, &shape.transformed(t));
        let top = y1 + self.protrude;
        part.add(s.collet, &socket.collet().shape(segs).transformed(t * up(y1)));
        part.hull_on(link, hull::transformed(&hull::cylinder(self.lip, y1, top), t));
    }
}

pub fn push_in_fitting(rng: &mut Rng) -> Part {
    let s = PushInFitting::sample(rng);
    let mut part = s.build(rng);
    tubes(&mut part, &s.tube_exits(), rng);
    part
}

pub(super) fn tubes(part: &mut Part, exits: &[CableExit], rng: &mut Rng) {
    let swivel = part.articulation.links.iter().position(|l| l == "swivel");
    let material = if rng.chance(0.75) { TubeMaterial::Pu } else { TubeMaterial::Pa };
    let color = material.color(rng);
    for exit in exits {
        let link = swivel.filter(|_| exit.dir().y.abs() < 0.5).unwrap_or(0);
        let tube = Cable::tube(exit.diameter, material, color);
        part.outlet(Outlet::new(*exit, tube).length(0.1..0.8).carried(0.35).on_link(link));
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PushInStyle {
    Male,
    Union,
    MaleElbow,
    UnionElbow,
    Tee,
    Y,
    Bulkhead,
}

impl PushInStyle {
    fn name(self) -> &'static str {
        match self {
            Self::Male => "male",
            Self::Union => "union",
            Self::MaleElbow => "male elbow",
            Self::UnionElbow => "union elbow",
            Self::Tee => "tee",
            Self::Y => "Y",
            Self::Bulkhead => "bulkhead",
        }
    }
}

#[derive(Clone, Debug)]
pub struct PushInFitting {
    pub tube: f32,
    pub style: PushInStyle,
    pub metal: Finish,
    pub body: Finish,
    pub collet: Material,
    pub stud: Option<FittingStud>,
    pub bulkhead: f32,
    pub lock_nut: f32,
    pub waist: f32,
}

impl PushInFitting {
    pub fn sample(rng: &mut Rng) -> Self {
        let tube = [4.0, 6.0, 8.0, 10.0, 12.0, 14.0, 16.0][rng.weighted_index(&[1.5, 3.0, 3.0, 2.0, 2.0, 0.4, 0.8])];
        use PushInStyle::*;
        let style = *rng.choose(&[Male, Male, Union, MaleElbow, MaleElbow, UnionElbow, Tee, Y, Bulkhead]);
        let plastic = match style {
            Male => rng.chance(0.35),
            Bulkhead => rng.chance(0.3),
            _ => rng.chance(0.65),
        };
        let metal = brass_finish(rng);
        let body = if plastic {
            let c = match rng.below(6) {
                0..=2 => Vec3::splat(rng.range(&(0.015..0.03))),
                3 => Vec3::new(0.6, 0.62, 0.62),
                4 => Vec3::new(0.75, 0.75, 0.72),
                _ => Vec3::new(0.18, 0.22, 0.28),
            };
            ("PBT", finish::molded(rng, c)).into()
        } else {
            metal.clone()
        };
        let collet_color = super::collet_color(rng);
        let collet = finish::molded(rng, collet_color);
        let stud = matches!(style, Male | MaleElbow).then(|| push_in_stud(rng, tube));
        let (bulkhead, lock_nut) = (rng.range(&(10.0..16.0)) * MM, rng.f32());
        let waist = if plastic { 0.0 } else { rng.range(&(0.0..3.0)) * MM };
        Self { tube, style, metal, body, collet, stud, bulkhead, lock_nut, waist }
    }

    pub fn new(tube: f32, style: PushInStyle, rng: &mut Rng) -> Self {
        let mut s = Self::sample(rng);
        s.tube =
            *[4.0, 6.0, 8.0, 10.0, 12.0, 14.0, 16.0].iter().min_by(|a, b| (*a - tube).abs().total_cmp(&(*b - tube).abs())).expect("a size");
        s.style = style;
        s.stud = matches!(style, PushInStyle::Male | PushInStyle::MaleElbow).then(|| push_in_stud(rng, s.tube));
        s
    }

    pub fn male(tube: f32, stud: FittingStud, rng: &mut Rng) -> Self {
        let mut s = Self::new(tube, PushInStyle::Male, rng);
        s.stud = Some(stud);
        s
    }

    pub fn height(&self) -> f32 {
        Self::male_height(self.tube, self.stud.as_ref())
    }

    pub fn male_height(tube: f32, stud: Option<&FittingStud>) -> f32 {
        let p = PushIn::new(tube);
        2.0 * stud_hex(stud, &p).1 + p.length() + p.protrude
    }

    fn stud_hex(&self, p: &PushIn) -> (f32, f32) {
        stud_hex(self.stud.as_ref(), p)
    }

    pub fn ports(&self) -> Vec<Port> {
        let p = PushIn::new(self.tube);
        let (head, out) = (p.length(), p.protrude);
        let tube = |at: Vec3, dir: Vec3| Port::tube(at, dir, p.d);
        let mut ports = Vec::new();
        match self.style {
            PushInStyle::Male | PushInStyle::MaleElbow => {
                let (_, hh) = self.stud_hex(&p);
                if self.style == PushInStyle::Male {
                    ports.push(tube(Vec3::new(0.0, self.height(), 0.0), Vec3::Y));
                } else {
                    let r = p.head * 1.04;
                    ports.push(tube(Vec3::new(r + head + out, hh + r + 0.5 * MM, 0.0), Vec3::X));
                }
                if let Some(s) = &self.stud {
                    ports.push(Port::male(Vec3::ZERO, Vec3::NEG_Y, s.name.clone(), &s.thread));
                }
            }
            PushInStyle::Union => {
                let y = head + self.waist + out;
                ports.extend([tube(Vec3::new(0.0, y, 0.0), Vec3::Y), tube(Vec3::new(0.0, -y, 0.0), Vec3::NEG_Y)]);
            }
            PushInStyle::UnionElbow | PushInStyle::Tee => {
                let y = p.head * 1.02 + head + out;
                let dirs: &[Vec3] = if self.style == PushInStyle::Tee { &[Vec3::X, Vec3::NEG_X, Vec3::Y] } else { &[Vec3::X, Vec3::Y] };
                ports.extend(dirs.iter().map(|&d| tube(d * y, d)));
            }
            PushInStyle::Y => {
                let (off, hy) = (p.head + 0.4 * MM, 0.7 * p.head + 1.5 * MM);
                for x in [-off, off] {
                    ports.push(tube(Vec3::new(x, hy + head + out, 0.0), Vec3::Y));
                }
                ports.push(tube(Vec3::new(0.0, -hy - head - out, 0.0), Vec3::NEG_Y));
            }
            PushInStyle::Bulkhead => {
                let (len, hh) = self.bulkhead_body(&p);
                ports.push(tube(Vec3::new(0.0, len + 2.0 * MM + 0.4 * p.d + out, 0.0), Vec3::Y));
                ports.push(tube(Vec3::new(0.0, -hh - head * 0.6 - out, 0.0), Vec3::NEG_Y));
                let t = self.bulkhead_thread(&p);
                ports.push(Port::male(Vec3::ZERO, Vec3::Y, format!("M{}×1", t.d / MM), &t));
            }
        }
        ports
    }

    pub fn tube_exits(&self) -> Vec<CableExit> {
        tube_exits(&self.ports())
    }

    fn bulkhead_thread(&self, p: &PushIn) -> Thread {
        Thread::metric(((2.0 * p.head + 1.0 * MM) / MM).ceil(), 1.0)
    }

    fn bulkhead_body(&self, p: &PushIn) -> (f32, f32) {
        let t = self.bulkhead_thread(p);
        (self.bulkhead + 0.4 * p.d, 0.3 * (t.d + 4.0 * MM))
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let d_mm = self.tube;
        let style = self.style.name();
        let p = PushIn::new(d_mm);
        let metal = self.metal.material.clone();
        let (body_name, body_material) = (self.body.name, self.body.material.clone());
        let mut part = Part::new("push_in_fitting", String::new());
        let slots = PushSlots { body: part.material(body_material), collet: part.material(self.collet.clone()) };
        let metal_slot = part.material(metal);
        let head_len = p.length();

        let mut stud_name = String::new();
        match style {
            "male" | "male elbow" => {
                let st = self.stud.clone().unwrap_or_else(|| push_in_stud(rng, d_mm));
                stud_name = format!(" × {}", st.name);
                let hex = st.hex.max(2.0 * p.head * 0.9);
                let hh = (0.3 * hex).max(3.0 * MM);
                let mut l = Lathe::at(0.0, 0.0);
                l.hex(hex, 0.0, hh).to(0.0, hh);
                let shape = l.shape(segments(0.6 * hex));
                part.hulls(bands(&shape, &[0.0, hh]));
                part.add(metal_slot, &shape);
                st.add(&mut part, metal_slot, hex, along(Vec3::ZERO, Vec3::NEG_Y), rng);
                if style == "male" {
                    p.add(&mut part, &slots, -0.5 * hh, hh + head_len, up(hh));
                    part.symmetry(Symmetry::cyclic(Vec3::Y, 6));
                } else {
                    let link = part.joint("swivel", Joint::revolute("swivel", 0, 0, Vec3::Y, Vec3::ZERO, -PI..PI).held());
                    let swivel = PushSlots { body: slot_on(&mut part, link, slots.body), collet: slot_on(&mut part, link, slots.collet) };
                    let r = p.head * 1.04;
                    let h = 2.0 * r + 1.0 * MM;
                    let mut b = Lathe::at(0.0, hh - 0.5 * MM);
                    b.to(r, hh - 0.5 * MM).bevel(r, hh + h, 0.35 * r).to(0.0, hh + h);
                    let shape = b.shape(segments(r));
                    for h in bands(&shape, &[hh, hh + h]) {
                        part.hull_on(link, h);
                    }
                    part.add(swivel.body, &shape);
                    p.add(&mut part, &swivel, 0.0, r + head_len, along(Vec3::new(0.0, hh + 0.5 * h, 0.0), Vec3::X));
                }
            }
            "union" => {
                let waist = self.waist;
                for t in [Affine3A::IDENTITY, along(Vec3::ZERO, Vec3::NEG_Y)] {
                    p.add(&mut part, &slots, 0.0, head_len + waist, t);
                }
                part.symmetry(Symmetry::revolution_flip(Vec3::Y, Vec3::X));
            }
            "union elbow" | "tee" => {
                let core = p.head * 1.02;
                part.add(slots.body, &rounded_block(Vec3::splat(core), 0.9 * core, 3, &[]));
                part.hull(block_hull(Vec3::splat(core), 0.9 * core, Affine3A::IDENTITY));
                let x = along(Vec3::ZERO, Vec3::X);
                if style == "tee" {
                    for t in [x, Affine3A::from_rotation_y(PI) * x, Affine3A::IDENTITY] {
                        p.add(&mut part, &slots, 0.0, core + head_len, t);
                    }
                    part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
                } else {
                    let swap = Affine3A::from_axis_angle(Vec3::new(1.0, 1.0, 0.0).normalize(), PI);
                    p.add(&mut part, &slots, 0.0, core + head_len, x);
                    p.add(&mut part, &slots, 0.0, core + head_len, swap * x);
                    part.symmetry(Symmetry { continuous: Vec::new(), discrete: vec![swap] });
                }
            }
            "Y" => {
                let off = p.head + 0.4 * MM;
                let half = Vec3::new(off + p.head, 0.7 * p.head + 1.5 * MM, p.head);
                part.add(slots.body, &rounded_block(half, 0.6 * p.head, 3, &[]));
                part.hull(block_hull(half, 0.6 * p.head, Affine3A::IDENTITY));
                for x in [-off, off] {
                    p.add(&mut part, &slots, 0.0, head_len, Affine3A::from_translation(Vec3::new(x, half.y, 0.0)));
                }
                p.add(&mut part, &slots, 0.0, head_len, along(Vec3::new(0.0, -half.y, 0.0), Vec3::NEG_Y));
                part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
            }
            _ => {
                let m = ((2.0 * p.head + 1.0 * MM) / MM).ceil();
                let thread = Thread::metric(m, 1.0);
                let hex = (m + 4.0) * MM;
                let hh = 0.3 * hex;
                let (len, _) = self.bulkhead_body(&p);
                let mut l = Lathe::at(0.0, -hh);
                l.hex(hex, -hh, 0.0).to(thread.minor(0.0) - 0.2 * thread.pitch, 0.0).male(&thread, 0.6 * MM, len).to(0.0, len);
                let shape = l.shape(segments(0.6 * hex));
                part.hulls(bands(&shape, &[-hh, 0.0, len]));
                part.add(metal_slot, &shape);
                let at = lerp(2.0..0.45 * len / MM, self.lock_nut) * MM;
                let screw = Joint::screw("lock_nut", 0, 0, Vec3::Y, Vec3::new(0.0, at, 0.0), thread.pitch, -NUT_TURN..NUT_TURN);
                let link = part.joint("lock_nut", screw);
                let slot = slot_on(&mut part, link, metal_slot);
                let nut = nut_lathe(6, hex, at, at + 0.35 * hex, 0.5 * thread.d + 0.05 * MM);
                part.add(slot, &nut.shape(segments(0.6 * hex)));
                part.hull_on(link, hull::hex_prism(hex, at, at + 0.35 * hex, 0.0));
                p.add(&mut part, &slots, len - 1.0 * MM, len + 2.0 * MM + 0.4 * p.d, Affine3A::IDENTITY);
                p.add(&mut part, &slots, hh - 1.0 * MM, hh + head_len * 0.6, along(Vec3::ZERO, Vec3::NEG_Y));
                stud_name = format!(" × M{m}×1");
                part.symmetry(Symmetry::cyclic(Vec3::Y, 6));
            }
        }
        part.name = format!("Push-in {style} {d_mm} mm{stud_name}, {body_name}");
        part
    }
}

fn stud_hex(stud: Option<&FittingStud>, p: &PushIn) -> (f32, f32) {
    let hex = stud.map_or(0.0, |s| s.hex).max(2.0 * p.head * 0.9);
    (hex, (0.3 * hex).max(3.0 * MM))
}

pub fn metric_stud(d: f32) -> FittingStud {
    match d as u32 {
        5 => FittingStud { name: "M5".into(), thread: Thread::metric(5.0, 0.8), length: 4.5 * MM, hex: 8.0 * MM, seal: true },
        6 => FittingStud { name: "M6".into(), thread: Thread::metric(6.0, 1.0), length: 5.0 * MM, hex: 9.0 * MM, seal: false },
        10 => FittingStud { name: "M10×1".into(), thread: Thread::metric(10.0, 1.0), length: 6.0 * MM, hex: 12.0 * MM, seal: false },
        _ => panic!("no push-in stud M{d}: M5, M6 or M10×1"),
    }
}

pub(super) fn push_in_stud(rng: &mut Rng, d_mm: f32) -> FittingStud {
    if d_mm <= 4.0 && rng.chance(0.35) {
        return metric_stud(if rng.chance(0.65) { 6.0 } else { 10.0 });
    }
    let i = match d_mm as u32 {
        0..=4 => rng.below(2),
        5..=6 => 1 + rng.below(2),
        7..=8 => 1 + rng.below(3),
        9..=12 => 2 + rng.below(3),
        _ => 3 + rng.below(2),
    };
    if i == 0 {
        return metric_stud(5.0);
    }
    pipe_stud(&super::PIPES[i - 1], if rng.chance(0.6) { PipeThread::G } else { PipeThread::R })
}

pub fn pipe_stud(pipe: &Pipe, kind: PipeThread) -> FittingStud {
    match kind {
        PipeThread::R => FittingStud {
            name: pipe.designation(PipeThread::R),
            thread: pipe.thread(PipeThread::R, true, 0.4 * pipe.length * MM, 1.0),
            length: pipe.length * MM * 0.85,
            hex: pipe.hex * MM,
            seal: false,
        },
        _ => FittingStud {
            name: pipe.designation(PipeThread::G),
            thread: pipe.thread(PipeThread::G, true, 0.0, 1.0),
            length: pipe.length * MM * 0.8,
            hex: pipe.hex * MM,
            seal: true,
        },
    }
}

pub type Hose = (u32, &'static str, f32, f32, (f32, f32, f32), usize);

pub const HOSES: [Hose; 7] = [
    (6, "1/4", 13.4, 15.0, (16.0, 1.5, 19.0), 1),
    (8, "5/16", 15.0, 16.6, (18.0, 1.5, 22.0), 1),
    (10, "3/8", 17.4, 19.0, (18.0, 1.5, 22.0), 2),
    (12, "1/2", 21.0, 22.2, (22.0, 1.5, 27.0), 3),
    (16, "5/8", 24.2, 25.4, (26.0, 1.5, 32.0), 3),
    (19, "3/4", 28.2, 29.3, (30.0, 2.0, 36.0), 4),
    (25, "1", 36.1, 38.1, (36.0, 2.0, 41.0), 5),
];

pub fn hose_fitting(rng: &mut Rng) -> Part {
    HoseFitting::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum HoseEnd {
    Dkol,
    Dkr,
    Agr,
}

#[derive(Clone, Debug)]
pub struct HoseFitting {
    pub size: &'static Hose,
    pub two_wire: bool,
    pub end: HoseEnd,
    pub bend: f32,
    pub finish: Finish,
    pub ferrule: Material,
    pub ferrule_scale: f32,
}

impl HoseFitting {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = &HOSES[rng.weighted_index(&[3.0, 1.5, 3.0, 3.0, 1.5, 1.2, 0.8])];
        let two_wire = rng.chance(0.4);
        let end = *rng.choose(&[HoseEnd::Dkol, HoseEnd::Dkol, HoseEnd::Dkol, HoseEnd::Dkr, HoseEnd::Agr]);
        let bend = *rng.choose(&[0.0, 0.0, 0.0, 45.0, 90.0]);
        let finish = hydraulic_finish(rng);
        let ferrule = if rng.chance(0.5) { finish.material.clone() } else { finish::zinc_plated(rng) };
        let ferrule_scale = rng.range(&(0.95..1.05));
        Self { size, two_wire, end, bend, finish, ferrule, ferrule_scale }
    }

    pub fn hose_exit(&self) -> CableExit {
        CableExit::new(Vec3::new(0.0, -self.ferrule_length(), 0.0), Vec3::NEG_Y, self.hose_od())
    }

    pub fn hose_od(&self) -> f32 {
        (if self.two_wire { self.size.3 } else { self.size.2 }) * MM
    }

    pub fn ferrule_length(&self) -> f32 {
        (22.0 * MM + self.hose_od()) * self.ferrule_scale
    }

    fn thread(&self) -> (Thread, String, f32) {
        let (nut_d, nut_p, nut_hex) = self.size.4;
        let pipe = &super::PIPES[self.size.5];
        match self.end {
            HoseEnd::Dkol => (Thread::metric(nut_d, nut_p), format!("M{nut_d}×{nut_p}"), nut_hex * MM),
            _ => (pipe.thread(PipeThread::G, self.end == HoseEnd::Agr, 0.0, 1.0), pipe.designation(PipeThread::G), pipe.hex * MM),
        }
    }

    pub fn port(&self) -> Port {
        let (t, name, hex) = self.thread();
        let neck = 0.5 * self.size.4.0 * MM * 0.6;
        let (at, dir) = if self.bend > 0.0 {
            let (r, a) = (2.4 * neck + 4.0 * MM, self.bend.to_radians());
            let dir = Vec3::new(a.sin(), a.cos(), 0.0);
            (Vec3::new(r * (1.0 - a.cos()), 2.0 * MM + r * a.sin(), 0.0) + dir * (3.0 * MM + 0.5 * neck), dir)
        } else {
            (Vec3::new(0.0, 1.5 * MM + 0.3 * neck, 0.0), Vec3::Y)
        };
        if self.end == HoseEnd::Agr {
            Port::male(at + dir * 0.45 * hex, dir, name, &t)
        } else {
            Port::female(at + dir * (0.55 * hex + 5.0 * MM), dir, name, &t)
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (dn, inch, _, _, (nut_d, nut_p, nut_hex), pipe_i) = *self.size;
        let (two, bend) = (self.two_wire, self.bend);
        let hose_r = 0.5 * self.hose_od();
        let end = match self.end {
            HoseEnd::Dkol => "DKOL",
            HoseEnd::Dkr => "DKR",
            HoseEnd::Agr => "AGR",
        };
        let (finish_name, material) = (self.finish.name, self.finish.material.clone());
        let mut part = Part::new("hose_fitting", String::new());
        let fitting = part.material(material);
        let ferrule = part.material(self.ferrule.clone());
        let rubber = part.material(finish::black_rubber(rng));

        let lf = self.ferrule_length();
        let rf = hose_r + 2.0 * MM + 0.08 * hose_r;
        let neck = 0.5 * nut_d * MM * 0.6;
        let pipe = &super::PIPES[pipe_i];
        let (thread, hex) = match end {
            "DKOL" => (Thread::metric(nut_d, nut_p), nut_hex * MM),
            _ => (pipe.thread(PipeThread::G, end == "AGR", 0.0, 1.0), pipe.hex * MM),
        };
        let segs = segments(rf.max(0.6 * hex));

        let add_fitting = |part: &mut Part, nut_name: &str, t: Affine3A| {
            let mut f = Lathe::at(hose_r + 0.1 * MM, -lf);
            f.to(rf - 0.6 * MM, -lf).round(rf, -lf + 0.6 * MM, 0.3 * MM);
            for k in 0..3 {
                let y = -lf + 2.5 * MM + 2.2 * k as f32 * MM;
                f.to(rf, y).to(rf - 0.35 * MM, y + 0.4 * MM).to(rf - 0.35 * MM, y + 0.8 * MM).to(rf, y + 1.2 * MM);
            }
            f.to(rf, -3.0 * MM)
                .round(neck + 1.5 * MM, -0.4 * MM, 1.5 * MM)
                .to(neck, 0.0)
                .to(neck, -lf + 6.0 * MM)
                .to(hose_r + 0.1 * MM, -lf + 6.0 * MM)
                .to(hose_r + 0.1 * MM, -lf)
                .flats(Flats { sides: 8, apothem: rf * 0.975, y0: -lf + 9.5 * MM, y1: -4.0 * MM, phase: PI / 8.0, reach: f32::INFINITY });
            let shape = f.shape(segs);
            part.hulls(bands_at(&shape, &[-lf, 0.0], t));
            part.add(ferrule, &shape.transformed(t));

            let at = if bend > 0.0 {
                let r = 2.4 * neck + 4.0 * MM;
                let a = f32::to_radians(bend);
                let straight = 2.0 * MM;
                let mut path = vec![Vec3::new(0.0, -6.0 * MM, 0.0), Vec3::new(0.0, straight, 0.0)];
                let steps = 16;
                for k in 1..=steps {
                    let u = a * k as f32 / steps as f32;
                    path.push(Vec3::new(r * (1.0 - u.cos()), straight + r * u.sin(), 0.0));
                }
                let dir = Vec3::new(a.sin(), a.cos(), 0.0);
                let leg = path[path.len() - 1] + dir * (3.0 * MM + 0.5 * neck);
                path.push(leg);
                part.add(fitting, &sweep(&path, &circle(neck, segments_for(neck)), false, true, Vec3::Z).transformed(t));
                for w in path.windows(2) {
                    let h = hull::transformed(&hull::cylinder(neck, 0.0, w[0].distance(w[1]).max(1e-4)), along(w[0], w[1] - w[0]));
                    part.hull(hull::transformed(&h, t));
                }
                t * along(leg, dir)
            } else {
                let n = 1.5 * MM + 0.3 * neck;
                let mut l = Lathe::at(0.0, -6.0 * MM);
                l.to(neck, -6.0 * MM).to(neck, n).to(0.0, n);
                part.add(fitting, &l.shape(segments(neck)).transformed(t));
                t * up(n)
            };
            if end == "AGR" {
                let hh = 0.45 * hex;
                let len = pipe.length * MM;
                let bore = 0.6 * thread.minor(len);
                let mut l = Lathe::at(0.0, -MM);
                l.to(neck, -MM)
                    .to(0.5 * hex * 0.95, 0.0)
                    .hex(hex, 0.0, hh)
                    .to(thread.minor(hh) - 0.2 * thread.pitch, hh)
                    .male(&thread, hh + 1.0 * MM, hh + len)
                    .to(bore + 1.5 * MM, hh + len)
                    .to(bore, hh + len - 1.5 * MM)
                    .to(bore, hh)
                    .to(0.0, hh - 0.6 * bore);
                let shape = l.shape(segments(0.6 * hex));
                part.hulls(bands_at(&shape, &[0.0, hh, hh + len], at));
                part.add(fitting, &shape.transformed(at));
            } else {
                let m = 0.55 * hex + 5.0 * MM;
                let deep = 0.35 * m;
                let t2 = Thread { gauge_y: m, taper: 0.0, ..thread };
                let mouth = Lathe::mouth(&t2, m);
                let drill = Lathe::drill(&t2, deep);
                let mut nut = Lathe::at(neck + 0.2 * MM, 0.0);
                nut.polygon(6, hex, 0.0, m, (true, true))
                    .to(mouth, m)
                    .female(&t2, m, deep, mouth)
                    .to(neck + 0.2 * MM, deep)
                    .to(neck + 0.2 * MM, 0.0);
                let swivel =
                    Joint::revolute(nut_name, 0, 0, at.transform_vector3(Vec3::Y), at.transform_point3(Vec3::ZERO), -PI..PI).held();
                let link = part.joint(nut_name, swivel);
                let slot = slot_on(part, link, fitting);
                part.add(slot, &nut.shape(segments(0.6 * hex)).transformed(at));
                part.hull_on(link, hull::transformed(&hull::hex_prism(hex, 0.0, m, 0.0), at));
                let tip = m - 1.5 * MM;
                let slope = f32::to_radians(if end == "DKOL" { 12.0 } else { 30.0 }).tan();
                let base_r = (drill - 0.4 * MM).min(neck + (tip - deep) * slope);
                let tip_r = (base_r - (tip - deep) * slope).max(0.75 * neck);
                let mut nose = Lathe::at(0.0, -MM);
                nose.to(neck, -MM)
                    .to(base_r, deep)
                    .to(tip_r, tip)
                    .bevel(0.6 * neck, tip, 0.3 * MM)
                    .to(0.6 * neck, deep)
                    .to(0.0, deep - 0.4 * neck);
                part.add(fitting, &nose.shape(segments(base_r)).transformed(at));
                if end == "DKOL" {
                    let y = deep + 0.45 * (tip - deep);
                    let r = base_r + (tip_r - base_r) * 0.45;
                    part.add(rubber, &torus(r, 0.9 * MM, segments(r), 16).transformed(at * up(y)));
                }
            }
        };
        add_fitting(&mut part, "nut", Affine3A::IDENTITY);
        if bend == 0.0 {
            part.symmetry(Symmetry::cyclic(Vec3::Y, 6));
        }
        let series = if two { "2SN" } else { "1SN" };
        let end_name = match end {
            "DKOL" => format!("DKOL M{nut_d}×{nut_p} ({}L)", LIGHT.iter().find(|s| s.1 == nut_d).map_or(0, |s| s.0 as u32)),
            "DKR" => format!("DKR {}", pipe.designation(PipeThread::G)),
            _ => format!("AGR {}", pipe.designation(PipeThread::G)),
        };
        let elbow = if bend > 0.0 { format!(" {bend}°") } else { String::new() };
        part.name = format!("EN 853 {series} DN{dn} ({inch}\") hose fitting, {end_name}{elbow}, {finish_name}");
        part
    }
}

pub fn quick_coupling(rng: &mut Rng) -> Part {
    QuickCoupling::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct QuickCoupling {
    pub standard: &'static str,
    pub pipe: &'static Pipe,
    pub half: &'static str,
    pub finish: Finish,
    pub sleeve: Material,
    pub radius_scale: f32,
    pub hex_scale: f32,
    pub coupler_scale: f32,
    pub nipple_scale: f32,
    pub grip: usize,
}

impl QuickCoupling {
    pub fn sample(rng: &mut Rng) -> Self {
        let standard = *rng.choose(&["ISO 7241-A", "ISO 7241-B", "ISO 7241-B", "ISO 16028"]);
        let pipe = Pipe::sample(rng, 1, 5);
        let half = *rng.choose(&["coupler", "coupler", "nipple", "nipple", "coupled"]);
        let finish: Finish = match rng.below(10) {
            0..=3 => ("zinc plated", finish::zinc_plated(rng)).into(),
            4..=6 => ("zinc-nickel", finish::zinc_nickel(rng, false)).into(),
            7 => ("yellow zinc", finish::yellow_zinc(rng)).into(),
            8 if standard == "ISO 7241-A" => brass_finish(rng),
            _ => ("stainless 316", finish::stainless(rng, Grain::U)).into(),
        };
        let sleeve = if rng.chance(0.6) { finish.material.clone() } else { finish::zinc_nickel(rng, false) };
        let (radius_scale, hex_scale) = (rng.range(&(0.95..1.06)), rng.range(&(1.08..1.22)));
        let (coupler_scale, nipple_scale) = (rng.range(&(0.92..1.08)), rng.range(&(0.92..1.08)));
        Self { standard, pipe, half, finish, sleeve, radius_scale, hex_scale, coupler_scale, nipple_scale, grip: rng.below(3) }
    }

    fn radius(&self) -> f32 {
        0.5 * (self.pipe.g * 1.45 + 6.0) * MM * self.radius_scale
    }

    fn stretch(&self) -> f32 {
        match self.standard {
            "ISO 16028" => 1.15,
            "ISO 7241-B" => 1.05,
            _ => 1.0,
        }
    }

    pub fn lengths(&self) -> (f32, f32) {
        let rs = self.radius();
        (4.0 * rs * self.stretch() * self.coupler_scale, 2.8 * rs * self.stretch() * self.nipple_scale)
    }

    pub fn ports(&self) -> Vec<Port> {
        let t = self.pipe.thread(PipeThread::G, false, 0.0, -1.0);
        let name = self.pipe.designation(PipeThread::G);
        let mut ports = vec![Port::female(Vec3::ZERO, Vec3::NEG_Y, name.clone(), &t)];
        if self.half == "coupled" {
            let (c, n) = self.lengths();
            let hh = 0.42 * (self.pipe.hex * self.hex_scale).round() * MM;
            ports.push(Port::female(Vec3::new(0.0, c + n - 0.6 * (n - hh), 0.0), Vec3::Y, name, &t));
        }
        ports
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (standard, pipe, half) = (self.standard, self.pipe, self.half);
        let flat = standard == "ISO 16028";
        let finish_name = self.finish.name;
        let mut part =
            Part::new("quick_coupling", format!("{standard} {} {half} {}, {finish_name}", pipe.name, pipe.designation(PipeThread::G)));
        let body = part.material(self.finish.material.clone());
        let sleeve = part.material(self.sleeve.clone());
        let valve = part.material(finish::machined_steel(rng, Grain::U));
        let rubber = part.material(finish::black_rubber(rng));

        let rs = self.radius();
        let s = (pipe.hex * self.hex_scale).round() * MM;
        let hh = 0.42 * s;
        let thread = pipe.thread(PipeThread::G, false, 0.0, -1.0);
        let mouth = Lathe::mouth(&thread, 0.0);
        let deep = pipe.length * MM;
        let (coupler_len, nipple_len) = self.lengths();
        let grip = self.grip;
        let segs = 144;
        let face = 0.48 * rs;

        let coupler = |part: &mut Part, t: Affine3A| {
            let len = coupler_len;
            let ys = hh + 0.25 * len;
            let rb = 0.78 * rs;
            let mut l = Lathe::at(mouth, 0.0);
            l.hex(s, 0.0, hh).to(rb, hh).round(rb, ys - 1.0 * MM, 0.6 * MM).to(rs - 1.2 * MM, ys - 1.0 * MM).round(rs, ys, 0.6 * MM);
            match grip {
                0 => {
                    l.ribs(Ribs {
                        ridges: 36,
                        depth: 0.5 * MM,
                        y0: ys + 0.2 * (len - ys),
                        y1: ys + 0.55 * (len - ys),
                        from: rs - 0.1 * MM,
                    });
                }
                1 => {
                    for k in 0..3 {
                        let y = ys + (0.25 + 0.12 * k as f32) * (len - ys);
                        l.to(rs, y)
                            .round(rs - 0.8 * MM, y + 0.8 * MM, 0.3 * MM)
                            .round(rs - 0.8 * MM, y + 2.2 * MM, 0.3 * MM)
                            .to(rs, y + 3.0 * MM);
                    }
                }
                _ => {}
            }
            l.round(rs, len, 1.2 * MM);
            if flat {
                let r1 = 0.85 * rs;
                l.to(r1, len)
                    .to(r1, len - 0.4 * MM)
                    .to(face + 0.3 * MM, len - 0.4 * MM)
                    .to(face + 0.3 * MM, len - 2.0 * MM)
                    .to(0.0, len - 2.0 * MM);
                let mut v = Lathe::at(0.0, len - 4.0 * MM);
                v.to(face, len - 4.0 * MM).bevel(face, len - 0.15 * MM, 0.4 * MM).to(0.0, len - 0.15 * MM);
                part.add(valve, &v.shape(segs).transformed(t));
                part.add(rubber, &torus(face + 0.3 * MM, 0.3 * MM, segs, 12).transformed(t * up(len - 1.0 * MM)));
            } else {
                let front = 0.5 * rs + 0.3 * MM;
                let cavity = 0.7 * len;
                l.bevel(front, len, 0.8 * MM).to(front, cavity).to(0.0, cavity);
                let mut v = Lathe::at(0.0, cavity - 1.0 * MM);
                v.to(0.55 * front, cavity - 1.0 * MM)
                    .round(0.55 * front, cavity + 3.0 * MM, 1.0 * MM)
                    .round(0.2 * front, cavity + 3.0 * MM + 0.5 * front, 1.5 * MM)
                    .to(0.0, cavity + 3.0 * MM + 0.5 * front);
                part.add(valve, &v.shape(segs).transformed(t));
            }
            l.to(0.0, deep + 2.0 * MM).to(Lathe::drill(&thread, deep), deep).female(&thread, 0.0, deep, mouth);
            let shape = l.shape(segs);
            part.hulls(bands_at(&shape, &[0.0, hh, ys, len], t));
            part.add(sleeve, &shape.transformed(t));
        };
        let nipple = |part: &mut Part, t: Affine3A, link: usize| {
            let (body, valve) = if link > 0 { (slot_on(part, link, body), slot_on(part, link, valve)) } else { (body, valve) };
            let len = nipple_len;
            let rp = if flat { 0.62 * rs } else { 0.5 * rs };
            let groove = hh + 0.45 * (len - hh);
            let mut l = Lathe::at(mouth, 0.0);
            l.hex(s * 0.92, 0.0, hh).to(rp * 0.95, hh).round(rp, hh + 1.5 * MM, 0.5 * MM);
            l.round(rp, groove - 2.0 * MM, 0.4 * MM)
                .round(rp - 1.0 * MM, groove - 0.8 * MM, 0.5 * MM)
                .round(rp - 1.0 * MM, groove + 0.8 * MM, 0.5 * MM)
                .round(rp, groove + 2.0 * MM, 0.4 * MM);
            if flat {
                l.bevel(rp, len, 1.0 * MM).to(face + 0.3 * MM, len).to(face + 0.3 * MM, len - 2.0 * MM).to(0.0, len - 2.0 * MM);
                let mut v = Lathe::at(0.0, len - 4.0 * MM);
                v.to(face, len - 4.0 * MM).bevel(face, len - 0.1 * MM, 0.4 * MM).to(0.0, len - 0.1 * MM);
                part.add(valve, &v.shape(segs).transformed(t));
            } else {
                let nose = 0.62 * rp;
                let bore = 0.42 * rp;
                l.round(rp, len - 0.25 * (len - hh), 1.0 * MM)
                    .bevel(nose, len - 0.12 * (len - hh), 0.6 * MM)
                    .bevel(nose, len, 0.5 * MM)
                    .to(bore, len)
                    .to(bore, len - 5.0 * MM)
                    .to(0.0, len - 5.0 * MM);
                let mut v = Lathe::at(0.0, len - 6.0 * MM);
                v.to(0.7 * bore, len - 6.0 * MM)
                    .round(0.7 * bore, len - 2.5 * MM, 0.5 * MM)
                    .round(0.3 * bore, len - 1.2 * MM, 0.8 * MM)
                    .to(0.0, len - 1.2 * MM);
                part.add(valve, &v.shape(segs).transformed(t));
            }
            l.to(0.0, deep + 2.0 * MM).to(Lathe::drill(&thread, deep), deep).female(&thread, 0.0, deep, mouth);
            let shape = l.shape(segs);
            for h in bands_at(&shape, &[0.0, hh, len], t) {
                part.hull_on(link, h);
            }
            part.add(body, &shape.transformed(t));
        };
        match half {
            "coupler" => coupler(&mut part, Affine3A::IDENTITY),
            "nipple" => nipple(&mut part, Affine3A::IDENTITY, 0),
            _ => {
                coupler(&mut part, Affine3A::IDENTITY);
                let insert = 0.6 * (nipple_len - hh);
                let link = part.joint("nipple", Joint::revolute("coupled", 0, 0, Vec3::Y, Vec3::ZERO, -PI..PI));
                nipple(&mut part, along(Vec3::new(0.0, coupler_len + nipple_len - insert, 0.0), Vec3::NEG_Y), link);
            }
        }
        part.symmetry(Symmetry::cyclic(Vec3::Y, 6));
        part
    }
}
