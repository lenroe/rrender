use std::f32::consts::{FRAC_1_SQRT_2, PI};

use glam::{Affine3A, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::block::{block_hull, rounded_block};
use super::lathe::{Flats, Lathe, Thread, bands, bands_at, nut_lathe, segments, up};
use super::{Finish, NUT_TURN, PIPES, Pipe, PipeThread, Port, brass_finish, hydraulic_finish, lerp, slot_on};
use crate::finish::{self, Grain};
use crate::mesh::{along, segments_for, sphere, tube};
use crate::metric::MM;
use crate::{Joint, Part, hull};

pub(super) const LIGHT: [(f32, f32, f32, f32); 10] = [
    (6.0, 12.0, 1.5, 14.0),
    (8.0, 14.0, 1.5, 17.0),
    (10.0, 16.0, 1.5, 19.0),
    (12.0, 18.0, 1.5, 22.0),
    (15.0, 22.0, 1.5, 27.0),
    (18.0, 26.0, 1.5, 32.0),
    (22.0, 30.0, 2.0, 36.0),
    (28.0, 36.0, 2.0, 41.0),
    (35.0, 45.0, 2.0, 50.0),
    (42.0, 52.0, 2.0, 60.0),
];
const HEAVY: [(f32, f32, f32, f32); 10] = [
    (6.0, 14.0, 1.5, 17.0),
    (8.0, 16.0, 1.5, 19.0),
    (10.0, 18.0, 1.5, 22.0),
    (12.0, 20.0, 1.5, 24.0),
    (14.0, 22.0, 1.5, 27.0),
    (16.0, 24.0, 1.5, 30.0),
    (20.0, 30.0, 2.0, 36.0),
    (25.0, 36.0, 2.0, 46.0),
    (30.0, 42.0, 2.0, 50.0),
    (38.0, 52.0, 2.0, 60.0),
];

struct TubeEnd {
    tube: f32,
    thread: Thread,
    hex: f32,
    height: f32,
    gap: f32,
    stub: Option<f32>,
}

struct Slots {
    body: usize,
    nut: usize,
    ring: usize,
    tube: usize,
}

fn tube_end(part: &mut Part, s: &Slots, e: &TubeEnd, name: &str, spigot: f32, into: f32, t: Affine3A) {
    let p = e.thread.pitch;
    let (tr, g, m) = (e.tube, spigot - 0.55 * e.height, e.height);
    let cone_r = tr * 1.08 + 0.6 * MM;
    let cone_depth = (cone_r - tr) / 12f32.to_radians().tan();
    let stop = spigot - cone_depth - 1.5 * MM;
    let bore = tr * 0.7;
    let segs = segments(0.6 * e.hex);
    let mut body = Lathe::at(0.0, -into);
    body.to(e.thread.minor(0.0) - 0.2 * p, -into)
        .male(&e.thread, 0.0, spigot)
        .to(cone_r, spigot)
        .to(tr, spigot - cone_depth)
        .to(tr, stop)
        .to(bore, stop)
        .to(bore, -0.5 * into)
        .to(0.0, -0.5 * into - 0.6 * bore);
    part.add(s.body, &body.shape(segs).transformed(t));

    let (axis, origin) = (t.transform_vector3(Vec3::Y), t.transform_point3(Vec3::new(0.0, g, 0.0)));
    let link = part.joint(name, Joint::screw(name, 0, 0, axis, origin, e.thread.pitch, -NUT_TURN..NUT_TURN));
    let (nut_slot, ring_slot) = (slot_on(part, link, s.nut), slot_on(part, link, s.ring));
    let front = 0.5 * e.thread.d + 0.1 * MM;
    let back = tr + 0.25 * MM;
    let hex_top = g + 0.8 * m;
    let ring_y = g + 0.78 * m;
    let face = 0.5 * e.hex * 0.95;
    let mut nut = Lathe::at(front, g);
    nut.polygon(6, e.hex, g, hex_top, (true, true))
        .round(back + 0.45 * (face - back), g + m, 0.4 * MM)
        .bevel(back, g + m, 0.25 * MM)
        .to(back, ring_y)
        .to(front, ring_y)
        .to(front, g);
    part.add(nut_slot, &nut.shape(segs).transformed(t));

    let mut ring = Lathe::at(tr, ring_y - 0.2 * m);
    ring.to(back, ring_y - 0.2 * m).to(back, ring_y).bevel(tr, ring_y, 0.3 * MM).to(tr, ring_y - 0.2 * m);
    part.add(ring_slot, &ring.shape(segs).transformed(t));

    part.hull_on(link, hull::transformed(&hull::hex_prism(e.hex, g, g + 0.8 * m, 0.0), t));
    part.hull_on(link, hull::transformed(&hull::cylinder(0.5 * e.hex * 0.95, g + 0.8 * m, g + m), t));
    part.hull(hull::transformed(&hull::cylinder(0.5 * e.thread.d, 0.0, g), t));
    if let Some(stub) = e.stub {
        let wall = (0.12 * tr).max(0.8 * MM);
        part.add(s.tube, &tube(tr - wall, tr - 0.01 * MM, stop + 0.2 * MM, g + m + stub, 0.15 * MM, segments_for(tr)).transformed(t));
        part.hull(hull::transformed(&hull::cylinder(tr, g + m, g + m + stub), t));
    }
}

pub fn compression_fitting(rng: &mut Rng) -> Part {
    CompressionFitting::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CompressionStyle {
    Union,
    Stud,
    Elbow,
    StudElbow,
    Tee,
    Bulkhead,
}

impl CompressionStyle {
    pub fn code(self) -> &'static str {
        match self {
            Self::Union => "G",
            Self::Stud => "GE",
            Self::Elbow => "W",
            Self::StudElbow => "WE",
            Self::Tee => "T",
            Self::Bulkhead => "SV",
        }
    }

    fn has_stud(self) -> bool {
        matches!(self, Self::Stud | Self::StudElbow)
    }
}

#[derive(Clone, Debug)]
pub struct CompressionFitting {
    pub heavy: bool,
    pub tube: f32,
    pub style: CompressionStyle,
    pub finish: Finish,
    pub stub: Option<f32>,
    pub nut_scale: f32,
    pub gap: f32,
    pub stud: Option<FittingStud>,
    pub block: f32,
    pub neck: f32,
    pub panel: f32,
}

impl CompressionFitting {
    pub fn sample(rng: &mut Rng) -> Self {
        let heavy = rng.chance(0.35);
        let i = rng.weighted_index(&[2.0, 2.5, 3.0, 3.0, 2.5, 2.0, 1.2, 0.8, 0.4, 0.3]);
        let tube = if heavy { HEAVY[i].0 } else { LIGHT[i].0 };
        use CompressionStyle::*;
        let style = *rng.choose(&[Union, Stud, Stud, Stud, Elbow, Elbow, StudElbow, Tee, Tee, Bulkhead]);
        let finish = hydraulic_finish(rng);
        let stub = rng.chance(0.3).then(|| rng.range(&(0.4..1.5)) * tube * MM + 4.0 * MM);
        let (nut_scale, gap) = (rng.range(&(0.96..1.04)), rng.range(&(1.0..2.5)));
        let stud = style.has_stud().then(|| stud_end(rng, tube));
        let (block, neck, panel) = (rng.range(&(0.92..1.02)), rng.range(&(0.0..0.12)), rng.range(&(2.0..10.0)) * MM);
        Self { heavy, tube, style, finish, stub, nut_scale, gap, stud, block, neck, panel }
    }

    pub fn new(heavy: bool, tube: f32, style: CompressionStyle, rng: &mut Rng) -> Self {
        let mut s = Self::sample(rng);
        s.heavy = heavy;
        s.tube = s.nearest(tube);
        s.style = style;
        s.stud = style.has_stud().then(|| stud_end(rng, s.tube));
        s
    }

    fn nearest(&self, tube: f32) -> f32 {
        let table = if self.heavy { &HEAVY } else { &LIGHT };
        table.iter().min_by(|a, b| (a.0 - tube).abs().total_cmp(&(b.0 - tube).abs())).expect("a size").0
    }

    fn row(&self) -> (f32, f32, f32, f32) {
        let table = if self.heavy { &HEAVY } else { &LIGHT };
        let od = self.nearest(self.tube);
        *table.iter().find(|r| r.0 == od).expect("a size")
    }

    pub fn ports(&self) -> Vec<Port> {
        let (od, _, pitch, hex) = self.row();
        let height = (0.55 * hex + if self.heavy { 6.0 } else { 4.0 }) * MM * self.nut_scale;
        let spigot = pitch * MM * self.gap + 0.55 * height;
        let out = spigot + 0.45 * height;
        let tube = |face: Vec3, dir: Vec3| Port::tube(face + dir * out, dir, od * MM);
        let mut ports = Vec::new();
        let stud = self.stud.as_ref().filter(|_| self.style.has_stud());
        let stud_port = |at: Vec3| stud.map(|s| Port::male(at, Vec3::NEG_Y, s.name.clone(), &s.thread));
        match self.style {
            CompressionStyle::Union | CompressionStyle::Stud | CompressionStyle::Bulkhead => {
                let body_hex = match self.style {
                    CompressionStyle::Stud => stud.map_or(0.0, |s| s.hex).max(hex * MM),
                    CompressionStyle::Bulkhead => (hex * MM * 1.18 / MM).round() * MM,
                    _ => hex * MM,
                };
                let hh = 0.5 * body_hex * if self.style == CompressionStyle::Bulkhead { 0.36 } else { 0.42 };
                let reach = if self.style == CompressionStyle::Bulkhead { self.panel + 0.6 * height + pitch * MM * self.gap } else { 0.0 };
                ports.push(tube(Vec3::new(0.0, hh + reach, 0.0), Vec3::Y));
                if self.style == CompressionStyle::Union {
                    ports.push(tube(Vec3::new(0.0, -hh, 0.0), Vec3::NEG_Y));
                }
                ports.extend(stud_port(Vec3::new(0.0, -hh, 0.0)));
            }
            _ => {
                let a = 0.5 * hex * MM * self.block;
                let face = a * (1.0 + self.neck);
                let dirs: &[Vec3] = match self.style {
                    CompressionStyle::Elbow => &[Vec3::X, Vec3::Y],
                    CompressionStyle::StudElbow => &[Vec3::X],
                    _ => &[Vec3::X, Vec3::NEG_X, Vec3::Y],
                };
                ports.extend(dirs.iter().map(|&d| tube(d * face, d)));
                ports.extend(stud_port(Vec3::new(0.0, -a, 0.0)));
            }
        }
        ports
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let heavy = self.heavy;
        let (tube_od, d, pitch, hex) = self.row();
        let series = if heavy { "S" } else { "L" };
        let style = self.style.code();
        let (finish_name, material) = (self.finish.name, self.finish.material.clone());
        let stub = self.stub;
        let height = (0.55 * hex + if heavy { 6.0 } else { 4.0 }) * MM * self.nut_scale;
        let end =
            TubeEnd { tube: 0.5 * tube_od * MM, thread: Thread::metric(d, pitch), hex: hex * MM, height, gap: pitch * MM * self.gap, stub };
        let stud = |rng: &mut Rng| self.stud.clone().unwrap_or_else(|| stud_end(rng, tube_od));
        let mut slots = Slots { body: 0, nut: 0, ring: 0, tube: 0 };
        let mut part = Part::new("compression_fitting", String::new());
        slots.body = part.material(material.clone());
        slots.nut = part.material(material);
        slots.ring = part.material(if rng.chance(0.5) { finish::zinc_plated(rng) } else { finish::zinc_nickel(rng, false) });
        slots.tube = part.material(if rng.chance(0.6) { finish::machined_steel(rng, Grain::V) } else { finish::stainless(rng, Grain::V) });
        let spigot = end.gap + 0.55 * end.height;
        let mut stud_name = String::new();

        match style {
            "G" | "GE" | "SV" => {
                let stud = (style == "GE").then(|| stud(rng));
                let body_hex = match (&stud, style) {
                    (Some(st), _) => st.hex.max(end.hex),
                    (None, "SV") => (end.hex * 1.18 / MM).round() * MM,
                    _ => end.hex,
                };
                let hh = 0.5 * body_hex * if style == "SV" { 0.36 } else { 0.42 };
                let mut body = Lathe::at(0.0, -hh);
                body.hex(body_hex, -hh, hh).to(0.0, hh);
                part.add(slots.body, &body.shape(segments(0.6 * body_hex)));
                part.hull(hull::hex_prism(body_hex, -hh, hh, 0.0));
                if style == "SV" {
                    let panel = self.panel;
                    let lock_h = 0.6 * end.height;
                    let reach = panel + lock_h + spigot + end.gap;
                    let screw =
                        Joint::screw("lock_nut", 0, 0, Vec3::Y, Vec3::new(0.0, hh + panel, 0.0), end.thread.pitch, -NUT_TURN..NUT_TURN);
                    let link = part.joint("lock_nut", screw);
                    let slot = slot_on(&mut part, link, slots.nut);
                    let lock = nut_lathe(6, end.hex, hh + panel, hh + panel + lock_h, 0.5 * end.thread.d + 0.05 * MM);
                    part.add(slot, &lock.shape(segments(0.6 * end.hex)));
                    part.hull_on(link, hull::hex_prism(end.hex, hh + panel, hh + panel + lock_h, 0.0));
                    tube_end(&mut part, &slots, &end, "nut", reach, 0.5 * hh, up(hh));
                } else {
                    tube_end(&mut part, &slots, &end, if style == "G" { "nut_a" } else { "nut" }, spigot, hh, up(hh));
                }
                match stud {
                    Some(st) => {
                        stud_name = st.name.clone();
                        st.add(&mut part, slots.body, body_hex, along(Vec3::new(0.0, -hh, 0.0), Vec3::NEG_Y), rng);
                        part.symmetry(Symmetry::cyclic(Vec3::Y, 6));
                    }
                    None => {
                        tube_end(&mut part, &slots, &end, "nut_b", spigot, hh, along(Vec3::new(0.0, -hh, 0.0), Vec3::NEG_Y));
                        if style == "G" {
                            part.symmetry(Symmetry::dihedral(Vec3::Y, 6, Vec3::X));
                        } else {
                            part.symmetry(Symmetry::cyclic(Vec3::Y, 6));
                        }
                    }
                }
            }
            _ => {
                let a = 0.5 * end.hex * self.block;
                let half = Vec3::splat(a);
                part.add(slots.body, &rounded_block(half, 0.22 * a, 3, &[]));
                part.hull(block_hull(half, 0.22 * a, Affine3A::IDENTITY));
                let neck = self.neck * a;
                let branch = |dir: Vec3| along(dir * (a + neck), dir);
                let necked = |part: &mut Part, dir: Vec3| {
                    if neck > 0.0 {
                        let r = 0.5 * end.thread.d * 0.92;
                        let mut l = Lathe::at(0.0, -a);
                        l.to(r, -a).bevel(r, neck, 0.2 * MM).to(0.0, neck);
                        part.add(slots.body, &l.shape(segments(r)).transformed(along(dir * a, dir)));
                    }
                };
                match style {
                    "W" | "WE" => {
                        necked(&mut part, Vec3::X);
                        tube_end(&mut part, &slots, &end, if style == "W" { "nut_a" } else { "nut" }, spigot, a, branch(Vec3::X));
                        if style == "WE" {
                            let st = stud(rng);
                            stud_name = st.name.clone();
                            st.add(&mut part, slots.body, 2.0 * a, along(Vec3::new(0.0, -a, 0.0), Vec3::NEG_Y), rng);
                        } else {
                            let swap = Affine3A::from_axis_angle(Vec3::new(1.0, 1.0, 0.0).normalize(), PI);
                            necked(&mut part, Vec3::Y);
                            tube_end(&mut part, &slots, &end, "nut_b", spigot, a, swap * branch(Vec3::X));
                            part.symmetry(Symmetry { continuous: Vec::new(), discrete: vec![swap] });
                        }
                    }
                    _ => {
                        let turn = Affine3A::from_rotation_y(PI);
                        for (name, t) in [("nut_a", branch(Vec3::X)), ("nut_b", turn * branch(Vec3::X)), ("nut_c", branch(Vec3::Y))] {
                            tube_end(&mut part, &slots, &end, name, spigot, a, t);
                        }
                        for dir in [Vec3::X, Vec3::NEG_X, Vec3::Y] {
                            necked(&mut part, dir);
                        }
                        part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
                    }
                }
            }
        }
        let stud_name = if stud_name.is_empty() { String::new() } else { format!(" {stud_name}") };
        part.name = format!("ISO 8434-1 {style} {}{series}{stud_name}, {finish_name}", tube_od as u32);
        part
    }
}

#[derive(Clone, Debug)]
pub struct FittingStud {
    pub name: String,
    pub thread: Thread,
    pub length: f32,
    pub hex: f32,
    pub seal: bool,
}

fn stud_end(rng: &mut Rng, tube_od: f32) -> FittingStud {
    let i = match tube_od as u32 {
        0..=6 => 0,
        7..=10 => 1,
        11..=14 => 2,
        15..=20 => 3,
        21..=22 => 4,
        23..=28 => 5,
        29..=35 => 6,
        _ => 7,
    };
    let pipe = &super::PIPES[i];
    let metric = [(10.0, 1.0), (12.0, 1.5), (16.0, 1.5), (18.0, 1.5), (22.0, 1.5), (27.0, 2.0), (33.0, 2.0), (42.0, 2.0)][i];
    let length = (pipe.length + 1.0) * MM;
    match rng.below(10) {
        0..=5 => {
            let seal = rng.chance(0.7);
            let thread = pipe.thread(PipeThread::G, true, 0.0, 1.0);
            FittingStud {
                name: format!("{}{}", pipe.designation(PipeThread::G), if seal { " ED" } else { "" }),
                thread,
                length,
                hex: pipe.hex * MM,
                seal,
            }
        }
        6..=8 => {
            let seal = rng.chance(0.6);
            let thread = Thread::metric(metric.0, metric.1);
            FittingStud {
                name: format!("M{}×{}{}", metric.0, metric.1, if seal { " ED" } else { "" }),
                thread,
                length,
                hex: (metric.0 + 4.0) * MM,
                seal,
            }
        }
        _ => FittingStud {
            name: pipe.designation(PipeThread::R),
            thread: pipe.thread(PipeThread::R, true, 0.5 * pipe.length * MM, 1.0),
            length: pipe.length * MM,
            hex: pipe.hex * MM,
            seal: false,
        },
    }
}

impl FittingStud {
    pub(super) fn add(&self, part: &mut Part, slot: usize, body: f32, t: Affine3A, rng: &mut Rng) {
        let th = &self.thread;
        let low = th.minor(0.0) - 0.2 * th.pitch;
        let seat = if self.seal { 2.0 * MM } else { 0.8 * MM };
        let bore = 0.6 * th.minor(self.length);
        let mut l = Lathe::at(0.0, -0.4 * body);
        l.to(low, -0.4 * body).male(th, seat, self.length).to(bore, self.length).to(bore, 0.0).to(0.0, -0.6 * bore);
        let shape = l.shape(segments(0.5 * th.d));
        part.hulls(bands_at(&shape, &[0.0, self.length], t));
        part.add(slot, &shape.transformed(t));
        let outer = (0.5 * th.d + 2.5 * MM).min(0.45 * body);
        if self.seal {
            let (name, rubber) = finish::elastomer(rng);
            let rubber = if name == "FKM" || name == "NBR" { rubber } else { finish::black_rubber(rng) };
            let seal = part.material(rubber);
            let mut ring = Lathe::at(low + 0.05 * MM, -0.4 * MM);
            ring.to(outer, -0.4 * MM)
                .round(outer, 1.3 * MM, 0.5 * MM)
                .round(outer - 1.0 * MM, seat, 0.3 * MM)
                .to(low + 0.05 * MM, seat)
                .to(low + 0.05 * MM, -0.4 * MM);
            part.add(seal, &ring.shape(segments(outer)).transformed(t));
        } else {
            let mut edge = Lathe::at(0.0, -0.5 * MM);
            edge.to(outer, -0.5 * MM).to(outer, 0.1 * MM).to(outer - 0.7 * MM, 0.6 * MM).to(0.0, 0.6 * MM);
            part.add(slot, &edge.shape(segments(outer)).transformed(t));
        }
    }
}

pub fn threaded_fitting(rng: &mut Rng) -> Part {
    ThreadedFitting::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PipeFitting {
    Nipple,
    Bush,
    Plug,
    Cap,
    Socket,
    Elbow,
    StreetElbow,
    Tee,
}

impl PipeFitting {
    fn name(self) -> &'static str {
        match self {
            Self::Nipple => "reducing nipple",
            Self::Bush => "bush",
            Self::Plug => "plug",
            Self::Cap => "cap",
            Self::Socket => "socket",
            Self::Elbow => "elbow",
            Self::StreetElbow => "street elbow",
            Self::Tee => "tee",
        }
    }
}

#[derive(Clone, Debug)]
pub struct ThreadedFitting {
    pub style: PipeFitting,
    pub npt: bool,
    pub cast: bool,
    pub finish: Finish,
    pub pipe: &'static Pipe,
    pub other: &'static Pipe,
    pub square: bool,
    pub proportion: f32,
}

impl ThreadedFitting {
    pub fn sample(rng: &mut Rng) -> Self {
        let npt = rng.chance(0.3);
        use PipeFitting::*;
        let (style, reducing) = *rng.choose(&[
            (Nipple, false),
            (Nipple, false),
            (Nipple, true),
            (Bush, true),
            (Plug, false),
            (Cap, false),
            (Socket, false),
            (Elbow, false),
            (Elbow, false),
            (StreetElbow, false),
            (Tee, false),
            (Tee, false),
        ]);
        let cast = !matches!(style, Nipple | Bush | Plug) && rng.chance(0.55);
        let finish = if cast {
            if rng.chance(0.6) {
                ("galvanized malleable iron", finish::galvanized(rng)).into()
            } else {
                ("black malleable iron", finish::cast_iron(rng)).into()
            }
        } else {
            match rng.below(10) {
                0..=4 => brass_finish(rng),
                5..=6 => ("stainless 316", finish::stainless(rng, Grain::U)).into(),
                7..=8 => ("zinc plated steel", finish::zinc_plated(rng)).into(),
                _ => ("steel", finish::machined_steel(rng, Grain::U)).into(),
            }
        };
        let pipe = Pipe::sample(rng, 0, 7);
        let smaller = &PIPES[pipe.index().saturating_sub(1 + rng.below(2))];
        let reducing = reducing || (style == Socket && rng.chance(0.3));
        let square = style == Plug && npt && rng.chance(0.6);
        Self { style, npt, cast, finish, pipe, other: if reducing { smaller } else { pipe }, square, proportion: rng.f32() }
    }

    fn threads(&self) -> (PipeThread, PipeThread) {
        if self.npt { (PipeThread::Npt, PipeThread::Npt) } else { (PipeThread::R, PipeThread::Rp) }
    }

    pub fn ports(&self) -> Vec<Port> {
        let (male, female) = self.threads();
        let (pipe, other, u) = (self.pipe, self.other, self.proportion);
        let m = |p: &Pipe, at: Vec3, dir: Vec3| Port::male(at, dir, p.designation(male), &p.thread(male, true, 0.0, 1.0));
        let f = |p: &Pipe, at: Vec3, dir: Vec3| Port::female(at, dir, p.designation(female), &p.thread(female, false, 0.0, 1.0));
        let y = |y: f32| Vec3::new(0.0, y, 0.0);
        match self.style {
            PipeFitting::Nipple => {
                let hh = 0.5 * pipe.hex.max(other.hex) * MM * lerp(0.38..0.48, u);
                vec![m(pipe, y(-hh), Vec3::NEG_Y), m(other, y(hh), Vec3::Y)]
            }
            PipeFitting::Bush => {
                let (a, b) = bush_sizes(pipe, other);
                vec![m(a, Vec3::ZERO, Vec3::NEG_Y), f(b, y(0.5 * a.hex * MM * lerp(0.3..0.4, u)), Vec3::Y)]
            }
            PipeFitting::Plug => vec![m(pipe, Vec3::ZERO, Vec3::NEG_Y)],
            PipeFitting::Cap => vec![f(pipe, Vec3::ZERO, Vec3::NEG_Y)],
            PipeFitting::Socket => {
                let h = (pipe.length + other.length) * 0.95 * MM + lerp(1.0..4.0, u) * MM;
                vec![f(pipe, Vec3::ZERO, Vec3::NEG_Y), f(other, y(h), Vec3::Y)]
            }
            _ => {
                let a = (0.75 * pipe.g + 14.0) * MM * lerp(0.95..1.05, u);
                match self.style {
                    PipeFitting::Elbow => vec![f(pipe, Vec3::X * a, Vec3::X), f(pipe, y(a), Vec3::Y)],
                    PipeFitting::StreetElbow => vec![f(pipe, Vec3::X * a, Vec3::X), m(pipe, y(a - pipe.length * MM), Vec3::Y)],
                    _ => vec![f(pipe, Vec3::X * a, Vec3::X), f(pipe, Vec3::NEG_X * a, Vec3::NEG_X), f(pipe, y(a), Vec3::Y)],
                }
            }
        }
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let (male, female) = self.threads();
        let style = self.style.name();
        let cast = self.cast;
        let (finish_name, material) = (self.finish.name, self.finish.material.clone());
        let (pipe, other, u) = (self.pipe, self.other, self.proportion);
        let mut part = Part::new("threaded_fitting", String::new());
        let slot = part.material(material);
        let len = |p: &Pipe| p.length * MM;
        let hex = |p: &Pipe| p.hex * MM;
        let segs = segments(0.6 * hex(pipe));
        let fine = 0.4 * MM;
        let name = |kinds: &[(&Pipe, PipeThread)]| kinds.iter().map(|(p, k)| p.designation(*k)).collect::<Vec<_>>().join(" × ");

        let designation = match style {
            "nipple" | "reducing nipple" => {
                let (a, b) = if style == "nipple" || other.index() == pipe.index() { (pipe, pipe) } else { (pipe, other) };
                let s = hex(a).max(hex(b));
                let hh = 0.5 * s * lerp(0.38..0.48, u);
                let ta = a.thread(male, true, -hh - 0.6 * len(a), -1.0);
                let tb = b.thread(male, true, hh + 0.6 * len(b), 1.0);
                let bore = 0.5 * a.g.min(b.g) * MM * 0.6;
                let mut l = Lathe::at(bore, -hh - len(a));
                l.male(&ta, -hh, -hh - len(a))
                    .hex(s, -hh, hh)
                    .male(&tb, hh, hh + len(b))
                    .bevel(bore, hh + len(b), fine)
                    .to(bore, -hh - len(a));
                let shape = l.shape(segs);
                part.hulls(bands(&shape, &[-hh - len(a), -hh, hh, hh + len(b)]));
                part.add(slot, &shape);
                part.symmetry(if a.index() == b.index() { Symmetry::dihedral(Vec3::Y, 6, Vec3::X) } else { Symmetry::cyclic(Vec3::Y, 6) });
                format!("hex nipple {}", name(&[(a, male), (b, male)]))
            }
            "bush" => {
                let (a, b) = bush_sizes(pipe, other);
                let s = hex(a);
                let hb = 0.5 * s * lerp(0.3..0.4, u);
                let ta = a.thread(male, true, -0.6 * len(a), -1.0);
                let tb = b.thread(female, false, hb, 1.0);
                let deep = (len(b) * 0.9).min(len(a) + hb - 2.0 * MM);
                let mouth = Lathe::mouth(&tb, hb);
                let bore = Lathe::drill(&tb, hb - deep) * 0.9;
                let mut l = Lathe::at(bore, -len(a));
                l.male(&ta, 0.0, -len(a))
                    .hex(s, 0.0, hb)
                    .to(mouth, hb)
                    .female(&tb, hb, hb - deep, mouth)
                    .to(bore, hb - deep - fine)
                    .to(bore, -len(a));
                let shape = l.shape(segs);
                part.hulls(bands(&shape, &[-len(a), 0.0, hb]));
                part.add(slot, &shape);
                part.symmetry(Symmetry::cyclic(Vec3::Y, 6));
                format!("reducing bush {}", name(&[(a, male), (b, female)]))
            }
            "plug" => {
                let square = self.square;
                let (sides, s) = if square { (4, 0.62 * pipe.npt * MM) } else { (6, hex(pipe) * 0.85) };
                let head = s * lerp(0.55..0.7, u);
                let t = pipe.thread(male, true, -0.6 * len(pipe), -1.0);
                let mut l = Lathe::at(0.0, -len(pipe));
                l.male(&t, 0.0, -len(pipe)).polygon(sides, s, 0.0, head, (false, true)).to(0.0, head);
                let shape = l.shape(segs);
                part.hulls(bands(&shape, &[-len(pipe), 0.0, head]));
                part.add(slot, &shape);
                part.symmetry(Symmetry::cyclic(Vec3::Y, sides));
                format!("{} plug {}", if square { "square head" } else { "hex head" }, name(&[(pipe, male)]))
            }
            _ if !matches!(style, "elbow" | "street elbow" | "tee") => {
                let deep = len(pipe) * 0.95;
                let b_pipe = if style == "socket" { other } else { pipe };
                let tb = pipe.thread(female, false, 0.0, -1.0);
                let mb = Lathe::mouth(&tb, 0.0);
                let wall = 0.25 * hex(pipe);
                let h = if style == "cap" { deep + wall } else { deep + len(b_pipe) * 0.95 + lerp(1.0..4.0, u) * MM };
                let rb = 0.5 * pipe.g * MM * 1.12 + 2.0 * MM;
                let mut l = Lathe::at(mb, 0.0);
                if cast {
                    beaded(&mut l, rb, 0.0, h, style == "socket");
                } else {
                    l.hex(hex(pipe), 0.0, h);
                }
                if style == "cap" {
                    l.to(0.0, h).to(0.0, deep + fine).to(Lathe::drill(&tb, deep), deep);
                } else {
                    let tt = b_pipe.thread(female, false, h, 1.0);
                    let mt = Lathe::mouth(&tt, h);
                    let dt = h - len(b_pipe) * 0.95;
                    l.to(mt, h).female(&tt, h, dt, mt).to(Lathe::drill(&tb, deep), deep);
                }
                l.female(&tb, 0.0, deep, mb);
                let shape = l.shape(segs);
                part.hulls(bands(&shape, &[0.0, 0.5 * h, h]));
                part.add(slot, &shape);
                part.symmetry(match (cast, style == "socket" && b_pipe.index() == pipe.index()) {
                    (true, true) => Symmetry::revolution_flip(Vec3::Y, Vec3::X).transformed(up(0.5 * h)),
                    (true, false) => Symmetry::revolution(Vec3::Y),
                    (false, true) => Symmetry::dihedral(Vec3::Y, 6, Vec3::X).transformed(up(0.5 * h)),
                    (false, false) => Symmetry::cyclic(Vec3::Y, 6),
                });
                if style == "cap" {
                    format!("cap {}", name(&[(pipe, female)]))
                } else {
                    format!("socket {}", name(&[(pipe, female), (b_pipe, female)]))
                }
            }
            _ => {
                let a = (0.75 * pipe.g + 14.0) * MM * lerp(0.95..1.05, u);
                let rb = 0.5 * pipe.g * MM * 1.12 + 2.0 * MM;
                let s = hex(pipe);
                let core = if cast { rb } else { 0.5 * s };
                if cast {
                    part.add(slot, &sphere(rb, segs));
                } else {
                    part.add(slot, &rounded_block(Vec3::splat(core), 0.35 * core, 3, &[]));
                }
                let female_branch = |street: bool| {
                    let mut l = Lathe::at(0.0, 0.0);
                    if street {
                        let t = pipe.thread(male, true, a - 0.6 * len(pipe), 1.0);
                        let base = a - len(pipe);
                        if cast {
                            let shoulder = t.major(base) + 1.2 * MM;
                            l.to(rb * 0.9, 0.0).to(rb * 0.9, base - 1.5 * MM).round(shoulder, base - 1.0 * MM, 0.5 * MM).to(shoulder, base);
                        } else {
                            l.to(0.5 * s * 0.95, 0.0).polygon(6, s, 0.0, base, (false, true));
                        }
                        l.male(&t, base, a).to(0.45 * t.d * 0.62, a).to(0.45 * t.d * 0.62, 0.3 * a).to(0.0, 0.25 * a);
                    } else {
                        let t = pipe.thread(female, false, a, 1.0);
                        let mouth = Lathe::mouth(&t, a);
                        let deep = a - len(pipe) * 0.9;
                        l.to(core * 0.98, 0.0);
                        if cast {
                            beaded(&mut l, rb, 0.0, a, false);
                        } else {
                            l.to(0.5 * s * 0.95, 0.0).polygon(6, s, 0.0, a, (false, true));
                        }
                        let drill = Lathe::drill(&t, deep);
                        l.to(mouth, a).female(&t, a, deep, mouth).to(drill * 0.85, deep - fine).to(drill * 0.85, 0.2 * a).to(0.0, 0.15 * a);
                    }
                    l.shape(segs)
                };
                let socket = female_branch(false);
                let swap = Affine3A::from_axis_angle(Vec3::new(1.0, 1.0, 0.0).normalize(), PI);
                let x = along(Vec3::ZERO, Vec3::X);
                let place = |part: &mut Part, shape: &crate::mesh::Shape, t: Affine3A| {
                    part.hulls(bands_at(shape, &[core * FRAC_1_SQRT_2, a], t));
                    part.add(slot, &shape.clone().transformed(t));
                };
                part.hull(hull::cuboid(Vec3::splat(-core), Vec3::splat(core)));
                match style {
                    "tee" => {
                        place(&mut part, &socket, x);
                        place(&mut part, &socket, Affine3A::from_rotation_y(PI) * x);
                        place(&mut part, &socket, Affine3A::IDENTITY);
                        part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
                        format!("tee {}", name(&[(pipe, female)]))
                    }
                    "street elbow" => {
                        place(&mut part, &socket, x);
                        place(&mut part, &female_branch(true), Affine3A::IDENTITY);
                        format!("street elbow {}", name(&[(pipe, female), (pipe, male)]))
                    }
                    _ => {
                        place(&mut part, &socket, x);
                        place(&mut part, &socket, swap * x);
                        part.symmetry(Symmetry { continuous: Vec::new(), discrete: vec![swap] });
                        format!("elbow 90° {}", name(&[(pipe, female)]))
                    }
                }
            }
        };
        let standard = if cast { "EN 10242 " } else { "" };
        part.name = format!("{standard}{designation}, {finish_name}");
        part
    }
}

fn bush_sizes(a: &'static Pipe, b: &'static Pipe) -> (&'static Pipe, &'static Pipe) {
    let (a, b) = (a.max_by_index(b), a.min_by_index(b));
    if a.index() == b.index() { (&PIPES[(a.index() + 1).min(8)], b) } else { (a, b) }
}

impl Pipe {
    fn max_by_index<'a>(&'a self, other: &'a Pipe) -> &'a Pipe {
        if other.index() > self.index() { other } else { self }
    }

    fn min_by_index<'a>(&'a self, other: &'a Pipe) -> &'a Pipe {
        if other.index() < self.index() { other } else { self }
    }
}

fn beaded(l: &mut Lathe, r: f32, y0: f32, y1: f32, both: bool) {
    let bead = 0.07 * r + 0.8 * MM;
    let band = (0.12 * (y1 - y0)).max(2.5 * MM);
    let fillet = 0.35 * bead;
    if both {
        l.round(r + bead, y0, fillet).round(r + bead, y0 + band, fillet).round(r, y0 + band + bead, fillet);
    } else {
        l.round(r, y0, fillet);
    }
    l.round(r, y1 - band - bead, fillet).round(r + bead, y1 - band, fillet).round(r + bead, y1, 0.6 * fillet);
}

#[derive(Clone, Copy, Debug)]
pub struct PlugSize {
    pub name: &'static str,
    pub d: f32,
    pub pitch: f32,
    pub collar: f32,
    pub k: f32,
    pub key: f32,
    pub length: f32,
}

const fn plug(name: &'static str, d: f32, pitch: f32, collar: f32, k: f32, key: f32, length: f32) -> PlugSize {
    PlugSize { name, d, pitch, collar, k, key, length }
}

pub const DIN_908: [PlugSize; 13] = [
    plug("M8×1", 8.0, 1.0, 12.0, 3.0, 4.0, 8.0),
    plug("M10×1", 10.0, 1.0, 14.0, 3.0, 5.0, 8.0),
    plug("M12×1.5", 12.0, 1.5, 17.0, 3.0, 6.0, 12.0),
    plug("M14×1.5", 14.0, 1.5, 19.0, 3.0, 6.0, 12.0),
    plug("M16×1.5", 16.0, 1.5, 21.0, 3.0, 8.0, 12.0),
    plug("M18×1.5", 18.0, 1.5, 23.0, 3.5, 8.0, 12.0),
    plug("M20×1.5", 20.0, 1.5, 25.0, 4.0, 10.0, 14.0),
    plug("M22×1.5", 22.0, 1.5, 27.0, 4.0, 10.0, 14.0),
    plug("M24×1.5", 24.0, 1.5, 29.0, 4.0, 12.0, 14.0),
    plug("M26×1.5", 26.0, 1.5, 31.0, 4.0, 12.0, 16.0),
    plug("M27×2", 27.0, 2.0, 32.0, 4.0, 12.0, 16.0),
    plug("M30×1.5", 30.0, 1.5, 36.0, 4.0, 17.0, 16.0),
    plug("M33×2", 33.0, 2.0, 39.0, 5.0, 17.0, 16.0),
];

pub fn screw_plug(rng: &mut Rng) -> Part {
    ScrewPlug::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PlugStyle {
    Din908,
    Din906,
    Din910,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PlugSeal {
    None,
    Copper,
    Aluminium,
    Bonded,
    Elastomer,
}

#[derive(Clone, Debug)]
pub struct ScrewPlug {
    pub style: PlugStyle,
    pub size: &'static PlugSize,
    pub pipe: Option<PipeThread>,
    pub finish: Finish,
    pub seal: PlugSeal,
    pub collar_scale: f32,
}

impl ScrewPlug {
    pub fn sample(rng: &mut Rng) -> Self {
        use PlugStyle::*;
        let style = *rng.choose(&[Din908, Din908, Din908, Din906, Din910]);
        let pipe_thread = rng.chance(0.35);
        let size = &DIN_908[rng.weighted_index(&[1.0, 2.0, 3.0, 2.5, 3.0, 2.0, 2.0, 1.5, 1.2, 0.8, 0.8, 0.6, 0.4])];
        let pipe = pipe_thread
            .then(|| if style == Din906 { if rng.chance(0.5) { PipeThread::R } else { PipeThread::Npt } } else { PipeThread::G });
        let finish = match rng.below(20) {
            0..=7 => ("zinc plated", finish::zinc_plated(rng)),
            8..=11 => ("steel, oiled", finish::machined_steel(rng, Grain::U)),
            12..=13 => ("black oxide", finish::black_oxide(rng)),
            14..=17 => ("stainless A4", finish::stainless(rng, Grain::U)),
            _ => ("brass", finish::brass(rng, Grain::U)),
        }
        .into();
        let seal = if style == Din908 {
            rng.weighted(&[
                (PlugSeal::Copper, 2.0),
                (PlugSeal::Aluminium, 1.0),
                (PlugSeal::Bonded, 2.0),
                (PlugSeal::Elastomer, 1.0),
                (PlugSeal::None, 4.0),
            ])
        } else {
            PlugSeal::None
        };
        Self { style, size, pipe, finish, seal, collar_scale: rng.range(&(0.98..1.02)) }
    }

    pub fn thread(&self) -> (Thread, String) {
        let s = self.size;
        let length = s.length * MM;
        match self.pipe {
            Some(kind) => {
                let i = DIN_908.iter().position(|p| p.d == s.d).unwrap_or(0);
                let pipe = &PIPES[(i / 2).min(5)];
                (pipe.thread(kind, true, 0.5 * length, 1.0), pipe.designation(kind))
            }
            None if self.style == PlugStyle::Din906 => {
                let t = Thread { taper: -1.0 / 32.0, gauge_y: 0.4 * length, ..Thread::metric(s.d, s.pitch) };
                (t, format!("{} conical", s.name))
            }
            None => (Thread::metric(s.d, s.pitch), s.name.to_string()),
        }
    }

    pub fn port(&self) -> Port {
        let (t, name) = self.thread();
        Port::male(Vec3::ZERO, Vec3::NEG_Y, name, &t)
    }

    pub fn thread_length(&self) -> f32 {
        self.size.length * MM
    }

    pub fn collar(&self) -> (f32, f32) {
        (self.size.collar * MM * self.collar_scale, self.size.key * MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let style = match self.style {
            PlugStyle::Din908 => "DIN 908",
            PlugStyle::Din906 => "DIN 906",
            PlugStyle::Din910 => "DIN 910",
        };
        let PlugSize { d, pitch, collar, k, key, length, .. } = *self.size;
        let (thread, thread_name) = self.thread();
        let length = length * MM;
        let (finish_name, material) = (self.finish.name, self.finish.material.clone());
        let mut part = Part::new("screw_plug", String::new());
        let slot = part.material(material);
        let (collar, k, key) = (collar * MM * self.collar_scale, k * MM, key * MM);
        let corner = 0.5 * key / (PI / 6.0).cos();
        let socket_depth = (0.55 * key + 1.5 * MM).min(if style == "DIN 906" { 0.7 * length } else { k + 0.5 * length });
        let segs = segments(0.5 * collar);
        let mut seal_name = "";
        let mut l;
        match style {
            "DIN 910" => {
                let hex = (collar * 0.82 / MM).round() * MM;
                let head = (0.45 * d * MM + 2.5 * MM).max(k + 2.0 * MM);
                l = Lathe::at(0.0, -head - k);
                l.polygon(6, hex, -head - k, -k, (true, false))
                    .to(0.5 * collar, -k)
                    .bevel(0.5 * collar, 0.0, 0.25 * k)
                    .to(thread.minor(0.0) - 0.2 * thread.pitch, 0.0)
                    .male(&thread, 0.8 * MM, length);
                l.to(0.0, length);
                let shape = l.shape(segs);
                part.hulls(bands(&shape, &[-head - k, -k, 0.0, length]));
                part.add(slot, &shape);
            }
            _ => {
                let base = if style == "DIN 906" { 0.0 } else { -k };
                l = Lathe::at(0.0, base + socket_depth + 0.4 * corner);
                l.flats(Flats {
                    sides: 6,
                    apothem: 0.5 * key,
                    y0: base - 1e-4,
                    y1: base + socket_depth + corner,
                    phase: 0.0,
                    reach: corner * 1.08,
                })
                .to(corner * 1.04, base + socket_depth)
                .to(corner * 1.04, base + 0.12 * key)
                .to(corner * 1.16, base);
                if style == "DIN 906" {
                    l.male(&thread, 0.0, length);
                } else {
                    l.bevel(0.5 * collar, base, 0.3 * k)
                        .bevel(0.5 * collar, 0.0, 0.1 * k)
                        .to(thread.minor(0.0) - 0.2 * thread.pitch, 0.0)
                        .male(&thread, 0.6 * MM + 0.5 * pitch * MM, length);
                }
                l.bevel(0.0, length, 0.0);
                let shape = l.shape(segs);
                part.hulls(bands(&shape, &[base, 0.0f32.max(base), length]));
                part.add(slot, &shape);
            }
        }
        if style == "DIN 908" {
            let (ri, ro) = (0.5 * d * MM + 0.15 * MM, 0.5 * collar * 0.96);
            let h = (0.1 * d * MM).clamp(1.0 * MM, 2.0 * MM);
            let ring = |part: &mut Part, m: Material, r0: f32, r1: f32| {
                let s = part.material(m);
                part.add(s, &tube(r0, r1, 0.0, h, 0.12 * h, segs));
            };
            match self.seal {
                PlugSeal::Copper => {
                    seal_name = ", copper ring DIN 7603";
                    ring(&mut part, finish::copper(rng), ri, ro);
                }
                PlugSeal::Aluminium => {
                    seal_name = ", aluminium ring DIN 7603";
                    ring(&mut part, finish::aluminium(rng, Grain::U), ri, ro);
                }
                PlugSeal::Bonded => {
                    seal_name = ", bonded seal";
                    ring(&mut part, finish::zinc_plated(rng), ri + 0.18 * (ro - ri), ro);
                    ring(&mut part, finish::black_rubber(rng), ri, ri + 0.2 * (ro - ri));
                }
                PlugSeal::Elastomer => {
                    seal_name = ", elastomer seal";
                    let (_, m) = finish::elastomer(rng);
                    ring(&mut part, m, ri, ro * 0.95);
                }
                PlugSeal::None => {}
            }
        }
        let flip = Affine3A::from_rotation_x(PI);
        for p in &mut part.pieces {
            let mesh = p.mesh_mut();
            for v in &mut mesh.positions {
                *v = flip.transform_point3(*v);
            }
            for n in &mut mesh.normals {
                *n = flip.transform_vector3(*n);
            }
        }
        for h in &mut part.hulls {
            *h = hull::transformed(h, flip);
        }
        part.symmetry(Symmetry::cyclic(Vec3::Y, 6));
        part.name = format!("{style} {thread_name}{seal_name}, {finish_name}");
        part
    }
}

pub fn grease_nipple(rng: &mut Rng) -> Part {
    GreaseNipple::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum NippleThread {
    M5,
    M6,
    M8x1,
    M10x1,
    R1_8,
}

impl NippleThread {
    pub fn spec(self) -> (&'static str, Thread, f32, f32) {
        match self {
            Self::M6 => ("M6", Thread::metric(6.0, 1.0), 7.0, 5.5),
            Self::M8x1 => ("M8×1", Thread::metric(8.0, 1.0), 9.0, 5.5),
            Self::M10x1 => ("M10×1", Thread::metric(10.0, 1.0), 11.0, 6.5),
            Self::M5 => ("M5", Thread::metric(5.0, 0.8), 7.0, 4.0),
            Self::R1_8 => ("R1/8", PIPES[0].thread(PipeThread::R, true, -3.0 * MM, -1.0), 11.0, 6.5),
        }
    }
}

#[derive(Clone, Debug)]
pub struct GreaseNipple {
    pub thread: NippleThread,
    pub form: &'static str,
    pub finish: Finish,
    pub hex_scale: f32,
}

impl GreaseNipple {
    pub fn sample(rng: &mut Rng) -> Self {
        use NippleThread::*;
        let thread = [M6, M6, M8x1, M8x1, M8x1, M8x1, M10x1, M5, R1_8][rng.below(9)];
        let form = *rng.choose(&["A", "A", "A", "B", "C"]);
        let finish = match rng.below(10) {
            0..=5 => ("zinc plated", finish::zinc_plated(rng)),
            6..=7 => ("yellow zinc", finish::yellow_zinc(rng)),
            8 => ("stainless", finish::stainless(rng, Grain::U)),
            _ => ("brass", finish::brass(rng, Grain::U)),
        }
        .into();
        Self { thread, form, finish, hex_scale: rng.range(&(0.9..1.05)) }
    }

    fn hex_height(&self) -> f32 {
        (0.55 * self.thread.spec().2 * MM).max(4.0 * MM) * self.hex_scale
    }

    pub fn port(&self) -> Port {
        let (name, t, ..) = self.thread.spec();
        Port::male(Vec3::ZERO, Vec3::NEG_Y, name, &t)
    }

    pub fn head(&self) -> (Vec3, Vec3) {
        let hh = self.hex_height();
        if self.form == "A" {
            return (Vec3::new(0.0, hh, 0.0), Vec3::Y);
        }
        let r = (0.4 * self.thread.spec().2 * MM).max(3.3 * MM);
        let dir = if self.form == "B" { Vec3::new(1.0, 1.0, 0.0).normalize() } else { Vec3::X };
        (Vec3::new(0.0, hh + 0.45 * 2.2 * r, 0.0) + dir * 0.6 * r, dir)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (thread_name, thread, hex, length) = self.thread.spec();
        let form = self.form;
        let (finish_name, material) = (self.finish.name, self.finish.material.clone());
        let mut part = Part::new("grease_nipple", format!("DIN 71412 {form} {thread_name}, {finish_name}"));
        let slot = part.material(material);
        let ball_slot = part.material(finish::ground_steel(rng, Grain::None));
        let (hex, length) = (hex * MM, length * MM);
        let hh = self.hex_height();
        let segs = segments(0.6 * hex);
        let mut l = Lathe::at(0.0, -length);
        let t = Thread { gauge_y: thread.gauge_y, ..thread };
        l.male(&t, 0.0, -length).hex(hex, 0.0, hh);
        let head = |part: &mut Part, t: Affine3A| {
            let (neck, r) = (2.3 * MM, 3.25 * MM);
            let n = 2.2 * MM;
            let mut h = Lathe::at(0.0, -MM);
            h.to(neck, -MM)
                .round(neck, n, 0.3 * MM)
                .round(r * 0.95, n + 0.9 * MM, 0.6 * MM)
                .round(r, n + 2.4 * MM, 1.2 * MM)
                .round(1.55 * MM, n + 5.3 * MM, 1.0 * MM)
                .bevel(1.2 * MM, n + 5.3 * MM, 0.15 * MM)
                .to(1.2 * MM, n + 4.2 * MM)
                .to(0.0, n + 4.0 * MM);
            let shape = h.shape(segments(r));
            part.hulls(bands_at(&shape, &[0.0, n + 5.3 * MM], t));
            part.add(slot, &shape.transformed(t));
            part.add(ball_slot, &sphere(1.5 * MM, 24).transformed(t * up(n + 4.55 * MM)));
        };
        match form {
            "A" => {
                l.to(0.0, hh);
                head(&mut part, up(hh));
                part.symmetry(Symmetry::cyclic(Vec3::Y, 6));
            }
            _ => {
                let r = (0.4 * hex).max(3.3 * MM);
                let boss = r * 2.2;
                l.to(r, hh).round(r, hh + boss, 0.9 * r).to(0.0, hh + boss);
                let at = Vec3::new(0.0, hh + 0.45 * boss, 0.0);
                let dir = if form == "B" { Vec3::new(1.0, 1.0, 0.0).normalize() } else { Vec3::X };
                head(&mut part, along(at + dir * 0.6 * r, dir));
            }
        }
        let shape = l.shape(segs);
        part.hulls(bands(&shape, &[-length, 0.0, hh]));
        part.add(slot, &shape);
        part
    }
}
