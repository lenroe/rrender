mod boxes;
mod distribution;
mod enclosure;
mod panel;

use glam::{Affine3A, Mat3, Vec3};
use rrender_model::Rng;

use super::fasteners::{self, Fasteners};
use crate::Part;
use crate::assembly::{Assembly, AssemblyKind, Dressing};
use crate::cabling::{Cable, CableExit, End, Lay, Via, dress, layout};
use crate::detail::Detail;
use crate::families::electrical::{DinRail, DinRailFinish, TerminalBlock, TerminalFunction, WireFerrule};
use crate::families::screws::{Coating, MachineForm};
use crate::families::switchgear::{EndBracket, EndBracketStyle, EndPlate, FuseStyle, FuseTerminal, TerminalMarker};
use crate::hull::{self, Hull};
use crate::mesh::along;
use crate::metric::{self, MM, Metric};

pub const KINDS: &[AssemblyKind] = &[
    AssemblyKind {
        name: "control_panel",
        description: "Small control cabinet: steel enclosure, mounting plate with DIN rails and ducts, breakers, contactors, relays, PLC, PSU, terminals, wiring, door with operators",
        generate: panel::control_panel,
    },
    AssemblyKind {
        name: "terminal_box",
        description: "Junction box with a DIN rail of terminal blocks, cable glands and a screwed lid",
        generate: boxes::terminal_box,
    },
    AssemblyKind {
        name: "operator_station",
        description: "Pushbutton station: molded or die-cast box with 22 mm pushbuttons, lamps, selector and emergency stop in its lid",
        generate: boxes::operator_station,
    },
    AssemblyKind {
        name: "distribution_box",
        description: "Wall-mounted distribution board: rails of breakers and RCDs with comb busbars, N and PE bars, cover and hinged clear door",
        generate: distribution::distribution_box,
    },
];

struct Builder {
    a: Assembly,
    frame: Affine3A,
    kit: Fasteners,
}

impl Builder {
    fn new(kind: &'static str, frame: Affine3A) -> Self {
        Self { a: Assembly::new(kind, String::new()), frame, kit: Fasteners::new(Coating::Zinc, Detail::Full) }
    }

    fn place(&mut self, part: usize, at: Affine3A, after: &[usize]) -> usize {
        self.a.place(part, self.frame * at, after)
    }

    fn place_on(&mut self, link: usize, part: usize, at: Affine3A, after: &[usize]) -> usize {
        self.a.place_on(link, part, self.frame * at, after)
    }

    fn collide(&mut self, m: usize, hulls: Vec<Hull>) {
        let hulls = hulls.iter().map(|h| hull::transformed(h, self.frame)).collect();
        self.a.collide(m, hulls);
    }

    fn part_rigid(&mut self, mut part: Part) -> usize {
        part.make_rigid();
        self.a.part(part)
    }

    fn place_covered(&mut self, part: usize, at: Affine3A, after: &[usize]) -> usize {
        fasteners::place(&mut self.a, 0, part, self.frame * at, after)
    }
}

fn rail_frame(x0: f32, y: f32, z: f32) -> Affine3A {
    Affine3A::from_mat3_translation(Mat3::from_cols(Vec3::Y, Vec3::Z, Vec3::X), Vec3::new(x0, y, z))
}

struct RailRow {
    rail: DinRail,
    x0: f32,
    y: f32,
    z: f32,
    reach: f32,
    members: Vec<usize>,
}

impl RailRow {
    fn new(length: f32, x0: f32, y: f32, z: f32, rng: &mut Rng) -> Self {
        let mut rail = DinRail::new(length, rng);
        rail.slots = Some(*rng.choose(&[(25.0, 5.2, 36.0), (15.0, 5.2, 25.0)]));
        rail.first_slot = None;
        if rail.finish == DinRailFinish::Aluminium {
            rail.finish = DinRailFinish::ZincPlated;
        }
        Self { rail, x0, y, z, reach: f32::INFINITY, members: Vec::new() }
    }

    fn top(&self) -> f32 {
        self.z + self.rail.depth()
    }

    fn device_at(&self, x: f32) -> Affine3A {
        Affine3A::from_translation(Vec3::new(x, self.y, self.top()))
    }

    fn screws(&self) -> Vec<Vec3> {
        let slots = self.rail.slot_centers();
        let n = slots.len();
        if n == 0 {
            return Vec::new();
        }
        let every = ((200.0 * MM) / self.rail.slots.map_or(25.0, |s| s.2) / MM).round().max(1.0) as usize;
        let t = self.thickness();
        let at = rail_frame(self.x0, self.y, self.z);
        (0..n).filter(|&i| i == 0 || i == n - 1 || i % every == 0).map(|i| at.transform_point3(slots[i] + Vec3::Y * t)).collect()
    }

    fn thickness(&self) -> f32 {
        if self.rail.deep { 1.5 * MM } else { 1.0 * MM }
    }

    fn place(&mut self, b: &mut Builder, rng: &mut Rng, after: &[usize]) {
        let rail = b.a.part(self.rail.build(rng));
        let at = rail_frame(self.x0, self.y, self.z);
        let m = b.place(rail, at, after);
        let l = self.rail.length;
        b.collide(
            m,
            vec![hull::cuboid(Vec3::new(self.x0, self.y - 17.5 * MM, self.z), Vec3::new(self.x0 + l, self.y + 17.5 * MM, self.top()))],
        );
        self.members.push(m);
        let form = if rng.chance(0.6) { MachineForm::CrossPan } else { MachineForm::SlottedCheese };
        let room = (self.thickness() + self.reach) / MM - 0.5;
        let length = metric::lengths(3.0, room.min(8.0)).last().copied().unwrap_or(3.0);
        let screw = b.kit.machine_screw(&mut b.a, rng, form, Metric::of(4.0), length);
        for p in self.screws() {
            let s = b.place_covered(screw, along(p, Vec3::Z), &[m]);
            self.members.push(s);
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct WirePort {
    tip: Vec3,
    dir: Vec3,
    member: usize,
}

struct TerminalStrip {
    top: Vec<WirePort>,
    bottom: Vec<WirePort>,
    members: Vec<usize>,
}

struct StripPlan {
    blocks: usize,
    neutral: usize,
    earth: usize,
    fuses: usize,
    section: f32,
}

fn terminal_strip(b: &mut Builder, row: &RailRow, x0: f32, plan: &StripPlan, after: &[usize], rng: &mut Rng) -> TerminalStrip {
    let StripPlan { blocks, neutral, earth, fuses, section } = *plan;
    let mut spec = TerminalBlock::for_section(section, rng);
    spec.function = TerminalFunction::FeedThrough;
    let style = if rng.chance(0.5) {
        EndBracketStyle::Screw
    } else if rng.chance(0.6) {
        EndBracketStyle::Snap
    } else {
        EndBracketStyle::Steel
    };
    let mut bracket = EndBracket::new(style, rng);
    bracket.color = spec.color;
    let bracket_part = b.a.part(bracket.build(rng));
    let feed = blocks - neutral - earth;
    let mut functions = vec![TerminalFunction::FeedThrough; feed];
    functions.extend(std::iter::repeat_n(TerminalFunction::Neutral, neutral));
    functions.extend(std::iter::repeat_n(TerminalFunction::Earth, earth));
    let w = spec.width();
    let mut x = x0;
    let mut members = Vec::new();
    let bw = bracket.width();
    let flip = if style == EndBracketStyle::Steel { Affine3A::from_rotation_z(std::f32::consts::PI) } else { Affine3A::IDENTITY };
    let first = b.place_covered(bracket_part, row.device_at(x + 0.5 * bw) * flip, after);
    members.push(first);
    x += bw;
    let (mut top, mut bottom) = (Vec::new(), Vec::new());
    let pin = 8.0 * MM;
    let mut last = first;
    if fuses > 0 {
        let mut fuse = FuseTerminal::new(FuseStyle::Lever, rng);
        fuse.color = spec.color;
        let part = b.a.part(fuse.build(rng));
        for _ in 0..fuses {
            let at = row.device_at(x + 0.5 * fuse.width());
            let m = b.place(part, at, &[last]);
            b.a.collide_box(m);
            let z = 0.22 * fuse.height + 2.2 * MM;
            for s in [-1.0f32, 1.0] {
                let p =
                    WirePort { tip: at.transform_point3(Vec3::new(0.0, s * (0.5 * fuse.length - pin), z)), dir: Vec3::Y * s, member: m };
                if s > 0.0 { top.push(p) } else { bottom.push(p) }
            }
            members.push(m);
            last = m;
            x += fuse.width();
        }
    }
    let blocks_x0 = x;
    let mut group: Vec<usize> = Vec::new();
    for (k, f) in functions.iter().enumerate() {
        let s = TerminalBlock { function: *f, ..spec };
        let part = b.a.part_keyed(format!("{s:?}"), || s.build(rng));
        let at = row.device_at(x + 0.5 * w);
        let m = b.place(part, at, &[if k == 0 { last } else { first }]);
        if k % 5 == 0 {
            let n = (functions.len() - k).min(5) as f32;
            let half = 0.5 * spec.length;
            b.collide(
                m,
                vec![hull::cuboid(Vec3::new(x, row.y - half, row.top()), Vec3::new(x + n * w, row.y + half, row.top() + spec.height))],
            );
        } else {
            b.a.uncollided(m);
        }
        let [lo, hi] = spec.entries();
        top.push(WirePort { tip: at.transform_point3(hi - Vec3::Y * pin), dir: Vec3::Y, member: m });
        bottom.push(WirePort { tip: at.transform_point3(lo + Vec3::Y * pin), dir: Vec3::NEG_Y, member: m });
        members.push(m);
        if *f == TerminalFunction::FeedThrough {
            group.push(m);
        }
        last = m;
        x += w;
    }
    let mut last_spec = spec;
    last_spec.function = *functions.last().unwrap();
    let plate = EndPlate::for_block(&last_spec, rng);
    let plate_part = b.a.part(plate.build(rng));
    let pm = b.place_covered(plate_part, row.device_at(x + 0.5 * plate.width()), &[last]);
    members.push(pm);
    x += plate.width();
    let second = b.place_covered(bracket_part, row.device_at(x + 0.5 * bw), &[pm]);
    members.push(second);
    let mut first_number = if rng.chance(0.5) { 1 } else { 1 + 10 * rng.below(5) };
    let prefix = rng.chance(0.4);
    let strip = rng.below(4) + 1;
    let mut k = 0;
    while k + 5 <= group.len() {
        let n = if k + 10 <= group.len() && rng.chance(0.6) { 10 } else { 5 };
        let mut marker = TerminalMarker::for_blocks(w, n, rng);
        marker.labels = (first_number..first_number + n).map(|i| if prefix { format!("X{strip}:{i}") } else { i.to_string() }).collect();
        let part = b.a.part(marker.build(rng));
        let x_first = blocks_x0 + k as f32 * w + 0.5 * w;
        let at = row.device_at(x_first - marker.tag_x(0)) * Affine3A::from_translation(marker.seat_on(&spec));
        let m = b.place_covered(part, at, &group[k..k + n]);
        members.push(m);
        first_number += n;
        k += n;
    }
    TerminalStrip { top, bottom, members }
}

fn keep_in(p: Vec3, d: &rrender_model::Aabb, r: f32) -> Vec3 {
    let near = rrender_model::Aabb { min: d.min - Vec3::splat(4.0 * MM), max: d.max + Vec3::splat(4.0 * MM) };
    if p.cmplt(near.min).any() || p.cmpgt(near.max).any() {
        return p;
    }
    let room = Vec3::splat(r).min(0.5 * (d.max - d.min));
    p.clamp(d.min + room, d.max - room)
}

struct Ferrules {
    spec: WireFerrule,
    part: usize,
}

impl Ferrules {
    fn new(b: &mut Builder, section: f32, rng: &mut Rng) -> Self {
        let spec = WireFerrule { twin: false, ..WireFerrule::for_section(section, rng) };
        let part = b.a.part_keyed(format!("{spec:?}"), || spec.build(rng));
        Self { spec, part }
    }
}

struct Core {
    cable: Cable,
    to: End,
    member: usize,
}

fn ferrule_end(b: &mut Builder, ferrules: &Ferrules, port: &WirePort, diameter: f32, after: &[usize]) -> (usize, End) {
    let at = along(port.tip, port.dir);
    let mut deps = vec![port.member];
    deps.extend_from_slice(after);
    let m = b.place_covered(ferrules.part, at, &deps);
    let exit = ferrules.spec.cable_exit(diameter).placed(at);
    (m, exit.end(ferrules.spec.length() - ferrules.spec.pin - 0.5 * MM))
}

#[allow(clippy::too_many_arguments)]
fn cable_in(
    b: &mut Builder,
    cable: &Cable,
    exits: [CableExit; 2],
    gm: usize,
    (far, outside): (End, &Lay),
    strip: f32,
    cores: &[Core],
    lay: &Lay,
    rng: &mut Rng,
) {
    let [outer, inner] = exits;
    let r = 0.5 * cable.diameter;
    let to_assembly = |path: &[Vec3], frame: Affine3A| -> Vec<Vec3> { path.iter().map(|p| frame.transform_point3(*p)).collect() };
    let mut end = Part::new("dressing", format!("{} end", cable.name));
    let core_cables: Vec<Cable> = cores.iter().map(|c| c.cable.clone()).collect();
    let mut loose = dress::loose_end(&mut end, cable, far, &core_cables, outside, rng);
    end.transform(b.frame);
    let from = match loose.len() {
        0 | 1 => far,
        n => End::new(loose[n - 1], far.dir),
    };
    loose.pop();
    loose.extend(layout::route(from, &[], outer.end(0.5 * r), cable, outside, rng));
    let top = inner.point() + inner.dir() * strip;
    let jacket = [inner.point() - inner.dir() * 2.0 * MM, top];
    let up = b.frame.transform_vector3(inner.at.transform_vector3(Vec3::X));
    cable.add(&mut end, &to_assembly(&loose, b.frame), up, rng);
    b.a.dress(Dressing::new(end, &[gm]).external(outer.placed(b.frame), cable.clone()));
    let mut part = Part::new("dressing", cable.name.clone());
    cable.add(&mut part, &to_assembly(&jacket, b.frame), up, rng);
    if rng.chance(lay.tidiness) {
        let shrink = rng.range(&(10.0..16.0)) * MM;
        dress::sleeve(&mut part, &to_assembly(&jacket, b.frame), strip - shrink + 2.0 * MM, shrink, r, Vec3::splat(0.03), false, rng);
    }
    b.a.dress(Dressing::new(part, &[gm]));
    let n = cores.len().max(1);
    let side = inner.at.transform_vector3(Vec3::X).normalize_or(Vec3::X);
    let other = inner.dir().cross(side);
    for (k, core) in cores.iter().enumerate() {
        let rc = 0.5 * core.cable.diameter;
        let a = std::f32::consts::TAU * (k as f32 + rng.range(&(-0.2..0.2))) / n as f32;
        let offset = (side * a.cos() + other * a.sin()) * (r - rc).max(0.0) * 0.6;
        let start = End::new(top - inner.dir() * 3.0 * MM + offset, inner.dir());
        let path = layout::route(start, &[], core.to, &core.cable, lay, rng);
        let mut wire = Part::new("dressing", core.cable.name.clone());
        core.cable.add(&mut wire, &to_assembly(&path, b.frame), up, rng);
        b.a.dress(Dressing::new(wire, &[gm, core.member]));
        let long = crate::cabling::path::length(&path) * rng.range(&(0.6..1.0));
        let hanging = layout::hang(start, long, &core.cable, lay, rng);
        let mut wire = Part::new("dressing", core.cable.name.clone());
        core.cable.add(&mut wire, &to_assembly(&hanging, b.frame), up, rng);
        b.a.dress(Dressing::new(wire, &[gm]).unless(&[core.member]));
    }
}

#[allow(clippy::too_many_arguments)]
fn wire(
    b: &mut Builder,
    ends: [&WirePort; 2],
    via: &[Via],
    ducts: &[rrender_model::Aabb],
    cable: &Cable,
    ferrules: &Ferrules,
    also: &[usize],
    lay: &Lay,
    rng: &mut Rng,
) -> [usize; 2] {
    let spec = &ferrules.spec;
    let exit = spec.cable_exit(cable.diameter);
    let inside = spec.length() - spec.pin - 0.5 * MM;
    let at = |p: &WirePort| along(p.tip, p.dir);
    let fa = b.place_covered(ferrules.part, at(ends[0]), &[ends[0].member]);
    let fb = b.place_covered(ferrules.part, at(ends[1]), &[ends[1].member]);
    let (ea, eb) = (exit.placed(at(ends[0])), exit.placed(at(ends[1])));
    let mut path = layout::route(ea.end(inside), via, eb.end(inside), cable, lay, rng);
    let r = 0.5 * cable.diameter;
    let n = path.len();
    for p in &mut path[1..n - 1] {
        for d in ducts {
            *p = keep_in(*p, d, r);
        }
    }
    let path: Vec<Vec3> = path.iter().map(|p| b.frame.transform_point3(*p)).collect();
    let mut part = cable.laid(&path, b.frame.transform_vector3(Vec3::Z), rng);
    if rng.chance(lay.tidiness) {
        let total = crate::cabling::path::length(&path);
        let (long, white) = (rng.range(&(6.0..10.0)) * MM, Vec3::new(0.85, 0.85, 0.8));
        for from in [inside + 3.0 * MM, total - inside - 3.0 * MM - long] {
            dress::sleeve(&mut part, &path, from, long, r, white, true, rng);
        }
    }
    let mut needs = vec![fa, fb];
    needs.extend_from_slice(also);
    b.a.dress(Dressing::new(part, &needs));
    [fa, fb]
}
