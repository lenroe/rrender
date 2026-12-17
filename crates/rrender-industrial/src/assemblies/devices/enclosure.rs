use std::f32::consts::PI;

use glam::{Affine3A, Quat, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use super::board::{self, BoardDesign, Comp, Flavor};
use crate::assemblies::fasteners::{self, Fasteners, screw_at};
use crate::assembly::{Assembly, AssemblyKind, Dressing};
use crate::cabling::path::length;
use crate::cabling::{Cable, End, Lay, dress, layout};
use crate::detail::Detail;
use crate::families::electrical::CableGland;
use crate::families::electronics::TerminalStyle;
use crate::families::housings::{BoxMaterial, Cut, Entry, JunctionBox, Wall};
use crate::families::molded::PcbSupport;
use crate::families::pins::Standoff;
use crate::families::screws::{Coating, MachineForm, SelfTappingScrew, TappingHead};
use crate::mesh::{along, circle_at, prism, rounded_rect};
use crate::metric::{MM, Metric};
use crate::{Part, finish, hull};

pub const KIND: AssemblyKind = AssemblyKind {
    name: "electronics_enclosure",
    description: "Electronics in an enclosure: a board in a junction box with glands and cables, or in an extruded aluminium case",
    generate: electronics_enclosure,
};

pub fn electronics_enclosure(rng: &mut Rng) -> Assembly {
    if rng.chance(0.55) { junction_box(rng) } else { extruded_case(rng) }
}

const CORES: [Vec3; 4] = [Vec3::new(0.2, 0.07, 0.02), Vec3::new(0.02, 0.1, 0.45), Vec3::splat(0.02), Vec3::splat(0.3)];

pub(super) fn terminal_entries(d: &BoardDesign, p: usize) -> Vec<(Vec3, Vec3)> {
    let Comp::Terminal(t) = &d.items[d.placed[p].item] else { return Vec::new() };
    let k = if t.pitch > 4.5 * MM { 1.0 } else { 0.78 };
    let depth = if t.style == TerminalStyle::Spring { 11.0 } else { 8.0 } * MM * k;
    let at = d.placed[p].at;
    (0..t.poles)
        .map(|i| {
            let x = (i as f32 - 0.5 * (t.poles as f32 - 1.0)) * t.pitch;
            (at.transform_point3(Vec3::new(x, 2.8 * MM * k, -0.5 * depth + 1.5 * MM)), at.transform_vector3(-Vec3::Z).normalize())
        })
        .collect()
}

#[allow(clippy::too_many_arguments)]
fn cable(
    a: &mut Assembly,
    gland: &CableGland,
    at: Affine3A,
    gm: usize,
    to: &[(Vec3, Vec3)],
    terminal: usize,
    (far, outside): (End, &Lay),
    lay: &Lay,
    rng: &mut Rng,
) {
    let d = rng.range(&(gland.size.cable_min..gland.size.cable_max)) * MM;
    let cable = Cable { diameter: d, ..Cable::multicore(to.len() as u32, 0.5, rng) };
    let [outer, inner] = gland.cable_exits(d).map(|e| e.placed(at));
    let r = 0.5 * d;
    let up = inner.at.transform_vector3(Vec3::X);
    let cores: Vec<Cable> =
        (0..to.len()).map(|k| if k == 4 { Cable::earth(0.5) } else { Cable::wire(0.5, CORES[k % CORES.len()]) }).collect();
    let mut part = Part::new("dressing", cable.name.clone());
    let mut path = dress::loose_end(&mut part, &cable, far, &cores, outside, rng);
    let from = if path.len() > 1 { End::new(path[path.len() - 1], far.dir) } else { far };
    path.pop();
    path.extend(layout::route(from, &[], outer.end(0.5 * r), &cable, outside, rng));
    cable.add(&mut part, &path, up, rng);
    let first = to.first().map_or(inner.point(), |e| e.0);
    let strip = rng.range(&(12.0..25.0)) * MM;
    let toward = (first - inner.point()).normalize_or(inner.dir());
    let end = End::new(inner.point() + inner.dir() * strip + toward * 0.5 * strip, -(toward + inner.dir()).normalize_or(toward));
    let jacket = layout::route(inner.end(2.0 * MM), &[], end, &cable, &Lay { tidiness: 1.0, ..*lay }, rng);
    cable.add(&mut part, &jacket, up, rng);
    a.dress(Dressing::new(part, &[gm]));
    let dir = -end.dir;
    for (k, ((pole, out), core)) in to.iter().zip(&cores).enumerate() {
        let spread = up * ((k as f32 - 0.5 * (to.len() - 1) as f32) * 0.6 * core.diameter);
        let start = End::new(end.at - dir * 3.0 * MM + spread, dir);
        let path = layout::route(start, &[], End::new(*pole, *out), core, lay, rng);
        a.dress(Dressing::new(core.laid(&path, up, rng), &[gm, terminal]));
        let hanging = layout::hang(start, length(&path) * rng.range(&(0.6..1.0)), core, lay, rng);
        a.dress(Dressing::new(core.laid(&hanging, up, rng), &[gm]).unless(&[terminal]));
    }
}

fn post(at: Vec2, y: f32, length: f32) -> crate::hull::Hull {
    hull::cuboid(Vec3::new(at.x - 3.0 * MM, y, at.y - 3.0 * MM), Vec3::new(at.x + 3.0 * MM, y + length, at.y + 3.0 * MM))
}

fn junction_box(rng: &mut Rng) -> Assembly {
    let flavor = if rng.chance(0.55) { Flavor::Io } else { Flavor::Controller };
    let size = Vec2::new(rng.range(&(70.0..150.0)), rng.range(&(50.0..95.0))) * MM;
    let d = board::design_sized(flavor, Vec2::new(size.x.max(size.y), size.x.min(size.y)), 0.0, rng);
    let tall = d.max_height();
    let mut bx = if rng.chance(0.6) { JunctionBox::polymer(rng) } else { JunctionBox::die_cast(rng) };
    bx.open = false;
    let polymer = bx.material == BoxMaterial::Polymer;
    let lift = rng.range(&(6.0..10.0)) * MM;
    let clear = 2.0 * (bx.wall + bx.corner.max(10.0 * MM)) + 26.0 * MM;
    bx.width = d.size.x + clear;
    bx.depth = d.size.y + clear;
    let inside = bx.wall + lift + d.thickness + tall + 6.0 * MM;
    bx.lid_height = (0.25 * inside).clamp(12.0 * MM, 30.0 * MM);
    bx.height = (inside + bx.lid_height - 4.0 * MM).max(55.0 * MM);
    bx.lugs = polymer && rng.chance(0.4);
    let supports = polymer || rng.chance(0.3);
    let chassis_hole = if supports { 4.0 * MM } else { 3.4 * MM };
    bx.floor_cuts = d.mounts.iter().map(|m| Cut::hole(Vec2::new(m.x, -m.y), chassis_hole)).collect();
    let terminals: Vec<usize> = (0..d.placed.len())
        .filter(|&p| matches!(&d.items[d.placed[p].item], Comp::Terminal(t) if t.style != TerminalStyle::Header && t.style != TerminalStyle::Plug))
        .take(3)
        .collect();
    let board_y = bx.wall + lift;
    let mut glands = Vec::new();
    let mut entries = Vec::new();
    for &p in &terminals {
        let es = terminal_entries(&d, p);
        let Some(&(at, out)) = es.first() else { continue };
        let wall = if out.z.abs() > out.x.abs() {
            if out.z < 0.0 { Wall::NegZ } else { Wall::PosZ }
        } else if out.x < 0.0 {
            Wall::NegX
        } else {
            Wall::PosX
        };
        let gland = CableGland::metric(*rng.choose(&[12, 16, 16, 20]), rng);
        let n = wall.normal();
        let along = Vec3::new(at.x, 0.0, at.z).dot(wall.along());
        let half = if n.x != 0.0 { 0.5 * bx.depth } else { 0.5 * bx.width } - bx.corner - gland.size.af * MM;
        let y = board_y + d.thickness + rng.range(&(6.0..10.0)) * MM;
        if along.abs() > half
            || y + 0.6 * gland.size.af * MM > bx.body_height()
            || entries.iter().any(|e: &Entry| e.wall == wall && (e.along - along).abs() < 1.2 * gland.size.af * MM)
        {
            continue;
        }
        entries.push(Entry { wall, along, y, d: gland.size.d * MM, double: false });
        glands.push((p, gland, es));
    }
    bx.entries = entries;
    let mut a = Assembly::new(
        "electronics_enclosure",
        format!(
            "{} {:.0}×{:.0} mm with a {} board",
            if polymer { "Junction box" } else { "Die-cast box" },
            bx.width / MM,
            bx.depth / MM,
            d.what
        ),
    );
    let body = a.part(bx.build_body(rng));
    let body_m = a.place(body, Affine3A::IDENTITY, &[]);
    let kit = Fasteners::new(Coating::Zinc, Detail::Full);
    let mut holders = Vec::new();
    if supports {
        let (name, rgb) = if rng.chance(0.7) { ("natural", Vec3::new(0.86, 0.85, 0.8)) } else { ("black", Vec3::splat(0.025)) };
        let resin = crate::families::molded::Resin {
            name: "PA66",
            color: crate::families::molded::Color { name, rgb, translucent: false },
            filled: false,
        };
        let mut s = PcbSupport::for_holes(lift, d.mount_d, chassis_hole, resin, rng);
        s.panel = bx.wall;
        s.pad = false;
        let sp = a.part(s.build(rng));
        for m in &d.mounts {
            let h = a.place(sp, Affine3A::from_translation(Vec3::new(m.x, bx.wall, m.y)), &[body_m]);
            a.collide(h, vec![post(*m, bx.wall, lift)]);
            holders.push(h);
        }
    } else {
        let s = Standoff::hex(Metric::of(3.0), lift / MM, false, rng);
        let sp = a.part(s.build(rng));
        let length = [6.0f32, 8.0, 10.0].into_iter().find(|&l| l * MM >= bx.wall + 3.0 * MM).unwrap_or(10.0);
        let screw_p = kit.machine_screw(&mut a, rng, MachineForm::CrossPan, Metric::of(3.0), length);
        for m in &d.mounts {
            let st = a.place(sp, Affine3A::from_translation(Vec3::new(m.x, bx.wall, m.y)), &[body_m]);
            a.collide(st, vec![post(*m, bx.wall, lift)]);
            fasteners::place(&mut a, 0, screw_p, screw_at(Vec3::new(m.x, 0.0, m.y), Vec3::Y), &[st]);
            holders.push(st);
        }
    }
    let (board_m, placed) = d.add_to(&mut a, Affine3A::from_translation(Vec3::Y * board_y), 0, &holders, rng);
    if !supports {
        let sp = kit.machine_screw(&mut a, rng, MachineForm::CrossPan, Metric::of(3.0), 6.0);
        for m in &d.mounts {
            fasteners::place(&mut a, 0, sp, Affine3A::from_translation(Vec3::new(m.x, board_y + d.thickness, m.y)), &[board_m]);
        }
    }
    let all_board: Vec<usize> = std::iter::once(board_m).chain(placed.iter().copied()).collect();
    let mut last = all_board.clone();
    let holes = bx.entry_holes();
    let room = rrender_model::Aabb {
        min: Vec3::new(-0.5 * bx.width + bx.wall, bx.wall, -0.5 * bx.depth + bx.wall),
        max: Vec3::new(0.5 * bx.width - bx.wall, bx.body_height(), 0.5 * bx.depth - bx.wall),
    };
    let lay = Lay::sample(Vec3::NEG_Y, rng).with_floor(board_y + d.thickness).with_inside(room);
    let surface = Lay { floor: Some(0.0), inside: None, ..lay };
    for ((p, gland, es), hole) in glands.iter().zip(&holes) {
        let outward = -hole.axis;
        let g = a.part(gland.build(rng));
        let at = along(hole.at, outward);
        let gm = a.place(g, at, &[body_m]);
        let r = 0.6 * gland.size.af * MM;
        a.collide(gm, vec![hull::transformed(&hull::cylinder(r, 0.0, gland.size.height * MM), at)]);
        last.push(gm);
        let to: Vec<(Vec3, Vec3)> = es.iter().map(|(e, o)| (Vec3::new(e.x, e.y + board_y, e.z), *o)).collect();
        let mouth = at.transform_point3(Vec3::Y * gland.size.height * MM);
        let away = outward.with_y(0.0).normalize_or(Vec3::X);
        let far_at = mouth + away * rng.range(&(0.1..0.3)) + away.cross(Vec3::Y) * rng.range(&(-0.1..0.1));
        let far_at = far_at.with_y(0.5 * gland.size.cable_max * MM);
        let far = End::new(far_at, (mouth - far_at).with_y(0.0).normalize_or(-away));
        cable(&mut a, gland, at, gm, &to, placed[*p], (far, &surface), &lay, rng);
    }
    let lid = a.part(bx.build_lid_bare(rng));
    let lid_m = a.place(lid, Affine3A::from_translation(Vec3::Y * bx.lid_seat()), &last);
    let screws = bx.lid_screws();
    let grip = bx.lid_height - (bx.lid_seat() + bx.lid_height - screws[0].at.y);
    let length = crate::families::screws::length_into(bx.screw, grip.max(2.0 * MM), 2.0).min(40.0);
    let lid_kit = if bx.material == BoxMaterial::Polymer { kit } else { kit.with_coating(Coating::Stainless) };
    let form = if rng.chance(0.5) { MachineForm::SlottedCheese } else { MachineForm::CrossPan };
    let screw = lid_kit.machine_screw(&mut a, rng, form, bx.screw, length);
    for s in &screws {
        fasteners::place(&mut a, 0, screw, along(s.at, -s.axis), &[lid_m]);
    }
    a
}

#[derive(Clone, Debug)]
struct CaseProfile {
    width: f32,
    height: f32,
    length: f32,
    wall: f32,
    slot_y: f32,
    slot_gap: f32,
    slot_depth: f32,
    channel: f32,
    bore: f32,
    color: Option<Vec3>,
}

impl CaseProfile {
    fn channels(&self) -> [Vec2; 4] {
        let (hx, hy) = (0.5 * self.width - self.channel, self.height - self.channel);
        [Vec2::new(-hx, self.channel), Vec2::new(hx, self.channel), Vec2::new(hx, hy), Vec2::new(-hx, hy)]
    }

    fn cavity(&self) -> Vec<Vec2> {
        let (w, t) = (self.width, self.wall);
        let (x0, x1, y0, y1) = (-0.5 * w + t, 0.5 * w - t, t, self.height - t);
        let boss = self.channel + 0.5 * self.bore + 1.2 * MM;
        let (sy, g, sd) = (y0 + self.slot_y, self.slot_gap, self.slot_depth);
        let rail = 1.2 * MM;
        let mut p = vec![
            Vec2::new(-0.5 * w + boss, y0),
            Vec2::new(0.5 * w - boss, y0),
            Vec2::new(0.5 * w - boss + 0.5 * (boss - t), y0 + 0.5 * (boss - t)),
            Vec2::new(x1, y0 + boss - t),
        ];
        p.extend([
            Vec2::new(x1, sy - rail),
            Vec2::new(x1 - sd, sy - rail),
            Vec2::new(x1 - sd, sy),
            Vec2::new(x1, sy),
            Vec2::new(x1, sy + g),
            Vec2::new(x1 - sd, sy + g),
            Vec2::new(x1 - sd, sy + g + rail),
            Vec2::new(x1, sy + g + rail),
        ]);
        p.extend([
            Vec2::new(x1, y1 - (boss - t)),
            Vec2::new(0.5 * w - boss + 0.5 * (boss - t), y1 - 0.5 * (boss - t)),
            Vec2::new(0.5 * w - boss, y1),
        ]);
        p.extend([
            Vec2::new(-0.5 * w + boss, y1),
            Vec2::new(-0.5 * w + boss - 0.5 * (boss - t), y1 - 0.5 * (boss - t)),
            Vec2::new(x0, y1 - (boss - t)),
        ]);
        p.extend([
            Vec2::new(x0, sy + g + rail),
            Vec2::new(x0 + sd, sy + g + rail),
            Vec2::new(x0 + sd, sy + g),
            Vec2::new(x0, sy + g),
            Vec2::new(x0, sy),
            Vec2::new(x0 + sd, sy),
            Vec2::new(x0 + sd, sy - rail),
            Vec2::new(x0, sy - rail),
        ]);
        p.extend([Vec2::new(x0, y0 + boss - t), Vec2::new(-0.5 * w + boss - 0.5 * (boss - t), y0 + 0.5 * (boss - t))]);
        p
    }

    fn build(&self, rng: &mut Rng) -> Part {
        let finish_name = match self.color {
            None => "natural anodized",
            Some(c) if c.max_element() < 0.1 => "black anodized",
            Some(_) => "anodized",
        };
        let mut part = Part::new(
            "extruded_case",
            format!(
                "Extruded aluminium enclosure {:.0}×{:.0}×{:.0} mm, {finish_name}",
                self.width / MM,
                self.height / MM,
                self.length / MM
            ),
        );
        let m = part.material(finish::anodized(rng, self.color));
        let outer: Vec<Vec2> =
            rounded_rect(Vec2::new(self.width, self.height), 2.5 * MM).into_iter().map(|p| p + Vec2::Y * 0.5 * self.height).collect();
        let mut holes = vec![self.cavity()];
        for c in self.channels() {
            holes.push(circle_at(c, 0.5 * self.bore, 16));
        }
        part.add(m, &prism(&outer, &holes, -0.5 * self.length, 0.5 * self.length, 0.3 * MM));
        let (w, h, l, t) = (self.width, self.height, self.length, self.wall);
        for (min, max) in [
            (Vec3::new(-0.5 * w, 0.0, -0.5 * l), Vec3::new(0.5 * w, t, 0.5 * l)),
            (Vec3::new(-0.5 * w, h - t, -0.5 * l), Vec3::new(0.5 * w, h, 0.5 * l)),
            (Vec3::new(-0.5 * w, 0.0, -0.5 * l), Vec3::new(-0.5 * w + t, h, 0.5 * l)),
            (Vec3::new(0.5 * w - t, 0.0, -0.5 * l), Vec3::new(0.5 * w, h, 0.5 * l)),
        ] {
            part.hull(hull::cuboid(min, max));
        }
        part
    }
}

fn end_plate(
    profile: &CaseProfile,
    thickness: f32,
    cutouts: &[(Vec2, Vec2)],
    holes: &[(Vec2, f32)],
    material: Material,
    what: &str,
) -> Part {
    let mut part = Part::new(
        "case_end_plate",
        format!("End plate {:.0}×{:.0}×{} mm, {what}", profile.width / MM, profile.height / MM, thickness / MM),
    );
    let m = part.material(material);
    let outer: Vec<Vec2> =
        rounded_rect(Vec2::new(profile.width, profile.height), 2.5 * MM).into_iter().map(|p| p + Vec2::Y * 0.5 * profile.height).collect();
    let mut cuts: Vec<Vec<Vec2>> = profile.channels().iter().map(|c| circle_at(*c, 0.5 * 3.4 * MM, 16)).collect();
    for (lo, hi) in cutouts {
        cuts.push(rounded_rect(*hi - *lo, 0.4 * MM).into_iter().map(|p| p + 0.5 * (*lo + *hi)).collect());
    }
    for (c, d) in holes {
        cuts.push(circle_at(*c, 0.5 * d, 24));
    }
    part.add(m, &prism(&outer, &cuts, -thickness, 0.0, 0.3 * MM));
    part.hull(hull::cuboid(Vec3::new(-0.5 * profile.width, 0.0, -thickness), Vec3::new(0.5 * profile.width, profile.height, 0.0)));
    part
}

fn extruded_case(rng: &mut Rng) -> Assembly {
    let plate_t = if rng.chance(0.6) { 2.0 * MM } else { 3.0 * MM };
    let wall = rng.range(&(1.8..2.5)) * MM;
    let board_w = *rng.choose(&[50.0, 60.0, 70.0, 80.0, 100.0]) * MM;
    let length = rng.range(&(80.0..160.0)) * MM;
    let slot_depth = 1.5 * MM;
    let width = board_w + 2.0 * wall + 0.5 * MM;
    let board_len = length - 2.0 * plate_t - 0.6 * MM;
    let flavor = if rng.chance(0.7) { Flavor::Controller } else { Flavor::Io };
    let d = board::design_sized(flavor, Vec2::new(board_w, board_len), plate_t + 0.3 * MM, rng);
    let tall = d.max_height();
    let channel = 3.5 * MM + 0.5 * wall;
    let boss = channel + 0.5 * 2.5 * MM + 1.2 * MM;
    let slot_y = boss - wall + 1.5 * MM;
    let height = wall + slot_y + d.thickness + tall + boss + 1.0 * MM;
    let profile = CaseProfile {
        width,
        height: height.max(25.0 * MM),
        length,
        wall,
        slot_y,
        slot_gap: d.thickness + 0.3 * MM,
        slot_depth,
        channel,
        bore: 2.5 * MM,
        color: finish::anodize_color(rng),
    };
    let mut a = Assembly::new(
        "electronics_enclosure",
        format!("Extruded aluminium case {:.0}×{:.0}×{:.0} mm with a {} board", width / MM, profile.height / MM, length / MM, d.what),
    );
    let case = a.part(profile.build(rng));
    let case_m = a.place(case, Affine3A::IDENTITY, &[]);
    let board_at = Affine3A::from_translation(Vec3::new(0.0, wall + slot_y + 0.15 * MM, 0.0));
    let (board_m, placed) = d.add_to(&mut a, board_at, 0, &[case_m], rng);
    let mut all: Vec<usize> = vec![board_m];
    all.extend(placed.iter().copied());
    let front_z = -0.5 * length + plate_t;
    let mut cutouts = Vec::new();
    for p in &d.placed {
        let on = d.items[p.item].on();
        let (lo, hi) = on.extent();
        let corners = [lo, hi].map(|c| board_at.transform_point3(p.at.transform_point3(Vec3::new(c.x, 0.0, c.y))));
        let zmin = corners[0].z.min(corners[1].z);
        if zmin < front_z + 0.1 * MM {
            let (x0, x1) = (corners[0].x.min(corners[1].x), corners[0].x.max(corners[1].x));
            let y0 = board_at.translation.y + p.at.translation.y;
            cutouts.push((Vec2::new(x0 - 0.3 * MM, y0 - 0.2 * MM), Vec2::new(x1 + 0.3 * MM, y0 + on.height() + 0.3 * MM)));
        }
    }
    let plastic = rng.chance(0.3);
    let plate_material =
        |rng: &mut Rng| if plastic { finish::molded(rng, Vec3::splat(0.02)) } else { finish::anodized(rng, profile.color) };
    let front = a.part(end_plate(&profile, plate_t, &cutouts, &[], plate_material(rng), if plastic { "ABS" } else { "aluminium" }));
    let front_m = a.place(front, Affine3A::from_translation(Vec3::Z * front_z), &all);
    let terminal = (0..d.placed.len()).find(|&p| {
        matches!(&d.items[d.placed[p].item], Comp::Terminal(t) if t.style == TerminalStyle::Screw || t.style == TerminalStyle::Spring)
            && d.spot(p).y > 0.0
    });
    let gland = CableGland::metric(*rng.choose(&[12, 16]), rng);
    let gland_at = Vec2::new(
        rng.range(&(-0.2..0.2)) * width,
        (0.5 * profile.height).max(wall + slot_y + 8.0 * MM).min(profile.height - wall - 0.6 * gland.size.af * MM),
    );
    let back_holes = if terminal.is_some() { vec![(gland_at, (gland.size.d + 0.5) * MM)] } else { Vec::new() };
    let back = a.part(end_plate(&profile, plate_t, &[], &back_holes, plate_material(rng), if plastic { "ABS" } else { "aluminium" }));
    let back_z = 0.5 * length - plate_t;
    let back_m = a.place(back, Affine3A::from_rotation_translation(Quat::from_rotation_y(PI), Vec3::Z * back_z), &all);
    let mut screw = SelfTappingScrew::sample(rng);
    screw.st = 2.9;
    screw.length = 9.5;
    screw.head = if rng.chance(0.5) { TappingHead::CrossCountersunk } else { TappingHead::CrossPan };
    screw.coating = if rng.chance(0.5) { Coating::Stainless } else { Coating::BlackOxide };
    let countersunk = screw.head == TappingHead::CrossCountersunk;
    let sp = a.part(screw.build(rng));
    for (plate, z, dir) in [(front_m, -0.5 * length, -1.0f32), (back_m, 0.5 * length, 1.0)] {
        for c in profile.channels() {
            let seat = if countersunk { z - dir * screw.head_height() } else { z };
            fasteners::place(&mut a, 0, sp, screw_at(Vec3::new(c.x, c.y, seat), -Vec3::Z * dir), &[plate]);
        }
    }
    if let Some(p) = terminal {
        let hole3 = Vec3::new(-gland_at.x, gland_at.y, back_z + plate_t);
        let g = a.part(gland.build(rng));
        let gm = a.place(g, along(hole3, Vec3::Z), &[back_m]);

        let es: Vec<(Vec3, Vec3)> = terminal_entries(&d, p).into_iter().map(|(e, o)| (board_at.transform_point3(e), o)).collect();
        let room = rrender_model::Aabb {
            min: Vec3::new(-0.5 * width + wall, wall, -0.5 * length + plate_t),
            max: Vec3::new(0.5 * width - wall, profile.height - wall, back_z),
        };
        let lay = Lay::sample(Vec3::NEG_Y, rng).with_floor(board_at.translation.y + d.thickness).with_inside(room);
        let surface = Lay { floor: Some(0.0), inside: None, ..lay };
        let mouth = hole3 + Vec3::Z * gland.size.height * MM;
        let far_at = Vec3::new(mouth.x + rng.range(&(-0.1..0.1)), 0.5 * gland.size.cable_max * MM, mouth.z + rng.range(&(0.1..0.3)));
        let far = End::new(far_at, (mouth - far_at).with_y(0.0).normalize_or(Vec3::NEG_Z));
        cable(&mut a, &gland, along(hole3, Vec3::Z), gm, &es, placed[p], (far, &surface), &lay, rng);
    }
    a
}
