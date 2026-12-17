use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;

use rrender_model::Aabb;

use super::{CordEnd, Rack, cord, loose_cord, mostly_closed, screw_holes};
use crate::assemblies::fasteners::{Fasteners, along, screw_at};
use crate::assemblies::servers::{RearPlug, ServerRole, ServerSpec, rack_server, rear_ports};
use crate::assembly::Dressing;
use crate::assembly::{Assembly, ExplodeHint};
use crate::cabling::bundle::{self, Strand};
use crate::cabling::{Cable, CableExit, End, Lay, Via, dress, layout};
use crate::detail::{self, Detail};
use crate::families::handling::{Castor, CastorMount, LevellingFoot};
use crate::families::networking::{
    BlankingPanel, BlankingStyle, CabinetDoor, CabinetFrame, CabinetPanel, CableManager, Coupler, Exit, KeystoneJack, NetworkSwitch,
    PanelRole, PatchPanel, PatchPanelStyle, Pdu, PortKind, PowerCordEnd, RackRail, RailHoles, RailProfile, Rj45Plug, U, cord_color,
    ear_holes,
};
use crate::hull;
use crate::metric::MM;

pub(super) fn cabinet_rails(
    a: &mut Assembly,
    frame: &CabinetFrame,
    at: Affine3A,
    square: bool,
    collide: bool,
    after: &[usize],
    rng: &mut Rng,
) -> (RackRail, Vec<usize>) {
    let (spec, members) = rails(a, frame, at, square, collide, after, rng);
    let kit = Fasteners { hex: true, ..Fasteners::new(crate::families::screws::Coating::Zinc, Detail::Hidden) };
    let (bolt, nut) = (kit.hex_bolt(a, rng, crate::metric::Metric::of(6.0), 12.0, true), kit.nut(a, rng, crate::metric::Metric::of(6.0)));
    for seat in frame.rail_bolts() {
        let b = super::fasteners::place(a, 0, bolt, at * screw_at(seat, Vec3::NEG_Z), &members);
        super::fasteners::place(a, 0, nut, at * along(seat - Vec3::Z * 3.0 * MM, Vec3::NEG_Z), &[b]);
    }
    (spec, members)
}

fn rails(
    a: &mut Assembly,
    frame: &CabinetFrame,
    at: Affine3A,
    square: bool,
    collide: bool,
    after: &[usize],
    rng: &mut Rng,
) -> (RackRail, Vec<usize>) {
    let mut spec = RackRail::sample(rng);
    spec.units = frame.units;
    spec.holes = if square { RailHoles::Square } else { RailHoles::Tapped(crate::families::networking::RackThread::M6) };
    spec.profile = if rng.chance(0.7) { RailProfile::Lipped } else { RailProfile::Angle };
    spec.depth = rng.range(&(25.0..40.0)) * MM;
    spec.outer = rng.range(&(10.0..13.0)) * MM;
    spec.finish = if rng.chance(0.6) { frame.finish } else { crate::families::networking::RackFinish::Zinc };
    let mut members = Vec::new();
    for (pose, left) in frame.rails() {
        spec.left = left;
        let key = format!("{spec:?}");
        let part = a.part_keyed(key, || spec.build(rng));
        let m = a.place(part, at * pose, after);
        if collide {
            a.collide_box(m);
        } else {
            a.uncollided(m);
        }
        a.explode_hint(m, ExplodeHint::Stay);
        members.push(m);
    }
    spec.left = true;
    (spec, members)
}

pub(super) struct Field {
    pub last: usize,
    pub bottom: u32,
    pub switch: (NetworkSwitch, u32, usize),
}

pub(super) fn patch_field(rack: &mut Rack, top: u32, max_depth: f32, after: &[usize], lay: &Lay, rng: &mut Rng) -> Option<Field> {
    let ports = if top >= 6 && rng.chance(0.35) { 48 } else { 24 };
    let panel = PatchPanel::with_ports(ports, rng);
    if top < panel.units + 2 {
        return None;
    }
    let panel_unit = top + 1 - panel.units;
    let part = rack.a.part(panel.build(rng));
    let holes = screw_holes(&ear_holes(panel.units), panel.units, false);
    let p = rack.mount(part, panel_unit, panel.units, &holes, panel.thickness(), after);
    let at = rack.unit(panel_unit);
    let mut sources: Vec<(Affine3A, usize)> = Vec::new();
    match panel.style {
        PatchPanelStyle::Keystone => {
            let mut jack = KeystoneJack::sample(rng);
            (jack.category, jack.shutter) = (panel.category, false);
            let k = rack.a.part(jack.build(rng));
            let seats = panel.keystone_seats();
            for (i, seat) in seats.iter().enumerate() {
                let m = super::fasteners::place(&mut rack.a, 0, k, at * *seat, &[p]);
                if i % 6 == 0 {
                    let group: Vec<Vec3> = seats[i..(i + 6).min(seats.len())].iter().map(|s| (at * *s).translation.into()).collect();
                    let (lo, hi) = group.iter().fold((Vec3::MAX, Vec3::MIN), |(lo, hi), q| (lo.min(*q), hi.max(*q)));
                    let half = Vec3::new(7.4 * MM, 9.7 * MM, 0.0);
                    let back = at.transform_vector3(Vec3::Z * -34.0 * MM);
                    rack.a.collide(m, vec![hull::cuboid(lo - half + back.min(Vec3::ZERO), hi + half + Vec3::Z * MM)]);
                }
                sources.push((at * *seat * jack.port().at, m));
            }
        }
        PatchPanelStyle::Fixed => sources.extend(panel.ports().iter().map(|q| (at * q.at, p))),
    }
    let manager = CableManager::d_rings(1, rng);
    let mu = panel_unit - 1;
    let part = rack.a.part(manager.build(rng));
    let mgr = rack.mount(part, mu, 1, &screw_holes(&ear_holes(1), 1, false), 1.5 * MM, &[p]);
    let mut switch = NetworkSwitch::with_ports(ports, rng);
    switch.access_form = None;
    switch.depth = switch.depth.min(max_depth);
    let su = mu - 1;
    let part = rack.a.part(switch.build(rng));
    let sw = rack.mount(part, su, 1, &screw_holes(&switch.holes(), 1, true), 1.5 * MM, &[mgr]);
    let targets: Vec<Affine3A> = switch.ports().iter().filter(|q| q.kind == PortKind::Rj45).map(|q| rack.unit(su) * q.at).collect();
    let used = ((sources.len() as f32 * rng.range(&(0.3..1.0))).ceil() as usize).min(targets.len());
    let colors: Vec<Vec3> = (0..rng.count(&(1..4))).map(|_| cord_color(rng)).collect();
    let plugs: Vec<(usize, Rj45Plug)> = colors
        .iter()
        .map(|&c| {
            let mut plug = Rj45Plug::sample(rng);
            (plug.category, plug.boot, plug.jacket, plug.shielded) = (panel.category, Some(c), c, false);
            (rack.a.part(plug.build(rng)), plug)
        })
        .collect();
    let run = rng.count(&(4..13)) as usize;
    let mut order: Vec<usize> = (0..targets.len()).collect();
    for i in 0..used {
        if lay.outlier(0.3, rng) {
            let j = (i + 1 + rng.below(4)).min(targets.len() - 1);
            order.swap(i, j);
        }
    }
    let rings = manager.rings();
    let m_at = rack.unit(mu);
    for i in 0..used {
        let (from, host) = sources[i];
        let to = targets[order[i]];
        let k = if lay.outlier(0.08, rng) { rng.below(plugs.len()) } else { (i / run) % plugs.len() };
        let (part, plug) = &plugs[k];
        let cable = Cable::patch(plug.category.name(), plug.cable, plug.jacket);
        let exit = plug.cable_exit();
        let ends = [CordEnd { part: *part, at: from, exit, link: 0 }, CordEnd { part: *part, at: to, exit, link: 0 }];
        let mut x = 0.5 * (from.translation.x + to.translation.x) - m_at.translation.x + rng.range(&(-8.0..8.0)) * MM;
        if let Some(r) = rings.iter().find(|&&r| (x - r).abs() < 11.0 * MM) {
            x = r + if x > *r { 11.0 } else { -11.0 } * MM;
        }
        let depth = 1.5 * MM + manager.depth * rng.range(&(0.3..0.85));
        let via = Via::at(m_at.transform_point3(Vec3::new(x, 0.5 * U, depth))).room(Vec3::new(4.0 * MM, 0.25 * U, 0.08 * manager.depth));
        let vias = if lay.outlier(0.1, rng) { Vec::new() } else { vec![via] };
        let cord_lay = if lay.outlier(0.08, rng) { lay.untidy() } else { *lay };
        cord(&mut rack.a, ends, [&[host], &[sw]], &vias, &cable, &cord_lay, rng);
    }
    for &j in &order[used..] {
        if lay.outlier(0.04, rng) {
            let (part, plug) = &plugs[rng.below(plugs.len())];
            let cable = Cable::patch(plug.category.name(), plug.cable, plug.jacket);
            let end = CordEnd { part: *part, at: targets[j], exit: plug.cable_exit(), link: 0 };
            loose_cord(&mut rack.a, end, &[sw], Some((*part, plug.cable_exit())), rng.range(&(0.3..1.0)), &cable, lay, rng);
        }
    }
    Some(Field { last: sw, bottom: su, switch: (switch, su, sw) })
}

fn cabinet_lay(frame: &CabinetFrame, at: Affine3A, rng: &mut Rng) -> Lay {
    let (w, d, h) = (frame.width, frame.depth, frame.height());
    let room = Aabb {
        min: Vec3::new(-0.5 * w + 30.0 * MM, frame.base(), -d + 25.0 * MM),
        max: Vec3::new(0.5 * w - 30.0 * MM, h - 40.0 * MM, -25.0 * MM),
    };
    let room = room.transform(&at);
    Lay::sample(Vec3::NEG_Y, rng).with_inside(room).with_floor(room.min.y)
}

pub(super) fn blanks(rack: &mut Rack, units: &[u32], tool_less: bool, fill: f32, after: &[usize], rng: &mut Rng) -> Vec<usize> {
    let mut made: Vec<(BlankingPanel, usize)> = Vec::new();
    let mut members = Vec::new();
    let mut k = 0;
    while k < units.len() {
        let u = units[k];
        let two = k + 1 < units.len() && units[k + 1] == u + 1 && rng.chance(0.4);
        let n = if two { 2 } else { 1 };
        k += n as usize;
        if !rng.chance(fill) {
            continue;
        }
        let style = if tool_less && rng.chance(0.85) {
            BlankingStyle::SnapIn
        } else if rng.chance(0.2) {
            BlankingStyle::Vented
        } else {
            BlankingStyle::Steel
        };
        let index = match made.iter().position(|(b, _)| b.units == n && b.style == style) {
            Some(i) => i,
            None => {
                let spec = BlankingPanel::of(n, style, rng);
                let part = rack.a.part(spec.build(rng));
                made.push((spec, part));
                made.len() - 1
            }
        };
        let (spec, part) = (made[index].0.clone(), made[index].1);
        let holes = if style == BlankingStyle::SnapIn { Vec::new() } else { screw_holes(&spec.holes(), n, false) };
        let m = rack.mount(part, u, n, &holes, spec.ear(), after);
        rack.a.uncollided(m);
        members.push(m);
    }
    members
}

pub(super) fn network_rack(rng: &mut Rng) -> Assembly {
    let units = *rng.choose(&[6, 9, 12, 12, 15]);
    let frame = CabinetFrame::wall(units, rng);
    let mut a = Assembly::new("network_rack", String::new());
    let fp = a.part(frame.build(rng));
    let f = a.place(fp, Affine3A::IDENTITY, &[]);
    let (rail, rails) = cabinet_rails(&mut a, &frame, Affine3A::IDENTITY, rng.chance(0.85), true, &[f], rng);
    close_cabinet(&mut a, &frame, Affine3A::IDENTITY, f, false, rng);
    let mut rack = Rack::new(a, frame.rack_origin(), units, &rail, rails[..2].to_vec(), rng);
    let max_depth = frame.depth - frame.setback() - 90.0 * MM;
    let lay = cabinet_lay(&frame, Affine3A::IDENTITY, rng);
    let mut fields = 0;
    let mut last = Vec::new();
    let mut top = units;
    while let Some(field) = patch_field(&mut rack, top, max_depth, &last, &lay, rng) {
        fields += 1;
        last = vec![field.last];
        top = field.bottom - 1;
        if top < 5 || fields == 2 || !rng.chance(0.4) {
            break;
        }
    }
    let mut pdu = false;
    if rack.free(1, 1) && rng.chance(0.75) {
        let spec = Pdu::horizontal(1, rng);
        let part = rack.a.part(spec.build(rng));
        let m = rack.mount(part, 1, 1, &screw_holes(&ear_holes(1), 1, false), 1.5 * MM, &last);
        last = vec![m];
        pdu = true;
    }
    let free = rack.free_units();
    blanks(&mut rack, &free, rng.chance(0.3), rng.range(&(0.6..1.0)), &last, rng);
    let mut a = rack.a;
    a.name = format!(
        "Wall network cabinet {units}U {:.0} mm deep, {fields} patch field{}{}",
        frame.depth / MM,
        if fields == 1 { "" } else { "s" },
        if pdu { ", PDU" } else { "" }
    );
    a
}

fn close_cabinet(a: &mut Assembly, frame: &CabinetFrame, at: Affine3A, f: usize, floor: bool, rng: &mut Rng) -> Vec<(Vec3, Vec2)> {
    let side = a.part(CabinetPanel::for_frame(frame, PanelRole::Side, rng).build(rng));
    for pose in frame.side_frames() {
        a.place(side, at * pose, &[f]);
    }
    let d = a.part(CabinetDoor::for_frame(frame, rng).build(rng));
    let front = a.place(d, at * frame.door_frame(), &[f]);
    a.uncollided(front);
    mostly_closed(a, front, 0.75);
    if floor {
        let mut spec = CabinetDoor::for_frame(frame, rng);
        spec.style = crate::families::networking::DoorStyle::Perforated;
        let r = a.part(spec.build(rng));
        let rear = a.place(r, at * frame.rear_door_frame(), &[f]);
        a.uncollided(rear);
        mostly_closed(a, rear, 0.8);
        let spec = CabinetPanel::for_frame(frame, PanelRole::Roof, rng);
        let roof = a.part(spec.build(rng));
        a.place(roof, at * frame.roof_frame(), &[f]);
        return spec
            .entries()
            .iter()
            .map(|[lo, hi]| ((at * frame.roof_frame()).transform_point3((0.5 * (*lo + *hi)).extend(1.2 * MM)), 0.5 * (*hi - *lo)))
            .collect();
    }
    Vec::new()
}

fn up_through(entries: &[(Vec3, Vec2)], x: f32, z: f32, top: f32, rng: &mut Rng) -> crate::cabling::End {
    let at = match entries.iter().min_by(|p, q| (p.0.x - x).abs().total_cmp(&(q.0.x - x).abs())) {
        Some((c, half)) => *c + Vec3::new(rng.range(&(-0.7..0.7)) * half.x, 0.0, rng.range(&(-0.6..0.6)) * half.y),
        None => Vec3::new(x, top, z),
    };
    crate::cabling::End::new(at + Vec3::Y * rng.range(&(0.01..0.03)), Vec3::NEG_Y)
}

pub(super) fn server_rack(rng: &mut Rng) -> Assembly {
    let units = *rng.choose(&[42, 42, 42, 47, 48]);
    let mut frame = CabinetFrame::floor(units, rng);
    frame.depth = *rng.choose(&[1000.0, 1200.0, 1200.0]) * MM;
    let mut a = Assembly::new("server_rack", String::new());
    let on_castors = rng.chance(0.25);
    let (lift, feet) = if !on_castors {
        let mut foot = LevellingFoot::with_thread(12.0, rng).unwrap_or_else(|| LevellingFoot::sample(rng));
        foot.length = 30.0;
        let mut part = foot.build_with(Detail::Plain, rng);
        part.make_rigid();
        (foot.collar().1 + 8.0 * MM, a.part(part))
    } else {
        let mut castor = Castor::with_diameter(*rng.choose(&[75.0, 100.0, 125.0]), rng);
        castor.mount = CastorMount::Stem { length: 25.0 };
        castor.brake = castor.swivel && rng.chance(0.5);
        let mut part = detail::scoped(Detail::Hidden, || castor.build(rng));
        part.make_rigid();
        (castor.mount_height(), a.part(part))
    };
    let lifted = Affine3A::from_translation(Vec3::Y * lift);
    let mut under = Vec::new();
    for h in frame.foot_holes() {
        under.push(super::fasteners::place(&mut a, 0, feet, Affine3A::from_translation(Vec3::new(h.x, 0.0, h.z)), &[]));
    }
    let fp = a.part(frame.build(rng));
    let f = a.place(fp, lifted, &under);
    let (w, d, h) = (frame.width, frame.depth, frame.height());
    let mut hulls: Vec<hull::Hull> = [(-1.0f32, 0.0f32), (1.0, 0.0), (-1.0, 1.0), (1.0, 1.0)]
        .iter()
        .map(|&(sx, back)| {
            let (x0, x1) = (sx * 0.5 * w, sx * (0.5 * w - 40.0 * MM));
            let z0 = -back * (d - 40.0 * MM);
            hull::cuboid(Vec3::new(x0.min(x1), lift, z0 - 40.0 * MM), Vec3::new(x0.max(x1), lift + h, z0))
        })
        .collect();
    hulls.push(hull::cuboid(Vec3::new(-0.5 * w, 0.0, -d), Vec3::new(0.5 * w, lift + 50.0 * MM, 0.0)));
    hulls.push(hull::cuboid(Vec3::new(-0.5 * w, lift + h - 40.0 * MM, -d), Vec3::new(0.5 * w, lift + h, 0.0)));
    a.collide(f, hulls);
    let (rail, rails) = cabinet_rails(&mut a, &frame, lifted, true, false, &[f], rng);
    let entries = close_cabinet(&mut a, &frame, lifted, f, true, rng);
    let length = (frame.height() - frame.base() - 0.3).min(1.8);
    let pdu = Pdu::vertical(length, rng);
    let pp = a.part(pdu.build(rng));
    let pdus: Vec<(Affine3A, usize)> = frame
        .pdu_frames()
        .iter()
        .map(|pose| {
            let m = a.place(pp, lifted * *pose, &[f]);
            a.uncollided(m);
            (lifted * *pose, m)
        })
        .collect();
    let lay = cabinet_lay(&frame, lifted, rng);
    let top = lifted.transform_point3(Vec3::Y * (frame.height() - 5.0 * MM)).y;
    for &(pose, m) in &pdus {
        let exit = pdu.cable_exit().placed(pose);
        let p = exit.point();
        let to = up_through(&entries, p.x, p.z, top, rng);
        super::input_cord(&mut a, m, exit, to, &lay, rng);
    }
    let mut rack = Rack::new(a, lifted * frame.rack_origin(), units, &rail, rails[..2].to_vec(), rng);
    rack.collide_devices = false;
    let max_depth = frame.mounting_depth() + 20.0 * MM;
    let field_units = 4;
    let span = frame.mounting_depth() - 2.0 * rail.thickness;
    let (last, inserted) = servers(&mut rack, units - field_units, rail.thickness, span, rng);
    let count = inserted.len();
    let field = patch_field(&mut rack, units, max_depth, &last, &lay, rng);
    let gaps = rack.free_units();
    let after: Vec<usize> = field.as_ref().map_or(last.clone(), |f| vec![f.last]);
    blanks(&mut rack, &gaps, true, 0.9, &after, rng);
    let mut a = rack.a;
    let mut cords = 0;
    let outlets = pdu.outlets();
    let mut free = [vec![true; outlets.len()], vec![true; outlets.len()]];
    let mut take = |side: usize, kind: PortKind, y: f32| -> Option<Affine3A> {
        let pose = pdus[side].0;
        let k = (0..outlets.len()).filter(|&k| free[side][k] && outlets[k].kind == kind).min_by(|&p, &q| {
            ((pose * outlets[p].at).translation.y - y).abs().total_cmp(&((pose * outlets[q].at).translation.y - y).abs())
        })?;
        free[side][k] = false;
        Some(pose * outlets[k].at)
    };
    if let Some(field) = &field {
        let (switch, su, sw) = &field.switch;
        let unit_at = frame.rack_origin() * Affine3A::from_translation(Vec3::Y * (*su - 1) as f32 * U);
        let color = *rng.choose(&[Vec3::splat(0.02), Vec3::new(0.55, 0.02, 0.02), Vec3::new(0.02, 0.12, 0.5)]);
        for inlet in switch.ports().iter().filter(|q| q.kind == PortKind::C14) {
            let at = lifted * unit_at * inlet.at;
            let side = if at.translation.x > 0.0 { 1 } else { 0 };
            let pm = pdus[side].1;
            let Some(outlet) = take(side, PortKind::C13, at.translation.y) else { continue };
            let mut ends = Vec::new();
            for coupler in [Coupler::C13, Coupler::C14] {
                let mut end = PowerCordEnd::of(coupler, rng);
                (end.exit, end.color, end.locking) = (Exit::Straight, color, false);
                end.cable = 7.0 * MM;
                ends.push((a.part_keyed(format!("{end:?}"), || end.build(rng)), end.cable_exit()));
            }
            let cord_ends = [
                CordEnd { part: ends[0].0, at, exit: ends[0].1, link: 0 },
                CordEnd { part: ends[1].0, at: outlet, exit: ends[1].1, link: 0 },
            ];
            let outlet_at: Vec3 = outlet.translation.into();
            let drop = rng.range(&(0.05..0.5));
            let low = Vec3::new(0.5 * (at.translation.x + outlet_at.x), at.translation.y.min(outlet_at.y) - drop, outlet_at.z + 0.12);
            let via = Via::at(low).room(Vec3::new(0.06, 0.05, 0.05));
            let cable = Cable::power_cord(ends[0].1.diameter, color);
            cord(&mut a, cord_ends, [&[*sw], &[pm]], &[via], &cable, &lay, rng);
            cords += 1;
        }
    }
    let (power, network) = server_cords(&mut a, &inserted, &pdus, &mut take, (&entries, top), &lay, rng);
    cords += power;
    a.name = format!(
        "Server cabinet {units}U {:.0}×{:.0} mm, {}, {count} server{}, 2 vertical PDUs{}{}",
        frame.width / MM,
        frame.depth / MM,
        if on_castors { "castors" } else { "levelling feet" },
        if count == 1 { "" } else { "s" },
        if field.is_some() { ", top-of-rack patch field" } else { "" },
        if cords > 0 { format!(", {cords} power cord{}", if cords == 1 { "" } else { "s" }) } else { String::new() }
    ) + &if network > 0 { format!(", {network} patch cord{}", if network == 1 { "" } else { "s" }) } else { String::new() };
    a
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ServerCabinet {
    pub units: u32,
    pub width: f32,
    pub depth: f32,
}

pub struct CabinetBuild {
    pub assembly: Assembly,
    pub doors: [usize; 2],
    pub post_flange: f32,
    pub span: f32,
}

impl ServerCabinet {
    pub fn frame(&self) -> CabinetFrame {
        CabinetFrame {
            kind: crate::families::networking::CabinetKind::Floor,
            units: self.units,
            width: self.width,
            depth: self.depth,
            finish: crate::families::networking::RackFinish::Black,
        }
    }

    const FOOT_THREAD: f32 = 12.0;
    const FOOT_BASE: f32 = 80.0;

    fn foot(rng: &mut Rng) -> LevellingFoot {
        LevellingFoot::with_size(Self::FOOT_THREAD, Self::FOOT_BASE, 30.0, true, rng).expect("an M12 foot")
    }

    pub fn lift(&self) -> f32 {
        LevellingFoot::sized_collar(Self::FOOT_THREAD, Self::FOOT_BASE, true).expect("an M12 foot").1 + 8.0 * MM
    }

    pub fn rack_origin(&self) -> Affine3A {
        Affine3A::from_translation(Vec3::Y * self.lift()) * self.frame().rack_origin()
    }

    pub fn mounting_depth(&self) -> f32 {
        self.frame().mounting_depth()
    }

    pub fn bounds(&self) -> Aabb {
        let f = self.frame();
        let (side, door) = (8.0 * MM, 40.0 * MM);
        Aabb {
            min: Vec3::new(-0.5 * f.width - side, 0.0, -f.depth - door),
            max: Vec3::new(0.5 * f.width + side, self.lift() + f.height(), door),
        }
    }

    pub fn build(&self, rng: &mut Rng) -> CabinetBuild {
        let mut frame = self.frame();
        frame.finish =
            if rng.chance(0.8) { crate::families::networking::RackFinish::Black } else { crate::families::networking::RackFinish::Gray };
        let mut a = Assembly::new("server_rack", String::new());
        let foot = Self::foot(rng);
        let mut part = foot.build_with(Detail::Plain, rng);
        part.make_rigid();
        let feet = a.part(part);
        let lifted = Affine3A::from_translation(Vec3::Y * self.lift());
        let under: Vec<usize> = frame
            .foot_holes()
            .iter()
            .map(|h| super::fasteners::place(&mut a, 0, feet, Affine3A::from_translation(Vec3::new(h.x, 0.0, h.z)), &[]))
            .collect();
        let fp = a.part(frame.build(rng));
        let f = a.place(fp, lifted, &under);
        let (rail, _) = rails(&mut a, &frame, lifted, true, false, &[f], rng);
        let entries = close_cabinet(&mut a, &frame, lifted, f, true, rng);
        let doors: Vec<usize> = (0..a.members.len()).filter(|&m| a.parts[a.members[m].part].kind == "cabinet_door").collect();
        for &d in &doors {
            mostly_closed(&mut a, d, 0.9);
        }
        let length = (frame.height() - frame.base() - 0.3).min(1.8);
        let pdu = Pdu::vertical(length, rng);
        let pp = a.part(pdu.build(rng));
        let lay = cabinet_lay(&frame, lifted, rng);
        let top = lifted.transform_point3(Vec3::Y * (frame.height() - 5.0 * MM)).y;
        for pose in frame.pdu_frames() {
            let m = a.place(pp, lifted * pose, &[f]);
            a.uncollided(m);
            let exit = pdu.cable_exit().placed(lifted * pose);
            let p = exit.point();
            let to = up_through(&entries, p.x, p.z, top, rng);
            let cord = super::input_cord(&mut a, m, exit, to, &lay, rng);
            let onward = CableExit::new(to.at, Vec3::Y, cord.diameter);
            a.dress(Dressing::onward(onward, cord, &[m]));
        }
        a.name = format!(
            "Server cabinet {}U {:.0}×{:.0} mm, levelling feet, 2 vertical PDUs, empty",
            self.units,
            frame.width / MM,
            frame.depth / MM
        );
        CabinetBuild {
            assembly: a,
            doors: [doors[0], doors[1]],
            post_flange: rail.thickness,
            span: frame.mounting_depth() - 2.0 * rail.thickness,
        }
    }
}

struct Inserted {
    members: Vec<usize>,
    spec: ServerSpec,
    pulls: Vec<usize>,
}

fn server_cords(
    a: &mut Assembly,
    inserted: &[Inserted],
    pdus: &[(Affine3A, usize)],
    take: &mut impl FnMut(usize, PortKind, f32) -> Option<Affine3A>,
    roof: (&[(Vec3, Vec2)], f32),
    lay: &Lay,
    rng: &mut Rng,
) -> (usize, usize) {
    let feeds = if rng.chance(0.6) { [Vec3::new(0.55, 0.02, 0.02), Vec3::new(0.02, 0.12, 0.5)] } else { [Vec3::splat(0.02); 2] };
    let patch = Rj45Plug::sample(rng);
    let patch_color = if rng.chance(0.5) { patch.jacket } else { cord_color(rng) };
    let mut power = 0;
    let mut strands: Vec<(usize, CableExit, Vec3)> = Vec::new();
    for server in inserted {
        if !rng.chance(0.9) {
            continue;
        }
        for &j in &server.pulls {
            a.articulation.joints[j].rest = 1.0;
        }
        let ports = rear_ports(a, &server.members, &server.spec);
        let jacks = if rng.chance(0.6) { 1 } else { 2 };
        let mut plugged = 0;
        for (plug, at, m) in ports {
            let link = a.members[m].link;
            match plug {
                RearPlug::Power(coupler) => {
                    let side = usize::from(at.translation.x > 0.0);
                    let Some(outlet) = take(side, PortKind::C13, at.translation.y + rng.range(&(-0.15..0.1))) else { continue };
                    let mut ends = Vec::new();
                    for c in [coupler, Coupler::C14] {
                        let mut end = PowerCordEnd::of(c, rng);
                        (end.exit, end.color, end.locking) = (Exit::Straight, feeds[side], false);
                        end.cable = if c == Coupler::C19 { 9.0 * MM } else { 7.0 * MM };
                        ends.push((a.part_keyed(format!("{end:?}"), || end.build(rng)), end.cable_exit()));
                    }
                    let cord_ends = [
                        CordEnd { part: ends[0].0, at, exit: ends[0].1, link },
                        CordEnd { part: ends[1].0, at: outlet, exit: ends[1].1, link: 0 },
                    ];
                    let (from, to): (Vec3, Vec3) = (at.translation.into(), outlet.translation.into());
                    let mid = Vec3::new(
                        from.x + (to.x - from.x) * rng.range(&(0.4..0.8)),
                        from.y.min(to.y) - rng.range(&(0.0..0.12)),
                        0.5 * (from.z + to.z) + 0.04,
                    );
                    let via = Via::at(mid).room(Vec3::new(0.03, 0.03, 0.03));
                    let cable = Cable::power_cord(ends[0].1.diameter, feeds[side]);
                    cord(a, cord_ends, [&[m], &[pdus[side].1]], &[via], &cable, lay, rng);
                    power += 1;
                }
                RearPlug::Network => {
                    if plugged >= jacks {
                        continue;
                    }
                    plugged += 1;
                    let part = a
                        .part_keyed(format!("{:?}", Rj45Plug { jacket: patch_color, boot: Some(patch_color), ..patch.clone() }), || {
                            Rj45Plug { jacket: patch_color, boot: Some(patch_color), ..patch.clone() }.build(rng)
                        });
                    let p = crate::assemblies::fasteners::place(a, link, part, at, &[m]);
                    let exit = patch.cable_exit().placed(at);
                    strands.push((p, exit, exit.point()));
                }
            }
        }
    }
    let network = strands.len();
    if network > 0 {
        patch_bundle(a, &strands, &Cable::patch(patch.category.name(), patch.cable, patch_color), roof, lay, rng);
    }
    (power, network)
}

fn patch_bundle(
    a: &mut Assembly,
    strands: &[(usize, CableExit, Vec3)],
    cable: &Cable,
    roof: (&[(Vec3, Vec2)], f32),
    lay: &Lay,
    rng: &mut Rng,
) {
    let r = 0.5 * cable.diameter;
    let lo = strands.iter().map(|s| s.2).fold(Vec3::MAX, Vec3::min);
    let hi = strands.iter().map(|s| s.2).fold(Vec3::MIN, Vec3::max);
    let x = 0.5 * (lo.x + hi.x) + rng.range(&(0.03..0.08));
    let z = lo.z - rng.range(&(0.06..0.12));
    let bottom = Vec3::new(x, lo.y - 0.05, z);
    let out = up_through(roof.0, x, z, roof.1, rng).at;
    let below = Vec3::new(out.x, roof.1 - 0.25, out.z);
    let spine = layout::resample(&crate::cabling::path::rounded(&[bottom, Vec3::new(x, below.y - 0.2, z), below, out], 0.1), 0.01);
    let along = |p: Vec3| (p.y - bottom.y).max(0.0);
    let parts: Vec<Strand> = strands
        .iter()
        .map(|s| Strand {
            radius: r,
            join: along(s.2) + rng.range(&(0.02..0.08)),
            leave: f32::MAX,
            enter: Vec2::from_angle(rng.range(&(0.0..std::f32::consts::TAU))) * 2.0 * r,
        })
        .collect();
    let first = parts.iter().map(|s| s.join).fold(f32::MAX, f32::min);
    let total = crate::cabling::path::length(&spine);
    let ties = bundle::tie_stations(first + 0.1, total - 0.05, rng.range(&(0.2..0.4)), lay, rng);
    let laid = bundle::lay(&spine, Vec3::X, &parts, &ties, lay, rng);
    for ((plug, exit, _), path) in strands.iter().zip(&laid.paths) {
        if path.len() < 2 {
            continue;
        }
        let join = End::new(path[0], -(path[1] - path[0]).normalize_or(Vec3::Y));
        let mut full = layout::route(exit.end(0.5 * exit.diameter), &[], join, cable, lay, rng);
        full.extend_from_slice(&path[1..]);
        a.dress(Dressing::new(cable.laid(&full, exit.at.transform_vector3(Vec3::X), rng), &[*plug]));
    }
    let color = Some(*rng.choose(&[Vec3::new(0.82, 0.8, 0.72), Vec3::splat(0.025)]));
    for at in &laid.ties {
        let y = at.frame.translation.y;
        let held: Vec<usize> =
            strands.iter().zip(&laid.paths).filter(|(_, p)| p.first().is_some_and(|q| q.y < y)).map(|(s, _)| s.0).collect();
        if held.is_empty() {
            continue;
        }
        let mut tie = crate::Part::new("dressing", "Cable tie");
        dress::tie(&mut tie, at, &[], color, lay, rng);
        a.dress(Dressing::new(tie, &held));
    }
}

const RAILED: usize = 17;

type Model = ((ServerRole, u32, bool), Assembly, Vec<Vec2>, ServerSpec);

const MODELS: usize = 4;

fn servers(rack: &mut Rack, top: u32, flange: f32, span: f32, rng: &mut Rng) -> (Vec<usize>, Vec<Inserted>) {
    let mut models: Vec<Model> = Vec::new();
    let mut last: Vec<usize> = Vec::new();
    let mut inserted = Vec::new();
    let mut count = 0;
    let mut u = 1;
    while u <= top {
        if rng.chance(0.1) {
            u += 1;
            continue;
        }
        let (role, units) = rng.weighted(&[
            ((ServerRole::Compute, 1), 4.0),
            ((ServerRole::Compute, 2), 3.0),
            ((ServerRole::Compute, 4), 0.4),
            ((ServerRole::Storage, 2), 1.0),
            ((ServerRole::Storage, 4), 0.5),
        ]);
        let units = if u + units - 1 > top { 1 } else { units };
        let role = if units == 1 { ServerRole::Compute } else { role };
        let rails = count < RAILED;
        let key = (role, units, rails);
        let fitting: Vec<usize> = (0..models.len()).filter(|&i| models[i].0.2 == rails && u + models[i].0.1 - 1 <= top).collect();
        let index = match models.iter().position(|(k, _, _, _)| *k == key) {
            Some(i) => i,
            None if models.len() >= MODELS && !fitting.is_empty() => *rng.choose(&fitting),
            None => {
                let mut spec = if role == ServerRole::Storage { ServerSpec::storage(units, rng) } else { ServerSpec::compute(units, rng) };
                (spec.rails, spec.post_flange, spec.rail_span) = (rails, flange, Some(span));
                let mut server = rack_server(&spec, rng);
                racked(&mut server);
                let holes = spec.ear_holes().iter().map(|h| Vec2::new(h.x, h.y)).collect();
                models.push((key, server, holes, spec));
                models.len() - 1
            }
        };
        let ((_, units, _), server, holes, spec) = &models[index];
        let units = *units;
        let first_joint = rack.a.articulation.joints.len();
        let members = rack.insert(server.clone(), u, units, holes, &last);
        let mut pulls = Vec::new();
        for (k, j) in rack.a.articulation.joints.iter_mut().enumerate().skip(first_joint) {
            if j.name.ends_with("_pull") {
                j.rest = 0.85;
                pulls.push(k);
            }
        }
        last = members.last().map_or(Vec::new(), |&m| vec![m]);
        inserted.push(Inserted { members, spec: spec.clone(), pulls });
        count += 1;
        u += units;
    }
    (last, inserted)
}

fn racked(server: &mut Assembly) {
    let mut first: Vec<Option<usize>> = vec![None; server.articulation.links.len()];
    for m in 0..server.members.len() {
        let link = server.members[m].link;
        match first[link] {
            None => first[link] = Some(m),
            Some(f) if link != 0 && !needs(server, m, f) => server.members[m].after.push(f),
            Some(_) => {}
        }
    }
    let mut seen = vec![false; server.articulation.links.len()];
    for m in 0..server.members.len() {
        let own = server.parts[server.members[m].part].articulation.links.len();
        server.members[m].link_hulls = (1..own).map(|l| (l, Vec::new())).collect();
        let link = server.members[m].link;
        if link != 0 && !seen[link] {
            seen[link] = true;
            server.collide_box(m);
        } else {
            server.uncollided(m);
        }
    }
}

fn needs(a: &Assembly, m: usize, f: usize) -> bool {
    let mut stack = a.members[m].after.clone();
    let mut seen = vec![false; m];
    while let Some(d) = stack.pop() {
        if d == f {
            return true;
        }
        if !std::mem::replace(&mut seen[d], true) {
            stack.extend_from_slice(&a.members[d].after);
        }
    }
    false
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn empty_cabinets_stand_where_their_geometry_says() {
        let mut rng = Rng::new(9);
        for (units, width) in [(42, 0.6), (48, 0.8)] {
            let cabinet = ServerCabinet { units, width, depth: 1.2 };
            let built = cabinet.build(&mut rng);
            built.assembly.validate().unwrap();
            let part = built.assembly.build(&built.assembly.complete()).part;
            let (b, outer) = (part.bounds(), cabinet.bounds());
            assert!(b.min.y.abs() < 1e-3, "{units}U: on the floor, {b:?}");
            let inside = b.min.cmpge(outer.min - 1e-3).all() && b.max.x <= outer.max.x + 1e-3 && b.max.z <= outer.max.z + 1e-3;
            assert!(inside, "{units}U: {b:?} past {outer:?}");
            let face = cabinet.rack_origin().translation;
            let rails: Vec<f32> = built
                .assembly
                .members
                .iter()
                .filter(|m| built.assembly.parts[m.part].kind == "rack_rail")
                .map(|m| m.at.translation.z)
                .collect();
            assert!(rails.iter().any(|z| (z - face.z).abs() < 1e-4), "{units}U: rails at {rails:?}, origin at {face}");
            assert!(built.span > 0.6 && built.post_flange > 0.0);
        }
    }

    #[test]
    fn server_racks_keep_their_parts_in_the_cabinet() {
        let a = server_rack(&mut Rng::new(4));
        a.validate().unwrap();
        let built = a.build(&a.complete());
        assert!(built.part.hulls.len() <= 60, "{} hulls", built.part.hulls.len());
    }
}
