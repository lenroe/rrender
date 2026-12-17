use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;

use super::{CordEnd, box_round, loose_cord, mostly_closed};
use crate::assembly::{Assembly, Dressing};
use crate::cabling::bundle::{self, Strand};
use crate::cabling::kinds::Section;
use crate::cabling::{Cable, CableExit, Lay, dress, layout};
use crate::families::networking::{
    CableEnd, Coupler, Exit, FiberConnector, FiberStyle, FormFactor, KeystoneJack, Media, NetworkSwitch, PatchPanel, PatchPanelStyle,
    PortKind, PowerCordEnd, Rj45Plug, Transceiver, cord_color,
};
use crate::metric::MM;

type Plug = (usize, CableExit);

struct CageKit {
    form: FormFactor,
    module: (Transceiver, usize),
    fiber: Option<(Plug, Cable)>,
    dac: (Plug, Cable),
}

impl CageKit {
    fn new(a: &mut Assembly, form: FormFactor, rng: &mut Rng) -> Self {
        let t = Transceiver::of(form, rng);
        let module = (t.clone(), a.part(t.build(rng)));
        let style = match t.media {
            Media::Mpo { fibers } => FiberStyle::Mpo { fibers: if fibers > 12 { 24 } else { 12 } },
            _ => *rng.choose(&[FiberStyle::LcDuplex, FiberStyle::LcDuplex, FiberStyle::LcUniboot]),
        };
        let fiber = (t.media != Media::Rj45).then(|| {
            let fc = FiberConnector::of(style, rng);
            let exits = fc.cable_exits();
            let split = exits[exits.len() - 1].point().x - exits[0].point().x;
            let exit = CableExit::new(0.5 * (exits[0].point() + exits[exits.len() - 1].point()), Vec3::Z, exits[0].diameter);
            let mut cable = Cable::fiber(exits.len() == 2, exits[0].diameter, fc.grade.jacket());
            if split > 0.0 {
                cable.section = Section::Twin { split: [split; 2] };
            }
            ((a.part(fc.build(rng)), exit), cable)
        });
        let d = CableEnd::of(form, rng);
        let cable = if d.active { Cable::fiber(false, d.cable, d.jacket) } else { Cable::twinax(d.cable, d.jacket) };
        let dac = ((a.part(d.build(rng)), d.cable_exit()), cable);
        Self { form, module, fiber, dac }
    }
}

pub(super) fn populated_switch(rng: &mut Rng) -> Assembly {
    let switch = NetworkSwitch::sample(rng);
    let mut a = Assembly::new("populated_switch", String::new());
    let sp = a.part(switch.build(rng));
    let s = a.place(sp, Affine3A::IDENTITY, &[]);
    let lay = Lay::sample(Vec3::NEG_Y, rng).with_floor(a.parts[sp].bounds().min.y);
    let ports = switch.ports();
    let access = switch.access as usize;
    let fill = rng.range(&(0.25..1.0));
    let cords: Vec<(usize, Rj45Plug)> = (0..rng.count(&(1..4)))
        .map(|_| {
            let p = Rj45Plug::sample(rng);
            (a.part(p.build(rng)), p)
        })
        .collect();
    let reach = rng.range(&(0.08..0.25));
    let plugged_ends = rng.range(&(0.2..0.8));
    let long = |rng: &mut Rng| reach * rng.range(&(0.6..1.25));
    let (mut plugs, mut modules, mut fibers, mut dacs) = (0, 0, 0, 0);
    let mut kits: Vec<CageKit> = Vec::new();
    let mut boxes = 24;
    let mut boxed = |a: &mut Assembly, m: usize| {
        if boxes > 0 {
            a.collide_box(m);
            boxes -= 1;
        } else {
            a.uncollided(m);
        }
    };
    for (i, port) in ports.iter().enumerate() {
        let uplink = i >= access && i < access + switch.uplinks.count as usize;
        match port.kind {
            PortKind::Rj45 if i < access => {
                if rng.chance(fill) {
                    let (part, plug) = rng.choose(&cords);
                    let cable = Cable::patch(plug.category.name(), plug.cable, plug.jacket);
                    let end = CordEnd { part: *part, at: port.at, exit: plug.cable_exit(), link: 0 };
                    let free = rng.chance(plugged_ends).then_some((*part, plug.cable_exit()));
                    let m = loose_cord(&mut a, end, &[s], free, long(rng), &cable, &lay, rng);
                    if plugs % 8 == 0 {
                        boxed(&mut a, m[0]);
                    }
                    plugs += 1;
                }
            }
            PortKind::Sfp | PortKind::Qsfp | PortKind::QsfpDd => {
                if modules >= 20 || !rng.chance(if uplink { 0.75 } else { fill }) {
                    continue;
                }
                let form = match (port.kind, uplink) {
                    (PortKind::Qsfp, _) => FormFactor::Qsfp28,
                    (PortKind::QsfpDd, _) => FormFactor::QsfpDd,
                    (_, true) => switch.uplinks.form,
                    _ => switch.access_form.unwrap_or(FormFactor::SfpPlus),
                };
                let k = match kits.iter().position(|c| c.form == form) {
                    Some(k) => k,
                    None => {
                        kits.push(CageKit::new(&mut a, form, rng));
                        kits.len() - 1
                    }
                };
                let kit = &kits[k];
                if rng.chance(0.75) {
                    let (t, tp) = &kit.module;
                    let m = a.place(*tp, port.at, &[s]);
                    boxed(&mut a, m);
                    mostly_closed(&mut a, m, 0.85);
                    modules += 1;
                    if let Some(((part, exit), cable)) = kit.fiber.as_ref().filter(|_| rng.chance(0.75)) {
                        let end = CordEnd { part: *part, at: port.at * t.receptacle(), exit: *exit, link: 0 };
                        let free = rng.chance(plugged_ends).then_some((*part, *exit));
                        loose_cord(&mut a, end, &[m], free, long(rng), cable, &lay, rng);
                        fibers += 1;
                    }
                } else {
                    let ((part, exit), cable) = &kit.dac;
                    let end = CordEnd { part: *part, at: port.at, exit: *exit, link: 0 };
                    let free = rng.chance(plugged_ends).then_some((*part, *exit));
                    let m = loose_cord(&mut a, end, &[s], free, long(rng) + 0.15, cable, &lay, rng);
                    boxed(&mut a, m[0]);
                    dacs += 1;
                }
            }
            PortKind::Rj45 if rng.chance(0.3) => {
                let blue = Vec3::new(0.05, 0.2, 0.6);
                let plug = Rj45Plug { boot: Some(blue), jacket: blue, ..Rj45Plug::sample(rng) };
                let part = a.part(plug.build(rng));
                let cable = Cable::patch(plug.category.name(), plug.cable, blue);
                let end = CordEnd { part, at: port.at, exit: plug.cable_exit(), link: 0 };
                loose_cord(&mut a, end, &[s], None, long(rng), &cable, &lay, rng);
            }
            PortKind::C14 if rng.chance(0.85) => {
                let mut end = PowerCordEnd::of(Coupler::C13, rng);
                end.exit = Exit::Straight;
                let part = a.part_keyed(format!("{end:?}"), || end.build(rng));
                let cable = Cable::power_cord(end.cable, end.color);
                let cord = CordEnd { part, at: port.at, exit: end.cable_exit(), link: 0 };
                let m = if rng.chance(0.35) {
                    coiled_cord(&mut a, cord, &[s], &cable, &lay, rng)
                } else {
                    loose_cord(&mut a, cord, &[s], None, long(rng) + 0.1, &cable, &lay, rng)[0]
                };
                boxed(&mut a, m);
            }
            _ => {}
        }
    }
    a.name = format!(
        "Switch {} with {plugs} patch cord{}, {modules} transceiver{} ({fibers} fiber cords), {dacs} DAC/AOC cable{}",
        switch.model,
        plural(plugs),
        plural(modules),
        plural(dacs)
    );
    a
}

fn coiled_cord(a: &mut Assembly, end: CordEnd, after: &[usize], cable: &Cable, lay: &Lay, rng: &mut Rng) -> usize {
    let plug = super::fasteners::place(a, 0, end.part, end.at, after);
    let exit = end.exit.placed(end.at);
    let drop = layout::hang(exit.end(0.5 * exit.diameter), rng.range(&(0.1..0.2)), cable, lay, rng);
    let n = drop.len();
    let up = -lay.down;
    let heading = (drop[n - 1] - drop[n - 2]).reject_from(up).normalize_or(up.any_orthonormal_vector());
    let frame = Affine3A::from_mat3_translation(glam::Mat3::from_cols(heading, up.cross(heading), up), drop[n - 1]);
    let radius = rng.range(&(0.05..0.09));
    let turns = rng.range(&(2.5..5.0));
    let coil = layout::coil(frame, radius, turns, cable, rng);
    let mut path = drop;
    path.extend_from_slice(&coil[1..]);
    let mut part = cable.laid(&path, up, rng);
    let local: Vec<Vec3> = coil.iter().map(|p| frame.inverse().transform_point3(*p)).collect();
    let across: Vec<f32> = local.iter().filter(|p| p.y > 1.8 * radius && p.x.abs() < 0.2 * radius).map(|p| p.z).collect();
    if across.len() >= 2 {
        let mid = 0.5 * (across.iter().fold(f32::MAX, |a, &b| a.min(b)) + across.iter().fold(f32::MIN, |a, &b| a.max(b)));
        let tie_frame = frame
            * Affine3A::from_mat3_translation(glam::Mat3::from_cols(Vec3::Y, Vec3::NEG_Z, Vec3::NEG_X), Vec3::new(0.0, 2.0 * radius, mid));
        let r = 0.5 * cable.diameter;
        let round = |k: i32| Vec2::from_angle(std::f32::consts::TAU * k as f32 / 12.0) * r;
        let section: Vec<Vec2> = across.iter().flat_map(|&z| (0..12).map(move |k| Vec2::new(0.0, mid - z) + round(k))).collect();
        let at = bundle::TieAt { frame: tie_frame, section: crate::mesh::convex_hull(&section) };
        dress::tie(&mut part, &at, &[], None, lay, rng);
    }
    a.dress(Dressing::new(part, &[plug]));
    plug
}

fn plural(n: usize) -> &'static str {
    if n == 1 { "" } else { "s" }
}

pub fn racked_switch(switch: &NetworkSwitch, rng: &mut Rng) -> Assembly {
    let mut a = Assembly::new("populated_switch", String::new());
    let sp = a.part(switch.build(rng));
    let s = a.place(sp, Affine3A::IDENTITY, &[]);
    let fill = rng.range(&(0.3..0.9));
    let mut modules: Vec<(FormFactor, usize)> = Vec::new();
    let mut count = 0;
    for (i, port) in switch.ports().iter().enumerate() {
        let form = match port.kind {
            PortKind::Qsfp => FormFactor::Qsfp28,
            PortKind::QsfpDd => FormFactor::QsfpDd,
            PortKind::Sfp if i >= switch.access as usize => switch.uplinks.form,
            PortKind::Sfp => switch.access_form.unwrap_or(FormFactor::SfpPlus),
            _ => continue,
        };
        if !rng.chance(fill) {
            continue;
        }
        let part = match modules.iter().find(|m| m.0 == form) {
            Some(&(_, part)) => part,
            None => {
                let part = a.part(Transceiver::of(form, rng).build(rng));
                modules.push((form, part));
                part
            }
        };
        let axis = port.at.transform_vector3(Vec3::Z);
        let name = format!("module{count}");
        let slide = crate::Joint::prismatic(name.clone(), 0, 0, axis, 0.0..0.75 * form.inside()).held().at_rest(0.9);
        let link = a.joint(name, slide);
        let m = a.place_on(link, part, port.at, &[s]);
        a.collide_box(m);
        mostly_closed(&mut a, m, 0.85);
        count += 1;
    }
    a.name = format!("{}, {count} transceiver{} in its cages", a.parts[sp].name, if count == 1 { "" } else { "s" });
    a
}

pub(super) fn patch_panel_assembly(rng: &mut Rng) -> Assembly {
    let mut panel = PatchPanel::sample(rng);
    panel.support_bar = true;
    let mut a = Assembly::new("patch_panel_assembly", String::new());
    let pp = a.part(panel.build(rng));
    let p = a.place(pp, Affine3A::IDENTITY, &[]);
    let lay = Lay::sample(Vec3::NEG_Y, rng).with_floor(a.parts[pp].bounds().min.y);
    let mut jacks: Vec<(Affine3A, usize, Vec3)> = Vec::new();
    match panel.style {
        PatchPanelStyle::Keystone => {
            let mut jack = KeystoneJack::sample(rng);
            (jack.category, jack.shutter) = (panel.category, false);
            let k = a.part(jack.build(rng));
            let seats = panel.keystone_seats();
            for (i, seat) in seats.iter().enumerate() {
                let m = super::fasteners::place(&mut a, 0, k, *seat, &[p]);
                if i % 6 == 0 {
                    let group: Vec<Vec3> = seats[i..(i + 6).min(seats.len())].iter().map(|s| s.translation.into()).collect();
                    let mut pts = group.clone();
                    pts.extend(group.iter().map(|q| *q + Vec3::Z * panel.back()));
                    a.collide(m, vec![box_round(&pts, 10.0 * MM)]);
                }
                jacks.push((*seat * jack.port().at, m, Vec3::from(seat.translation) + Vec3::new(0.0, 1.0 * MM, panel.back() - 2.0 * MM)));
            }
        }
        PatchPanelStyle::Fixed => {
            for q in panel.ports() {
                let c: Vec3 = q.at.translation.into();
                jacks.push((q.at, p, Vec3::new(c.x, c.y, panel.back() - 1.0 * MM)));
            }
        }
    }
    let wired = ((jacks.len() as f32) * rng.range(&(0.5..1.0))).ceil() as usize;
    let cables = lacing_bar_bundle(&mut a, &panel, &jacks[..wired], &lay, rng);
    let cords: Vec<(usize, Rj45Plug)> = (0..rng.count(&(1..3)))
        .map(|_| {
            let c = cord_color(rng);
            let plug = Rj45Plug { category: panel.category, boot: Some(c), jacket: c, ..Rj45Plug::sample(rng) };
            (a.part(plug.build(rng)), plug)
        })
        .collect();
    let fill = rng.range(&(0.0..0.8));
    let reach = rng.range(&(0.08..0.25));
    let mut plugged = 0;
    for (i, (port, host, _)) in jacks.iter().enumerate() {
        if rng.chance(fill) {
            let (part, plug) = rng.choose(&cords);
            let cable = Cable::patch(plug.category.name(), plug.cable, plug.jacket);
            let end = CordEnd { part: *part, at: *port, exit: plug.cable_exit(), link: 0 };
            let free = rng.chance(0.4).then_some((*part, plug.cable_exit()));
            let m = loose_cord(&mut a, end, &[*host], free, reach * rng.range(&(0.6..1.25)), &cable, &lay, rng);
            if i % 12 == 0 {
                a.collide_box(m[0]);
            }
            plugged += 1;
        }
    }
    a.name = format!(
        "Patch panel {} ports {}, {cables} cables to the lacing bar, {plugged} patch cords",
        panel.ports,
        if panel.style == PatchPanelStyle::Keystone { "with keystone jacks" } else { "fixed" },
    );
    a
}

fn lacing_bar_bundle(a: &mut Assembly, panel: &PatchPanel, jacks: &[(Affine3A, usize, Vec3)], lay: &Lay, rng: &mut Rng) -> usize {
    let Some((bar_z, bar_top, shelf)) = panel.lacing_bar() else { return 0 };
    if jacks.is_empty() {
        return 0;
    }
    let d = rng.range(&(5.6..6.6)) * MM;
    let color = *rng.choose(&[Vec3::new(0.05, 0.2, 0.55), Vec3::splat(0.45), Vec3::splat(0.8), Vec3::new(0.75, 0.6, 0.05)]);
    let cable =
        Cable { name: format!("Installation cable {} U/UTP, Ø{:.1} mm", panel.category.name(), d / MM), ..Cable::patch("", d, color) };
    let cable = Cable { stiffness: 0.55, min_bend: 6.0 * d, ..cable };
    let side = if rng.chance(0.5) { 1.0 } else { -1.0 };
    let reach = 0.5 * crate::families::networking::OPENING;
    let far = jacks.iter().map(|j| side * j.2.x).fold(f32::INFINITY, f32::min) * side - side * 10.0 * MM;
    let r_bundle = crate::cabling::path::bundle_radius(jacks.len(), 0.5 * d);
    let (y, z) = (bar_top + r_bundle + 0.5 * MM, bar_z + 0.5 * shelf.max(2.0 * r_bundle));
    let end_x = side * (reach + rng.range(&(25.0..60.0)) * MM);
    let floor = lay.floor.unwrap_or(y - 0.1);
    let back = Vec3::new(end_x + side * rng.range(&(0.0..0.04)), y + rng.range(&(-0.01..0.02)), bar_z - rng.range(&(0.08..0.18)));
    let corners = [
        Vec3::new(far, y, z),
        Vec3::new(end_x, y, z),
        back,
        Vec3::new(back.x + side * rng.range(&(0.0..0.1)), floor + r_bundle, back.z - rng.range(&(0.05..0.25))),
    ];
    let spine = layout::settle(&crate::cabling::path::rounded(&corners, 4.0 * d), &cable, lay, [0.0, 0.0]);
    let spine_len = crate::cabling::path::length(&spine);
    let strands: Vec<Strand> = jacks
        .iter()
        .map(|j| Strand {
            radius: 0.5 * d,
            join: (side * (j.2.x - far)).max(0.0),
            leave: spine_len,
            enter: Vec2::new(rng.range(&(0.3..0.9)), rng.range(&(-0.5..0.5))) * r_bundle,
        })
        .collect();
    let bar_end = (end_x - far).abs();
    let pitch = rng.range(&(50.0..110.0)) * MM;
    let ties = bundle::tie_stations(20.0 * MM, bar_end - 10.0 * MM, pitch, lay, rng);
    let laid = bundle::lay(&spine, Vec3::Y, &strands, &ties, lay, rng);
    let mut part = crate::Part::new("dressing", format!("{} cables on the lacing bar", jacks.len()));
    let members: Vec<usize> = jacks.iter().map(|j| j.1).collect();
    for ((_, member, back_at), path) in jacks.iter().zip(&laid.paths) {
        if path.len() < 2 {
            continue;
        }
        let from = crate::cabling::End::new(*back_at, Vec3::NEG_Z);
        let lead = from.at + from.dir * 8.0 * MM;
        let into = (path[1] - path[0]).normalize_or(Vec3::X * side);
        let mut breakout = vec![from.at, lead];
        breakout.extend(layout::span(lead, Vec3::NEG_Z, path[0], into, 0.02, &cable, lay, rng));
        let breakout = layout::settle(&breakout, &cable, lay, [8.0 * MM, 0.0]);
        let mut whole = breakout;
        whole.extend_from_slice(&path[1..]);
        cable.add(&mut part, &whole, Vec3::Y, rng);
        if rng.chance(0.5 * lay.tidiness) {
            let (at, dir) = crate::cabling::path::along(&whole, rng.range(&(25.0..45.0)) * MM);
            dress::flag(&mut part, at, dir, 0.5 * cable.diameter, rng);
        }
        let hanging = layout::hang(from, rng.range(&(0.2..0.5)), &cable, lay, rng);
        a.dress(Dressing::new(cable.laid(&hanging, Vec3::Y, rng), &[*member]).unless(&members));
    }
    let tie_color = rng.chance(0.8).then(|| *rng.choose(&[Vec3::new(0.82, 0.8, 0.72), Vec3::splat(0.025)]));
    let laced = rng.chance(0.15);
    let mut lacing = Vec::new();
    for at in &laid.ties {
        let inv = at.frame.inverse();
        let shelf_section: Vec<Vec2> =
            [(bar_z, bar_top), (bar_z + shelf, bar_top), (bar_z + shelf, bar_top - 1.5 * MM), (bar_z, bar_top - 1.5 * MM)]
                .iter()
                .map(|&(z, y)| inv.transform_point3(Vec3::new(at.frame.translation.x, y, z)).truncate())
                .collect();
        if laced {
            let mut section = at.section.clone();
            section.extend(shelf_section);
            lacing.push(bundle::TieAt { frame: at.frame, section: crate::mesh::convex_hull(&section) });
        } else {
            dress::tie(&mut part, at, &shelf_section, tie_color, lay, rng);
        }
    }
    if laced {
        dress::lacing(&mut part, &lacing, lay, rng);
    }
    let mut needs = members.clone();
    needs.dedup();
    a.dress(Dressing::new(part, &needs));
    jacks.len()
}
