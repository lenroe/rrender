use std::f32::consts::PI;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;

use super::{Run, dress_leaving, floor, harness, kit, plug_size, stud_for, trail};
use crate::assemblies::fasteners::{self, length_in, screw_at};
use crate::assembly::Assembly;
use crate::cabling::{Cable, CableExit, Lay, Via};
use crate::families::fluid::{
    CETOP, CompressionFitting, CompressionStyle, DIN_908, DirectionalValve, HOSES, HoseEnd, HoseFitting, PipeThread, PlugStyle, PortThread,
    ScrewPlug,
};
use crate::families::housings::{BasePlate, Machining};
use crate::families::pneumatics::{
    CAVITIES, CartridgeFunction, CartridgeValve, Connection, GaugeCase, HydraulicManifold, PressureGauge, RANGES, SandwichValve,
};
use crate::families::screws::length_into;
use crate::mesh::along;
use crate::metric::{MM, Metric};

pub fn hydraulic_block(rng: &mut Rng) -> Assembly {
    let block = if rng.chance(0.7) {
        let pattern = &CETOP[if rng.chance(0.7) { 0 } else { 1 }];
        HydraulicManifold::with_stations(pattern, 1 + rng.below(4) as u32, rng)
    } else {
        let cav = &CAVITIES[rng.below(CAVITIES.len())];
        HydraulicManifold::cartridge_block(vec![cav; 2 + rng.below(4)], rng)
    };
    let screws = kit(rng);
    let s = block.size();
    let mut a = Assembly::new(
        "hydraulic_block",
        format!(
            "Hydraulic block, {}, on a base plate",
            match block.pattern {
                Some(p) if block.stations == 1 => format!("subplate {}", p.name),
                Some(p) => format!("{} stations {}", block.stations, p.name),
                None => format!("{} cartridges {}", block.cavities.len(), block.cavities[0].name),
            }
        ),
    );

    let holes = block.mount_holes();
    let screw = Metric::of(holes[0].1 / MM);
    let grip = holes[0].2;
    let len = length_into(screw, grip, 1.2);
    let engaged = len * MM - grip;
    let thickness = (engaged / MM + rng.range(&(3.0..10.0))).round().max(15.0) * MM;
    let margin = rng.range(&(30.0..60.0)) * MM;
    let plate_size = Vec2::new(s.x + 2.0 * margin, s.z + 2.0 * margin);
    let mut plate = BasePlate::new(plate_size.x, plate_size.y, thickness, Metric::of(10.0), rng);
    let depth = engaged + 1.0 * MM;
    for (c, _, _) in &holes {
        plate.top.push(Machining::Tapped { at: Vec2::new(c.x, c.z), size: screw, depth });
    }
    let pp = a.part(plate.build(rng));
    let pm = a.place(pp, Affine3A::IDENTITY, &[]);
    let on = Affine3A::from_translation(Vec3::new(0.0, thickness, 0.0));
    let bp = a.part(block.build(rng));
    let bm = a.place(bp, on, &[pm]);
    for (seat, d, _) in holes {
        let sp = screws.cap_screw(&mut a, rng, Metric::of(d / MM), len);
        fasteners::place(&mut a, 0, sp, on * screw_at(seat, Vec3::NEG_Y), &[bm]);
    }

    let mut solenoids = Vec::new();
    if let Some(pattern) = block.pattern {
        let mut valve = DirectionalValve::sample(rng);
        valve.ng10 = pattern.bolt >= 6.0;
        valve.screw_heads = false;
        let vscrew = valve.screw();
        let half = valve.half();
        for face in block.station_faces() {
            let face = on * face;
            let mut after = bm;
            let mut stack = 0.0;
            for _ in 0..[0, 0, 0, 1, 1, 2][rng.below(6)] {
                let plate = SandwichValve::new(pattern, rng);
                let sp = a.part_keyed(format!("sandwich {:?} {}", plate.function, plate.knob), || plate.build(rng));
                let m = a.place(sp, face * Affine3A::from_translation(Vec3::new(0.0, stack, 0.0)), &[after]);
                a.collide_box(m);
                stack += plate.height();
                after = m;
            }
            let vp = a.part_keyed("valve", || {
                let mut part = valve.build(rng);
                part.make_rigid();
                part
            });
            let at = face * Affine3A::from_translation(Vec3::new(0.0, stack + half.y, 0.0));
            let vm = a.place(vp, at, &[after]);
            solenoids.extend(valve.cable_exits().into_iter().map(|e| (vm, e.placed(at))));
            let grip = half.y + valve.screw_seat() + stack;
            let sp = screws.cap_screw(&mut a, rng, vscrew, length_in(vscrew, grip, 3.8 * vscrew.d * MM));
            let seats: Vec<Affine3A> =
                valve.screw_holes().iter().map(|hole| at * screw_at(Vec3::new(hole.x, valve.screw_seat(), hole.z), Vec3::NEG_Y)).collect();
            fasteners::place_all(&mut a, 0, sp, &seats, &[vm]);
        }
    }

    let kinds = [
        CartridgeFunction::Solenoid,
        CartridgeFunction::Solenoid,
        CartridgeFunction::Relief,
        CartridgeFunction::Reducing,
        CartridgeFunction::Check,
        CartridgeFunction::Needle,
    ];
    let same = rng.chance(0.5).then(|| *rng.choose(&kinds));
    for (f, cav) in block.cavities() {
        let kind = same.unwrap_or_else(|| *rng.choose(&kinds));
        let v = CartridgeValve::new(cav, kind, rng);
        let vp = a.part_keyed(format!("cartridge {} {kind:?}", cav.name), || v.build(rng));
        a.place(vp, on * f, &[bm]);
    }

    let mut plug = ScrewPlug::sample(rng);
    plug.style = if rng.chance(0.7) { PlugStyle::Din908 } else { PlugStyle::Din910 };
    plug.pipe = Some(PipeThread::G);
    let two_wire = rng.chance(0.4);
    let mut hoses = Vec::new();
    for port in block.plug_ports().iter().chain(block.ports().iter().filter(|p| p.name != "M")) {
        let t = port.thread().expect("tapped");
        let hose = match t {
            PortThread::G(p) => HOSES.iter().find(|h| h.5 == p.index()),
            _ => None,
        };
        let pick = rng.below(10);
        if let (false, true, PortThread::G(p)) = (port.name.is_empty(), pick < 4, t) {
            let pipe = [6.0f32, 8.0, 12.0, 15.0, 22.0, 28.0][p.index().min(5)];
            let mut f = CompressionFitting::new(false, pipe, CompressionStyle::Stud, rng);
            f.stud = Some(stud_for(t));
            let shoulder = f.ports().last().map_or(0.0, |s| -s.at.y);
            let fp = a.part_keyed(format!("stud fitting {}", p.name), || f.build(rng));
            let m = a.place(fp, on * port.at * Affine3A::from_translation(Vec3::Y * shoulder), &[bm]);
            a.collide_box(m);
            continue;
        }
        if let (false, true, Some(size)) = (port.name.is_empty(), pick < 8, hose) {
            let bend = *rng.choose(&[0.0, 0.0, 90.0]);
            let f = HoseFitting { size, two_wire, end: HoseEnd::Agr, bend, ..HoseFitting::sample(rng) };
            let fp = a.part_keyed(format!("hose fitting {} {bend}", size.0), || f.build(rng));
            let stud = f.port();
            let into = on * port.at * Affine3A::from_rotation_x(PI);
            let rolls: Vec<Affine3A> = (0..8)
                .map(|k| {
                    into * Affine3A::from_rotation_y(k as f32 * PI / 4.0 + rng.range(&(-0.3..0.3))) * along(stud.at, stud.dir).inverse()
                })
                .filter(|at| bend == 0.0 || (-0.2..0.75).contains(&f.hose_exit().placed(*at).dir().y))
                .collect();
            let at = *rng.choose(&rolls);
            let m = a.place(fp, at, &[bm]);
            a.collide_box(m);
            hoses.push((m, f.hose_exit().placed(at), Cable::hose(f.hose_od()), port.at.transform_vector3(Vec3::Y)));
            continue;
        }
        let i = plug_size(t);
        let spec = ScrewPlug { size: &DIN_908[i], ..plug.clone() };
        let pp = a.part_keyed(format!("plug {i}"), || spec.build(rng));
        let m = a.place(pp, on * port.at, &[bm]);
        a.uncollided(m);
    }
    if let Some(port) = block.ports().iter().find(|p| p.name == "M") {
        let mut g = PressureGauge::sized(*rng.choose(&[40.0, 63.0]), rng);
        (g.connection, g.case, g.filled, g.thread) = (Connection::Back, GaugeCase::Stainless, true, PipeThread::G);
        g.range = &RANGES[7 + rng.below(4)];
        g.pipe = match port.thread() {
            Some(PortThread::G(p)) => p,
            _ => g.pipe,
        };
        let gp = a.part(g.build(rng));
        let m = a.place(gp, on * port.at, &[bm]);
        a.collide_box(m);
    }

    let bench = floor(&a);
    let lay = Lay::sample(Vec3::NEG_Y, rng).with_floor(bench);
    let edge = Vec2::new(0.5 * plate_size.x, 0.5 * plate_size.y);
    for (m, exit, hose, out) in hoses {
        let from = exit.end(5.5 * MM);
        let out = Vec3::new(out.x, 0.0, out.z).normalize_or(Vec3::X);
        let first = Via::at(from.at + from.dir * (hose.min_bend + rng.range(&(10.0..40.0)) * MM)).room(Vec3::splat(10.0 * MM));
        let reach = if out.x.abs() > 0.5 { edge.x } else { edge.y };
        let flat = Vec3::new(first.at.x, 0.0, first.at.z);
        let beyond = flat - out * flat.dot(out) + out * (reach + rng.range(&(0.4..1.2)) * hose.min_bend);
        let drop = Via::at(beyond + Vec3::Y * (thickness + 0.5 * hose.diameter + rng.range(&(0.0..30.0)) * MM))
            .room(Vec3::new(20.0, 5.0, 20.0) * MM);
        let (path, at) = trail(from, &[first, drop], rng.range(&(0.15..0.45)), &hose, &lay, rng);
        dress_leaving(&mut a, &path, at, &hose, &[m], &[], rng);
    }
    if !solenoids.is_empty() {
        let cable = Cable::multicore(3, 0.75, rng);
        let side = if rng.chance(0.5) { 1.0f32 } else { -1.0 };
        let tied = rng.chance(0.3 + 0.5 * lay.tidiness);
        for end in [1.0f32, -1.0] {
            let group: Vec<&(usize, CableExit)> = solenoids.iter().filter(|(_, e)| e.dir().x * end > 0.0).collect();
            let Some(first) = group.first() else { continue };
            let x = group.iter().map(|(_, e)| e.point().x * end).fold(f32::MIN, f32::max) * end + end * rng.range(&(35.0..70.0)) * MM;
            let y = first.1.point().y;
            let off = |rng: &mut Rng, z: f32| {
                Via::at(Vec3::new(x + end * rng.range(&(0.0..20.0)) * MM, y - rng.range(&(0.0..15.0)) * MM, z)).room(Vec3::splat(6.0 * MM))
            };
            let (z0, z1) = (side * (edge.y + rng.range(&(20.0..50.0)) * MM), side * (edge.y + rng.range(&(70.0..160.0)) * MM));
            if tied && group.len() > 1 {
                let runs = group
                    .iter()
                    .map(|&&(vm, exit)| {
                        let z = exit.point().z;
                        Run { from: exit.end(4.0 * MM), via: vec![off(rng, z)], cable: cable.clone(), needs: vec![vm] }
                    })
                    .collect();
                let start = group.iter().map(|(_, e)| e.point().z * side).fold(f32::MIN, f32::max) * side + side * 20.0 * MM;
                let corners = [
                    Vec3::new(x, y - 10.0 * MM, start),
                    Vec3::new(x + end * rng.range(&(0.0..30.0)) * MM, thickness + 0.3 * (y - thickness), z0),
                    Vec3::new(x + end * rng.range(&(20.0..80.0)) * MM, bench, z1),
                ];
                harness(&mut a, runs, &corners, rng.range(&(40.0..90.0)) * MM, 0.05..0.3, &lay, rng);
            } else {
                for &&(vm, exit) in &group {
                    let low = thickness + rng.range(&(0.2..0.6)) * (y - thickness);
                    let drop = Via::at(Vec3::new(x + end * rng.range(&(0.0..40.0)) * MM, low, z0 + side * rng.range(&(0.0..40.0)) * MM))
                        .room(Vec3::splat(10.0 * MM));
                    let (path, at) = trail(exit.end(4.0 * MM), &[drop], low - bench + rng.range(&(0.05..0.3)), &cable, &lay, rng);
                    dress_leaving(&mut a, &path, at, &cable, &[vm], &[], rng);
                }
            }
        }
    }
    a
}
