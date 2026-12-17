use std::f32::consts::{FRAC_PI_2, PI};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;

use super::{Run, Tubing, dress_leaving, floor, harness, kit, plug_size, silencer_size, stud_for, trail, tube_end, tube_for};
use crate::assemblies::fasteners::{self, length_in, screw_at};
use crate::assembly::Assembly;
use crate::cabling::kinds::TubeMaterial;
use crate::cabling::{Cable, CableExit, Lay, Via};
use crate::families::electrical::{Circular, CircularConnector, DinRail};
use crate::families::electronics::DSub;
use crate::families::fluid::{DIN_908, PipeThread, PlugStyle, PushInFitting, PushInStyle, ScrewPlug, Silencer};
use crate::families::housings::{Cut, LaserPlate, PlateShape};
use crate::families::pneumatics::{
    EndConnector, Side, TerminalEndPlate, TerminalValve, ValveFunction, ValveManifold, ValveSize, housing_color,
};
use crate::mesh::Corner;
use crate::metric::{MM, Metric};

pub fn valve_terminal(rng: &mut Rng) -> Assembly {
    let size = ValveSize::sample(rng);
    let most = if size.pitch < 15.0 { 12 } else { 8 };
    let stations = [2, 3, 4, 4, 6, 6, 8, 8, 10, 12][rng.below(10)].min(most);
    let modular = rng.chance(0.3);
    let screws = kit(rng);
    let pitch = size.pitch * MM;
    let length = stations as f32 * pitch;
    let (mh, md) = size.manifold_size();

    let mut groups = Vec::new();
    if modular {
        let mut left = stations;
        while left > 0 {
            let n = *rng.choose(&[1, 2, 2, 4]).min(&left);
            groups.push(n);
            left -= n;
        }
    } else {
        groups.push(stations);
    }
    let anodize = ValveManifold::bar(size, 1, rng).anodize;
    let plate_color = if rng.chance(0.5) { Some(housing_color(rng)) } else { None };
    let connector = *rng.choose(&[EndConnector::SubD25, EndConnector::SubD25, EndConnector::SubD44, EndConnector::M12]);
    let left = TerminalEndPlate { size, side: Side::Left, connector: Some(connector), tapped: false, din_rail: true, color: plate_color };
    let right = TerminalEndPlate { size, side: Side::Right, connector: None, tapped: modular, din_rail: true, color: plate_color };
    let t = left.thickness();
    let on_plate = rng.chance(0.4);

    let conn_name = match connector {
        EndConnector::SubD25 => "Sub-D 25",
        EndConnector::SubD44 => "Sub-D 44",
        EndConnector::M12 => "M12",
    };
    let mut a = Assembly::new(
        "valve_terminal",
        format!(
            "Valve terminal, {stations} stations at {} mm, {}, {conn_name}, on a DIN rail{}",
            size.pitch,
            if modular { "modular sub-bases" } else { "bar manifold" },
            if on_plate { " on a mounting plate" } else { "" }
        ),
    );

    let margin = rng.range(&(10.0..60.0)) * MM;
    let mut rail = DinRail::new(length + 2.0 * t + 2.0 * margin, rng);
    if on_plate && rail.slots.is_none() {
        rail.slots = Some((25.0, 5.2, 36.0));
    }
    let x0 = -t - margin;
    let rail_at = Affine3A::from_translation(Vec3::new(x0, -2.0 * MM - rail.depth(), 0.0)) * Affine3A::from_rotation_y(FRAC_PI_2);
    let mut base = Vec::new();
    let (mut base_left, mut base_front, mut base_top) = (x0, 17.5 * MM, None);
    if on_plate {
        let thickness = 5.0 * MM;
        let (w, h) = (rail.length + rng.range(&(20.0..80.0)) * MM, md + rng.range(&(30.0..90.0)) * MM);
        let center = Vec3::new(x0 + 0.5 * rail.length, rail_at.translation.y - thickness, 0.0);
        (base_left, base_front, base_top) = (center.x - 0.5 * w, 0.5 * h, Some(rail_at.translation.y));
        let mut plate = LaserPlate::new(PlateShape::Rect { corner: Corner::Fillet(4.0 * MM) }, w, h, thickness, rng);
        let screws_at: Vec<Vec3> = rail.slot_centers().iter().map(|&c| rail_at.transform_point3(c)).collect();
        let picked: Vec<Vec3> =
            screws_at.iter().enumerate().filter(|(i, _)| i % 2 == 0 || *i + 1 == screws_at.len()).map(|(_, &p)| p).collect();
        for p in &picked {
            plate.cuts.push(Cut::hole(Vec2::new(p.x - center.x, -(p.z - center.z)), 4.2 * MM));
        }
        let plate_part = a.part(plate.build(rng));
        let pm = a.place(plate_part, Affine3A::from_translation(center), &[]);
        let rail_part = a.part(rail.build(rng));
        let rm = a.place(rail_part, rail_at, &[pm]);
        let sheet = if rail.deep { 1.5 * MM } else { 1.0 * MM };
        let m5 = Metric::of(5.0);
        let s = screws.cap_screw(&mut a, rng, m5, length_in(m5, sheet, thickness));
        let seats: Vec<Affine3A> = picked.iter().map(|&p| screw_at(p + Vec3::new(0.0, sheet, 0.0), Vec3::NEG_Y)).collect();
        fasteners::place_all(&mut a, 0, s, &seats, &[rm]);
        base.push(rm);
    } else {
        let rail_part = a.part(rail.build(rng));
        let rm = a.place(rail_part, rail_at, &[]);
        base.push(rm);
    }

    let left_part = a.part(left.build(rng));
    let lm = a.place(left_part, Affine3A::IDENTITY, &base);
    let mut subs = Vec::new();
    let mut x = 0.0;
    let mut prev = lm;
    for &n in &groups {
        let spec = ValveManifold { size, stations: n, modular, anodize };
        let p = a.part_keyed(format!("manifold {n}"), || spec.build(rng));
        let m = a.place(p, Affine3A::from_translation(Vec3::new(x, 0.0, 0.0)), &[prev]);
        for k in 0..n {
            subs.push((m, x, spec, k));
        }
        x += spec.length();
        prev = m;
    }
    let right_part = a.part(right.build(rng));
    let right_at = Affine3A::from_translation(Vec3::new(length, 0.0, 0.0));
    let rmember = a.place(right_part, right_at, &[prev]);

    let tie = Metric::of(size.tie);
    for (plate, at, member) in [(&left, Affine3A::IDENTITY, lm), (&right, right_at, rmember)] {
        if plate.tapped {
            continue;
        }
        let out = if plate.side == Side::Left { -1.0 } else { 1.0 };
        for (seat, _) in plate.screws() {
            let grip = seat.x.abs() + if modular { length } else { 0.0 };
            let s = screws.cap_screw(&mut a, rng, tie, length_in(tie, grip, 2.4 * size.tie * MM));
            fasteners::place(&mut a, 0, s, at * screw_at(seat, Vec3::X * -out), &[member, rmember]);
        }
    }

    let looks = TerminalValve::new(size, rng);
    let vscrew = Metric::of(size.screw);
    for (k, &(sub, x0, spec, local)) in subs.iter().enumerate() {
        let function = match rng.below(12) {
            0..=4 => ValveFunction::Single,
            5..=7 => ValveFunction::Double,
            8 => ValveFunction::MidClosed,
            9 | 10 => ValveFunction::Dual,
            _ if k + 1 == subs.len() || rng.chance(0.5) => ValveFunction::Blank,
            _ => ValveFunction::Single,
        };
        let v = TerminalValve { function, ..looks };
        let vp = a.part_keyed(format!("valve {function:?}"), || v.build(rng));
        let at = Affine3A::from_translation(Vec3::new(x0 + spec.station_x(local), mh, 0.0));
        let vm = a.place(vp, at, &[sub]);
        a.collide_box(vm);
        for (seat, _, grip) in v.screws() {
            let s = screws.cap_screw(&mut a, rng, vscrew, length_in(vscrew, grip, 2.1 * size.screw * MM));
            fasteners::place(&mut a, 0, s, at * screw_at(seat, Vec3::NEG_Y), &[vm]);
        }
    }

    let work = size.work_thread();
    let od = match size.pitch as u32 {
        10 => 4.0 * MM,
        14 => 6.0 * MM,
        18 => *rng.choose(&[6.0, 8.0]) * MM,
        _ => *rng.choose(&[8.0, 10.0]) * MM,
    };
    let elbows = rng.chance(0.35);
    let straight = PushInFitting { stud: Some(stud_for(work)), ..PushInFitting::new(od / MM, PushInStyle::Male, rng) };
    let elbow = PushInFitting { style: PushInStyle::MaleElbow, ..straight.clone() };
    let sp = a.part(straight.build(rng));
    let ep = elbows.then(|| {
        let mut part = elbow.build(rng);
        part.make_rigid();
        a.part(part)
    });
    let mut work_exits = Vec::new();
    for &(sub, x0, spec, local) in &subs {
        for (row, port) in spec.work_ports(local).into_iter().enumerate() {
            let at = Affine3A::from_translation(Vec3::new(x0, 0.0, 0.0)) * port.at;
            let (fp, exit, at) = match ep {
                Some(ep) if row == 0 => {
                    let exit = elbow.tube_exits()[0];
                    let turn = [FRAC_PI_2, -FRAC_PI_2]
                        .into_iter()
                        .map(|t| at * Affine3A::from_rotation_y(t))
                        .max_by(|p, q| exit.placed(*p).dir().y.total_cmp(&exit.placed(*q).dir().y))
                        .expect("two turns");
                    (ep, exit, turn)
                }
                _ => (sp, straight.tube_exits()[0], at),
            };
            let fm = a.place(fp, at, &[sub]);
            a.collide_box(fm);
            work_exits.push((fm, exit.placed(at), row));
        }
    }

    let supply = size.supply_thread();
    let sod = tube_for(supply);
    let sfit = PushInFitting { stud: Some(stud_for(supply)), ..PushInFitting::new(sod / MM, PushInStyle::Male, rng) };
    let sfp = a.part(sfit.build(rng));
    let mut silencer = Silencer::sample(rng);
    silencer.size = silencer_size(supply);
    let silp = a.part(silencer.build(rng));
    let mut plug = ScrewPlug::sample(rng);
    (plug.style, plug.size, plug.pipe) = (PlugStyle::Din908, &DIN_908[plug_size(supply)], Some(PipeThread::G));
    let right_silenced = rng.chance(0.4);
    let mut supply_at = None;
    for (plate, at, member) in [(&left, Affine3A::IDENTITY, lm), (&right, right_at, rmember)] {
        for port in plate.ports() {
            let pat = at * port.at;
            let m = match (plate.side, port.name) {
                (Side::Left, "1") => {
                    let fm = a.place(sfp, pat, &[member]);
                    supply_at = Some((fm, sfit.tube_exits()[0].placed(pat)));
                    fm
                }
                (Side::Left, _) => a.place(silp, pat, &[member]),
                _ if right_silenced && port.name != "1" => a.place(silp, pat, &[member]),
                _ => {
                    let pp = a.part_keyed("plug", || plug.build(rng));
                    a.place(pp, pat, &[member])
                }
            };
            a.collide_box(m);
        }
    }

    let at = left.connector_at().expect("the left plate's connector");
    let (cm, cable_exit, cable) = match connector {
        EndConnector::M12 => {
            let mut c = CircularConnector::new(Circular::M12, rng);
            (c.male, c.pins, c.angled) = (false, 8, false);
            let part = c.build(rng);
            let tip = Vec3::new(0.0, part.bounds().min.y, 0.0);
            let cp = a.part(part);
            let pose = at * Affine3A::from_rotation_x(PI);
            let cable = Cable { color: c.cable_color, ..Cable::cordset(rng) };
            (a.place(cp, pose, &[lm]), CableExit::new(tip, Vec3::NEG_Y, cable.diameter).placed(pose), cable)
        }
        _ => {
            let plug = DSub::new(left.dsub().expect("a D-sub"), true, true, rng);
            let part = plug.build(rng);
            let tip = Vec3::new(0.0, plug.axis(), part.bounds().max.z);
            let cp = a.part(part);
            let turn = Affine3A::from_cols(Vec3::Z.into(), Vec3::X.into(), Vec3::Y.into(), Vec3::new(0.0, -6.0 * MM, 0.0).into());
            let pose = at * turn * Affine3A::from_translation(Vec3::new(0.0, -plug.axis(), 0.0));
            let mut cable = Cable::multicore(4, 0.25, rng);
            cable.diameter = rng.range(&(7.0..9.5)) * MM;
            cable.min_bend = 5.0 * cable.diameter;
            cable.name = format!("Multipin cable {}×0.25 mm², Ø{:.1} mm", plug.size.positions, cable.diameter / MM);
            (a.place(cp, pose, &[lm]), CableExit::new(tip, Vec3::Z, cable.diameter).placed(pose), cable)
        }
    };
    a.collide_box(cm);

    let bench = floor(&a);
    let lay = Lay::sample(Vec3::NEG_Y, rng).with_floor(bench);
    let loose_lay = base_top.map_or(lay, |top| lay.with_floor(top));
    let tubing = Tubing::sample(rng);
    let front = work_exits.iter().map(|(_, e, _)| e.point().z).fold(base_front, f32::max);
    let gather = Vec3::new(
        match rng.below(3) {
            0 => rng.range(&(0.0..0.3)) * length,
            1 => rng.range(&(0.7..1.0)) * length,
            _ => rng.range(&(0.3..0.7)) * length,
        },
        bench,
        front + rng.range(&(40.0..110.0)) * MM,
    );
    let mut runs = Vec::new();
    for &(fm, exit, row) in &work_exits {
        let tube = tubing.tube(od, row);
        let from = tube_end(&exit);
        let reach = rng.range(&(10.0..35.0)) * MM + if row == 0 { 2.0 * od } else { 0.0 };
        let mut out = from.at + from.dir * (reach + if from.dir.y > 0.5 { 10.0 * MM } else { 0.0 });
        if from.dir.y > 0.5 {
            out += Vec3::Z * rng.range(&(10.0..30.0)) * MM;
        }
        runs.push(Run { from, via: vec![Via::at(out).room(Vec3::splat(0.3 * od))], cable: tube.clone(), needs: vec![fm, cm] });
        let ahead = Via::at(from.at + Vec3::new(0.0, if from.dir.y > 0.5 { 25.0 } else { -5.0 } * MM, rng.range(&(25.0..60.0)) * MM))
            .room(Vec3::new(8.0, 4.0, 10.0) * MM);
        let (path, at) = trail(from, &[ahead], rng.range(&(0.05..0.25)), &tube, &loose_lay, rng);
        dress_leaving(&mut a, &path, at, &tube, &[fm], &[cm], rng);
    }
    runs.push(Run { from: cable_exit.end(0.5 * cable.diameter), via: Vec::new(), cable, needs: vec![cm] });
    let run = rng.range(&(0.08..0.22));
    let aside = rng.range(&(-0.25..0.25));
    let corners = [
        gather + Vec3::Y * 0.5 * od,
        gather + Vec3::new(0.3 * aside * run, 0.5 * od, 0.5 * run),
        gather + Vec3::new(aside * run, 0.5 * od, run),
    ];
    harness(&mut a, runs, &corners, rng.range(&(50.0..120.0)) * MM, 0.03..0.2, &lay, rng);

    if let Some((fm, exit)) = supply_at {
        let tube = Cable::tube(sod, tubing.material, if rng.chance(0.6) { tubing.colors[0] } else { TubeMaterial::Pu.color(rng) });
        let from = tube_end(&exit);
        let off = Via::at(Vec3::new(base_left - rng.range(&(20.0..80.0)) * MM, bench + rng.range(&(15.0..40.0)) * MM, exit.point().z))
            .room(Vec3::new(10.0, 5.0, 30.0) * MM);
        let (path, at) = trail(from, &[off], rng.range(&(0.1..0.4)), &tube, &lay, rng);
        dress_leaving(&mut a, &path, at, &tube, &[fm], &[], rng);
    }
    a
}
