use std::f32::consts::{FRAC_PI_2, PI};

use glam::{Affine3A, Mat3, Vec3};
use rrender_model::Rng;

use super::{Run, Tubing, dress_leaving, floor, harness, kit, stud_for, trail, tube_end};
use crate::Joint;
use crate::assemblies::fasteners::{self, length_in, screw_at};
use crate::assembly::{Assembly, Dressing};
use crate::cabling::{Cable, CableExit, Lay, Via, layout};
use crate::families::electrical::CircularConnector;
use crate::families::fluid::{FlowControlValve, PIPES, PneumaticCylinder, PortThread, PushInFitting, PushInStyle};
use crate::families::pins::{ClevisPin, SplitPin};
use crate::families::pneumatics::{CylinderMount, CylinderSize, MountForm, RodAttachment, RodClevis, SensorPlug, SlotForm, SlotSensor};
use crate::mesh::along;
use crate::metric::{self, MM, Metric};

fn lying() -> Affine3A {
    Affine3A::from_mat3(Mat3::from_cols(Vec3::Z, Vec3::X, Vec3::Y))
}

pub fn cylinder_unit(rng: &mut Rng) -> Assembly {
    let bore = [32.0, 32.0, 40.0, 40.0, 50.0, 63.0, 80.0, 100.0][rng.below(8)];
    let stroke = *rng.choose(&[25.0, 40.0, 50.0, 80.0, 100.0, 125.0, 160.0, 200.0]);
    let mut cyl = PneumaticCylinder::new(bore, stroke, rng);
    let size = CylinderSize::of(cyl.size.bore);
    let screws = kit(rng);
    let mount = match rng.below(10) {
        0..=2 => Some(MountForm::Foot),
        3..=4 => Some(MountForm::Flange),
        5..=6 => Some(MountForm::RearClevis),
        7 => Some(MountForm::RearEye),
        _ => None,
    };
    let rod_end = match rng.below(10) {
        0..=3 => Some(RodAttachment::Fork),
        4..=5 => Some(RodAttachment::Eye),
        6..=7 => Some(RodAttachment::FloatingJoint),
        _ => None,
    };
    let kk = cyl.kk();
    if rod_end.is_some() {
        cyl.rod_thread.female = false;
        cyl.rod_thread.nut = Some(rng.range(&(0.0..0.15)));
    }
    let mut a = Assembly::new(
        "cylinder_unit",
        format!(
            "Cylinder unit Ø{}×{}, {}, {}",
            cyl.size.bore,
            cyl.stroke,
            match mount {
                Some(MountForm::Foot) => "feet",
                Some(MountForm::Flange) => "flange",
                Some(MountForm::RearClevis) => "rear clevis on an eye bracket",
                Some(MountForm::RearEye) => "rear eye on a clevis bracket",
                _ => "no mounting",
            },
            match rod_end {
                Some(RodAttachment::Fork) => "rod clevis",
                Some(RodAttachment::Eye) => "rod eye",
                Some(RodAttachment::FloatingJoint) => "floating joint",
                None => "rod nut",
            }
        ),
    );
    let place = lying();
    let cp = a.part(cyl.build(rng));
    let cm = a.place(cp, place, &[]);
    let length = cyl.length();
    let cap = cyl.cap();

    let tapped = Metric::of(cyl.size.mount);
    let mut mounts = Vec::new();
    if let Some(form) = mount {
        let spec = CylinderMount { steel: rng.chance(0.4), ..CylinderMount::new(size, form, rng) };
        let mp = a.part(spec.build(rng));
        let front = Affine3A::from_translation(Vec3::new(0.0, length, 0.0)) * Affine3A::from_rotation_z(PI);
        let at: Vec<Affine3A> = match form {
            MountForm::Foot => vec![Affine3A::IDENTITY, front],
            MountForm::Flange if rng.chance(0.5) => vec![front],
            _ => vec![Affine3A::IDENTITY],
        };
        for local in at {
            let m = a.place(mp, place * local, &[cm]);
            mounts.push(m);
            for (seat, dir, _, grip) in spec.cap_screws() {
                let s = screws.cap_screw(&mut a, rng, tapped, length_in(tapped, grip, 1.55 * cyl.size.mount * MM));
                fasteners::place(&mut a, 0, s, place * local * screw_at(seat, dir), &[m]);
            }
        }
        if let Some((pin_at, _, d, width)) = spec.pin() {
            let bracket_form = if form == MountForm::RearClevis { MountForm::EyeBracket } else { MountForm::ClevisBracket };
            let bracket = CylinderMount { form: bracket_form, ..spec };
            let (bpin, _, _, bwidth) = bracket.pin().expect("a bracket's pin");
            let pin_world = (place * Affine3A::from_translation(pin_at)).transform_point3(Vec3::ZERO);
            let turn = Affine3A::from_mat3(Mat3::from_cols(Vec3::Z, Vec3::Y, Vec3::NEG_X));
            let bracket_at = Affine3A::from_translation(pin_world - turn.transform_vector3(bpin)) * turn;
            let pivot = a.joint("pivot", Joint::revolute("pivot", 0, 0, Vec3::NEG_Z, pin_world, -0.1..0.6).held());
            let bp = a.part(bracket.build(rng));
            let bm = a.place_on(pivot, bp, bracket_at, &[mounts[0]]);
            let outer = width.max(bwidth);
            pin(&mut a, rng, pin_world, Vec3::Z, d, outer, &[bm], None);
        }
    }

    if let Some(form) = rod_end {
        let spec = RodClevis { kk: (kk.d / MM, kk.pitch / MM), form, stainless: rng.chance(0.2) };
        let u = cyl.rod_thread.nut.unwrap_or(0.0);
        let face = cyl.rod_end() + u * 1.5 * kk.d + 0.5 * kk.d;
        let at = place * Affine3A::from_translation(Vec3::new(0.0, face, 0.0)) * Affine3A::from_rotation_y(rng.range(&(0.0..PI)));
        let rp = a.part(spec.build(rng));
        let rm = a.place_on_member(cm, 2, rp, at, &[cm]);
        if form == RodAttachment::Fork {
            let (c, axis, d, width) = spec.pin();
            pin(&mut a, rng, at.transform_point3(c), at.transform_vector3(axis), d, width, &[rm], Some((cm, 2)));
        }
    }

    let ports = cyl.ports();
    let thread = PortThread::G(&PIPES[cyl.size.port]);
    let od = if cyl.size.bore <= 40.0 {
        6.0
    } else if cyl.size.bore <= 63.0 {
        8.0
    } else {
        10.0
    } * MM;
    let kind = rng.below(3);
    let mut fittings = Vec::new();
    for (k, port) in ports.iter().enumerate() {
        let pat = place * along(port.at, port.dir);
        let toward = if k == 0 { FRAC_PI_2 } else { -FRAC_PI_2 };
        let rigid = |mut part: crate::Part| {
            part.make_rigid();
            part
        };
        let (part, exit, turn) = match kind {
            0 => {
                let f = PushInFitting { stud: Some(stud_for(thread)), ..PushInFitting::new(od / MM, PushInStyle::Male, rng) };
                let p = a.part_keyed("fitting", || f.build(rng));
                (p, f.tube_exits()[0], 0.0)
            }
            1 => {
                let f = PushInFitting { stud: Some(stud_for(thread)), ..PushInFitting::new(od / MM, PushInStyle::MaleElbow, rng) };
                let p = a.part_keyed("elbow", || rigid(f.build(rng)));
                (p, f.tube_exits()[0], toward)
            }
            _ => {
                let mut f = FlowControlValve::new(od / MM, false, rng);
                f.stud = Some(stud_for(thread));
                let p = a.part_keyed("flow control", || rigid(f.build(rng)));
                (p, f.tube_exits()[0], toward)
            }
        };
        let at = pat * Affine3A::from_rotation_y(turn);
        let fm = a.place(part, at, &[cm]);
        a.collide_box(fm);
        fittings.push((fm, exit.placed(at)));
    }

    let e = cyl.square();
    let mut sensors = Vec::new();
    let mut pigtail = None;
    if !cyl.tie_rods {
        let mut sensor = SlotSensor::sample(rng);
        sensor.slot = SlotForm::T;
        let barrel = length - 2.0 * cap;
        if 0.5 * barrel - sensor.length - 4.0 * MM > 10.0 * MM {
            let sp = a.part(sensor.build(rng));
            let exit = sensor.cable_exit();
            if rng.chance(0.5) {
                let plug = SensorPlug::new(exit.diameter, rng);
                let extension = rng.chance(0.4).then(|| {
                    let spec = CircularConnector::mating(&plug.receptacle(), rng);
                    (spec, a.part(spec.build(rng)))
                });
                pigtail = Some((a.part(plug.build(rng)), plug, extension));
            }
            let (x, z) = (0.22 * e, 0.485 * e);
            let two = rng.chance(0.7);
            for (y, along) in [(cap + 2.0 * MM, 1.0f32), (length - cap - 2.0 * MM, -1.0)].into_iter().take(if two { 2 } else { 1 }) {
                let r = Affine3A::from_mat3(Mat3::from_cols(Vec3::Y * along, Vec3::Z, Vec3::X * along));
                let at = place * Affine3A::from_translation(Vec3::new(x, y, z)) * r;
                let m = a.place(sp, at, &[cm]);
                a.collide_box(m);
                sensors.push((m, exit.placed(at)));
            }
        }
    }

    let bench = floor(&a);
    let lay = Lay::sample(Vec3::NEG_Y, rng).with_floor(bench);
    let tubing = Tubing::sample(rng);
    let side = if rng.chance(0.5) { 1.0f32 } else { -1.0 };
    let top = 0.5 * e;
    let marker = sensors.last().map_or(fittings[fittings.len() - 1].0, |s| s.0);
    let reach = fittings.iter().map(|(_, x)| x.point().y).fold(top, f32::max);
    let mid = 0.5 * length + rng.range(&(-0.15..0.15)) * length;
    let gather = Vec3::new(mid, reach + rng.range(&(20.0..55.0)) * MM, side * rng.range(&(0.15..0.45)) * e);
    let mut runs = Vec::new();
    let aside = |rng: &mut Rng, x: f32| {
        Via::at(Vec3::new(x, top + rng.range(&(5.0..30.0)) * MM, side * (0.5 * e + rng.range(&(15.0..45.0)) * MM)))
            .room(Vec3::new(15.0, 5.0, 8.0) * MM)
    };
    for (k, &(fm, exit)) in fittings.iter().enumerate() {
        let tube = tubing.tube(od, k);
        let from = tube_end(&exit);
        let out = Via::at(from.at + from.dir * (rng.range(&(12.0..30.0)) * MM + tube.min_bend)).room(Vec3::splat(0.4 * od));
        runs.push(Run { from, via: vec![out], cable: tube.clone(), needs: vec![fm, marker] });
        if fm != marker {
            let x = from.at.x + rng.range(&(-40.0..40.0)) * MM;
            let off = aside(rng, x);
            let (path, at) = trail(from, &[out, off], off.at.y - bench + rng.range(&(0.05..0.25)), &tube, &lay, rng);
            dress_leaving(&mut a, &path, at, &tube, &[fm], &[marker], rng);
        }
    }
    let wire = Cable { diameter: sensors.first().map_or(3.0 * MM, |s| s.1.diameter), ..Cable::cordset(rng) };
    let wire = Cable { min_bend: 5.0 * wire.diameter, ..wire };
    for &(m, exit) in &sensors {
        let from = exit.end(0.5 * exit.diameter);
        let in_slot = Via::at(from.at + from.dir * rng.range(&(8.0..35.0)) * MM).taut();
        match pigtail {
            Some((plug, spec_plug, extension)) => {
                let own = spec_plug.cable_exit();
                let x = in_slot.at.x + from.dir.x * rng.range(&(5.0..25.0)) * MM;
                let off = aside(rng, x);
                let rest = lay.with_floor(bench + 5.5 * MM - 0.5 * exit.diameter);
                let (path, _) = trail(from, &[in_slot, off], (off.at.y - bench + 0.03).max(rng.range(&(0.12..0.3))), &wire, &rest, rng);
                let tip = CableExit::at_end(&path, Vec3::Y, own.diameter);
                let tip = CableExit { at: tip.at * Affine3A::from_translation(Vec3::Z * 0.5 * own.diameter), ..tip };
                let plug_at = tip.mate(&own, rng.range(&(0.0..std::f32::consts::TAU)));
                let pm = a.place(plug, plug_at, &[m]);
                a.dress(Dressing::new(wire.laid(&path, Vec3::Y, rng), &[m]));
                if let Some((spec, part)) = extension {
                    let r = spec_plug.receptacle().placed(plug_at);
                    let toward = Vec3::new(r.out().x, 0.0, r.out().z) + Vec3::new(rng.normal(), 0.0, rng.normal()) * 0.5;
                    let (c, exit) = crate::assemblies::screw_on(&mut a, (&spec, part), &r, toward, None, &[pm], rng);
                    let cable = spec.cable(rng);
                    let path = layout::hang(exit.end(0.5 * cable.diameter), rng.range(&(0.15..0.45)), &cable, &lay, rng);
                    a.dress(Dressing::new(cable.laid(&path, Vec3::Y, rng), &[c]).external(exit, cable.clone()));
                }
            }
            None => {
                runs.push(Run { from, via: vec![in_slot], cable: wire.clone(), needs: vec![m, marker] });
                if m != marker {
                    let off = aside(rng, in_slot.at.x);
                    let (path, at) = trail(from, &[in_slot, off], off.at.y - bench + rng.range(&(0.05..0.25)), &wire, &lay, rng);
                    dress_leaving(&mut a, &path, at, &wire, &[m], &[marker], rng);
                }
            }
        }
    }
    let out = side * (0.5 * e + rng.range(&(25.0..55.0)) * MM);
    let corners = [
        gather,
        Vec3::new(mid + rng.range(&(-30.0..30.0)) * MM, top - rng.range(&(0.0..0.3)) * e, out),
        Vec3::new(mid + rng.range(&(-60.0..60.0)) * MM, bench, out + side * rng.range(&(40.0..120.0)) * MM),
        Vec3::new(mid + rng.range(&(-100.0..100.0)) * MM, bench, out + side * rng.range(&(130.0..280.0)) * MM),
    ];
    harness(&mut a, runs, &corners, rng.range(&(40.0..100.0)) * MM, 0.03..0.2, &lay, rng);
    a
}

#[allow(clippy::too_many_arguments)]
fn pin(a: &mut Assembly, rng: &mut Rng, center: Vec3, axis: Vec3, d: f32, width: f32, after: &[usize], on: Option<(usize, usize)>) {
    let mut p = ClevisPin::sample(rng);
    let d_mm = [4.0f32, 5.0, 6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0, 24.0]
        .into_iter()
        .min_by(|x, y| (x - d / MM).abs().total_cmp(&(y - d / MM).abs()))
        .expect("a pin size");
    p.d = d_mm;
    p.drilled = true;
    let split_nominal = p.hole_diameter() / MM;
    let need = width / MM + 2.2 * split_nominal + 0.3 * d_mm;
    p.length = metric::lengths(need, need + 40.0).first().copied().unwrap_or(need.ceil());
    p.hole_from_end = (p.length - width / MM) * 0.5;
    let head = center + axis * 0.5 * width;
    let pin_at = along(head, axis);
    let pp = a.part(p.build(rng));
    let pm = match on {
        Some((host, link)) => a.place_on_member(host, link, pp, pin_at, after),
        None => a.place(pp, pin_at, after),
    };
    a.collide_box(pm);
    let mut s = SplitPin::sample(rng);
    s.nominal = split_nominal;
    s.length = metric::lengths(1.6 * d_mm, 4.0 * d_mm + 10.0).first().copied().unwrap_or(2.0 * d_mm);
    let hole = pin_at.transform_point3(p.hole_center());
    let across = pin_at.transform_vector3(Vec3::X);
    let sp = a.part(s.build(rng));
    let split_at = along(hole + across * 0.5 * d, across);
    let sm = match on {
        Some((host, link)) => a.place_on_member(host, link, sp, split_at, &[pm]),
        None => a.place(sp, split_at, &[pm]),
    };
    a.uncollided(sm);
}
