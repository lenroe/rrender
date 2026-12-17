use std::f32::consts::PI;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;

use super::{fastener_kit, screws};
use crate::assemblies::fasteners::{self, Fasteners, length_in, screw_at};
use crate::assemblies::pneumatic_units::stud_for;
use crate::assembly::{Assembly, Dressing};
use crate::cabling::kinds::TubeMaterial;
use crate::cabling::{Cable, End, Lay, layout};
use crate::families::fluid::{PortThread, PushInFitting, PushInStyle};
use crate::families::pins::{Coating, DowelForm, DowelPin};
use crate::families::pneumatics::{CupForm, EjectorStyle, LevelCompensator, PortKind, SuctionCup, VacuumEjector};
use crate::families::robotics::{FlangeShape, GripperDrive, GripperFinger, Iso9409, ParallelGripper, ToolChanger, ToolFlange, ToolSide};
use crate::families::screws::length_into;
use crate::hole::{Block, Bore, Feature};
use crate::metric::{self, MM, Metric};
use crate::{Part, finish, hull};

pub fn end_effector(rng: &mut Rng, iso: Iso9409, robot_screws: bool) -> Assembly {
    match rng.below(8) {
        0..=3 => gripper_effector(rng, iso, robot_screws),
        4 | 5 => vacuum_effector(rng, iso, robot_screws),
        _ => changer_effector(rng, iso, robot_screws),
    }
}

fn robot_screws(a: &mut Assembly, rng: &mut Rng, kit: &Fasteners, iso: Iso9409, seat: f32, after: usize) -> Vec<usize> {
    let length = length_into(Metric::of(iso.screw), seat, 1.5);
    let seats: Vec<Vec3> = iso.holes().into_iter().map(|p| Vec3::new(p.x, seat, -p.y)).collect();
    let mut members = screws(a, rng, kit, 0, Metric::of(iso.screw), length, &seats, Vec3::NEG_Y, &[after]);
    let pin = DowelPin {
        d: iso.pin,
        length: metric::lengths(1.5 * iso.pin, 15.0).last().copied().unwrap_or(2.0 * iso.pin),
        form: DowelForm::Hardened,
        vent: false,
        coating: Coating::Ground,
    };
    let part = a.part_keyed(format!("{pin:?}"), || pin.build(rng));
    let at = iso.pin_at();
    members.push(fasteners::place(a, 0, part, Affine3A::from_translation(Vec3::new(at.x, -0.5 * pin.length * MM, -at.y)), &[after]));
    members
}

fn gripper_for(iso: Iso9409, rng: &mut Rng) -> ParallelGripper {
    let sizes = [40.0f32, 50.0, 64.0, 80.0, 100.0];
    let target = iso.outer * rng.range(&(0.8..1.4));
    let size = sizes.iter().copied().min_by(|a, b| (a - target).abs().total_cmp(&(b - target).abs())).unwrap_or(64.0);
    let drive = if rng.chance(0.3) { GripperDrive::Electric } else { GripperDrive::Pneumatic };
    ParallelGripper::of_size(size, drive, rng)
}

pub fn gripper_effector(rng: &mut Rng, iso: Iso9409, with_robot_screws: bool) -> Assembly {
    let gripper = gripper_for(iso, rng);
    let (points, screw) = gripper.through_holes();
    let mut adapter = ToolFlange::for_robot(iso, rng);
    if adapter.shape == FlangeShape::Extension {
        adapter.shape = FlangeShape::Round;
    }
    adapter.thickness = adapter.thickness.max(2.2 * screw * MM + 4.0 * MM);
    let mut best = (0, 0.0f32);
    for k in 0..8 {
        let yaw = PI * k as f32 / 8.0;
        adapter.tool = ToolSide::Holes { points: points.map(|p| turn(p, yaw)), screw };
        let kept = adapter.tool_holes().len();
        if kept > best.0 {
            best = (kept, yaw);
        }
    }
    let yaw = best.1;
    adapter.tool = ToolSide::Holes { points: points.map(|p| turn(p, yaw)), screw };
    let t = adapter.thickness;
    let kept = adapter.tool_holes();
    let kit = fastener_kit(rng);
    let mut a = Assembly::new("gripper_effector", format!("Gripper on {}", iso.designation()));
    let adapter_part = adapter.build(rng);
    let gripper_part = gripper.build(rng);
    let name = gripper_part.name.clone();
    let plate = a.part(adapter_part);
    let base = a.place(plate, Affine3A::IDENTITY, &[]);
    a.collide_box(base);
    let mut before_gripper = vec![base];
    if with_robot_screws {
        before_gripper.extend(robot_screws(&mut a, rng, &kit, iso, adapter.robot_screw_seat(), base));
    }
    let body_at = Affine3A::from_translation(Vec3::new(0.0, t, 0.0)) * Affine3A::from_rotation_y(yaw);
    let g = a.part(gripper_part);
    let body = a.place(g, body_at, &before_gripper);
    let ports = gripper.air_ports();
    if !ports.is_empty() {
        let style = if rng.chance(0.6) { PushInStyle::MaleElbow } else { PushInStyle::Male };
        let mut f = PushInFitting::new(4.0, style, rng);
        f.stud = Some(stud_for(PortThread::M5));
        let mut part = f.build(rng);
        part.make_rigid();
        let fp = a.part(part);
        for (at, dir) in ports {
            let side = Vec3::Z * at.z.signum();
            let frame = Affine3A::from_cols(side.into(), dir.into(), side.cross(dir).into(), at.into());
            let m = a.place(fp, body_at * frame, &[body]);
            a.uncollided(m);
        }
    }
    let m = Metric::of(screw);
    let h = gripper.height;
    let seat = h - ((m.socket_height + 0.5) * MM).min(0.6 * h);
    let seats: Vec<Vec3> = kept.iter().map(|p| Vec3::new(p.x, t + seat, p.y)).collect();
    kit.tapped(&mut a, rng, m, seat, (2.0 * screw * MM).min(0.8 * t), false).place_all(&mut a, 0, &seats, Vec3::NEG_Y, &[body]);
    let finger = GripperFinger::for_jaw(gripper.jaw_pattern(), rng);
    let finger_part = a.part(finger.build(rng));
    let jaw = gripper.jaw_pattern();
    let fm = Metric::of(jaw.screw);
    let base_h = finger.base_height();
    let fseat = base_h - ((fm.socket_height + 0.5) * MM).min(0.6 * base_h);
    let flen = length_in(Metric::of(jaw.screw), fseat, 1.5 * jaw.screw * MM);
    let fscrew = kit.cap_screw(&mut a, rng, Metric::of(jaw.screw), flen);
    let dowel = DowelPin {
        d: jaw.pin,
        length: metric::lengths(1.5 * jaw.pin, (base_h / MM).min(10.0) - 0.5).last().copied().unwrap_or(2.0 * jaw.pin),
        form: DowelForm::Hardened,
        vent: false,
        coating: Coating::Ground,
    };
    let dowel_part = a.part_keyed(format!("{dowel:?}"), || dowel.build(rng));
    for side in 0..2 {
        let at = body_at * gripper.jaw_at(side);
        let pin = fasteners::place_on_member(
            &mut a,
            (body, 1 + side),
            dowel_part,
            at * Affine3A::from_translation(Vec3::NEG_Y * 0.5 * dowel.length * MM),
            &[body],
        );
        let f = a.place_on_member(body, 1 + side, finger_part, at, &[pin]);
        for p in jaw.holes() {
            fasteners::place_on_member(&mut a, (body, 1 + side), fscrew, at * Affine3A::from_translation(Vec3::new(p.x, fseat, p.y)), &[f]);
        }
    }
    a.name = format!("Gripper end effector: {name}, {} fingers on {}", tip_name(&finger), iso.designation());
    a
}

fn tip_name(f: &GripperFinger) -> &'static str {
    match f.tip {
        crate::families::robotics::FingerTip::Straight => "straight",
        crate::families::robotics::FingerTip::Stepped => "stepped",
        crate::families::robotics::FingerTip::Prism => "prism",
        crate::families::robotics::FingerTip::Padded => "padded",
    }
}

fn turn(p: Vec2, yaw: f32) -> Vec2 {
    let (s, c) = yaw.sin_cos();
    Vec2::new(c * p.x + s * p.y, -s * p.x + c * p.y)
}

pub fn vacuum_effector(rng: &mut Rng, iso: Iso9409, with_robot_screws: bool) -> Assembly {
    let kit = fastener_kit(rng);
    let mut adapter = ToolFlange::for_robot(iso, rng);
    adapter.shape = FlangeShape::Round;
    let plate_screw = if iso.outer > 70.0 { 6.0 } else { 5.0 };
    let rho = (0.3 * iso.pitch * MM).max(iso.spigot_radius() + plate_screw * MM);
    adapter.tool = ToolSide::Holes {
        points: [Vec2::new(rho, 0.0), Vec2::new(0.0, rho), Vec2::new(-rho, 0.0), Vec2::new(0.0, -rho)],
        screw: plate_screw,
    };
    adapter.thickness = adapter.thickness.max(2.4 * plate_screw * MM + 3.0 * MM);
    let t = adapter.thickness;
    let r_adapter = adapter.half_width();
    let cups = 2 + rng.below(2) as u32;
    let sleeve = if iso.pitch >= 63.0 { *rng.choose(&[10.0f32, 12.0, 16.0]) } else { *rng.choose(&[10.0f32, 12.0]) };
    let mut comp = LevelCompensator::sized(sleeve, rng);
    let tube = if sleeve <= 12.0 { 4.0 } else { 6.0 } * MM;
    comp.supply = PortKind::PushIn { tube, depth: crate::families::pneumatics::PushIn::new(tube).depth };
    let form = match rng.below(5) {
        0 | 1 => CupForm::Flat,
        2 | 3 => CupForm::Bellows { folds: *rng.choose(&[1.5f32, 2.5]) },
        _ => CupForm::Deep,
    };
    let cup_d = (sleeve * rng.range(&(2.0..4.0))).round().clamp(15.0, 60.0);
    let cup_d = [15.0f32, 20.0, 25.0, 30.0, 40.0, 50.0, 60.0]
        .into_iter()
        .min_by(|a, b| (a - cup_d).abs().total_cmp(&(b - cup_d).abs()))
        .unwrap_or(30.0)
        * MM;
    let cup = SuctionCup::for_thread(form, cup_d, comp.cup, rng);
    let ejector = VacuumEjector::new(EjectorStyle::Inline, rng);
    let eb = ejector.body();
    let nut = Metric::of(sleeve).hex * MM;
    let pitch = (r_adapter + 0.5 * nut.max(cup_d) + 6.0 * MM).max(0.5 * eb.x + 0.5 * nut + 8.0 * MM);
    let xs: Vec<f32> = (0..cups)
        .map(|k| (k as f32 - 0.5 * (cups - 1) as f32) * if cups == 2 { 2.0 * pitch } else { pitch.max(nut.max(cup_d) + 6.0 * MM) })
        .collect();
    let xs: Vec<f32> = if cups == 3 { vec![-pitch - 0.5 * nut.max(cup_d), 0.0, pitch + 0.5 * nut.max(cup_d)] } else { xs };
    let length = 2.0 * xs.iter().fold(0.0f32, |m, x| m.max(x.abs())) + nut.max(cup_d) + 12.0 * MM;
    let ez = r_adapter + 0.5 * eb.z + 4.0 * MM;
    let width = 2.0 * (ez + 0.5 * eb.z + 5.0 * MM);
    let tp = (0.6 * sleeve * MM).max(8.0 * MM);
    let centered = cups == 3;
    let mut block = Block::new(Vec3::new(length, tp, width), 0.6 * MM);
    let pm = Metric::of(plate_screw);
    let holes = adapter.tool_holes();
    for p in &holes {
        block.add(3, Feature::bore(&Bore::counterbored(pm, tp), Vec2::new(p.x, -p.y), 20));
    }
    let sleeve_hole = 0.5 * sleeve * MM + 0.3 * MM;
    for &x in &xs {
        if centered && x == 0.0 {
            let thread = comp.cup.thread(false);
            let tap = Bore::tapped(thread.d, thread.pitch, 0.8 * tp);
            block.add(3, Feature::bore(&tap, Vec2::new(x, 0.0), 24));
        } else {
            block.add(2, Feature::bore(&Bore::drilled(sleeve_hole, tp), Vec2::new(x, 0.0), 32));
        }
    }
    let ejector_holes = ejector.mount_holes();
    let mount_d = if ejector_holes.first().is_some_and(|h| h.2 < 4.0 * MM) { 3.0 } else { 4.0 };
    let em = Metric::of(mount_d);
    let ejector_xs: Vec<f32> = xs.iter().copied().filter(|&x| !(centered && x == 0.0)).collect();
    for &x in &ejector_xs {
        for (p, _, _) in &ejector_holes {
            let at = Vec2::new(x + p.x, ez - p.z);
            block.add(2, Feature::bore(&Bore::tapped(mount_d * MM, em.pitch * MM, 0.7 * tp), at, 16));
        }
    }
    let mut plate = Part::new("cup_plate", format!("Vacuum cup plate {:.0}×{:.0}×{:.0}, aluminium", length / MM, width / MM, tp / MM));
    let slot = plate.material(finish::aluminium(rng, finish::Grain::U));
    plate.add(slot, &block.shape());
    plate.hull(hull::cuboid(-0.5 * Vec3::new(length, tp, width), 0.5 * Vec3::new(length, tp, width)));
    let plate_at = Affine3A::from_translation(Vec3::new(0.0, t + 0.5 * tp, 0.0)) * Affine3A::from_rotation_x(PI);

    let mut a = Assembly::new("vacuum_gripper", format!("Vacuum gripper, {cups} × {} on {}", cup_name(&cup), iso.designation()));
    let adapter_p = a.part(adapter.build(rng));
    let base = a.place(adapter_p, Affine3A::IDENTITY, &[]);
    a.collide_box(base);
    let mut before = vec![base];
    if with_robot_screws {
        before.extend(robot_screws(&mut a, rng, &kit, iso, adapter.robot_screw_seat(), base));
    }
    let plate_p = a.part(plate);
    let plate_m = a.place(plate_p, plate_at, &before);
    let seat = tp - ((pm.socket_height + 0.5) * MM).min(0.6 * tp);
    let seats: Vec<Vec3> = holes.iter().map(|p| Vec3::new(p.x, t + seat, p.y)).collect();
    kit.tapped(&mut a, rng, pm, seat, (2.0 * plate_screw * MM).min(0.8 * t), false).place_all(&mut a, 0, &seats, Vec3::NEG_Y, &[plate_m]);
    let (_, y0, y1) = comp.sleeve();
    let clamp_y = (y0 + 2.0 * MM).min(y1 - tp - 4.0 * MM);
    let comp = comp.clamp(clamp_y, tp);
    let comp_p = a.part(comp.build(rng));
    let cup_p = a.part(cup.build(rng));
    let cup_port = cup.port();
    let flip = Affine3A::from_rotation_x(PI);
    let ejector_p = a.part(ejector.build(rng));
    let ejector_screw = kit.cap_screw(&mut a, rng, Metric::of(mount_d), length_in(Metric::of(mount_d), eb.y, 0.7 * tp));
    let tube_od = match ejector.ports().iter().find(|p| p.name == "V").map(|p| p.kind) {
        Some(PortKind::PushIn { tube, .. }) => tube,
        _ => 6.0 * MM,
    };
    let material = if rng.chance(0.8) { TubeMaterial::Pu } else { TubeMaterial::Pa };
    let color = material.color(rng);
    let lay = Lay::sample(Vec3::NEG_Y, rng);
    for &x in &xs {
        if centered && x == 0.0 {
            let at = Affine3A::from_translation(Vec3::new(0.0, t + tp, 0.0)) * flip * cup_port.at.inverse();
            let m = a.place(cup_p, at, &[plate_m]);
            a.collide_box(m);
            continue;
        }
        let comp_at = Affine3A::from_translation(Vec3::new(x, t + tp + clamp_y, 0.0)) * flip;
        let c = a.place(comp_p, comp_at, &[plate_m]);
        let cup_at = comp_at * comp.cup_port().at * flip * cup_port.at.inverse();
        let cm = a.place(cup_p, cup_at, &[c]);
        a.collide_box(cm);
        let e_at = Affine3A::from_translation(Vec3::new(x, t, ez)) * flip;
        let e = a.place(ejector_p, e_at, &[plate_m]);
        a.collide(
            e,
            vec![hull::transformed(&hull::cuboid(Vec3::new(-0.5 * eb.x, 0.0, -0.5 * eb.z), Vec3::new(0.5 * eb.x, eb.y, 0.5 * eb.z)), e_at)],
        );
        for (p, dir, _) in &ejector_holes {
            fasteners::place(&mut a, 0, ejector_screw, e_at * screw_at(*p, *dir), &[e]);
        }
        let ports = ejector.ports();
        let v = ports.iter().find(|p| p.name == "V").expect("a vacuum port");
        let s = comp.supply_port();
        let (va, vd) = port_end(e_at * v.at);
        let (sa, sd) = port_end(comp_at * s.at);
        let tube = Cable::tube(tube_od, material, color);
        let into = |at: Vec3, dir: Vec3, od: f32| End::new(at - dir * 1.2 * od, dir);
        let path = layout::route(into(va, vd, tube_od), &[], into(sa, sd, tube_od), &tube, &lay, rng);
        a.dress(Dressing::new(tube.laid(&path, Vec3::Y, rng), &[e, c]));
        if let Some(p) = ports.iter().find(|p| p.name == "P") {
            let (pa, pd) = port_end(e_at * p.at);
            let od = match p.kind {
                PortKind::PushIn { tube, .. } => tube,
                _ => 6.0 * MM,
            };
            let supply = Cable::tube(od, material, color);
            let rise = Vec3::new(rng.range(&(-0.3..0.3)), -1.0, rng.range(&(-0.3..0.3))).normalize();
            let end = pa + pd * 4.0 * od + rise * rng.range(&(0.05..0.12));
            let path = layout::route(into(pa, pd, od), &[], End::new(end, -rise), &supply, &lay, rng);
            a.dress(Dressing::new(supply.laid(&path, Vec3::Y, rng), &[e]));
        }
    }
    a
}

fn port_end(at: Affine3A) -> (Vec3, Vec3) {
    (at.transform_point3(Vec3::ZERO), at.transform_vector3(Vec3::Y).normalize())
}

fn cup_name(c: &SuctionCup) -> String {
    let form = match c.form {
        CupForm::Flat => "flat",
        CupForm::Bellows { .. } => "bellows",
        CupForm::Deep => "deep",
        CupForm::Oval { .. } => "oval",
    };
    format!("{form} cup Ø{:.0}", c.diameter / MM)
}

pub fn changer_effector(rng: &mut Rng, iso: Iso9409, with_robot_screws: bool) -> Assembly {
    let mut changer = ToolChanger::of_diameter(iso.outer * MM * rng.range(&(1.05..1.35)), rng);
    changer.robot = iso;
    changer.module = rng.chance(0.3);
    let kit = fastener_kit(rng);
    let vacuum = !with_robot_screws && rng.chance(0.35);
    let tool = if vacuum { vacuum_effector(rng, changer.tool, true) } else { gripper_effector(rng, changer.tool, true) };
    let mut a = Assembly::new("tool_changer_effector", format!("Tool changer Ø{:.0} with {}", changer.diameter / MM, mid_name(&tool.name)));
    let master = a.part(changer.master(rng));
    let m = a.place(master, Affine3A::IDENTITY, &[]);
    a.collide_box(m);
    let mut before = vec![m];
    if with_robot_screws {
        let h = changer.master_height();
        let sm = Metric::of(iso.screw);
        let seat = h - ((sm.socket_height + 0.5) * MM).min(0.6 * h);
        before.extend(robot_screws(&mut a, rng, &kit, iso, seat, m));
    }
    let plate = a.part(changer.tool(rng));
    let at = changer.tool_at();
    let p = a.place(plate, at, &before);
    a.collide_box(p);
    a.insert(tool, at * Affine3A::from_translation(Vec3::new(0.0, changer.tool_height(), 0.0)), 0, &[p]);
    a
}

pub fn mid_name(name: &str) -> String {
    let word = |word: &str| {
        let mut letters = word.chars();
        match (letters.next(), letters.next()) {
            (Some(first), Some(second)) if first.is_uppercase() && second.is_lowercase() => {
                first.to_lowercase().chain([second]).chain(letters).collect()
            }
            _ => word.to_string(),
        }
    };
    name.split(' ').map(word).collect::<Vec<String>>().join(" ")
}

pub fn gripper_kind(rng: &mut Rng) -> Assembly {
    let iso = Iso9409::sample(rng);
    gripper_effector(rng, iso, false)
}

pub fn vacuum_kind(rng: &mut Rng) -> Assembly {
    let iso = Iso9409::sample(rng);
    vacuum_effector(rng, iso, false)
}

pub fn changer_kind(rng: &mut Rng) -> Assembly {
    let iso = Iso9409::sample(rng);
    changer_effector(rng, iso, false)
}

#[cfg(test)]
mod tests {
    use super::mid_name;

    #[test]
    fn a_name_inside_another_keeps_its_designations() {
        assert_eq!(
            mid_name("Vacuum gripper, 3 × Flat cup Ø30 on ISO 9409-1-40-4-M5"),
            "vacuum gripper, 3 × flat cup Ø30 on ISO 9409-1-40-4-M5"
        );
        assert_eq!(mid_name("Tool changer Ø46 with SCARA M6"), "tool changer Ø46 with SCARA M6");
    }
}
