use glam::{Affine3A, Quat, Vec2, Vec3};
use rrender_model::Rng;

use super::head::HeadFit;
use super::wiring::{Sleeve, Wire, lead};
use super::{Kit, bolt_length};
use crate::assemblies::devices::stepstick::{ROWS, StepStickDriver, stepstick, stepstick_socket};
use crate::assemblies::fasteners;
use crate::assembly::Dressing;
use crate::cabling::kinds::belt_loop;
use crate::cabling::kinds::{CORE_COLORS, Jacket, TubeMaterial};
use crate::cabling::path::bundle_radius;
use crate::cabling::{Cable, CableExit, End, Via, layout};
use crate::families::electrical::{AxialFan, Board, Stepper};
use crate::families::electronics::{
    Electrolytic, Led, LedPackage, OnBoard, PcbTerminal, PinHeader, PowerPackage, PowerStyle, SmdIc, TerminalStyle, UsbConnector, UsbStyle,
};
use crate::families::housings::{Cut, LaserPlate, PlateFinish, PlateShape};
use crate::families::printing::{
    DisplayUnit, EnclosedPsu, Endstop, EndstopStyle, Extruder, ExtruderStyle, FilamentSpool, HeatedBed, meshed, printed,
};
use crate::families::screws::length_into;
use crate::families::transmission::TimingPulley;
use crate::finish;
use crate::mesh::{Corner, along, basis};
use crate::metric::{MM, Metric};
use crate::sdf::Sdf;
use crate::{Joint, Part};

pub(crate) fn printed_part(kind: &'static str, name: &str, sdf: &Sdf, color: Vec3, rng: &mut Rng) -> Part {
    let mut part = Part::new(kind, name.to_string());
    let m = part.material(printed(rng, color));
    let b = sdf.bounds();
    let cell = ((b.max - b.min).max_element() / 120.0).clamp(0.5 * MM, 1.0 * MM);
    part.add(m, &meshed(sdf, cell));
    part.hulls(sdf.hulls(1));
    part
}

pub(crate) fn stepper_cable(kit: &mut Kit, link: usize, motor_at: Affine3A, motor: &Stepper, via: &[Vec3], member: usize) {
    let from = stepper_exit(motor).placed(motor_at).end(2.0 * MM);
    let via = along_frame(kit, via);
    let cable = kit.cables.stepper.clone();
    kit.wire(Wire::new(link, cable, from, &via, member));
}

pub(crate) fn along_frame(kit: &mut Kit, points: &[Vec3]) -> Vec<Via> {
    let tidy = kit.lay.tidiness;
    points
        .iter()
        .map(|p| {
            let via = Via::at(*p).room(Vec3::splat(kit.rng.range(&(0.005..0.02))));
            if kit.rng.chance(0.3 + 0.6 * tidy) { via.taut() } else { via }
        })
        .collect()
}

pub(crate) fn stepper_exit(motor: &Stepper) -> CableExit {
    let leads = motor.cable_exits();
    if leads.is_empty() {
        return CableExit::new(Vec3::new(-motor.length + 5.0 * MM, -0.5 * motor.width() - 4.5 * MM, 0.0), Vec3::NEG_Y, 4.0 * MM);
    }
    let at = leads.iter().map(CableExit::point).sum::<Vec3>() / leads.len() as f32;
    CableExit::new(at, leads[0].dir(), 4.0 * MM)
}

pub(crate) fn motor_pulley(
    kit: &mut Kit,
    link: usize,
    motor_at: Affine3A,
    pulley: &TimingPulley,
    belt_at: f32,
    after: &[usize],
) -> (usize, Affine3A) {
    let (f0, f1) = pulley.face_span();
    let along_shaft = Affine3A::from_rotation_z(-std::f32::consts::FRAC_PI_2);
    let at = motor_at * Affine3A::from_translation(Vec3::X * (belt_at - 0.5 * (f0 + f1))) * along_shaft;
    let p = pulley.clone();
    let m = kit.small(link, format!("pulley {pulley:?}"), |rng| p.build(rng), at, after);
    for seat in pulley.set_screw_seats() {
        let (screw, local) = kit.set_screw(&seat);
        fasteners::place(&mut kit.a, link, screw, at * local, &[m]);
    }
    (m, at)
}

pub(crate) fn gt2_loop(pulley: &TimingPulley, want: f32) -> f32 {
    let teeth = TimingPulley::belt_teeth(pulley, pulley, want).round() as u32;
    TimingPulley::center_distance(pulley, pulley, teeth)
}

pub(crate) fn gt2_belt() -> Cable {
    Cable::timing_belt("2GT", 2.0 * MM, 0.75 * MM, 6.0 * MM)
}

pub(crate) fn closed_belt(kit: &mut Kit, link: usize, pulley: &TimingPulley, frame: Affine3A, centers: &[Vec2], needs: &[usize]) {
    let belt = gt2_belt();
    let r = 0.5 * pulley.pitch_diameter() - pulley.profile.offset * MM - belt.belt_inset();
    let pulleys: Vec<(Vec2, f32)> = centers.iter().map(|c| (*c, r)).collect();
    let path = belt_loop(&pulleys, frame);
    let part = belt.laid(&path, frame.transform_vector3(Vec3::Z), kit.rng);
    kit.a.dress(Dressing::new(part, needs).on_link(link));
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct Wrap {
    pub center: Vec2,
    pub radius: f32,
    pub side: f32,
}

pub(crate) fn belt_line(start: Vec2, pulleys: &[Wrap], end: Vec2) -> Vec<Vec2> {
    let tangent = |c1: Vec2, r1: f32, c2: Vec2, r2: f32| -> (Vec2, Vec2) {
        let v = c2 - c1;
        let l = v.length().max(1e-6);
        let theta = v.y.atan2(v.x) - ((r1 - r2) / l).clamp(-1.0, 1.0).asin();
        let n = Vec2::new(-theta.sin(), theta.cos());
        (c1 + n * r1, c2 + n * r2)
    };
    let signed: Vec<(Vec2, f32)> = std::iter::once((start, 0.0))
        .chain(pulleys.iter().map(|w| (w.center, w.side * w.radius)))
        .chain(std::iter::once((end, 0.0)))
        .collect();
    let spans: Vec<(Vec2, Vec2)> = signed.windows(2).map(|w| tangent(w[0].0, w[0].1, w[1].0, w[1].1)).collect();
    let mut out = vec![start];
    for (k, w) in pulleys.iter().enumerate() {
        let (into, from) = (spans[k].1, spans[k + 1].0);
        out.push(into);
        let (a0, mut a1) = ((into - w.center).to_angle(), (from - w.center).to_angle());
        if w.side > 0.0 {
            while a1 > a0 {
                a1 -= std::f32::consts::TAU;
            }
        } else {
            while a1 < a0 {
                a1 += std::f32::consts::TAU;
            }
        }
        let steps = (((a1 - a0).abs() / 0.15).ceil() as u32).max(1);
        out.extend((1..=steps).map(|i| w.center + Vec2::from_angle(a0 + (a1 - a0) * i as f32 / steps as f32) * w.radius));
    }
    out.push(end);
    out.dedup_by(|a, b| a.distance(*b) < 1e-6);
    out
}

pub(crate) fn open_belt(kit: &mut Kit, link: usize, line: &[Vec2], y: f32, teeth: f32, needs: &[usize]) {
    let path: Vec<Vec3> = line.iter().map(|p| Vec3::new(p.x, y, p.y)).collect();
    let part = gt2_belt().laid(&path, Vec3::Y * teeth, kit.rng);
    kit.a.dress(Dressing::new(part, needs).on_link(link));
}

pub(crate) fn mainboard(kit: &mut Kit, link: usize, at: Affine3A, size: Vec2, after: &[usize]) -> usize {
    let board = Board::new(size, kit.rng);
    let b = board;
    let bm = kit.small(link, format!("board {:?}", (size.x, size.y)), |rng| b.build(rng), at, after);
    let top = at * Affine3A::from_translation(Vec3::Y * board.thickness);
    let on =
        |x: f32, z: f32, turn: f32| top * Affine3A::from_rotation_translation(Quat::from_rotation_y(turn), Vec3::new(x * MM, 0.0, z * MM));
    let h = 0.5 * size / MM;
    let mcu = SmdIc::of("LQFP-64", kit.rng);
    kit.small(link, format!("{mcu:?}"), |rng| mcu.build(rng), on(-h.x + 14.0, -6.0, 0.0), &[bm]);
    let driver = *kit.rng.choose(&[StepStickDriver::Tmc2209, StepStickDriver::Tmc2209, StepStickDriver::A4988, StepStickDriver::Drv8825]);
    let module = stepstick(driver, kit.rng);
    let socket = stepstick_socket(kit.rng);
    let socket_h = socket.height();
    let header = PinHeader::male(1, 4, kit.rng);
    let turn = std::f32::consts::FRAC_PI_2;
    for k in 0..4 {
        let x = -h.x + 32.0 + 17.5 * k as f32;
        let mut sockets = Vec::new();
        for dx in [-0.5 * ROWS, 0.5 * ROWS] {
            let at_s = top * Affine3A::from_rotation_translation(Quat::from_rotation_y(turn), Vec3::new(x * MM + dx, 0.0, -2.0 * MM));
            sockets.push(kit.small(link, format!("{socket:?}"), |rng| socket.build(rng), at_s, &[bm]));
        }
        let at_m = top * Affine3A::from_rotation_translation(Quat::from_rotation_y(turn), Vec3::new(x * MM, socket_h, -2.0 * MM));
        let members = kit.a.insert(module.clone(), at_m, link, &sockets);
        for m in members {
            kit.a.uncollided(m);
        }
        kit.small(link, format!("{header:?}"), |rng| header.build(rng), on(x, h.y - 4.0, 0.0), &[bm]);
    }
    let cap = Electrolytic::radial(8.0, 10.5, kit.rng);
    kit.small(link, format!("{cap:?}"), |rng| cap.build(rng), on(-h.x + 9.0, 10.0, 0.0), &[bm]);
    let fet = PowerPackage::new(PowerStyle::To252, kit.rng);
    kit.small(link, format!("{fet:?}"), |rng| fet.build(rng), on(-h.x + 22.0, -14.0, 0.0), &[bm]);
    let mut terminal = PcbTerminal::new(TerminalStyle::Screw, kit.rng);
    terminal.poles = 2;
    kit.small(link, format!("{terminal:?}"), |rng| terminal.build(rng), on(-h.x + 20.0, 12.0, turn), &[bm]);
    let usb = UsbConnector::new(UsbStyle::MicroB, kit.rng);
    kit.small(link, format!("{usb:?}"), |rng| usb.build(rng), on(-h.x + 10.0, -h.y, 0.0), &[bm]);
    let led = Led::new(LedPackage::Chip(1.6 * MM, 0.8 * MM), kit.rng);
    kit.small(link, format!("{led:?}"), |rng| led.build(rng), on(-h.x + 14.0, 4.0, 0.0), &[bm]);
    bm
}

pub(crate) fn electronics_box(kit: &mut Kit, link: usize, at: Affine3A, color: Vec3, after: &[usize]) -> (usize, End, Vec3) {
    let (w, d, h) = (120.0 * MM, 36.0 * MM, 56.0 * MM);
    let wall = 1.8 * MM;
    let board = Vec2::new(w - 20.0 * MM, h - 16.0 * MM);
    let board_y = wall + 6.0 * MM;
    let holes: Vec<Vec2> = [(-1.0f32, -1.0f32), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
        .iter()
        .map(|&(x, z)| Vec2::new(x * (0.5 * board.x - 4.0 * MM), z * (0.5 * board.y - 4.0 * MM)))
        .collect();
    let corners: Vec<Vec2> = [(-1.0f32, -1.0f32), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
        .iter()
        .map(|&(x, z)| Vec2::new(x * (0.5 * w - 5.0 * MM), z * (0.5 * h - 5.0 * MM)))
        .collect();
    let shell = Sdf::rounded_box(Vec3::new(0.0, 0.5 * d, 0.0), Vec3::new(w, d, h), 2.5 * MM).shell(wall)
        - Sdf::cuboid(Vec3::new(-0.5 * w + wall, d - 2.0 * wall, -0.5 * h + wall), Vec3::new(0.5 * w - wall, d + MM, 0.5 * h - wall));
    let bosses =
        Sdf::union_all(holes.iter().map(|c| Sdf::cylinder(Vec3::new(c.x, wall - 0.5 * MM, c.y), Vec3::new(c.x, board_y, c.y), 3.0 * MM)))
            | Sdf::union_all(
                corners.iter().map(|c| Sdf::cylinder(Vec3::new(c.x, wall - 0.5 * MM, c.y), Vec3::new(c.x, d - wall, c.y), 3.2 * MM)),
            );
    let tabs = Sdf::union_all([-1.0f32, 1.0].map(|s| {
        Sdf::rounded_box(Vec3::new(s * (0.5 * w + 4.0 * MM), 1.5 * MM, 0.0), Vec3::new(16.0 * MM, 3.0 * MM, 18.0 * MM), 1.0 * MM)
    }));
    let cuts = Sdf::union_all(
        holes.iter().chain(&corners).map(|c| Sdf::cylinder(Vec3::new(c.x, wall, c.y), Vec3::new(c.x, d + MM, c.y), 1.25 * MM)),
    ) | Sdf::union_all([-1.0f32, 1.0].map(|s| {
        Sdf::cylinder(Vec3::new(s * (0.5 * w + 6.0 * MM), -MM, 0.0), Vec3::new(s * (0.5 * w + 6.0 * MM), 4.0 * MM, 0.0), 2.8 * MM)
    })) | Sdf::cuboid(Vec3::new(-15.0 * MM, 8.0 * MM, -0.5 * h - MM), Vec3::new(15.0 * MM, 20.0 * MM, -0.5 * h + 2.0 * wall));
    let case_sdf = (shell | bosses | tabs) - cuts;
    let case = kit.put(
        link,
        format!("electronics case {color:?}"),
        |rng| printed_part("electronics_case", "Electronics case, printed", &case_sdf, color, rng),
        at,
        after,
    );
    let board_at = at * Affine3A::from_translation(Vec3::Y * board_y);
    let bm = mainboard(kit, link, board_at, board, &[case]);
    for c in holes.iter().step_by(2) {
        kit.cap_screw(
            link,
            3.0,
            6.0,
            at.transform_point3(Vec3::new(c.x, board_y + 1.6 * MM, c.y)),
            at.transform_vector3(Vec3::NEG_Y),
            &[bm],
        );
    }
    let fan_c = Vec2::new(0.25 * w, 0.0);
    let mut lid_cuts = vec![Cut::hole(Vec2::new(fan_c.x, -fan_c.y), 37.0 * MM)];
    for s in [(-1.0f32, -1.0f32), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
        lid_cuts.push(Cut::hole(Vec2::new(fan_c.x + s.0 * 16.0 * MM, s.1 * 16.0 * MM), 3.4 * MM));
    }
    for c in &corners {
        lid_cuts.push(Cut::hole(Vec2::new(c.x, -c.y), 3.4 * MM));
    }
    for k in 0..5 {
        let x = -0.38 * w + k as f32 * 6.0 * MM;
        lid_cuts.push(Cut::Slot { a: Vec2::new(x, -0.25 * h), b: Vec2::new(x, 0.25 * h), width: 3.0 * MM });
    }
    let face = finish::anodized(kit.rng, Some(Vec3::splat(0.03)));
    let lid = LaserPlate {
        shape: PlateShape::Rect { corner: Corner::Fillet(2.5 * MM) },
        w,
        h,
        thickness: 1.5 * MM,
        finish: PlateFinish { name: "EN AW-5754, black anodized".into(), face, edge: None },
        cuts: lid_cuts,
    };
    let lid_at = at * Affine3A::from_translation(Vec3::Y * d);
    let lm = kit.small(link, "electronics lid", |rng| lid.build(rng), lid_at, &[bm]);
    for c in corners.iter().step_by(2) {
        kit.cap_screw(link, 3.0, 8.0, at.transform_point3(Vec3::new(c.x, d + 1.5 * MM, c.y)), at.transform_vector3(Vec3::NEG_Y), &[lm]);
    }
    let mut fan = AxialFan::side(40, kit.rng);
    fan.size = 0;
    fan.guard = true;
    let fan_at = at * Affine3A::from_translation(Vec3::new(fan_c.x, d + 1.5 * MM, fan_c.y));
    let fm = kit.boxed(link, format!("box fan {fan:?}"), |rng| fan.build(rng), fan_at, &[lm]);
    for hole in fan.holes().into_iter().step_by(2) {
        let len = bolt_length(3.0, 11.5 * MM);
        let s = kit.cap_screw(
            link,
            3.0,
            len,
            (fan_at * Affine3A::from_translation(hole + Vec3::Y * 10.0 * MM)).translation.into(),
            at.transform_vector3(Vec3::NEG_Y),
            &[fm],
        );
        kit.lock_nut(
            link,
            3.0,
            at.transform_point3(Vec3::new(fan_c.x + hole.x, d, fan_c.y + hole.z)),
            at.transform_vector3(Vec3::NEG_Y),
            &[s],
        );
    }
    (case, End::of(at, Vec3::new(0.0, 14.0 * MM, -0.5 * h), Vec3::NEG_Z), at.transform_vector3(Vec3::X))
}

pub(crate) fn spool_holder(kit: &mut Kit, link: usize, at: Affine3A, spool: &FilamentSpool, color: Vec3, after: &[usize]) -> usize {
    let r = spool.radius();
    let w = spool.width();
    let rod_y = r + 22.0 * MM;
    let arm_x = 0.5 * w + 10.0 * MM;
    let mut arms = Vec::new();
    for s in [-1.0f32, 1.0] {
        let x = s * arm_x;
        let sdf = Sdf::rounded_box(Vec3::new(x, 3.0 * MM, 0.0), Vec3::new(8.0 * MM, 6.0 * MM, 40.0 * MM), 1.5 * MM)
            | Sdf::capsule(Vec3::new(x, 3.0 * MM, -14.0 * MM), Vec3::new(x, rod_y, 0.0), 4.0 * MM)
            | Sdf::capsule(Vec3::new(x, 3.0 * MM, 14.0 * MM), Vec3::new(x, rod_y, 0.0), 4.0 * MM)
            | Sdf::cylinder(Vec3::new(x - 4.0 * MM, rod_y, 0.0), Vec3::new(x + 4.0 * MM, rod_y, 0.0), 7.0 * MM);
        let sdf = sdf
            - Sdf::cylinder(Vec3::new(x - 5.0 * MM, rod_y, 0.0), Vec3::new(x + 5.0 * MM, rod_y, 0.0), 4.05 * MM)
            - Sdf::cylinder(Vec3::new(x, -MM, 0.0), Vec3::new(x, 7.0 * MM, 0.0), 2.8 * MM);
        let m = kit.put(
            link,
            format!("spool arm {x:.4} {rod_y:.4} {color:?}"),
            |rng| printed_part("spool_holder", "Spool holder arm, printed", &sdf, color, rng),
            at,
            after,
        );
        kit.t_nut(
            link,
            5.0,
            at.transform_point3(Vec3::new(x, 0.0, 0.0)),
            at.transform_vector3(Vec3::Y),
            at.transform_vector3(Vec3::X),
            &[m],
        );
        kit.button_screw(link, 5.0, 10.0, at.transform_point3(Vec3::new(x, 6.0 * MM, 0.0)), at.transform_vector3(Vec3::NEG_Y), &[m]);
        arms.push(m);
    }
    let rod_len = 2.0 * arm_x + 16.0 * MM;
    let rod = crate::families::bearings::LinearShaft::new(8.0, rod_len / MM, kit.rng);
    let rm = kit.put(
        link,
        format!("{rod:?}"),
        |rng| rod.build(rng),
        at * Affine3A::from_rotation_translation(
            Quat::from_rotation_z(-std::f32::consts::FRAC_PI_2),
            Vec3::new(-0.5 * rod_len, rod_y, 0.0),
        ),
        &arms,
    );
    let axis_y = rod_y + 4.0 * MM - 0.5 * spool.hub_bore();
    let axis = at.transform_point3(Vec3::new(0.0, axis_y, 0.0));
    let spin = kit.a.joint(
        "spool",
        Joint::revolute("spool", link, 0, at.transform_vector3(Vec3::X), axis, -std::f32::consts::PI..std::f32::consts::PI),
    );
    let s = *spool;
    let at_spool = at * along(Vec3::new(0.0, axis_y, 0.0), Vec3::X);
    let sm = kit.put(spin, format!("{spool:?}"), |rng| s.build(rng), at_spool, &[rm]);
    kit.a.collide(sm, vec![crate::hull::transformed(&crate::hull::cylinder(r, -0.5 * w, 0.5 * w), at_spool)]);
    spin
}

pub(crate) fn bowden_extruder(kit: &mut Kit, face: Vec3, out: f32, color: Vec3, post: usize, via: &[Vec3]) -> (End, usize) {
    let mut e = Extruder::new(*kit.rng.choose(&[ExtruderStyle::Lever, ExtruderStyle::Lever, ExtruderStyle::DualGearLever]), true, kit.rng);
    e.with_gear = false;
    e.with_couplers = false;
    let mut motor = Stepper::nema(17, kit.rng);
    motor.connector = true;
    motor.dual = false;
    let x_e = face.x + out * 26.0 * MM;
    let (y_e, z_e) = (face.y, face.z - 12.0 * MM);
    let turn = basis(Vec3::NEG_Z, Vec3::Y, Vec3::ZERO);
    let ext_at = Affine3A::from_translation(Vec3::new(x_e, y_e, z_e)) * turn;
    let motor_at = Affine3A::from_translation(Vec3::new(x_e, y_e, z_e + 4.0 * MM)) * turn;
    let bracket =
        Sdf::rounded_box(Vec3::new(x_e - out * 2.0 * MM, y_e, z_e + 2.0 * MM), Vec3::new(48.0 * MM, 46.0 * MM, 4.0 * MM), 2.0 * MM)
            | Sdf::rounded_box(Vec3::new(face.x + out * 2.5 * MM, y_e, face.z), Vec3::new(5.0 * MM, 46.0 * MM, 40.0 * MM), 2.0 * MM);
    let bracket = bracket
        - Sdf::cylinder(Vec3::new(x_e, y_e, z_e - MM), Vec3::new(x_e, y_e, z_e + 5.0 * MM), 11.5 * MM)
        - Sdf::union_all(motor.holes().map(|h| {
            let p = motor_at.transform_point3(h);
            Sdf::cylinder(p.with_z(z_e - MM), p.with_z(z_e + 5.0 * MM), 1.7 * MM)
        }));
    let bm = kit.put(
        0,
        format!("extruder bracket {x_e:.4} {y_e:.4} {color:?}"),
        |rng| printed_part("extruder_mount", "Extruder bracket, printed", &bracket, color, rng),
        Affine3A::IDENTITY,
        &[post],
    );
    let p = Vec3::new(face.x + out * 5.0 * MM, y_e, face.z + 10.0 * MM);
    let sc = kit.button_screw(0, 5.0, 10.0, p, Vec3::X * -out, &[bm]);
    kit.t_nut(0, 5.0, p.with_x(face.x), Vec3::X * out, Vec3::Y, &[sc]);
    let mo = motor;
    let mm = kit.boxed(0, format!("stepper {motor:?}"), |rng| mo.build(rng), motor_at, &[bm]);
    let (gear, gear_at) = e.gear();
    let gm = kit.small(0, format!("{gear:?}"), |rng| gear.build(rng), ext_at * gear_at, &[mm]);
    let e2 = e;
    let em = kit.boxed(0, format!("extruder {e:?}"), |rng| e2.build(rng), ext_at, &[gm]);
    for (seat, grip) in e.screws() {
        kit.cap_screw(
            0,
            3.0,
            length_into(Metric::of(3.0), grip + 4.0 * MM, 1.5),
            ext_at.transform_point3(seat),
            ext_at.transform_vector3(Vec3::NEG_X),
            &[em],
        );
    }
    let mut outlet = End::new(Vec3::ZERO, Vec3::NEG_Y);
    for (c, c_at) in e.couplers() {
        let w = ext_at * c_at;
        kit.small(0, format!("coupler {c:?}"), |rng| c.coupler(rng).build(rng), w, &[em]);
        outlet = End::of(w, Vec3::Y * c.height(), Vec3::Y);
    }
    stepper_cable(kit, 0, motor_at, &motor, via, mm);
    (outlet, em)
}

pub(crate) fn endstop(kit: &mut Kit, link: usize, at: Affine3A, t_nuts: bool, after: &[usize], via: &[Vec3]) -> usize {
    let style = *kit.rng.choose(&[EndstopStyle::SwitchBoard, EndstopStyle::SwitchBoard, EndstopStyle::Optical, EndstopStyle::Housed]);
    let e = Endstop::new(style, kit.rng);
    let e2 = e;
    let m = kit.boxed(link, format!("{e:?}"), |rng| e2.build(rng), at, after);
    let grip = if style == EndstopStyle::Housed { e.size().y - 4.0 * MM } else { 1.6 * MM };
    for h in e.holes() {
        let face = at.transform_point3(h);
        let s = kit.cap_screw(
            link,
            3.0,
            length_into(Metric::of(3.0), grip, 2.0),
            at.transform_point3(h + Vec3::Y * grip),
            at.transform_vector3(Vec3::NEG_Y),
            &[m],
        );
        if t_nuts {
            kit.t_nut(link, 3.0, face, at.transform_vector3(Vec3::Y), at.transform_vector3(Vec3::X), &[s]);
        }
    }
    let exit = e.cable_exit().placed(at);
    let cable = kit.cables.switch.clone();
    let via = along_frame(kit, via);
    kit.wire(Wire::new(link, cable, exit.end(1.0 * MM), &via, m));
    m
}

pub(crate) fn bowden(kit: &mut Kit, link: usize, outlet: End, mid: Vec3, inlet: End, extruder: usize, head: usize) {
    let tube =
        Cable { name: "PTFE bowden tube 4 × 2 mm".into(), ..Cable::tube(4.0 * MM, TubeMaterial::Ptfe, Vec3::new(0.85, 0.86, 0.84)) };
    let lay = kit.lay;
    let ends = |e: End| End::new(e.at - e.dir * 3.0 * MM, e.dir);
    let path = layout::route(ends(outlet), &[Via::at(mid).room(Vec3::splat(0.03))], ends(inlet), &tube, &lay, kit.rng);
    kit.dress(link, &tube, &path, &[extruder, head], &[]);
    let long = kit.rng.range(&(0.2..0.5));
    let hanging = layout::hang(ends(outlet), long, &tube, &lay, kit.rng);
    kit.dress(0, &tube, &hanging, &[extruder], &[head]);
}

pub(crate) fn loom(kit: &mut Kit, link: usize, fit: &HeadFit, via: &[Via], head: usize) {
    let color = *kit.rng.choose(&[Vec3::splat(0.02), Vec3::splat(0.02), Vec3::splat(0.75), Vec3::new(0.03, 0.06, 0.25)]);
    let sleeve = if kit.rng.chance(0.65) { Sleeve::Braid(color) } else { Sleeve::Spiral(color) };
    let mut wire = Wire::new(link, fit.loom(), fit.cable, via, head);
    wire.needs = fit.wired();
    wire.sleeve = Some(sleeve);
    kit.wire(wire);
}

pub(crate) fn bed_leads(kit: &mut Kit, link: usize, bed: &HeatedBed, at: Affine3A, member: usize) {
    let exits = bed.cable_exits().map(|e| e.placed(at));
    let via = [Via::at(exits[1].point() + exits[1].dir() * 60.0 * MM + Vec3::NEG_Y * 30.0 * MM).room(Vec3::splat(0.03))];
    if kit.rng.chance(0.4) {
        let d = 2.0 * bundle_radius(3, 1.8 * MM) + 1.0 * MM;
        let color = *kit.rng.choose(&[Vec3::splat(0.02), Vec3::splat(0.75)]);
        let cable =
            Cable { name: "Heated bed loom".into(), min_bend: 6.0 * d, stiffness: 0.5, ..lead("", d, Vec3::splat(0.03), Jacket::Pvc) };
        let mut wire = Wire::new(link, cable, exits[1].end(2.0 * MM), &via, member);
        wire.sleeve = Some(if kit.rng.chance(0.6) { Sleeve::Braid(color) } else { Sleeve::Spiral(color) });
        kit.wire(wire);
        return;
    }
    let colors = [Vec3::new(0.55, 0.02, 0.02), Vec3::splat(0.02), Vec3::splat(0.8)];
    for (exit, color) in exits.iter().zip(colors) {
        let name = if exit.diameter > 3.0 * MM { "Bed power lead, silicone 2.5 mm²" } else { "Bed thermistor lead" };
        let cable = lead(name, exit.diameter, color, Jacket::Rubber);
        kit.wire(Wire::new(link, cable, exit.end(1.0 * MM), &via, member));
    }
}

pub(crate) fn psu_wiring(kit: &mut Kit, psu: &EnclosedPsu, at: Affine3A, member: usize) {
    let d = kit.rng.range(&(2.6..3.4)) * MM;
    let exits: Vec<CableExit> = psu.wire_exits(d).into_iter().map(|e| e.placed(at)).collect();
    let n = exits.len();
    for (k, color) in [(3, Vec3::splat(0.02)), (n - 1, Vec3::new(0.55, 0.02, 0.02))] {
        let cable = lead("Power lead 1.5 mm²", d, color, Jacket::Pvc);
        kit.wire(Wire::new(0, cable, exits[k].end(4.0 * MM), &[], member));
    }
    let lay = kit.lay;
    let floor = lay.floor.unwrap_or(0.0);
    let color = *kit.rng.choose(&[Vec3::splat(0.02), Vec3::splat(0.02), Vec3::splat(0.7)]);
    let cord = Cable::power_cord(kit.rng.range(&(6.5..8.0)) * MM, color);
    let out = exits[1].dir();
    let sheath = exits[1].point() + out * kit.rng.range(&(0.05..0.09)) + lay.down * kit.rng.range(&(0.0..0.03));
    let sheath = sheath.with_y(sheath.y.max(floor + 0.5 * cord.diameter + 2.0 * MM));
    let along = (out + lay.down * kit.rng.range(&(0.3..1.2))).normalize();
    let cores = [(0, Cable::wire(0.75, CORE_COLORS[0])), (1, Cable::wire(0.75, CORE_COLORS[3])), (2, Cable::earth(0.75))];
    let mut part = Part::new("dressing", cord.name.clone());
    for (k, core) in cores {
        let into = sheath + along.any_orthonormal_vector() * (k as f32 - 1.0) * 0.25 * cord.diameter - along * 4.0 * MM;
        let path = layout::route(exits[k].end(4.0 * MM), &[], End::new(into, -along), &core, &lay, kit.rng);
        core.add(&mut part, &path, Vec3::Y, kit.rng);
    }
    kit.a.dress(Dressing::new(part, &[member]));
    let path = layout::hang(End::new(sheath, along), kit.rng.range(&(0.12..0.3)), &cord, &lay, kit.rng);
    let onward = CableExit::new(sheath, along, cord.diameter);
    kit.a.dress(Dressing::new(cord.laid(&path, Vec3::Y, kit.rng), &[member]).external(onward, cord));
}

pub(crate) fn display_cables(kit: &mut Kit, unit: &DisplayUnit, at: Affine3A, member: usize) {
    let lead_color = *kit.rng.choose(&[Vec3::splat(0.02), Vec3::splat(0.75)]);
    for exit in unit.cable_exits().into_iter().map(|e| e.placed(at)) {
        let cable = if exit.diameter < 1.0 * MM {
            Cable::ribbon(10)
        } else {
            lead("Display lead 4 × 0.2 mm²", exit.diameter, lead_color, Jacket::Pvc)
        };
        let mut wire = Wire::new(0, cable, exit.end(1.0 * MM), &[], member);
        wire.up = exit.at.transform_vector3(Vec3::X);
        kit.wire(wire);
    }
}
