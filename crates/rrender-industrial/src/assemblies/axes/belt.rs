use std::f32::consts::{FRAC_PI_2, PI, TAU};

use glam::{Affine3A, Mat3, Vec2, Vec3};
use rrender_model::Rng;

use super::carrier::Carrier;
use super::{fastener_kit, lay_cables, plate_counterbore, screw_plate_down};
use crate::assemblies::drive_units::set_screws;
use crate::assemblies::fasteners::{self, length_in, screw_at};
use crate::assembly::{Assembly, Dressing};
use crate::cabling::Cable;
use crate::cabling::kinds::belt_loop;
use crate::families::bearings::{GuideCarriage, GuideRail};
use crate::families::electrical::ServoMotor;
use crate::families::housings::{Extrusion, Profile, TNut};
use crate::families::motion::{BeltClamp, CarriagePlate, Finish, MotorFlange};
use crate::families::transmission::{GT2, GearboxFinish, HubBore, PlanetaryGearbox, TIMING, TimingPulley};
use crate::finish::Grain;
use crate::hole::Block;
use crate::mesh::basis;
use crate::metric::{MM, at_most, half_mm};
use crate::{Joint, Part, hull};

pub(super) fn belt_axis(rng: &mut Rng) -> Assembly {
    let f = fastener_kit(rng);
    let name = *rng.choose(&["4080", "4080", "4590", "3060"]);
    let profile = Profile::named(name).expect("a profile");
    let s = profile.system.size * MM;
    let stroke = (rng.range(&(150.0..450.0)) / 10.0).round() * 10.0 * MM;
    let rail_size = if s < 35.0 * MM { *rng.choose(&[12, 15]) } else { *rng.choose(&[15, 15, 20]) };
    let miniature = rail_size == 12;
    let mut rail = GuideRail::new(rail_size, miniature, 400.0, rng).expect("a rail size");
    let mut carriage = GuideCarriage::for_rail(&rail, rng).expect("a carriage for the rail");
    carriage.flanged = false;
    let (_, rail_h) = rail.section();
    let x_rail = -0.5 * s;
    let x_belt = 0.5 * s;
    let top = s;
    let plate_y = top + carriage.height();
    let belt_profile = if s < 35.0 * MM || rng.chance(0.4) { &GT2 } else { rng.choose(&TIMING[..2]) };
    let back = ((0.5 * belt_profile.depth + 0.15 * belt_profile.pitch).max(0.35) - 0.5 * belt_profile.offset) * MM;
    let room = carriage.height() - 2.0 * back - belt_profile.depth * MM - 3.0 * MM;
    let teeth = ((PI * room / (belt_profile.pitch * MM)) as u32).clamp(14, 40);
    let mut pulley = TimingPulley::new(belt_profile, teeth, rng);
    let belt_width = if belt_profile.pitch < 2.5 { *rng.choose(&[6.0, 9.0, 10.0]) } else { *rng.choose(&[9.0, 10.0, 15.0]) };
    (pulley.belt_width, pulley.face) = (belt_width, belt_width + 1.5);
    pulley.flanges = 2;
    let rp = 0.5 * pulley.pitch_diameter();
    let axis_y = plate_y - back - rp;
    let flange_r = 0.5 * pulley.flange_diameter * MM;
    let gear_size = if s < 35.0 * MM { 40.0 } else { *rng.choose(&[60.0f32, 60.0, 80.0]) };
    let finish = if rng.chance(0.7) { GearboxFinish::BlackAnodized } else { GearboxFinish::NaturalAnodized };
    let gearbox = PlanetaryGearbox::sized(gear_size, *rng.choose(&[3.0, 5.0, 7.0, 10.0]), finish, rng);
    let (shaft_r, (shaft_end, _)) = gearbox.output_shaft();
    let (g_side, g_t, g_hole, g_holes) = gearbox.flange();
    let face = pulley.face * MM;
    let cheek = 8.0 * MM;
    let x_shaft_end = s + shaft_end;
    let x_belt = x_belt.max(x_shaft_end + 0.5 * face + 1.0 * MM).min(s - cheek - 2.0 * MM - 0.5 * face);
    pulley.hub_length = pulley.hub_length.min(((s - cheek - 1.5 * MM - x_belt - 0.5 * face) / MM).max(2.0));
    let mut drive = pulley.clone();
    let shaft_d = (2.0 * shaft_r / MM).round();
    drive.bore = if gearbox.keyed { HubBore::keyed(shaft_d) } else { HubBore::plain(shaft_d) };
    let idler_screw = at_most((2.0 * (0.5 * pulley.hub_diameter * MM - 3.0 * MM) / MM).clamp(5.0, 10.0));
    let mut idler = pulley.clone();
    idler.bore = HubBore::plain(idler_screw.d + 0.2);
    idler.set_screws.clear();

    let block_l = half_mm((g_side + 4.0 * MM).max(2.0 * flange_r + 14.0 * MM));
    let block_h = half_mm((axis_y + flange_r + 6.0 * MM).max(axis_y + 0.5 * g_side + 1.0 * MM));
    let cav0 = (axis_y - flange_r - 2.0 * MM).max(4.0 * MM);
    let (cx0, cx1) = (x_belt - 0.5 * face - 3.0 * MM, (x_belt + 0.5 * face + pulley.hub_length * MM + 1.5 * MM).min(s - cheek));
    let carriage_l = carriage.length();
    let zs: Vec<f32> = if rng.chance(0.5) { vec![-0.5 * carriage_l - 5.0 * MM, 0.5 * carriage_l + 5.0 * MM] } else { vec![0.0] };
    let mut plate = CarriagePlate::for_carriages(&carriage, &[x_rail], &zs, rng);
    let clamp = BeltClamp::for_belt(belt_profile, belt_width * MM, rng);
    plate.width = plate.width.max(2.0 * (x_belt + 0.5 * clamp.width + 4.0 * MM));
    plate.length = plate.length.max(2.0 * clamp.length + 20.0 * MM);
    plate.nut.clear();
    plate.grid = None;
    plate.flag_holes = false;
    let travel_half = 0.5 * stroke + 0.5 * plate.length + 6.0 * MM;
    let pulley_in = 0.5 * block_l;
    let want = 2.0 * (travel_half + pulley_in);
    let teeth = TimingPulley::belt_teeth(&drive, &idler, want).ceil() as u32;
    let centers = TimingPulley::center_distance(&drive, &idler, teeth);
    let profile_l = half_mm(centers - 2.0 * pulley_in);
    let z0 = -0.5 * profile_l;
    let z1 = 0.5 * profile_l;
    let extrusion = Extrusion::new(profile, profile_l, rng);

    let mut a = Assembly::new(
        "belt_axis",
        format!(
            "Belt axis {name}, {} {:.0} mm belt, stroke {:.0}, rail {}{}, gearbox {:.0}, servo",
            belt_profile.name,
            belt_width,
            stroke / MM,
            if miniature { "miniature " } else { "" },
            rail_size,
            gear_size
        ),
    );
    let lay = Affine3A::from_translation(Vec3::new(0.0, 0.5 * s, z0)) * Affine3A::from_mat3(Mat3::from_cols(Vec3::Y, Vec3::Z, Vec3::X));
    let profile_part = a.part(extrusion.build(rng));
    let base = a.place(profile_part, lay, &[]);

    rail.length = half_mm(stroke + carriage_l + if zs.len() > 1 { carriage_l + 10.0 * MM } else { 0.0 } + 20.0 * MM).min(profile_l) / MM;
    let rail_z = -0.5 * rail.length * MM;
    let rail_part = a.part(rail.build(rng));
    let rail_m = a.place(rail_part, Affine3A::from_translation(Vec3::new(x_rail, top, rail_z)), &[base]);
    let rail_screw = at_most(rail.holes().1 / MM - 0.4);
    let nut =
        TNut::for_thread(profile.system, rail_screw.d, rng).unwrap_or_else(|| TNut::for_thread(profile.system, 5.0, rng).expect("a T-nut"));
    let nut_part = a.part(nut.build(rng));
    let (_, cb) = rail.counterbore();
    let screw = f.cap_screw(&mut a, rng, rail_screw, length_in(rail_screw, rail_h - cb + 0.2 * MM, nut.height()));
    for z in rail.holes().0 {
        let at = Vec3::new(x_rail, top, rail_z + z);
        let n = a.place(nut_part, Affine3A::from_translation(at) * Affine3A::from_rotation_y(FRAC_PI_2), &[base]);
        a.uncollided(n);
        fasteners::place(&mut a, 0, screw, screw_at(at + Vec3::Y * (rail_h - cb), Vec3::NEG_Y), &[rail_m, n]);
    }

    let core = extrusion.core_thread();
    let block_finish = Finish::aluminium(rng);
    let gear_screw = at_most(2.0 * g_hole / MM - 0.4);
    let mut pulleys = Vec::new();
    for (k, (z_inner, dir)) in [(z0, -1.0f32), (z1, 1.0)].into_iter().enumerate() {
        let drive_end = k == 0;
        let z_axis = z_inner + dir * pulley_in;
        let z_outer = z_inner + dir * block_l;
        let (za, zb) = (z_inner.min(z_outer), z_inner.max(z_outer));
        let wall_t = 6.0 * MM;
        let (wa, wb) = if dir < 0.0 { (za, za + wall_t) } else { (zb - wall_t, zb) };
        let c = 0.4 * MM;
        let mut floor = Block::between(Vec3::new(-s, 0.0, za), Vec3::new(s, cav0, zb), c);
        let mut solid = Block::between(Vec3::new(-s, cav0 - 1.0 * MM, za), Vec3::new(cx0, block_h, zb), c);
        let mut outer = Block::between(Vec3::new(cx1, cav0 - 1.0 * MM, za), Vec3::new(s, block_h, zb), c);
        let wall = Block::between(Vec3::new(cx0 - 1.0 * MM, cav0 - 1.0 * MM, wa), Vec3::new(cx1 + 1.0 * MM, block_h, wb), c);
        let end_face = if dir < 0.0 { 5 } else { 4 };
        let mut core_screws = Vec::new();
        for p in extrusion.cores() {
            let w = lay.transform_point3(p);
            let at = Vec3::new(w.x, w.y, z_outer);
            if w.y < cav0 - 0.6 * core.d * MM - 2.0 * MM {
                floor.counterbore(end_face, at, core);
            } else if w.x < cx0 - core.d * MM {
                solid.counterbore(end_face, at, core);
            } else {
                continue;
            }
            core_screws.push(at);
        }
        if drive_end {
            outer.drill(0, Vec3::new(s, axis_y, z_axis), 2.0 * shaft_r + 2.0 * MM);
            for c in g_holes {
                let p = Vec3::new(s, axis_y - c.x, z_axis + c.y);
                if p.y > cav0 {
                    outer.tap(0, p, gear_screw, Some(1.6 * gear_screw.d * MM));
                } else {
                    floor.tap(0, p, gear_screw, Some(1.6 * gear_screw.d * MM));
                }
            }
        } else {
            outer.clearance(0, Vec3::new(s, axis_y, z_axis), idler_screw);
            solid.tap(0, Vec3::new(cx0, axis_y, z_axis), idler_screw, Some(2.0 * idler_screw.d * MM));
        }
        let mut part = Part::new(
            "belt_end_block",
            format!(
                "Belt axis {} block {name}, {:.0}×{:.0}×{:.0}, {}",
                if drive_end { "drive" } else { "idler" },
                2.0 * s / MM,
                block_h / MM,
                block_l / MM,
                block_finish.name()
            ),
        );
        let m = part.material(block_finish.material(rng, Grain::V));
        let mut shape = floor.shape();
        for p in [&solid, &outer, &wall] {
            shape.append(&p.shape());
        }
        part.add(m, &shape);
        part.hulls([floor.hull(), solid.hull(), outer.hull(), wall.hull()]);
        let bp = a.part(part);
        let block = a.place(bp, Affine3A::IDENTITY, &[base]);
        let ct = plate_counterbore(core, block_l);
        let screw = f.cap_screw(&mut a, rng, core, length_in(core, block_l - ct, extrusion.thread_depth()));
        for at in core_screws {
            fasteners::place(&mut a, 0, screw, screw_at(at - Vec3::Z * dir * ct, Vec3::Z * -dir), &[block]);
        }
        let to_belt = Mat3::from_cols(Vec3::Z, Vec3::X, Vec3::Y);
        let pulley_at = Affine3A::from_mat3_translation(to_belt, Vec3::new(x_belt - 0.5 * face, axis_y, z_axis))
            * Affine3A::from_rotation_y(rng.range(&(0.0..TAU)));
        let pp = a.part(if drive_end { drive.build(rng) } else { idler.build(rng) });
        let pm = a.place(pp, pulley_at, &[block]);
        a.collide(pm, vec![hull::transformed(&hull::cylinder(flange_r, 0.0, face), pulley_at)]);
        pulleys.push(pm);
        if drive_end {
            let gear_at = Affine3A::from_translation(Vec3::new(s, axis_y, z_axis)) * Affine3A::from_rotation_z(-FRAC_PI_2);
            let gp = a.part(gearbox.build(rng));
            let gm = a.place(gp, gear_at, &[block, pm]);
            set_screws(&mut a, rng, &f, 0, pulley_at, &drive.set_screw_seats(), &[gm]);
            let screw = f.cap_screw(&mut a, rng, gear_screw, length_in(gear_screw, g_t, 1.6 * gear_screw.d * MM));
            for c in g_holes {
                fasteners::place(
                    &mut a,
                    0,
                    screw,
                    screw_at(gear_at.transform_point3(Vec3::new(c.x, g_t, c.y)), gear_at.transform_vector3(Vec3::NEG_Y)),
                    &[gm],
                );
            }
            let (in_h, in_side) = gearbox.input_face();
            let flanges = [40u32, 60, 80, 100];
            let servo_size = *flanges.iter().rev().find(|&&fl| fl as f32 * MM <= in_side + 2.0 * MM).unwrap_or(&40);
            let servo = ServoMotor::flange(servo_size, rng);
            let mf = MotorFlange::of_servo(&servo);
            let roll = *rng.choose(&[PI, PI, FRAC_PI_2, -FRAC_PI_2]);
            let motor_at = gear_at
                * Affine3A::from_translation(Vec3::Y * in_h)
                * Affine3A::from_rotation_z(-FRAC_PI_2)
                * Affine3A::from_rotation_x(roll);
            let sp = a.part(servo.build(rng));
            let sm = a.place(sp, motor_at, &[gm]);
            let back = (0.12 * servo.flange as f32 * MM).clamp(6.0 * MM, 14.0 * MM);
            let ms = mf.metric();
            let screw = f.cap_screw(&mut a, rng, ms, length_in(ms, back, 2.0 * ms.d * MM));
            for h in mf.holes {
                fasteners::place(
                    &mut a,
                    0,
                    screw,
                    screw_at(motor_at.transform_point3(h - Vec3::X * back), motor_at.transform_vector3(Vec3::X)),
                    &[sm],
                );
            }
            let outer = a.parts[sp].bounds().transform(&motor_at).max.x;
            let cables = crate::assemblies::servo_cordsets(&mut a, &servo, sm, motor_at, Vec3::X, rng);
            lay_cables(&mut a, &cables, (outer, z_outer - 40.0 * MM), false, rng);
        } else {
            let screw = f.cap_screw(&mut a, rng, idler_screw, length_in(idler_screw, s - cx0, 2.0 * idler_screw.d * MM));
            fasteners::place(&mut a, 0, screw, screw_at(Vec3::new(s, axis_y, z_axis), Vec3::NEG_X), &[pm]);
        }
    }
    let belt = Cable::timing_belt(belt_profile.name, belt_profile.pitch * MM, belt_profile.depth * MM, belt_width * MM);
    let r = rp - belt_profile.offset * MM - belt.belt_inset();
    let belt_at = basis(Vec3::Z, Vec3::Y, Vec3::new(x_belt, axis_y, 0.0));
    let path = belt_loop(&[(Vec2::new(z0 - pulley_in, 0.0), r), (Vec2::new(z1 + pulley_in, 0.0), r)], belt_at);
    a.dress(Dressing::new(belt.laid(&path, belt_at.transform_vector3(Vec3::Z), rng), &pulleys));

    let carried = stroke >= 0.25 && rng.chance(0.6);
    let rest = if carried { 1.0 } else { 0.0 };
    let slide = a.joint("carriage", Joint::prismatic("carriage", 0, 0, Vec3::Z, -0.5 * stroke..0.5 * stroke).held().at_rest(rest));
    let carriage_part = a.part(carriage.build(rng));
    let mut carriages = Vec::new();
    for &z in &zs {
        let m = a.place_on(slide, carriage_part, Affine3A::from_translation(Vec3::new(x_rail, top, z)), &[rail_m]);
        let (w, h, l) = (carriage.width(), carriage.height(), carriage.length());
        a.collide(
            m,
            vec![hull::cuboid(
                Vec3::new(x_rail - 0.5 * w, top + 0.6 * rail_h, z - 0.5 * l),
                Vec3::new(x_rail + 0.5 * w, top + h, z + 0.5 * l),
            )],
        );
        carriages.push(m);
    }
    let (clamp_seats, clamp_screw) = clamp.screw_seats();
    let clamp_zs = [-0.5 * plate.length + 0.5 * clamp.length + 4.0 * MM, 0.5 * plate.length - 0.5 * clamp.length - 4.0 * MM];
    let flip = Affine3A::from_rotation_z(PI);
    for &zc in &clamp_zs {
        for s in &clamp_seats {
            plate.tapped.push(Vec2::new(x_belt - s.x, zc + s.z));
        }
    }
    plate.tapped_screw = clamp_screw.d * MM;
    let carrier = if carried {
        let (top, z_fixed) = (plate_y + plate.thickness, rng.range(&(-0.1..0.1)) * stroke);
        Carrier::plan(rng, &mut plate, (top, 0.0), -s, (z_fixed, stroke))
    } else {
        None
    };
    let plate_part = a.part(plate.build(rng));
    let plate_at = Affine3A::from_translation(Vec3::Y * plate_y);
    let plate_m = a.place_on(slide, plate_part, plate_at, &carriages);
    screw_plate_down(&mut a, rng, &f, (slide, plate_m, plate_at), plate.carriage_screws(), |size| {
        (1.5 * size.d * MM).min(carriage.height() - rail_h)
    });
    let clamp_part = a.part(clamp.build(rng));
    for &zc in &clamp_zs {
        let at = Affine3A::from_translation(Vec3::new(x_belt, plate_y, zc)) * flip;
        let cm = a.place_on(slide, clamp_part, at, &[plate_m, pulleys[0], pulleys[1]]);
        let grip = clamp_seats[0].y;
        let screw =
            f.cap_screw(&mut a, rng, clamp_screw, length_in(clamp_screw, grip, (1.6 * clamp_screw.d * MM).min(plate.thickness - 3.0 * MM)));
        for s in &clamp_seats {
            fasteners::place(&mut a, slide, screw, screw_at(at.transform_point3(*s), Vec3::Y), &[cm]);
        }
    }
    if let Some(c) = carrier {
        c.place(&mut a, rng, &f, base, slide, plate_m);
    }
    a
}
