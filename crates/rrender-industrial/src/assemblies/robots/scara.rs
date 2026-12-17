use std::f32::consts::PI;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;

use super::{casting, end_effector, fastener_kit, mid_name, motor_screws, place_split, robot_flange, screws};
use crate::assembly::{Assembly, Dressing};
use crate::cabling::{End, Lay, Via, layout};
use crate::families::consumables::Nameplate;
use crate::families::electrical::ServoMotor;
use crate::families::robotics::robot_finish;
use crate::families::robotics::{FlexKind, Iso9409, StrainWave, StrainWaveUnit};
use crate::families::transmission::BallScrew;
use crate::hole::{Block, Bore, Feature};
use crate::metric::{MM, Metric};
use crate::sdf::Sdf;
use crate::{Joint, finish, hull, metric};

pub fn scara_robot(rng: &mut Rng) -> Assembly {
    let reach = rng.range(&(0.25..0.5));
    let a1 = reach * rng.range(&(0.5..0.62));
    let a2 = reach - a1;
    let s = reach / 0.5;
    let base_h = (0.22 + 0.1 * s) * rng.range(&(0.85..1.1)) * 0.6;
    let (color_name, paint) = robot_finish(rng);
    let white_cover = rng.chance(0.5);
    let cover_paint = if white_cover { finish::molded(rng, Vec3::new(0.82, 0.82, 0.8)) } else { paint.clone() };
    let kit = fastener_kit(rng);
    let cell = (0.004 * s).clamp(1.2 * MM, 2.2 * MM);
    let fillet = 0.01 * s;

    let unit = |size: u32, rng: &mut Rng| {
        let u = StrainWaveUnit::of(StrainWave::new(size, *rng.choose(&[50u32, 80, 100]), FlexKind::Cup { short: true }), rng);
        (u.build(rng), 0.5 * u.outer_diameter(), u.height - u.output_proud(), u.height)
    };
    let (red1, r_r1, front1, face1) = unit(if s > 0.9 { 25 } else { 20 }, rng);
    let (red2, r_r2, front2, face2) = unit(if s > 0.9 { 20 } else { 17 }, rng);
    let wall = (0.012 * s).max(5.0 * MM);

    let plate_t = 15.0 * MM;
    let col = Vec3::new(0.16 * s.max(0.8), base_h, 0.13 * s.max(0.8));
    let col_c = Vec3::new(-0.25 * col.x, plate_t + 0.5 * base_h, 0.0);
    let foot = Vec3::new(col.x + 0.06, 12.0 * MM, col.z + 0.04);
    let top = plate_t + base_h;
    let r1 = (r_r1 + wall).max(0.5 * col.z);
    let anchor = 8.0;
    let am = Metric::of(anchor);
    let anchors: Vec<Vec2> = [(1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)]
        .iter()
        .map(|&(x, z)| Vec2::new(col_c.x + x * (0.5 * foot.x - 12.0 * MM), z * (0.5 * foot.z - 12.0 * MM)))
        .collect();
    let mut base = Sdf::rounded_box(col_c, col, 0.12 * col.z)
        .smooth_union(Sdf::rounded_box(Vec3::new(col_c.x, plate_t + 0.5 * foot.y, 0.0), foot, 6.0 * MM), 3.0 * fillet)
        .smooth_union(Sdf::cylinder(Vec3::new(0.0, top - 0.3 * base_h, 0.0), Vec3::new(0.0, top, 0.0), r1), 2.0 * fillet);
    for p in &anchors {
        base = base
            - Sdf::cylinder(
                Vec3::new(p.x, plate_t - MM, p.y),
                Vec3::new(p.x, plate_t + foot.y + MM, p.y),
                0.5 * am.clearance_hole(metric::Fit::Medium),
            );
    }
    base = base
        - Sdf::cylinder(Vec3::new(0.0, top - front1 - 0.5 * MM, 0.0), Vec3::new(0.0, top + MM, 0.0), r_r1 + 0.4 * MM)
        - Sdf::cylinder(Vec3::new(0.0, top - 1.6 * front1, 0.0), Vec3::new(0.0, top - front1, 0.0), 0.55 * r_r1);
    let base_part = casting("scara_base", format!("SCARA base, cast, {color_name}"), &base, cell, paint.clone(), 2);

    let y1 = top + (face1 - front1) + 0.3 * MM;
    let t1 = (0.055 * s).max(front2 + wall + 5.0 * MM);
    let r2 = r_r2 + wall;
    let arm1 = Sdf::cylinder(Vec3::new(0.0, y1, 0.0), Vec3::new(0.0, y1 + t1, 0.0), r1)
        .smooth_union(Sdf::cylinder(Vec3::new(a1, y1, 0.0), Vec3::new(a1, y1 + t1, 0.0), r2), fillet)
        .smooth_union(
            Sdf::rounded_box(Vec3::new(0.5 * a1, y1 + 0.5 * t1, 0.0), Vec3::new(a1, 0.85 * t1, 1.5 * r2.min(r1)), 0.3 * t1),
            3.0 * fillet,
        )
        - Sdf::cylinder(Vec3::new(a1, y1 + t1 - front2 - 0.5 * MM, 0.0), Vec3::new(a1, y1 + t1 + MM, 0.0), r_r2 + 0.4 * MM)
        - Sdf::cylinder(Vec3::new(a1, y1 - MM, 0.0), Vec3::new(a1, y1 + t1 - front2, 0.0), 0.55 * r_r2);
    let arm1_part = casting("scara_arm_1", format!("SCARA first arm, cast, {color_name}"), &arm1, cell, paint.clone(), 2);

    let y2 = y1 + t1 + (face2 - front2) + 0.3 * MM;
    let t2 = (0.03 * s).max(14.0 * MM);
    let bs = BallScrew::sized(if s > 0.9 { 20.0 } else { 16.0 }, if s > 0.9 { 20.0 } else { 10.0 }, 0.0, rng)
        .unwrap_or_else(|| BallScrew::sample(rng));
    let rq = 0.5 * bs.diameter * MM;
    let r_end = (0.045 * s).max(rq + 14.0 * MM);
    let deck_w = 2.0 * r2.max(r_end);
    let arm2 = Sdf::cylinder(Vec3::new(a1, y2, 0.0), Vec3::new(a1, y2 + t2, 0.0), r2)
        .smooth_union(Sdf::cylinder(Vec3::new(reach, y2, 0.0), Vec3::new(reach, y2 + t2, 0.0), r_end), fillet)
        .smooth_union(
            Sdf::rounded_box(Vec3::new(0.5 * (a1 + reach), y2 + 0.5 * t2, 0.0), Vec3::new(a2, t2, deck_w), 0.25 * t2),
            2.0 * fillet,
        )
        - Sdf::cylinder(Vec3::new(reach, y2 - MM, 0.0), Vec3::new(reach, y2 + t2 + MM, 0.0), rq + 1.0 * MM);
    let arm2_part = casting("scara_arm_2", format!("SCARA second arm, cast, {color_name}"), &arm2, cell, paint.clone(), 2);
    let motor_f = if s > 0.9 { 60 } else { 40 };
    let mut m3 = ServoMotor::flange(motor_f, rng);
    let mut m4 = ServoMotor::flange(40, rng);
    m3.length = m3.length.min(1.3 * motor_f as f32 * MM);
    m4.length = m4.length.min(1.3 * 40.0 * MM);
    for m in [&mut m3, &mut m4] {
        (m.connectors, m.sideways) = (1, false);
    }
    let cover_h = (m3.length.max(m4.length) + 0.6 * motor_f as f32 * MM + 25.0 * MM).max(0.08);
    let rr = 0.3 * deck_w;
    let cover_c = Vec3::new(0.5 * (a1 + reach), y2 + t2 + 0.5 * (cover_h - rr), 0.0);
    let cover_size = Vec3::new(a2 + 2.0 * r_end, cover_h + rr, deck_w);
    let cover = Sdf::rounded_box(cover_c, cover_size, rr).shell(3.0 * MM) - Sdf::half_space(Vec3::Y, y2 + t2);
    let cover = cover - Sdf::cylinder(Vec3::new(reach, y2, 0.0), Vec3::new(reach, y2 + cover_h + 0.1, 0.0), rq + 1.5 * MM);
    let cover_part = casting(
        "scara_cover",
        format!("SCARA arm cover, {}", if white_cover { "white" } else { color_name }),
        &cover,
        cell,
        cover_paint,
        2,
    );

    let stroke = (0.1 + 0.1 * s.min(1.0)).min(0.2);
    let below = 0.03 * s + 0.02;
    let mut shaft = bs;
    shaft.length = ((cover_h + t2 + stroke + below) / MM).round();
    let shaft_y0 = y2 - stroke - below;
    let iso = Iso9409::of(if s > 0.9 { 40.0 } else { 31.5 });
    let t_fl = 10.0 * MM;
    let journal = -shaft.journals()[0].0;
    let flange_at = Affine3A::from_translation(Vec3::new(reach, shaft_y0 - journal - t_fl, 0.0)) * Affine3A::from_rotation_x(PI);

    let mut a = Assembly::new("scara_robot", format!("SCARA robot, {:.0} mm reach, {color_name}", reach / MM));
    let l1 = a.joint("arm_1", Joint::revolute("j1", 0, 0, Vec3::Y, Vec3::ZERO, -2.3..2.3).spread(0.6).held());
    let l2 = a.joint("arm_2", Joint::revolute("j2", l1, 0, Vec3::Y, Vec3::new(a1, 0.0, 0.0), -2.5..2.5).spread(0.6).held());
    let l3 = a.joint("quill", Joint::prismatic("j3", l2, 0, Vec3::NEG_Y, 0.0..stroke).spread(1.0).held());
    let l4 = a.joint("tool", Joint::revolute("j4", l3, 0, Vec3::Y, Vec3::new(reach, 0.0, 0.0), -PI..PI).spread(1.0).held());

    let plate_size = Vec3::new(foot.x + 0.06, plate_t, foot.z + 0.06);
    let mut plate = crate::Part::new(
        "robot_mounting_plate",
        format!("Robot mounting plate {:.0}×{:.0}×{:.0}, steel", plate_size.x / MM, plate_size.z / MM, plate_t / MM),
    );
    let shade = rng.range(&(0.05..0.3));
    let steel = plate.material(finish::paint(rng, Vec3::splat(shade)));
    let mut block = Block::new(plate_size, 1.0 * MM);
    let tap = Bore::tapped(anchor * MM, am.pitch * MM, 0.9 * plate_t);
    for p in &anchors {
        block.add(2, Feature::bore(&tap, Vec2::new(p.x - col_c.x, -p.y), 24));
    }
    plate.add(steel, &block.shape().transformed(Affine3A::from_translation(Vec3::new(col_c.x, 0.5 * plate_t, 0.0))));
    plate.hull(hull::cuboid(
        Vec3::new(col_c.x - 0.5 * plate_size.x, 0.0, -0.5 * plate_size.z),
        Vec3::new(col_c.x + 0.5 * plate_size.x, plate_t, 0.5 * plate_size.z),
    ));
    let pp = a.part(plate);
    let plate_m = a.place(pp, Affine3A::IDENTITY, &[]);
    let bp = a.part(base_part);
    let base_m = a.place(bp, Affine3A::IDENTITY, &[plate_m]);
    let seats: Vec<Vec3> = anchors.iter().map(|p| Vec3::new(p.x, plate_t + foot.y, p.y)).collect();
    kit.tapped(&mut a, rng, am, foot.y, 0.9 * plate_t, true).place_all(&mut a, 0, &seats, Vec3::NEG_Y, &[base_m]);
    let mut np = Nameplate::sample(rng);
    if np.w > 0.8 * col.z / MM {
        np.w = (0.8 * col.z / MM).floor();
        np.h = np.h.min(0.6 * np.w);
        np.holes = Nameplate::standard_holes(np.w, np.h, 4);
    }
    let rear = col_c.x - 0.5 * col.x;
    let np_at = Affine3A::from_translation(Vec3::new(rear - 0.2 * MM, plate_t + 0.5 * base_h - 0.5 * np.h * MM, -0.5 * np.w * MM))
        * Affine3A::from_rotation_y(-0.5 * PI);
    let npp = a.part(np.build(rng));
    let n = a.place(npp, np_at, &[base_m]);
    a.uncollided(n);

    let at1 = Affine3A::from_translation(Vec3::new(0.0, top - front1, 0.0));
    let (_, o1) = place_split(&mut a, &red1, at1, 0, l1, &[base_m]);
    let ap = a.part(arm1_part);
    let arm1_m = a.place_on(l1, ap, Affine3A::IDENTITY, &[o1]);
    let at2 = Affine3A::from_translation(Vec3::new(a1, y1 + t1 - front2, 0.0));
    let (_, o2) = place_split(&mut a, &red2, at2, l1, l2, &[arm1_m]);
    let ap = a.part(arm2_part);
    let arm2_m = a.place_on(l2, ap, Affine3A::IDENTITY, &[o2]);

    let m2 = ServoMotor::flange(motor_f, rng);
    let m2_at = Affine3A::from_cols(Vec3::Y.into(), Vec3::NEG_X.into(), Vec3::Z.into(), Vec3::new(a1, y1, 0.0).into());
    let mp = a.part(m2.build(rng));
    let motor2 = a.place_on(l1, mp, m2_at, &[arm1_m]);
    motor_screws(&mut a, rng, &kit, l1, &m2, m2_at, motor2);
    let f2 = motor_f as f32 * MM;
    let cup_r = 0.72 * f2 + 4.0 * MM;
    let cup = (Sdf::capsule(Vec3::new(a1, y1 - m2.length - 0.02, 0.0), Vec3::new(a1, y1 + 0.5 * cup_r, 0.0), cup_r).shell(3.0 * MM))
        & Sdf::half_space(Vec3::Y, y1 - 0.2 * MM);
    let cup = casting("scara_cover", format!("SCARA J2 motor cover, {color_name}"), &cup, cell, paint.clone(), 1);
    let cp = a.part(cup);
    a.place_on(l1, cp, Affine3A::IDENTITY, &[motor2]);

    let deck = y2 + t2;
    let mut deck_motors = Vec::new();
    for (k, m) in [&m3, &m4].into_iter().enumerate() {
        let f = m.flange as f32 * MM;
        let x = reach - r_end - 0.5 * f - 6.0 * MM - k as f32 * (f + 8.0 * MM);
        let x = x.max(a1 + r2 + 0.5 * f);
        let at = Affine3A::from_cols(Vec3::NEG_Y.into(), Vec3::X.into(), Vec3::Z.into(), Vec3::new(x, deck, 0.0).into());
        let mp = a.part(m.build(rng));
        let mm = a.place_on(l2, mp, at, &[arm2_m]);
        motor_screws(&mut a, rng, &kit, l2, m, at, mm);
        deck_motors.push((m, mm, at));
    }
    let shaft_part = shaft.build(rng);
    let sp = a.part(shaft_part);
    let shaft_m = a.place_on(l3, sp, Affine3A::from_translation(Vec3::new(reach, shaft_y0, 0.0)), &[arm2_m]);
    a.collide(
        shaft_m,
        vec![hull::transformed(&hull::cylinder(rq, 0.0, shaft.length * MM), Affine3A::from_translation(Vec3::new(reach, shaft_y0, 0.0)))],
    );
    let cvp = a.part(cover_part);
    let cover_m = a.place_on(l2, cvp, Affine3A::IDENTITY, &[arm2_m, shaft_m]);
    let seats: Vec<Vec3> = [-1.0f32, 1.0]
        .iter()
        .flat_map(|&z| {
            [Vec3::new(a1 + 0.25 * a2, deck + cover_h, z * 0.3 * deck_w), Vec3::new(reach - 0.25 * a2, deck + cover_h, z * 0.3 * deck_w)]
        })
        .collect();
    screws(&mut a, rng, &kit, l2, Metric::of(3.0), 8.0, &seats, Vec3::NEG_Y, &[cover_m]);
    let lay = Lay::sample(Vec3::NEG_Y, rng);
    let side = if rng.chance(0.5) { 1.0 } else { -1.0 };
    for (m, mm, at) in deck_motors {
        for (k, (exit, c, cable)) in crate::assemblies::servo_cordsets(&mut a, m, mm, at, Vec3::NEG_X, rng).into_iter().enumerate() {
            let z = side * (0.5 * deck_w - 0.6 * cable.diameter - k as f32 * 1.2 * cable.diameter - rng.range(&(2.0..8.0)) * MM);
            let along = Via::at(Vec3::new(a1 + r2 + 0.04, deck + 0.5 * cable.diameter + rng.range(&(5.0..20.0)) * MM, z))
                .room(Vec3::new(15.0, 4.0, 2.0) * MM);
            let into = End::new(Vec3::new(a1 + 0.6 * r2, deck - 2.0 * MM, z.clamp(-0.6 * r2, 0.6 * r2)), Vec3::Y);
            let path = layout::route(exit.end(0.5 * exit.diameter), &[along], into, &cable, &lay, rng);
            a.dress(Dressing::new(cable.laid(&path, Vec3::Y, rng), &[c]).unless(&[cover_m]).on_link(l2));
        }
    }

    let flange = robot_flange(iso, (iso.outer * 0.5 * MM).max(rq + 6.0 * MM), t_fl, finish::black_oxide(rng), "SCARA");
    let fp = a.part(flange);
    let fm = a.place_on(l4, fp, flange_at, &[shaft_m]);
    a.collide_box(fm);
    let tool = end_effector(rng, iso, true);
    a.name = format!("{}, {}", a.name, mid_name(&tool.name));
    a.insert(tool, flange_at, l4, &[fm]);
    a
}
