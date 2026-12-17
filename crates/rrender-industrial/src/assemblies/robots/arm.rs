use std::f32::consts::{FRAC_PI_2, PI};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use super::{casting, end_effector, fastener_kit, floor_cable, mid_name, motor_screws, place_split, robot_flange, screws};
use crate::assemblies::fasteners::{Fasteners, along};
use crate::assembly::{Assembly, Dressing};
use crate::cabling::{Cable, End, Lay, Via, dress, layout};
use crate::families::consumables::Nameplate;
use crate::families::electrical::ServoMotor;
use crate::families::robotics::robot_finish;
use crate::families::robotics::{ConduitClamp, ConduitSize, CycloidalReducer, FlexKind, Iso9409, StrainWave, StrainWaveUnit};
use crate::families::screws::length_into;
use crate::metric::{MM, Metric};
use crate::sdf::Sdf;
use crate::{Joint, Part, finish, hull, metric};

struct Reducer {
    part: Part,
    radius: f32,
    front: f32,
    face: f32,
}

impl Reducer {
    fn new(target: f32, rv: bool, rng: &mut Rng) -> Self {
        if rv {
            let mut r = CycloidalReducer::of_diameter(target.clamp(0.08, 0.2), rng);
            r.flange = false;
            if matches!(r.input, crate::families::robotics::ReducerInput::Shaft { .. }) {
                r.input = crate::families::robotics::ReducerInput::Pinion { gears: 2 };
            }
            let part = r.build(rng);
            return Self { part, radius: 0.5 * r.diameter, front: r.case_height(), face: r.height };
        }
        let sizes = [14u32, 17, 20, 25, 32, 40];
        let size =
            sizes.iter().rev().copied().find(|&s| 1.36 * StrainWave::new(s, 50, FlexKind::Hat).outer_diameter() <= target).unwrap_or(14);
        let ratios: Vec<u32> = StrainWave::ratios(size).iter().copied().filter(|&q| q >= 50).collect();
        let ratio = *rng.choose(&ratios);
        let flex = if rng.chance(0.3) { FlexKind::Hat } else { FlexKind::Cup { short: rng.chance(0.4) } };
        let unit = StrainWaveUnit::of(StrainWave::new(size, ratio, flex), rng);
        let part = unit.build(rng);
        Self { part, radius: 0.5 * unit.outer_diameter(), front: unit.height - unit.output_proud(), face: unit.height }
    }

    fn proud(&self) -> f32 {
        self.face - self.front
    }

    fn at(&self, center: Vec3, axis: Vec3, face: f32) -> Affine3A {
        along(center + axis * (face - self.front), axis)
    }

    fn seat(&self, center: Vec3, axis: Vec3, face: f32) -> Sdf {
        let front = center + axis * (face + 0.5 * MM);
        let back = center + axis * (face - self.front - 0.5 * MM);
        Sdf::cylinder(back, front, self.radius + 0.4 * MM)
            | Sdf::cylinder(back - axis * (0.6 * self.front), back + axis * MM, 0.55 * self.radius)
    }
}

fn motor_at(at: Vec3, axis: Vec3, up: Vec3) -> Affine3A {
    let x = axis.normalize();
    let y = (up - x * up.dot(x)).normalize();
    Affine3A::from_cols(x.into(), y.into(), x.cross(y).into(), at.into())
}

fn motor_cover(motor: &ServoMotor, paint: Material, name: &str) -> (Part, Vec<Vec3>) {
    let f = motor.flange as f32 * MM;
    let l = motor.length + 12.0 * MM;
    let half = 0.5 * f + 7.0 * MM;
    let top = 0.5 * f + (0.45 * f).max(38.0 * MM);
    let wall = 2.5 * MM;
    let r = 0.45 * half;
    let center = Vec3::new(-0.5 * l, 0.5 * (top - half), 0.0);
    let size = Vec3::new(l, top + half, 2.0 * half);
    let shell = Sdf::rounded_box(center, size, r).shell(wall) - Sdf::half_space(Vec3::X, -1.5 * MM).complement();
    let lip = 6.0 * MM;
    let ring = Sdf::rounded_box(Vec3::new(-0.5 * lip, center.y, 0.0), Vec3::new(lip, size.y + 2.0 * lip, size.z + 2.0 * lip), r)
        - Sdf::rounded_box(
            Vec3::new(-0.5 * lip, center.y, 0.0),
            Vec3::new(lip + 2.0 * MM, size.y - 2.0 * wall, size.z - 2.0 * wall),
            r - wall,
        );
    let corners = [
        Vec3::new(-lip, center.y + 0.5 * size.y + 0.5 * lip, 0.5 * size.z + 0.5 * lip),
        Vec3::new(-lip, center.y + 0.5 * size.y + 0.5 * lip, -0.5 * size.z - 0.5 * lip),
        Vec3::new(-lip, center.y - 0.5 * size.y - 0.5 * lip, 0.5 * size.z + 0.5 * lip),
        Vec3::new(-lip, center.y - 0.5 * size.y - 0.5 * lip, -0.5 * size.z - 0.5 * lip),
    ];
    let holes = Sdf::union_all(corners.iter().map(|c| Sdf::cylinder(*c - Vec3::X * MM, *c + Vec3::X * (lip + 2.0 * MM), 2.2 * MM)));
    let sdf = shell.smooth_union(ring, 2.0 * MM) - holes;
    let part = casting("motor_cover", format!("{name} motor cover for {} mm servo", motor.flange), &sdf, 2.8 * MM, paint, 1);
    (part, corners.to_vec())
}

#[allow(clippy::too_many_arguments)]
fn motor_cables(a: &mut Assembly, motor: &ServoMotor, m: usize, at: Affine3A, link: usize, unless: &[usize], lay: &Lay, rng: &mut Rng) {
    let f = motor.flange as f32 * MM;
    let toward = at.transform_vector3(Vec3::X);
    for (k, (exit, c, cable)) in crate::assemblies::servo_cordsets(a, motor, m, at, toward, rng).into_iter().enumerate() {
        let z = (k as f32 - 0.5) * 1.6 * cable.diameter + rng.range(&(-0.1..0.1)) * f;
        let entry = at.transform_point3(Vec3::new(2.0 * MM, 0.5 * f + 0.5 * cable.diameter + rng.range(&(3.0..9.0)) * MM, z));
        let into = End::new(entry, at.transform_vector3(Vec3::NEG_X));
        let path = layout::route(exit.end(0.5 * exit.diameter), &[], into, &cable, lay, rng);
        a.dress(Dressing::new(cable.laid(&path, at.transform_vector3(Vec3::Y), rng), &[c]).unless(unless).on_link(link));
    }
}

fn motor_pad(motor: &ServoMotor, at: Affine3A, depth: f32) -> Sdf {
    let f = motor.flange as f32 * MM;
    let half = 0.5 * f + 7.0 * MM;
    let top = 0.5 * f + (0.45 * f).max(38.0 * MM);
    let lip = 6.0 * MM;
    let size = Vec3::new(depth, top + half + 2.0 * lip + 2.0 * MM, 2.0 * half + 2.0 * lip + 2.0 * MM);
    Sdf::rounded_box(Vec3::new(0.5 * depth, 0.5 * (top - half), 0.0), size, 0.45 * half).transform(at)
}

struct Geometry {
    h1: f32,
    a1: f32,
    a2: f32,
    a3: f32,
    d4: f32,
    d6: f32,
}

pub fn six_axis_robot(rng: &mut Rng) -> Assembly {
    let reach = rng.range(&(0.35..0.72));
    let g = Geometry {
        h1: reach * rng.range(&(0.42..0.5)),
        a1: reach * rng.range(&(0.03..0.09)),
        a2: reach * rng.range(&(0.36..0.45)),
        a3: reach * rng.range(&(0.025..0.05)),
        d4: reach * rng.range(&(0.36..0.44)),
        d6: reach * rng.range(&(0.1..0.13)),
    };
    let r = reach;
    let cell = (0.004 * r).clamp(1.2 * MM, 2.8 * MM);
    let fillet = 0.018 * r;
    let (color_name, paint) = robot_finish(rng);
    let shade = rng.range(&(0.02..0.08));
    let dark = finish::paint(rng, Vec3::splat(shade));
    let black_base = rng.chance(0.4);
    let base_paint = if black_base { dark.clone() } else { paint.clone() };
    let covered = rng.chance(0.75);
    let cover_paint = if rng.chance(0.75) { paint.clone() } else { dark.clone() };
    let rv = r > 0.55 && rng.chance(0.6);
    let kit = fastener_kit(rng);

    let red = [
        Reducer::new(0.26 * r, rv, rng),
        Reducer::new(0.24 * r, rv, rng),
        Reducer::new(0.18 * r, false, rng),
        Reducer::new(0.13 * r, false, rng),
        Reducer::new(0.11 * r, false, rng),
        Reducer::new(0.095 * r, false, rng),
    ];
    let wall = (0.02 * r).max(4.0 * MM);
    let hub = |k: usize| red[k].radius + wall;
    let motor_sizes: [u32; 4] = if r > 0.55 { [80, 80, 60, 40] } else { [60, 60, 40, 40] };
    let motors: Vec<ServoMotor> = motor_sizes
        .iter()
        .map(|&f| {
            let mut m = ServoMotor::flange(f, rng);
            m.color = Vec3::splat(0.03);
            m.length = m.length.min(2.0 * f as f32 * MM);
            m
        })
        .collect();

    let j2 = Vec3::new(g.a1, g.h1, 0.0);
    let j3 = Vec3::new(g.a1, g.h1 + g.a2, 0.0);
    let y4 = g.h1 + g.a2 + g.a3;
    let j4 = Vec3::new(g.a1, y4, 0.0);
    let j5 = Vec3::new(g.a1 + g.d4, y4, 0.0);
    let flange_y = y4 - g.d6;

    let t_la = (0.075 * r).max(red[1].front.min(red[2].front) + wall + 2.0 * MM);
    let f4 = motors[3].flange as f32 * MM;
    let bay_z = 0.5 * f4 + 10.0 * MM;
    let la0 = (0.04 * r + 1.5 * red[1].proud()).max(bay_z + 6.0 * MM + red[2].proud()).max(hub(3) + 4.0 * MM + red[2].proud());
    let z_in = la0 - red[1].proud();
    let la1 = la0 + t_la;
    let zf2 = z_in;
    let zf3 = la0 - red[2].proud();

    let plate_half = 0.2 * r + 10.0 * MM;
    let plate_t = (0.035 * r).max(12.0 * MM);
    let anchor = if r > 0.55 {
        12.0
    } else if r > 0.45 {
        10.0
    } else {
        8.0
    };
    let foot_t = (0.035 * r).max(10.0 * MM);
    let foot_half = 0.17 * r;
    let rb = hub(0).max(0.11 * r);
    let base_top = plate_t + (0.2 * r).max(red[0].front + 20.0 * MM);
    let anchors: Vec<Vec2> = [(1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)]
        .iter()
        .map(|&(x, z)| Vec2::new(x, z) * (foot_half - 0.6 * anchor * MM - 6.0 * MM))
        .collect();
    let am = Metric::of(anchor);
    let mut base_sdf =
        Sdf::rounded_box(Vec3::new(0.0, plate_t + 0.5 * foot_t, 0.0), Vec3::new(2.0 * foot_half, foot_t, 2.0 * foot_half), 0.04 * r)
            .smooth_union(Sdf::cylinder(Vec3::new(0.0, plate_t, 0.0), Vec3::new(0.0, base_top, 0.0), rb), 2.0 * fillet)
            .smooth_union(
                Sdf::rounded_box(
                    Vec3::new(-0.75 * rb, plate_t + 0.4 * (base_top - plate_t), 0.0),
                    Vec3::new(0.9 * rb, 0.8 * (base_top - plate_t), 1.3 * rb),
                    0.15 * rb,
                ),
                fillet,
            );
    for p in &anchors {
        base_sdf = base_sdf
            - Sdf::cylinder(
                Vec3::new(p.x, plate_t - MM, p.y),
                Vec3::new(p.x, plate_t + foot_t + MM, p.y),
                0.5 * am.clearance_hole(metric::Fit::Medium),
            );
    }
    let j1_face = base_top;
    let base_sdf = base_sdf - red[0].seat(Vec3::ZERO, Vec3::Y, j1_face);
    let base = casting(
        "robot_base",
        format!("Robot base, cast, {}", if black_base { "black" } else { color_name }),
        &base_sdf,
        cell,
        base_paint.clone(),
        2,
    );

    let drum0 = j1_face + red[0].proud() + 0.3 * MM;
    let drum1 = drum0 + (0.05 * r).max(15.0 * MM);
    let r2 = hub(1);
    let tz0 = (zf2 - 1.7 * red[1].front - 12.0 * MM).min(-0.06 * r);
    let mut turret = Sdf::cylinder(Vec3::new(0.0, drum0, 0.0), Vec3::new(0.0, drum1, 0.0), rb)
        .smooth_union(Sdf::cylinder(Vec3::new(j2.x, j2.y, tz0), Vec3::new(j2.x, j2.y, zf2), r2), 0.5 * fillet)
        .smooth_union(
            Sdf::rounded_box(
                Vec3::new(0.5 * j2.x, 0.5 * (drum0 + j2.y), 0.5 * (tz0 + zf2)),
                Vec3::new(1.6 * r2, j2.y - drum0, zf2 - tz0),
                0.35 * r2,
            ),
            2.0 * fillet,
        );
    let pad = Vec3::new(-rb - 0.1 * motor_sizes[0] as f32 * MM, drum1 + 0.25 * r2, -0.15 * rb);
    let m1 = &motors[0];
    let f1 = m1.flange as f32 * MM;
    turret = turret.smooth_union(
        Sdf::rounded_box(pad - Vec3::Y * 0.5 * (pad.y - drum0), Vec3::new(f1 + 6.0 * MM, pad.y - drum0, f1 + 6.0 * MM), 0.15 * f1),
        fillet,
    );
    let pad_depth = 10.0 * MM;
    turret = turret
        .smooth_union(motor_pad(&motors[0], motor_at(pad, Vec3::NEG_Y, Vec3::NEG_X), pad_depth), fillet)
        .smooth_union(motor_pad(&motors[1], motor_at(Vec3::new(j2.x, j2.y, tz0), Vec3::Z, Vec3::Y), pad_depth), fillet);
    turret = turret - red[1].seat(j2, Vec3::Z, zf2);
    turret = turret - Sdf::cylinder(pad + Vec3::Y * MM, pad - Vec3::Y * 15.0 * MM, 0.5 * m1.pilot_diameter() + 0.3 * MM);
    turret = turret
        - Sdf::cylinder(
            Vec3::new(j2.x, j2.y, tz0 - MM),
            Vec3::new(j2.x, j2.y, tz0 + 12.0 * MM),
            0.5 * motors[1].pilot_diameter() + 0.3 * MM,
        );
    let turret = casting("robot_turret", format!("Robot turret (J1), cast, {color_name}"), &turret, cell, paint.clone(), 2);

    let r3 = hub(2);
    let web = (0.65 * r3).max(0.06 * r);
    let zc = 0.5 * (la0 + la1);
    let flat = rng.chance(0.5);
    let mut lower = Sdf::cylinder(Vec3::new(j2.x, j2.y, la0), Vec3::new(j2.x, j2.y, la1), r2)
        .smooth_union(Sdf::cylinder(Vec3::new(j3.x, j3.y, la0), Vec3::new(j3.x, j3.y, la1), r3), fillet);
    let link = Sdf::capsule(Vec3::new(j2.x, j2.y, zc), Vec3::new(j3.x, j3.y, zc), web);
    let link = if flat { link & Sdf::cuboid(Vec3::new(-r, 0.0, la0), Vec3::new(r, 2.0 * r, la1)) } else { link };
    lower = lower.smooth_union(link, 2.5 * fillet);
    lower = lower.smooth_union(motor_pad(&motors[2], motor_at(Vec3::new(j3.x, j3.y, la1), Vec3::NEG_Z, Vec3::Y), 10.0 * MM), fillet);
    lower = lower - red[2].seat(j3, Vec3::NEG_Z, -la0);
    lower = lower
        - Sdf::cylinder(
            Vec3::new(j3.x, j3.y, la1 + MM),
            Vec3::new(j3.x, j3.y, la1 - 12.0 * MM),
            0.5 * motors[2].pilot_diameter() + 0.3 * MM,
        );
    let lower_arm = casting("robot_lower_arm", format!("Robot lower arm (J2), cast, {color_name}"), &lower, cell, paint.clone(), 2);

    let m4 = &motors[3];
    let r4 = hub(3);
    let ez0 = -(0.6 * red[2].front).max(r4 + 2.0 * MM);
    let collar1 = j4.x + 0.5 * r3 + red[3].front + 0.02 * r;
    let bay_half = Vec3::new(0.5 * (m4.length + 30.0 * MM), 0.5 * f4 + 0.5 * (0.45 * f4).max(38.0 * MM) + 6.0 * MM, 0.5 * f4 + 6.0 * MM);
    let bay_front = j4.x - 0.6 * r3;
    let bay_c = Vec3::new(bay_front - bay_half.x, y4 + 0.5 * (0.45 * f4).max(38.0 * MM) * 0.5, 0.0);
    let mut elbow = Sdf::cylinder(Vec3::new(j3.x, j3.y, ez0), Vec3::new(j3.x, j3.y, zf3), r3)
        .smooth_union(Sdf::cylinder(Vec3::new(j4.x - 0.3 * r3, y4, 0.0), Vec3::new(collar1, y4, 0.0), r4), 1.5 * fillet)
        .smooth_union(Sdf::rounded_box(bay_c, 2.0 * bay_half + Vec3::splat(2.0 * 4.0 * MM), 0.25 * bay_half.z), 1.5 * fillet);
    elbow = elbow - Sdf::rounded_box(bay_c - Vec3::X * 2.0 * MM, 2.0 * bay_half + Vec3::X * 6.0 * MM, 0.2 * bay_half.z);
    elbow = elbow - red[3].seat(j4, Vec3::X, collar1 - j4.x);
    let elbow_part = casting("robot_elbow", format!("Robot elbow housing (J3), cast, {color_name}"), &elbow, cell, paint.clone(), 2);
    let bay_back = bay_c.x - bay_half.x - 4.0 * MM;
    let bay_wall = bay_c.x + bay_half.x + 1.0 * MM;

    let x4 = collar1 + red[3].proud() + 0.3 * MM;
    let r5 = hub(4);
    let r6 = hub(5);
    let t_ch = red[4].front + wall + 3.0 * MM;
    let zf5 = r6.max(0.6 * r5) + 2.0 * MM;
    let ch0 = zf5 + red[4].proud();
    let ch1 = ch0 + t_ch;
    let tube_r = (0.85 * r4).max(0.05 * r);
    let x_t = j5.x - g.d6.max(r5) - 0.02 * r;
    let wb = (0.8 * tube_r).max(0.03 * r);
    let height = 1.6 * 0.8 * tube_r;
    let mut forearm = Sdf::cone(Vec3::new(x4, y4, 0.0), Vec3::new(x_t, y4, 0.0), tube_r, 0.8 * tube_r)
        .smooth_union(Sdf::rounded_box(Vec3::new(x_t - 0.5 * wb, y4, 0.5 * ch1), Vec3::new(wb, height, ch1), 0.3 * wb), 1.5 * fillet)
        .smooth_union(
            Sdf::rounded_box(
                Vec3::new(0.5 * (x_t - wb + j5.x), y4, 0.5 * (ch0 + ch1)),
                Vec3::new(j5.x - x_t + wb, height, ch1 - ch0),
                0.3 * (ch1 - ch0),
            ),
            fillet,
        )
        .smooth_union(Sdf::cylinder(Vec3::new(j5.x, y4, ch0), Vec3::new(j5.x, y4, ch1), r5 + 2.0 * MM), fillet);
    forearm = forearm - red[4].seat(j5, Vec3::NEG_Z, -ch0);
    let forearm_part = casting("robot_forearm", format!("Robot forearm (J4), cast, {color_name}"), &forearm, cell, paint.clone(), 2);

    let iso = Iso9409::for_outer((2.0 * r6).min(0.16));
    let t_fl = (0.3 * iso.pitch * MM).clamp(8.0 * MM, 14.0 * MM);
    let n0 = flange_y + t_fl + red[5].proud() + 0.3 * MM;
    let wz0 = -(r6 + 2.0 * MM).max(0.03 * r);
    let wrist = Sdf::cylinder(Vec3::new(j5.x, y4, wz0), Vec3::new(j5.x, y4, zf5), r5)
        .smooth_union(Sdf::cylinder(Vec3::new(j5.x, y4, 0.0), Vec3::new(j5.x, n0, 0.0), r6), fillet)
        - red[5].seat(Vec3::new(j5.x, n0, 0.0), Vec3::NEG_Y, 0.0);
    let wrist_part = casting("robot_wrist", format!("Robot wrist (J5), cast, {color_name}"), &wrist, cell, paint.clone(), 2);

    let mut a = Assembly::new("six_axis_robot", format!("Six-axis robot, {:.0} mm reach, {color_name}", r / MM));
    let l1 = a.joint("turret", Joint::revolute("j1", 0, 0, Vec3::Y, Vec3::ZERO, -2.97..2.97).spread(0.5).held());
    let l2 = a.joint("lower_arm", Joint::revolute("j2", l1, 0, Vec3::Z, j2, -1.4..1.1).spread(0.4).held());
    let l3 = a.joint("elbow", Joint::revolute("j3", l2, 0, Vec3::Z, j3, -1.2..2.6).spread(0.35).held());
    let l4 = a.joint("forearm", Joint::revolute("j4", l3, 0, Vec3::X, j4, -3.0..3.0).spread(0.5).held());
    let l5 = a.joint("wrist", Joint::revolute("j5", l4, 0, Vec3::Z, j5, -2.1..2.1).spread(0.6).held());
    let flange_c = Vec3::new(j5.x, flange_y, 0.0);
    let l6 = a.joint("flange", Joint::revolute("j6", l5, 0, Vec3::NEG_Y, flange_c, -PI..PI).spread(1.0).held());

    let mut plate = Part::new(
        "robot_mounting_plate",
        format!("Robot mounting plate {:.0}×{:.0}×{:.0}, steel", 2.0 * plate_half / MM, 2.0 * plate_half / MM, plate_t / MM),
    );
    let shade = rng.range(&(0.05..0.3));
    let steel = plate.material(finish::paint(rng, Vec3::splat(shade)));
    let mut block = crate::hole::Block::new(Vec3::new(2.0 * plate_half, plate_t, 2.0 * plate_half), 1.0 * MM);
    let tap = crate::hole::Bore::tapped(anchor * MM, am.pitch * MM, 0.9 * plate_t);
    for p in &anchors {
        block.add(2, crate::hole::Feature::bore(&tap, Vec2::new(p.x, -p.y), 24));
    }
    plate.add(steel, &block.shape().transformed(Affine3A::from_translation(Vec3::new(0.0, 0.5 * plate_t, 0.0))));
    plate.hull(hull::cuboid(Vec3::new(-plate_half, 0.0, -plate_half), Vec3::new(plate_half, plate_t, plate_half)));
    let plate_p = a.part(plate);
    let plate_m = a.place(plate_p, Affine3A::IDENTITY, &[]);
    let base_p = a.part(base);
    let base_m = a.place(base_p, Affine3A::IDENTITY, &[plate_m]);
    let seats: Vec<Vec3> = anchors.iter().map(|p| Vec3::new(p.x, plate_t + foot_t, p.y)).collect();
    kit.tapped(&mut a, rng, am, foot_t, 0.9 * plate_t, true).place_all(&mut a, 0, &seats, Vec3::NEG_Y, &[base_m]);
    let mut np = Nameplate::sample(rng);
    let max_w = (0.6 * rb) / MM;
    if np.w > max_w {
        np.w = max_w.floor();
        np.h = (np.h).min(0.6 * np.w);
        np.holes = Nameplate::standard_holes(np.w, np.h, 4);
    }
    let rear_x = -1.2 * rb;
    let np_at =
        Affine3A::from_translation(Vec3::new(rear_x - 0.2 * MM, plate_t + 0.4 * (base_top - plate_t) - 0.5 * np.h * MM, -0.62 * rb))
            * Affine3A::from_rotation_y(-FRAC_PI_2);
    let np_p = a.part(np.build(rng));
    let n = a.place(np_p, np_at, &[base_m]);
    a.uncollided(n);
    let d = (0.12 * rb).clamp(7.0 * MM, 12.0 * MM);
    let cable = Cable { name: format!("Robot cable PUR, Ø{:.1} mm", d / MM), diameter: d, min_bend: 7.5 * d, ..Cable::servo(rng) };
    let gland_at = crate::mesh::along(Vec3::new(rear_x + 1.0 * MM, plate_t + 0.4 * (base_top - plate_t), 0.33 * rb), Vec3::NEG_X);
    let lay = Lay::sample(Vec3::NEG_Y, rng);
    floor_cable(&mut a, gland_at, &cable, (plate_t, plate_half), &[base_m], &lay, rng);

    let at1 = red[0].at(Vec3::ZERO, Vec3::Y, j1_face);
    let (_, o1) = place_split(&mut a, &red[0].part, at1, 0, l1, &[base_m]);
    let turret_p = a.part(turret);
    let turret_m = a.place_on(l1, turret_p, Affine3A::IDENTITY, &[o1]);
    let covers: Vec<(Part, Vec<Vec3>)> =
        motors.iter().zip(["J1", "J2", "J3", "J4"]).map(|(m, n)| motor_cover(m, cover_paint.clone(), n)).collect();
    let place_motor = |a: &mut Assembly, rng: &mut Rng, kit: &Fasteners, k: usize, link: usize, at: Affine3A, after: usize, cover: bool| {
        let m = &motors[k];
        let p = a.part(m.build(rng));
        let mm = a.place_on(link, p, at, &[after]);
        motor_screws(a, rng, kit, link, m, at, mm);
        if cover {
            let (part, seats) = covers[k].clone();
            let c = a.part(part);
            let cm = a.place_on(link, c, at, &[mm]);
            let seats: Vec<Vec3> = seats.iter().map(|s| at.transform_point3(*s)).collect();
            screws(
                a,
                rng,
                kit,
                link,
                Metric::of(4.0),
                length_into(Metric::of(4.0), 6.0 * MM, 1.5),
                &seats,
                at.transform_vector3(Vec3::X),
                &[cm],
            );
        }
        mm
    };
    let motor_lay = Lay::sample(Vec3::NEG_Y, rng);
    let at_m1 = motor_at(pad, Vec3::NEG_Y, Vec3::NEG_X);
    let motor1 = place_motor(&mut a, rng, &kit, 0, l1, at_m1, turret_m, covered);
    if !covered {
        motor_cables(&mut a, &motors[0], motor1, at_m1, l1, &[], &motor_lay, rng);
    }

    let at2 = red[1].at(j2, Vec3::Z, zf2);
    let (_, o2) = place_split(&mut a, &red[1].part, at2, l1, l2, &[turret_m]);
    let lower_p = a.part(lower_arm);
    let lower_m = a.place_on(l2, lower_p, Affine3A::IDENTITY, &[o2]);
    let at_m2 = motor_at(Vec3::new(j2.x, j2.y, tz0), Vec3::Z, Vec3::Y);
    let motor2 = place_motor(&mut a, rng, &kit, 1, l1, at_m2, turret_m, covered);
    if !covered {
        motor_cables(&mut a, &motors[1], motor2, at_m2, l1, &[], &motor_lay, rng);
    }

    let at3 = red[2].at(j3, Vec3::NEG_Z, -la0);
    let (_, o3) = place_split(&mut a, &red[2].part, at3, l2, l3, &[lower_m]);
    let elbow_p = a.part(elbow_part);
    let elbow_m = a.place_on(l3, elbow_p, Affine3A::IDENTITY, &[o3]);
    let at_m3 = motor_at(Vec3::new(j3.x, j3.y, la1), Vec3::NEG_Z, Vec3::Y);
    let motor3 = place_motor(&mut a, rng, &kit, 2, l2, at_m3, lower_m, covered);
    if !covered {
        motor_cables(&mut a, &motors[2], motor3, at_m3, l2, &[], &motor_lay, rng);
    }

    let at4 = red[3].at(j4, Vec3::X, collar1 - j4.x);
    let (_, o4) = place_split(&mut a, &red[3].part, at4, l3, l4, &[elbow_m]);
    let forearm_p = a.part(forearm_part);
    let forearm_m = a.place_on(l4, forearm_p, Affine3A::IDENTITY, &[o4]);
    let m4_at = motor_at(Vec3::new(bay_wall, y4, 0.0), Vec3::X, Vec3::Y);
    let motor4 = place_motor(&mut a, rng, &kit, 3, l3, m4_at, elbow_m, false);
    let bay_cover = bay_cover(bay_c, bay_half, bay_back, cover_paint.clone());
    let bc = a.part(bay_cover.0);
    let bcm = a.place_on(l3, bc, Affine3A::IDENTITY, &[motor4]);
    let cover_len = length_into(Metric::of(4.0), 12.0 * MM, 1.5);
    screws(&mut a, rng, &kit, l3, Metric::of(4.0), cover_len, &bay_cover.1, Vec3::X, &[bcm]);

    let at5 = red[4].at(j5, Vec3::NEG_Z, -ch0);
    let (_, o5) = place_split(&mut a, &red[4].part, at5, l4, l5, &[forearm_m]);
    let wrist_p = a.part(wrist_part);
    let wrist_m = a.place_on(l5, wrist_p, Affine3A::IDENTITY, &[o5]);
    let at6 = red[5].at(Vec3::new(j5.x, n0, 0.0), Vec3::NEG_Y, 0.0);
    let (_, o6) = place_split(&mut a, &red[5].part, at6, l5, l6, &[wrist_m]);
    let flange_m = finish::machined_steel(rng, finish::Grain::U);
    let flange = robot_flange(iso, (iso.outer * MM * 0.5).max(r6 - 2.0 * MM).min(r6 + 4.0 * MM), t_fl, flange_m, "Robot");
    let flange_at = Affine3A::from_translation(flange_c) * Affine3A::from_rotation_x(PI);
    let fp = a.part(flange);
    let fm = a.place_on(l6, fp, flange_at, &[o6]);
    a.collide_box(fm);

    if rng.chance(0.7) {
        let size = if r > 0.55 { ConduitSize::nw(23) } else { ConduitSize::nw(17) };
        let clamp = ConduitClamp { size, swivel: false, metal: rng.chance(0.3) };
        let ch = clamp.axis_height();
        let top = y4 + 0.8 * tube_r;
        let xs = [x4 + 0.25 * (j5.x - x4), x4 + 0.7 * (j5.x - x4)];
        let clamp_p = a.part(clamp.build(rng));
        let (seats, d) = clamp.screw_seats();
        let screw = Metric::of(d);
        let len = length_into(screw, seats[0].y, 1.5);
        let mut clamps = Vec::new();
        for &x in &xs {
            let at = Affine3A::from_translation(Vec3::new(x, top, 0.0)) * Affine3A::from_rotation_y(FRAC_PI_2);
            let c = a.place_on(l4, clamp_p, at, &[forearm_m]);
            a.uncollided(c);
            let world: Vec<Vec3> = seats.iter().map(|&s| at.transform_point3(s)).collect();
            clamps.extend(screws(&mut a, rng, &kit, l4, screw, len, &world, Vec3::NEG_Y, &[c]));
        }
        let y = top + ch;
        let lay = Lay::sample(Vec3::NEG_Y, rng);
        let conduit = Cable::conduit(size, rng);
        let from = End::new(Vec3::new(x4 - 0.05 * r, y + 0.02 * r, 0.0), Vec3::NEG_X);
        let to = End::new(Vec3::new(j5.x - 0.4 * r5, y + 0.01 * r, 0.0), Vec3::X);
        let via: Vec<Via> = xs.iter().map(|&x| Via::at(Vec3::new(x, y, 0.0)).taut()).collect();
        let line = layout::route(from, &via, to, &conduit, &lay, rng);
        let mut part = conduit.laid(&line, Vec3::Y, rng);
        if rng.chance(0.3) {
            let color = *rng.choose(&[Vec3::splat(0.02), Vec3::new(0.75, 0.55, 0.02)]);
            let s = crate::cabling::path::length(&line);
            let wrap = crate::cabling::path::section(&line, 0.6 * s, 0.95 * s);
            dress::spiral_wrap(&mut part, &wrap, 0.5 * size.outer * MM, rng.range(&(15.0..25.0)) * MM, color, rng);
        }
        a.dress(Dressing::new(part, &clamps).on_link(l4));
    }

    let tool = end_effector(rng, iso, true);
    a.name = format!("{}, {}", a.name, mid_name(&tool.name));
    a.insert(tool, flange_at, l6, &[fm]);
    a
}

fn bay_cover(c: Vec3, half: Vec3, back: f32, paint: Material) -> (Part, Vec<Vec3>) {
    let t = 4.0 * MM;
    let size = Vec3::new(t + 8.0 * MM, 2.0 * half.y + 8.0 * MM, 2.0 * half.z + 8.0 * MM);
    let sdf = Sdf::rounded_box(Vec3::new(back - 0.5 * size.x, c.y, c.z), size, 0.25 * half.z)
        - Sdf::rounded_box(Vec3::new(back - 0.5 * size.x + t, c.y, c.z), size - Vec3::new(0.0, 2.0 * t, 2.0 * t), 0.25 * half.z - t);
    let seats = vec![
        Vec3::new(back - size.x, c.y + half.y + 2.0 * MM, c.z),
        Vec3::new(back - size.x, c.y - half.y - 2.0 * MM, c.z),
        Vec3::new(back - size.x, c.y, c.z + half.z + 2.0 * MM),
        Vec3::new(back - size.x, c.y, c.z - half.z - 2.0 * MM),
    ];
    (casting("robot_cover", "Robot elbow rear cover, cast".into(), &sdf, 2.5 * MM, paint, 1), seats)
}
