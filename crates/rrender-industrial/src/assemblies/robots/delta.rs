use std::f32::consts::{PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use super::{casting, end_effector, fastener_kit, mid_name, robot_flange, screws};
use crate::assemblies::fasteners::{self, along, length_in};
use crate::assembly::{Assembly, Dressing};
use crate::cabling::{Cable, CableExit, End, Lay, Via, layout};
use crate::families::housings::{Extrusion, Profile};
use crate::families::robotics::Iso9409;
use crate::families::springs::{ExtensionSpring, Hook, SpringFinish};
use crate::families::transmission::{GearboxFinish, PlanetaryGearbox, ServoGearmotor};
use crate::mesh::{self, LAY_FLAT, cylinder, sphere, tube};
use crate::metric::{MM, Metric};
use crate::sdf::Sdf;
use crate::{Part, finish, hull};

struct Delta {
    base: f32,
    arm: f32,
    rod: f32,
    plate: f32,
    pair: f32,
}

impl Delta {
    fn solve(&self, p: Vec3, phi: f32) -> Option<f32> {
        let r = Vec3::new(phi.cos(), 0.0, -phi.sin());
        let t = r.cross(Vec3::Y);
        let q = p + r * self.plate;
        let (px, py, pz) = (q.dot(r), q.y, q.dot(t));
        let (a, b) = (self.base - px, -py);
        let k = (self.rod * self.rod - pz * pz - a * a - b * b - self.arm * self.arm) / (2.0 * self.arm);
        let m = (a * a + b * b).sqrt();
        if k.abs() > m {
            return None;
        }
        let theta = (k / m).acos() - b.atan2(a);
        let theta = (theta + PI).rem_euclid(TAU) - PI;
        (-0.6..1.4).contains(&theta).then_some(theta)
    }

    fn elbow(&self, phi: f32, theta: f32) -> Vec3 {
        let r = Vec3::new(phi.cos(), 0.0, -phi.sin());
        r * (self.base + self.arm * theta.cos()) - Vec3::Y * self.arm * theta.sin()
    }
}

fn upper_arm(d: &Delta, hub_r: f32, shaft_r: f32, width: f32, rng: &mut Rng) -> Part {
    let beam = (0.09 * d.arm).max(9.0 * MM);
    let sdf = Sdf::cylinder(Vec3::new(0.0, 0.0, -0.5 * width), Vec3::new(0.0, 0.0, 0.5 * width), hub_r)
        .smooth_union(Sdf::capsule(Vec3::ZERO, Vec3::new(d.arm, 0.0, 0.0), beam), 4.0 * MM)
        .smooth_union(
            Sdf::capsule(Vec3::new(d.arm, 0.0, -0.5 * d.pair + 6.0 * MM), Vec3::new(d.arm, 0.0, 0.5 * d.pair - 6.0 * MM), 0.75 * beam),
            3.0 * MM,
        )
        - Sdf::cylinder(Vec3::new(0.0, 0.0, -width), Vec3::new(0.0, 0.0, width), shaft_r + 0.05 * MM);
    let carbon = rng.chance(0.5);
    let paint = if carbon { Material::plastic(Vec3::splat(0.02), 0.25).clearcoat(1.0, 0.05) } else { finish::cast_aluminium(rng) };
    let mut part = casting(
        "delta_upper_arm",
        format!("Delta upper arm {:.0} mm, {}", d.arm / MM, if carbon { "carbon" } else { "cast aluminium" }),
        &sdf,
        1.2 * MM,
        paint,
        2,
    );
    let steel = part.material(finish::ground_steel(rng, finish::Grain::None));
    let ball = 0.35 * beam + 3.0 * MM;
    for s in [-1.0f32, 1.0] {
        let c = Vec3::new(d.arm, 0.0, s * 0.5 * d.pair);
        part.add(steel, &sphere(ball, 24).transformed(Affine3A::from_translation(c)));
        part.add(
            steel,
            &cylinder(0.5 * ball, 0.0, 7.0 * MM, 0.3 * MM, 16)
                .transformed(Affine3A::from_translation(c) * Affine3A::from_rotation_x(s * 0.5 * PI)),
        );
    }
    part
}

fn rod_radius(length: f32) -> f32 {
    (0.012 * length).clamp(4.0 * MM, 7.0 * MM)
}

fn rod(length: f32, ball: f32, rng: &mut Rng) -> Part {
    let r = rod_radius(length);
    let mut part = Part::new("delta_rod", format!("Delta rod {:.0} mm, carbon fiber, ball sockets", length / MM));
    let carbon = part.material(
        Material::plastic(Vec3::splat(0.025), 0.2)
            .clearcoat(1.0, 0.05)
            .with_finish(rrender_model::FinishLayer::new(rrender_model::Mask::Noise, 0.002).strength(0.2)),
    );
    let color = *rng.choose(&[Vec3::new(0.85, 0.85, 0.82), Vec3::splat(0.04), Vec3::new(0.7, 0.3, 0.05)]);
    let pom = part.material(finish::molded(rng, color));
    let cup = 1.35 * ball;
    part.add(carbon, &cylinder(r, cup, length - cup, 0.5 * MM, 20));
    for (y, s) in [(0.0, 1.0f32), (length, -1.0)] {
        let at = Affine3A::from_translation(Vec3::new(0.0, y, 0.0)) * Affine3A::from_rotation_z(0.5 * PI);
        part.add(pom, &tube(0.98 * ball, cup, -1.1 * ball, 1.1 * ball, 0.8 * MM, 32).transformed(at));
        part.add(pom, &cylinder(1.05 * r, y.min(y + s * 1.6 * cup), y.max(y + s * 1.6 * cup), 0.5 * MM, 20));
    }
    part.hull(hull::cylinder(1.1 * r, 0.0, length));
    part
}

fn rod_spring(pair: f32, r: f32) -> ExtensionSpring {
    let loop_d = 2.0 * r / MM + 2.0;
    let wire = [1.0f32, 1.2, 1.4, 1.6].into_iter().find(|&w| loop_d / 0.9 / w <= 11.0).unwrap_or(1.6);
    let mut s = ExtensionSpring {
        wire,
        mean: loop_d / 0.9,
        coils: 10.0,
        hooks: (Hook::Center, Hook::Center),
        loop_diameter: loop_d,
        shank: 0.0,
        finish: SpringFinish::Stainless,
    };
    let want = pair + 2.0 * r;
    let (b, t) = s.hook_points();
    s.coils = (s.coils + (want - b.distance(t)) / (wire * MM)).floor().max(5.0);
    s
}

pub fn delta_robot(rng: &mut Rng) -> Assembly {
    let base = rng.range(&(0.07..0.105));
    let d = Delta {
        base,
        arm: base * rng.range(&(1.3..1.65)),
        rod: base * rng.range(&(2.6..3.6)),
        plate: rng.range(&(0.03..0.045)),
        pair: rng.range(&(0.045..0.06)),
    };
    let phis = [0.5 * PI, 0.5 * PI + TAU / 3.0, 0.5 * PI + 2.0 * TAU / 3.0];
    let mut pose = None;
    for _ in 0..200 {
        let depth = d.arm * rng.range(&(0.2..0.8)) + (d.rod * d.rod - (d.base + 0.7 * d.arm - d.plate).powi(2)).max(0.0).sqrt();
        let off = Vec2::from_angle(rng.range(&(0.0..TAU))) * d.arm * rng.range(&(0.0..0.6));
        let p = Vec3::new(off.x, -depth, off.y);
        let thetas: Option<Vec<f32>> = phis.iter().map(|&phi| d.solve(p, phi)).collect();
        if let Some(t) = thetas {
            pose = Some((p, t));
            break;
        }
    }
    let (p, thetas) = pose.unwrap_or((Vec3::new(0.0, -0.8 * d.rod, 0.0), vec![0.5; 3]));
    let size = if base > 0.095 { 60.0 } else { 40.0 };
    let gearbox = PlanetaryGearbox::sized(size, *rng.choose(&[5.0f32, 7.0, 10.0]), GearboxFinish::BlackAnodized, rng);
    let gm = ServoGearmotor { gearbox, motor_length: 0.9 * size * rng.range(&(1.0..1.4)) };
    let (shaft_r, (shaft_end, _)) = gearbox.output_shaft();
    let (flange_side, flange_t, hole_r, holes) = gearbox.flange();
    let hub_w = (0.6 * -shaft_end).max(14.0 * MM);
    let wall_t = 8.0 * MM;
    let wall_z = 0.5 * hub_w + 2.0 * MM;
    let iso = Iso9409::of(if d.plate > 0.038 { 40.0 } else { 31.5 });
    let tool = end_effector(rng, iso, true);
    let tool_reach = tool.build(&tool.complete()).part.bounds().max.y.max(0.05);

    let floor_t = 12.0 * MM;
    let housing_h = 0.6 * size * MM + 0.03;
    let lowest = -p.y + 0.03 + tool_reach;
    let pivot_y = floor_t + lowest + 0.03;
    let top_y = pivot_y + housing_h;
    let top_t = 12.0 * MM;
    let post_r = d.base + d.arm + 0.06;
    let profile = if top_y > 0.5 { "4545" } else { "4040" };
    let post = Extrusion::new(Profile::named(profile).expect("a profile"), top_y - floor_t, rng);
    let half = 0.5 * post.size().x;
    let cell = 1.6 * MM;

    let mut housing = Sdf::cylinder(Vec3::new(0.0, top_y - 18.0 * MM, 0.0), Vec3::new(0.0, top_y, 0.0), d.base + 0.025).smooth_union(
        Sdf::cone(Vec3::new(0.0, pivot_y + 0.01, 0.0), Vec3::new(0.0, top_y - 10.0 * MM, 0.0), 0.5 * d.base, 0.85 * d.base),
        6.0 * MM,
    );
    let mut gear_frames = Vec::new();
    for &phi in &phis {
        let r = Vec3::new(phi.cos(), 0.0, -phi.sin());
        let t = r.cross(Vec3::Y);
        let pivot = r * d.base + Vec3::Y * pivot_y;
        let (w0, w1) = (pivot_y - 0.6 * flange_side, top_y - 4.0 * MM);
        let wall_c = pivot + t * (wall_z + 0.5 * wall_t) + Vec3::Y * (0.5 * (w0 + w1) - pivot_y) - r * 0.01;
        let wall = Sdf::cuboid(
            Vec3::new(-0.5 * flange_side - 0.03, -0.5 * (w1 - w0), -0.5 * wall_t),
            Vec3::new(0.5 * flange_side + 0.01, 0.5 * (w1 - w0), 0.5 * wall_t),
        );
        let frame = Affine3A::from_cols(r.into(), Vec3::Y.into(), t.into(), wall_c.into());
        housing = housing.smooth_union(wall.transform(frame), 4.0 * MM);
        housing = housing - Sdf::cylinder(pivot + t * (wall_z - MM), pivot + t * (wall_z + wall_t + MM), shaft_r + 0.06 * size * MM);
        let at = Affine3A::from_cols(Vec3::Y.into(), t.into(), Vec3::Y.cross(t).into(), (pivot + t * (wall_z + wall_t)).into());
        gear_frames.push((pivot, r, t, at));
    }
    let housing_color =
        *rng.choose(&[Vec3::new(0.8, 0.8, 0.78), Vec3::new(0.6, 0.62, 0.62), Vec3::splat(0.05), Vec3::new(0.75, 0.3, 0.02)]);
    let housing_paint = finish::paint(rng, housing_color);
    let housing = casting("delta_housing", "Delta robot housing, cast aluminium, painted".into(), &housing, cell, housing_paint, 2);

    let mut a = Assembly::new("delta_robot", format!("Delta robot, {:.0} mm arms, {:.0} mm rods", d.arm / MM, d.rod / MM));
    let kit = fastener_kit(rng);
    let floor_half = post_r + half + 0.02;
    let mut floor = Part::new("delta_stand_plate", format!("Delta stand floor plate Ø{:.0}, steel", 2.0 * floor_half / MM));
    let shade = rng.range(&(0.05..0.3));
    let fm = floor.material(finish::paint(rng, Vec3::splat(shade)));
    let tri: Vec<Vec2> = (0..3)
        .flat_map(|k| {
            let a0 = phis[k] + PI / 3.0;
            [Vec2::from_angle(a0 - 0.35) * floor_half, Vec2::from_angle(a0 + 0.35) * floor_half]
        })
        .collect();
    let outline = mesh::rounded(&tri, &[mesh::Corner::Fillet(0.03); 6], true);
    floor.add(fm, &mesh::plate(&outline, &[], 0.0, floor_t, 1.0 * MM));
    floor.hull(hull::transformed(&hull::prism(&outline, 0.0, floor_t), LAY_FLAT));
    let fp = a.part(floor);
    let floor_m = a.place(fp, Affine3A::IDENTITY, &[]);
    let mut top = Part::new("delta_stand_plate", format!("Delta stand top plate Ø{:.0}, aluminium", 2.0 * floor_half / MM));
    let tm = top.material(finish::aluminium(rng, finish::Grain::V));
    top.add(tm, &mesh::plate(&outline, &[], 0.0, top_t, 1.0 * MM));
    top.hull(hull::transformed(&hull::prism(&outline, 0.0, top_t), LAY_FLAT));
    let post_part = a.part(post.build(rng));
    let tp = a.part(top);
    let mut posts = Vec::new();
    let bolt = post.core_thread().d;
    let bolt_len = length_in(Metric::of(bolt), floor_t, post.thread_depth());
    for &phi in &phis {
        let c = Vec2::from_angle(phi + PI / 3.0) * post_r;
        let at = Affine3A::from_translation(Vec3::new(c.x, floor_t, -c.y)) * Affine3A::from_rotation_y(phi + PI / 3.0);
        let m = a.place(post_part, at, &[floor_m]);
        a.collide_box(m);
        posts.push(m);
        screws(&mut a, rng, &kit, 0, Metric::of(bolt), bolt_len, &[Vec3::new(c.x, 0.0, -c.y)], Vec3::Y, &[m]);
    }
    let top_m = a.place(tp, Affine3A::from_translation(Vec3::new(0.0, top_y, 0.0)), &posts);
    for &phi in &phis {
        let c = Vec2::from_angle(phi + PI / 3.0) * post_r;
        screws(
            &mut a,
            rng,
            &kit,
            0,
            Metric::of(bolt),
            length_in(Metric::of(bolt), top_t, post.thread_depth()),
            &[Vec3::new(c.x, top_y + top_t, -c.y)],
            Vec3::NEG_Y,
            &[top_m],
        );
    }
    let hp = a.part(housing);
    let housing_m = a.place(hp, Affine3A::IDENTITY, &[top_m]);

    let mut gearmotor = gm.build(rng);
    gearmotor.make_rigid();
    let gm_p = a.part(gearmotor);
    let arm_p = a.part(upper_arm(&d, (shaft_r + 6.0 * MM).max(0.12 * d.arm), shaft_r, hub_w, rng));
    let ball = 0.35 * (0.09 * d.arm).max(9.0 * MM) + 3.0 * MM;
    let rod_p = a.part(rod(d.rod, ball, rng));
    let spring = rod_spring(d.pair, rod_radius(d.rod));
    let spring_p = a.part(spring.build(rng));
    let screw_d = if 2.0 * hole_r > 5.0 * MM { 5.0 } else { 4.0 };
    let screw = kit.cap_screw(&mut a, rng, Metric::of(screw_d), length_in(Metric::of(screw_d), flange_t, 0.8 * wall_t));
    let mut rods = Vec::new();
    let lay = Lay::sample(Vec3::NEG_Y, rng).with_floor(0.0);
    for (i, &(pivot, r, t, at)) in gear_frames.iter().enumerate() {
        let g = a.place(gm_p, at, &[housing_m]);
        a.collide_box(g);
        for h in holes {
            fasteners::place(&mut a, 0, screw, at * Affine3A::from_translation(Vec3::new(h.x, flange_t, h.y)), &[g]);
        }
        let post = Vec2::from_angle(phis[(i + 2 * rng.below(2)) % 3] + PI / 3.0) * post_r;
        let post = Vec3::new(post.x, 0.0, -post.y);
        let out = post.normalize_or(Vec3::X);
        let inside = post - out * (half + 12.0 * MM);
        let across = out.cross(Vec3::Y);
        let side = across * rng.range(&(-1.0..1.0)) * 10.0 * MM;
        for (k, exit) in gm.cable_exits().map(|e| e.placed(at)).into_iter().enumerate() {
            let cable = Cable { diameter: exit.diameter, min_bend: 7.5 * exit.diameter, ..Cable::servo(rng) };
            let side = side + across * (k as f32 - 0.5) * 1.3 * cable.diameter;
            let up = Vec3::new(exit.point().x, top_y - rng.range(&(20.0..35.0)) * MM, exit.point().z);
            let via = [
                Via::at(up).room(Vec3::splat(8.0 * MM)),
                Via::at(inside + side + Vec3::Y * (top_y - 30.0 * MM)).room(Vec3::new(10.0, 5.0, 10.0) * MM).taut(),
                Via::at(inside + side + Vec3::Y * (floor_t + 0.12)).room(Vec3::new(5.0, 20.0, 5.0) * MM).taut(),
            ];
            let edge = post + out * (0.02 + 0.5 * cable.diameter) + side + Vec3::Y * (floor_t + 0.5 * cable.diameter);
            let path = layout::route(exit.end(0.3 * exit.diameter), &via, End::new(edge, -out), &cable, &lay.with_floor(floor_t), rng);
            a.dress(Dressing::new(cable.laid(&path, Vec3::Y, rng), &[g]));
            let away = (out + out.cross(Vec3::Y) * rng.range(&(-0.6..0.6)) + Vec3::NEG_Y).normalize();
            let tail = layout::hang(End::new(edge, away), rng.range(&(0.1..0.25)), &cable, &lay, rng);
            let onward = CableExit::new(edge, out, cable.diameter);
            a.dress(Dressing::new(cable.laid(&tail, Vec3::Y, rng), &[g]).external(onward, cable));
        }
        let theta = thetas[i];
        let arm_at = Affine3A::from_cols(r.into(), Vec3::Y.into(), t.into(), pivot.into()) * Affine3A::from_rotation_z(-theta);
        let arm = a.place(arm_p, arm_at, &[g]);
        let elbow = pivot + (d.elbow(phis[i], theta) - r * d.base);
        let platform = Vec3::new(0.0, pivot_y, 0.0) + p + r * d.plate;
        for s in [-1.0f32, 1.0] {
            let upper = elbow + t * s * 0.5 * d.pair;
            let lower = platform + t * s * 0.5 * d.pair;
            let dir = (lower - upper).normalize();
            let at = along(upper, dir);
            rods.push(a.place(rod_p, at, &[arm]));
        }
        let pair_rods = [rods[rods.len() - 2], rods[rods.len() - 1]];
        let rod_dir = (platform - elbow).normalize();
        let n = rod_dir.cross(t).normalize();
        let (hb, ht) = spring.hook_points();
        let rot = Affine3A::from_cols(n.into(), t.into(), n.cross(t).into(), Vec3::ZERO.into());
        let inset = 1.6 * 1.35 * ball + 10.0 * MM;
        for c in [elbow + rod_dir * inset, platform - rod_dir * inset] {
            let at = Affine3A::from_translation(c - rot.transform_vector3(0.5 * (hb + ht))) * rot;
            let sm = a.place(spring_p, at, &pair_rods);
            a.uncollided(sm);
        }
    }

    let plate_c = Vec3::new(0.0, pivot_y, 0.0) + p;
    let mut plate = Part::new("delta_plate", format!("Delta travelling plate, {:.0} mm, aluminium", 2.0 * d.plate / MM));
    let alu = plate.material(finish::anodized(rng, None));
    let steel = plate.material(finish::ground_steel(rng, finish::Grain::None));
    let tri: Vec<Vec2> = (0..3)
        .flat_map(|k| {
            let r = Vec2::from_angle(phis[k]);
            let t = Vec2::new(r.y, -r.x);
            [r * (d.plate - 4.0 * MM) - t * (0.5 * d.pair + 6.0 * MM), r * (d.plate - 4.0 * MM) + t * (0.5 * d.pair + 6.0 * MM)]
        })
        .collect();
    let outline = mesh::rounded(&order(tri), &[mesh::Corner::Fillet(6.0 * MM); 6], true);
    let pt = 12.0 * MM;
    plate.add(alu, &mesh::plate(&outline, &[], -pt, 0.0, 0.8 * MM));
    for &phi in &phis {
        let r = Vec3::new(phi.cos(), 0.0, -phi.sin());
        let t = r.cross(Vec3::Y);
        for s in [-1.0f32, 1.0] {
            let c = r * d.plate + t * s * 0.5 * d.pair;
            plate.add(steel, &sphere(ball, 24).transformed(Affine3A::from_translation(c)));
            plate.add(
                steel,
                &cylinder(0.5 * ball, 0.0, 6.0 * MM, 0.3 * MM, 16)
                    .transformed(Affine3A::from_translation(c) * Affine3A::from_rotation_x(-s * 0.5 * PI) * Affine3A::from_rotation_z(0.0)),
            );
        }
    }
    plate.hull(hull::transformed(&hull::prism(&outline, -pt, 0.0), LAY_FLAT));
    let pp = a.part(plate);
    let plate_m = a.place(pp, Affine3A::from_translation(plate_c), &rods);
    let t_fl = 8.0 * MM;
    let flange = robot_flange(iso, 0.5 * iso.outer * MM, t_fl, finish::black_oxide(rng), "Delta");
    let flange_at = Affine3A::from_translation(plate_c - Vec3::Y * (pt + t_fl)) * Affine3A::from_rotation_x(PI);
    let flp = a.part(flange);
    let fl = a.place(flp, flange_at, &[plate_m]);
    a.collide_box(fl);
    a.name = format!("{}, {}", a.name, mid_name(&tool.name));
    a.insert(tool, flange_at, 0, &[fl]);
    a
}

fn order(mut points: Vec<Vec2>) -> Vec<Vec2> {
    let c = points.iter().sum::<Vec2>() / points.len() as f32;
    points.sort_by(|a, b| (*a - c).to_angle().total_cmp(&(*b - c).to_angle()));
    points
}
