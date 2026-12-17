use std::f32::consts::PI;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;

use super::custom::{JigHole, JigPlate, parallel, stock_block};
use super::kit;
use crate::Joint;
use crate::assemblies::fasteners::{self, screw_at};
use crate::assembly::Assembly;
use crate::families::nuts::ClampingNut;
use crate::families::screws::{Coating, LowHeadCapScrew, TSlotBolt, length_into, t_slot_profile};
use crate::families::workholding::{
    JawFace, MachineVise, ViseBody, ViseHandle, ViseJaw, ViseJawPlate, ViseSpindle, ViseStyle, ViseSwivelBase, gib_screw,
};
use crate::finish;
use crate::metric::{self, MM, Metric, mm};

pub fn machine_vise(rng: &mut Rng) -> Assembly {
    let vise = MachineVise::sample(rng);
    let swivel = rng.chance(0.4);
    let workpiece = rng.chance(0.5);
    vise_assembly(&vise, swivel, workpiece, rng)
}

pub fn vise_assembly(v: &MachineVise, swivel: bool, workpiece: bool, rng: &mut Rng) -> Assembly {
    let style = match v.style {
        ViseStyle::Precision => "Precision",
        ViseStyle::Heavy => "Heavy",
    };
    let face = ViseJawPlate::sample_face(rng);
    let face_name = match face {
        JawFace::Smooth => "smooth",
        JawFace::Serrated => "serrated",
        JawFace::Grooved => "vee-grooved",
        JawFace::Stepped => "stepped",
        JawFace::Soft => "soft",
    };
    let mut name = format!("{style} machine vise {}×{}, {face_name} jaws", mm(v.width(), 1), mm(v.travel(), 1));
    if swivel {
        name.push_str(", on swivel base");
    }
    let mut a = Assembly::new("machine_vise", name.clone());

    let mut root = Vec::new();
    let (link, at) = if swivel {
        let base = ViseSwivelBase { vise: *v };
        let hb = base.height();
        let p = a.part(base.build(rng));
        root.push(a.place(p, Affine3A::IDENTITY, &[]));
        let l = a.joint("swivel", Joint::revolute("swivel", 0, 0, Vec3::Y, Vec3::ZERO, -PI..PI).held());
        (l, Affine3A::from_translation(Vec3::new(-v.pivot().0.x, hb, 0.0)))
    } else {
        (0, Affine3A::IDENTITY)
    };
    let body = {
        let p = a.part(ViseBody { vise: *v }.build(rng));
        a.place_on(link, p, at, &root)
    };

    if swivel {
        let base = ViseSwivelBase { vise: *v };
        let d = v.hold_down_bolt();
        let (_, _, c, h) = t_slot_profile(d);
        let nut = ClampingNut::new(d);
        let need = (h - c) * MM + v.hold_down_height() + nut.height() + 2.0 * Metric::of(d).pitch * MM;
        let length = metric::lengths(need / MM, 300.0).first().copied().unwrap_or(need / MM);
        let bolt = a.part(TSlotBolt::new(d, length).build(rng));
        let nut_part = a.part(nut.build(rng));
        for s in [-1.0f32, 1.0] {
            let z = s * base.slot_radius();
            let head = Affine3A::from_translation(Vec3::new(0.0, base.height() - (h - c) * MM, z)) * Affine3A::from_rotation_y(0.5 * PI);
            let b = a.place_on(link, bolt, head, &[root[0]]);
            let nut_at = Affine3A::from_translation(Vec3::new(0.0, base.height() + v.hold_down_height(), z));
            fasteners::place(&mut a, link, nut_part, nut_at, &[body, b]);
        }
    }

    let fixed = if v.bolted_jaw {
        let p = a.part(ViseJaw { vise: *v, fixed: true }.build(rng));
        let jaw = a.place_on(link, p, at, &[body]);
        let (d, seats, grip) = v.fixed_jaw_screws();
        let m = Metric::of(d);
        let screw = kit().cap_screw(&mut a, rng, m, length_into(m, grip + 0.03 * v.width(), 1.5));
        let seats: Vec<Affine3A> = seats.into_iter().map(|s| at * screw_at(s, Vec3::NEG_Y)).collect();
        fasteners::place_all(&mut a, link, screw, &seats, &[jaw]);
        jaw
    } else {
        body
    };

    let work_x = if workpiece { (v.travel() * rng.range(&(0.2..0.75))).max(15.0 * MM) } else { 0.0 };
    let jaw_link =
        a.joint("jaw", Joint::prismatic("jaw", link, 0, at.transform_vector3(Vec3::X), 0.0..(v.travel() - work_x).max(1.0 * MM)).held());
    let jaw_at = at * Affine3A::from_translation(Vec3::new(work_x, 0.0, 0.0));
    let jaw = {
        let p = a.part(ViseJaw { vise: *v, fixed: false }.build(rng));
        a.place_on(jaw_link, p, jaw_at, &[body])
    };
    if v.style == ViseStyle::Heavy {
        gibs(&mut a, v, jaw_link, jaw_at, jaw, rng);
    }

    let plate = ViseJawPlate::for_vise(v, face);
    let plate_part = a.part(plate.build(rng));
    let m = Metric::of(plate.screw);
    let grip = plate.screw_seat();
    let screw = LowHeadCapScrew { size: m, length: length_into(m, grip, 1.5), coating: Coating::BlackOxide };
    let screw_part = a.part(screw.build(rng));
    for (l, holder, pose) in [(link, fixed, at * v.fixed_plate_pose()), (jaw_link, jaw, jaw_at * v.moving_plate_pose())] {
        let pl = a.place_on(l, plate_part, pose, &[holder]);
        let seats: Vec<Affine3A> =
            plate.screw_holes().iter().map(|h| pose * screw_at(Vec3::new(plate.screw_seat(), h.x, h.y), Vec3::NEG_X)).collect();
        fasteners::place_all(&mut a, l, screw_part, &seats, &[pl]);
    }

    let ys = v.spindle_height();
    let spindle_link = a.joint(
        "spindle",
        Joint::revolute("spindle", link, 0, at.transform_vector3(Vec3::X), at.transform_point3(Vec3::new(0.0, ys, 0.0)), -PI..PI).held(),
    );
    let spindle = {
        let p = a.part(ViseSpindle { vise: *v }.build(rng));
        a.place_on(spindle_link, p, at, &[jaw])
    };
    if rng.chance(0.8) {
        let p = a.part(ViseHandle::for_vise(v, rng).build(rng));
        a.place_on(spindle_link, p, at * v.handle_pose(), &[spindle]);
    }

    if workpiece {
        let w = v.width();
        let jaw_h = v.jaw_height * MM;
        let rise = if rng.chance(0.75) { jaw_h * rng.range(&(0.3..0.75)) } else { 0.0 };
        let mut on = vec![fixed];
        if rise > 6.0 * MM {
            let t = rng.range(&(4.0..7.0)).round() * MM;
            let p = a.part(parallel(t, rise, w * rng.range(&(0.9..1.15)), rng));
            for x in [0.0, work_x - t] {
                let m = a.place_on(link, p, at * Affine3A::from_translation(Vec3::new(x, v.bed(), 0.0)), &[body]);
                on.push(m);
            }
        }
        let bottom = v.bed() + if rise > 6.0 * MM { rise } else { 0.0 };
        let height = v.top() - bottom + rng.range(&(0.15..0.6)) * jaw_h;
        let size = Vec3::new(work_x, height, w * rng.range(&(0.5..1.3)));
        let p = a.part(stock_block(size, rng));
        a.place_on(link, p, at * Affine3A::from_translation(Vec3::new(0.5 * work_x, bottom, 0.0)), &on);
    }
    a
}

fn gibs(a: &mut Assembly, v: &MachineVise, link: usize, jaw_at: Affine3A, jaw: usize, rng: &mut Rng) {
    let w = v.width();
    let (spacing, inner, bottom) = v.gib_seats();
    let lm = v.moving_length();
    let xc = v.plate_thickness_m() + 0.5 * lm;
    let skirt = 0.06 * w;
    let (z0, z1) = (inner - 0.045 * w, inner + skirt);
    let t = (0.05 * w).max(5.0 * MM);
    let d = gib_screw(v);
    let m = Metric::of(d);
    let (cb, cb_h) = m.counterbore();
    let cb_depth = (cb_h + 0.3 * MM).min(0.7 * t);
    let zh = inner + 0.03 * w;
    let mut plate = JigPlate::new(Vec2::new(0.9 * lm, z1 - z0), t);
    for dx in [-0.5, 0.5] {
        plate.hole(
            Vec2::new(dx * spacing, -(zh - 0.5 * (z0 + z1))),
            JigHole::Counterbored { r: 0.5 * m.clearance_hole(metric::Fit::Medium), cb: 0.5 * cb + 0.3 * MM, depth: cb_depth },
        );
    }
    let part = plate.build(
        "gib_plate",
        format!("Gib plate {}×{}×{}, C45, ground", mm(0.9 * lm, 1), mm(z1 - z0, 1), mm(t, 1)),
        finish::ground_steel(rng, finish::Grain::U),
    );
    let gib = a.part(part);
    let screw = kit().cap_screw(a, rng, m, length_into(m, t - cb_depth, 1.5));
    let plus = Affine3A::from_translation(Vec3::new(xc, bottom, 0.5 * (z0 + z1))) * Affine3A::from_rotation_x(PI);
    let mirror = Affine3A::from_translation(Vec3::new(xc, 0.0, 0.0))
        * Affine3A::from_rotation_y(PI)
        * Affine3A::from_translation(Vec3::new(-xc, 0.0, 0.0));
    for pose in [jaw_at * plus, jaw_at * mirror * plus] {
        let g = a.place_on(link, gib, pose, &[jaw]);
        let seats = [-0.5, 0.5].map(|dx| pose * screw_at(Vec3::new(dx * spacing, t - cb_depth, -(zh - 0.5 * (z0 + z1))), Vec3::NEG_Y));
        fasteners::place_all(a, link, screw, &seats, &[g]);
    }
}
