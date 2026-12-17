use std::f32::consts::FRAC_PI_2;

use glam::{Affine3A, Mat3, Vec2, Vec3};
use rrender_model::Rng;

use super::{StageOptions, fastener_kit, plate_counterbore, screw_stage};
use crate::assemblies::fasteners::{self, length_in, screw_at};

use crate::assembly::Assembly;
use crate::families::motion::Finish;
use crate::finish::Grain;
use crate::hole::Block;
use crate::mesh::prism;
use crate::metric::{MM, Metric, half_mm};
use crate::{Part, hull};

pub(super) fn xy_table(rng: &mut Rng) -> Assembly {
    let lead = rng.chance(0.5);
    let upper = screw_stage(rng, lead, &StageOptions { mount_top: true, max_stroke: 0.18, compact: true, ..Default::default() });
    let turn = Affine3A::from_rotation_y(FRAC_PI_2) * Affine3A::from_translation(Vec3::new(0.0, 0.0, -upper.base_z));
    let holes: Vec<Vec2> = upper.mount.iter().map(|p| turn.transform_point3(*p)).map(|q| Vec2::new(q.x, q.z)).collect();
    let reach = holes.iter().fold(Vec2::ZERO, |m, p| m.max(p.abs()));
    let margin = Vec2::splat(1.5 * upper.mount_screw.d * MM + 6.0 * MM);
    let lower = screw_stage(
        rng,
        lead,
        &StageOptions {
            plate_min: 2.0 * (reach + margin),
            plate_holes: holes,
            plate_screw: upper.mount_screw.d * MM,
            max_stroke: 0.25,
            compact: true,
            ..Default::default()
        },
    );
    let at = Affine3A::from_translation(lower.top) * turn;
    let name = format!("XY table: {} on {}", upper.a.name, lower.a.name);
    let mut a = lower.a;
    let inserted = a.insert(upper.a, at, lower.slide, &[lower.plate]);
    let f = fastener_kit(rng);
    let size = upper.mount_screw;
    let ct = plate_counterbore(size, upper.base_t);
    let screw = f.cap_screw(&mut a, rng, size, length_in(size, upper.base_t - ct, (1.6 * size.d * MM).min(lower.plate_t - 3.0 * MM)));
    for p in &upper.mount {
        fasteners::place(&mut a, lower.slide, screw, screw_at(at.transform_point3(*p), Vec3::NEG_Y), &[inserted[0]]);
    }
    a.kind = "xy_table";
    a.name = name;
    a
}

pub(super) fn lifting_unit(rng: &mut Rng) -> Assembly {
    let lead = rng.chance(0.4);
    let stage =
        screw_stage(rng, lead, &StageOptions { mount_below: true, max_stroke: 0.22, compact: true, upright: true, ..Default::default() });
    let size = stage.mount_screw;
    let (cd, _) = size.counterbore();
    let upright_t = half_mm(cd + 8.0 * MM).max(14.0 * MM);
    let foot_t = upright_t;
    let gusset = (0.7 * upright_t).max(8.0 * MM);
    let width = half_mm(stage.base.x + 2.0 * (cd + 8.0 * MM));
    let foot_screw = Metric::of(8.0);
    let up = Affine3A::from_mat3(Mat3::from_cols(Vec3::X, Vec3::Z, Vec3::NEG_Y));
    let far = stage.base_z + 0.5 * stage.base.y;
    let gap = 2.0 * MM;
    let at = Affine3A::from_translation(Vec3::new(0.0, foot_t + gap + far, 0.0)) * up;
    let mounts: Vec<Vec3> = stage.mount.iter().map(|p| at.transform_point3(*p)).collect();
    let top = mounts.iter().map(|p| p.y).fold(0.0, f32::max);
    let height = half_mm(top + cd + 10.0 * MM);
    let reach = half_mm(stage.top.y + 10.0 * MM);
    let back = half_mm(0.45 * height).max(3.0 * gusset);
    let finish = if rng.chance(0.5) { Finish::Painted(crate::finish::machine_color(rng)) } else { Finish::aluminium(rng) };
    let mut part =
        Part::new("angle_plate", format!("Angle plate {:.0}×{:.0}×{:.0}, {}", width / MM, height / MM, (reach + back) / MM, finish.name()));
    let m = part.material(finish.material(rng, Grain::V));
    let c = 0.8 * MM;
    let mut upright = Block::between(Vec3::new(-0.5 * width, 0.0, -upright_t), Vec3::new(0.5 * width, height, 0.0), c);
    for p in &mounts {
        upright.counterbore(5, Vec3::new(p.x, p.y, -upright_t), size);
    }
    let mut foot = Block::between(Vec3::new(-0.5 * width, 0.0, -upright_t - back), Vec3::new(0.5 * width, foot_t, reach), c);
    let (fcd, _) = foot_screw.counterbore();
    let fx = 0.5 * width - 0.5 * fcd - 4.0 * MM;
    let feet = [
        Vec2::new(-fx, reach - 0.5 * fcd - 4.0 * MM),
        Vec2::new(fx, reach - 0.5 * fcd - 4.0 * MM),
        Vec2::new(0.0, -upright_t - 0.5 * back),
    ];
    for p in feet {
        foot.counterbore(2, Vec3::new(p.x, foot_t, p.y), foot_screw);
    }
    let mut shape = upright.shape();
    shape.append(&foot.shape());
    let mut hulls = vec![upright.hull(), foot.hull()];
    let tri = [
        Vec2::new(upright_t - 0.5 * MM, foot_t - 0.5 * MM),
        Vec2::new(upright_t + back - 2.0 * MM, foot_t - 0.5 * MM),
        Vec2::new(upright_t - 0.5 * MM, 0.8 * height),
    ];
    let across = Affine3A::from_mat3(Mat3::from_cols(Vec3::NEG_Z, Vec3::Y, Vec3::X));
    for x in [0.5 * width - gusset, -0.5 * width] {
        shape.append(&prism(&tri, &[], x, x + gusset, 0.5 * MM).transformed(across));
        hulls.push(hull::transformed(&hull::prism(&tri, x, x + gusset), across));
    }
    part.add(m, &shape);
    part.hulls(hulls);

    let name = format!("Lifting unit: {}, on an angle plate", stage.a.name);
    let mut a = Assembly::new("lifting_unit", name);
    let plate = a.part(part);
    let base = a.place(plate, Affine3A::IDENTITY, &[]);
    let inserted = a.insert(stage.a, at, 0, &[base]);
    let f = fastener_kit(rng);
    let ct = plate_counterbore(size, upright_t);
    let screw = f.cap_screw(&mut a, rng, size, length_in(size, upright_t - ct, (1.5 * size.d * MM).min(0.5 * stage.base_t)));
    for p in &mounts {
        fasteners::place(&mut a, 0, screw, screw_at(Vec3::new(p.x, p.y, -upright_t + ct), Vec3::Z), &[inserted[0]]);
    }
    a
}
