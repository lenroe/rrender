use std::f32::consts::{FRAC_PI_2, PI};

use glam::{Affine3A, Quat, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use super::head::{Belts, Carriage, PrintHead};
use super::parts::{
    Wrap, belt_line, bowden, bowden_extruder, display_cables, electronics_box, endstop, loom, motor_pulley, open_belt, printed_part,
    psu_wiring, stepper_cable,
};
use super::{Kit, bolt_length};
use crate::assembly::Assembly;
use crate::cabling::End;
use crate::cabling::Via;
use crate::families::bearings::{GuideCarriage, GuideRail, LinearBushing, LinearBushingStyle, LinearShaft};
use crate::families::electrical::Stepper;
use crate::families::housings::{Cut, LaserPlate, PlateFinish, PlateShape, VSlotProfile};
use crate::families::printing::{
    BuildSheet, DisplayStyle, DisplayUnit, EnclosedPsu, Extruder, ExtruderStyle, FilamentSpool, HeatedBed, PsuModel, print_color,
};
use crate::families::screws::length_into;
use crate::families::transmission::{BellowsCoupling, IdlerPulley, IdlerStyle, LeadScrew, LeadScrewNut, NutStyle, TimingPulley};
use crate::finish;
use crate::mesh::{Corner, along, basis};
use crate::metric::{MM, Metric};
use crate::sdf::Sdf;
use crate::{Joint, hull};

pub fn corexy(rng: &mut Rng) -> Assembly {
    let b = *rng.choose(&[120.0, 180.0, 220.0, 220.0, 250.0, 300.0]) * MM;
    let enclosed = rng.chance(0.5);
    let black = rng.chance(0.55);
    let print = print_color(rng);
    let name = format!("CoreXY 3D printer, {:.0}×{:.0} mm bed, {}", b / MM, b / MM, if enclosed { "enclosed" } else { "open frame" });
    let mut kit = Kit::new("corexy_printer", name, rng);
    build(&mut kit, b, enclosed, black, print);
    kit.finish()
}

struct Box3 {
    w: f32,
    d: f32,
    h: f32,
}

struct Layout {
    b: f32,
    fr: Box3,
    hw: f32,
    hd: f32,
    h: f32,
    black: bool,
    print: (&'static str, Vec3),
}

impl Layout {
    fn profile(&self, length: f32) -> VSlotProfile {
        VSlotProfile { modules: (1, 1), length, black: self.black }
    }
}

struct FrameBars {
    posts: Vec<usize>,
    rails: Vec<usize>,
    top_left: usize,
    top_right: usize,
    bottom_rear: usize,
    bottom_front: usize,
}

struct BeltPlan {
    beam_y: f32,
    y_a: f32,
    y_b: f32,
    x_g: f32,
    x_o: f32,
    r: f32,
    z_r: f32,
    z_f: f32,
    z_m: f32,
}

struct Lift {
    axis: usize,
    carrier: usize,
    carrier_y: f32,
    carrier_t: f32,
    rod_x: f32,
    z_rod: f32,
}

fn build(kit: &mut Kit, b: f32, enclosed: bool, black: bool, print: (&'static str, Vec3)) {
    let fr = Box3 { w: b + 170.0 * MM, d: b + 160.0 * MM, h: b + 250.0 * MM };
    let (hw, hd, h) = (0.5 * fr.w, 0.5 * fr.d, fr.h);
    let lay = Layout { b, fr, hw, hd, h, black, print };
    let bars = frame(kit, &lay);
    let fr = &lay.fr;

    let y_rail = GuideRail::new(12, true, ((fr.d - 120.0 * MM) / MM).round(), kit.rng).expect("MGN12");
    let block = GuideCarriage { size: 12, miniature: true, flanged: false, long: false, finish: y_rail.finish };
    let hc = block.height();
    let beam_y = h + hc + 6.0 * MM + 10.0 * MM;
    let x_rail = GuideRail::new(12, true, ((fr.w - 130.0 * MM) / MM).round(), kit.rng).expect("MGN12");
    let belts = Belts::Stacked { y: [26.0 * MM, 35.0 * MM], z: -10.0 * MM };
    let mut head = PrintHead::new(Carriage::Rail { rail: x_rail.clone() }, belts, kit.rng);
    head.print = print;
    if enclosed && head.extruder.is_none() {
        let mut e = Extruder::new(ExtruderStyle::Geared, false, kit.rng);
        e.with_gear = false;
        e.with_couplers = false;
        let mut motor = Stepper::nema(17, kit.rng);
        motor.length = 34.0 * MM;
        motor.dual = false;
        head.extruder = Some((e, motor));
    }
    let nozzle = head.nozzle();
    let y_a = beam_y + 26.0 * MM;
    let y_b = beam_y + 35.0 * MM;

    let travel_y = 0.5 * fr.d - 60.0 * MM - 0.5 * block.length() - 45.0 * MM;
    let gantry = kit.a.joint("y", Joint::prismatic("y", 0, 0, Vec3::Z, -travel_y.max(0.02)..travel_y.max(0.02)).spread(1.0));
    let x_g = hw - 35.0 * MM;
    let pulley = TimingPulley::gt2(20, 5.0, kit.rng);
    let r = 0.5 * pulley.pitch_diameter();
    let idler = IdlerPulley {
        diameter: (2.0 * r / MM - 0.6).round(),
        width: 8.0,
        bore: 3.0,
        style: IdlerStyle::Flanged,
        finish: ("aluminium", finish::aluminium(kit.rng, crate::finish::Grain::U)),
    };
    let (z_r, z_f) = (-hd + 30.0 * MM, hd - 30.0 * MM);
    let plan = BeltPlan { beam_y, y_a, y_b, x_g, x_o: x_g + 2.0 * r, r, z_r, z_f, z_m: z_r + 45.0 * MM };
    let ends: Vec<usize> = [-1.0f32, 1.0]
        .into_iter()
        .enumerate()
        .map(|(k, sx)| {
            let host = if k == 0 { bars.top_left } else { bars.top_right };
            gantry_end(kit, &lay, &plan, (&y_rail, &block), &idler, gantry, (sx, host))
        })
        .collect();
    let (beam, beam_len, xm) = gantry_beam(kit, &lay, beam_y, &x_rail, gantry, &ends);
    let head_half = 50.0 * MM;
    let travel_x = (0.5 * x_rail.length * MM - head_half).max(0.02);
    let x_axis = kit.a.joint("x", Joint::prismatic("x", gantry, 0, Vec3::X, -travel_x..travel_x).spread(1.0));
    let head_at = Affine3A::from_translation(Vec3::new(0.0, beam_y, 10.0 * MM));
    let (fit, head_first) = super::head::build(&head, kit, x_axis, head_at, &[xm]);

    let pulleys_m = xy_motors(kit, &lay, &plan, &bars, &pulley);
    let corner_idlers = corner_idlers(kit, &lay, &plan, &bars, &idler);
    let (line_a, line_b) = belt_lines(&plan);
    let mut deps = vec![head_first, pulleys_m[0], pulleys_m[1]];
    deps.extend_from_slice(&corner_idlers);
    open_belt(kit, gantry, &line_a, y_a, -1.0, &deps);
    open_belt(kit, gantry, &line_b, y_b, 1.0, &deps);

    let lift = bed_lift(kit, &lay, &plan, nozzle, bars.bottom_rear);
    z_rods(kit, &lay, &lift, &bars);
    z_drive(kit, &lay, &lift, bars.bottom_rear);

    let (ebox, entry, across, box_at) = electronics_plate(kit, &lay, &bars);
    let x_at = basis(Vec3::X, Vec3::Y, Vec3::new(-0.5 * beam_len + 30.0 * MM, beam_y + 10.0 * MM, 0.0));
    endstop(kit, gantry, x_at, true, &[beam], &[]);
    for s in [-1.0f32, 1.0] {
        let hole = box_at.transform_point3(Vec3::new(s * 66.0 * MM, 3.0 * MM, 0.0));
        let sc = kit.button_screw(0, 5.0, bolt_length(5.0, 6.0 * MM), hole, Vec3::NEG_Y, &[ebox]);
        kit.lock_nut(0, 5.0, hole.with_y(20.0 * MM), Vec3::NEG_Y, &[sc]);
    }

    display(kit, Vec3::new(0.0, 10.0 * MM, hd), bars.bottom_front, print.1);
    if !enclosed {
        let spool = FilamentSpool::with_size(*kit.rng.choose(&[0, 1, 2]), kit.rng);
        side_spool(kit, Vec3::new(hw, h - 10.0 * MM, 0.0), &spool, print.1, bars.top_right);
    }
    if head.extruder.is_none() {
        let face = Vec3::new(hw, h - 80.0 * MM, -hd + 10.0 * MM);
        let via = [Vec3::new(hw - 28.0 * MM, h - 120.0 * MM, -hd + 28.0 * MM), Vec3::new(hw - 28.0 * MM, 0.4 * h, -hd + 28.0 * MM)];
        let (outlet, extruder) = bowden_extruder(kit, face, 1.0, print.1, bars.posts[1], &via);
        let mid = 0.5 * (outlet.at + fit.filament.at) + Vec3::new(0.0, 80.0 * MM, 0.0);
        bowden(kit, x_axis, outlet, mid, fit.filament, extruder, head_first);
    }
    let via = [
        Via::at(fit.cable.at + Vec3::new(0.0, 50.0 * MM, -20.0 * MM)).room(Vec3::splat(0.015)),
        Via::at(Vec3::new(-hw + 45.0 * MM, fit.cable.at.y + 50.0 * MM, -20.0 * MM)).room(Vec3::splat(0.02)),
        Via::at(Vec3::new(-hw + 40.0 * MM, h + 20.0 * MM, -hd + 40.0 * MM)).room(Vec3::splat(0.02)),
        Via::at(Vec3::new(-hw + 40.0 * MM, 100.0 * MM, -hd + 40.0 * MM)).room(Vec3::splat(0.02)),
    ];
    loom(kit, x_axis, &fit, &via, head_first);
    kit.wire_board(ebox, entry, across);

    if enclosed {
        enclosure(kit, fr, &bars.posts, print.1);
    }
}

fn frame(kit: &mut Kit, lay: &Layout) -> FrameBars {
    let (fr, hw, hd, h) = (&lay.fr, lay.hw, lay.hd, lay.h);
    let prof = |length: f32| lay.profile(length);
    let mut posts = Vec::new();
    for (sx, sz) in [(-1.0f32, -1.0f32), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
        posts.push(kit.profile(0, &prof(h), Vec3::new(sx * (hw - 10.0 * MM), 0.0, sz * (hd - 10.0 * MM)), Vec3::Y, Vec3::Z, &[]));
    }
    let mut rails = Vec::new();
    for y in [10.0 * MM, h - 10.0 * MM] {
        for sz in [-1.0f32, 1.0] {
            let m = kit.profile(
                0,
                &prof(fr.w - 40.0 * MM),
                Vec3::new(-hw + 20.0 * MM, y, sz * (hd - 10.0 * MM)),
                Vec3::X,
                Vec3::Y,
                &[posts[0], posts[1]],
            );
            for sx in [-1.0f32, 1.0] {
                kit.button_screw(0, 5.0, 30.0, Vec3::new(sx * hw, y, sz * (hd - 10.0 * MM)), Vec3::X * -sx, &[m]);
            }
            rails.push(m);
        }
        for sx in [-1.0f32, 1.0] {
            let m = kit.profile(
                0,
                &prof(fr.d - 40.0 * MM),
                Vec3::new(sx * (hw - 10.0 * MM), y, -hd + 20.0 * MM),
                Vec3::Z,
                Vec3::Y,
                &[posts[1], posts[2]],
            );
            for sz in [-1.0f32, 1.0] {
                kit.button_screw(0, 5.0, 30.0, Vec3::new(sx * (hw - 10.0 * MM), y, sz * hd), Vec3::Z * -sz, &[m]);
            }
            rails.push(m);
        }
    }
    FrameBars { top_left: rails[6], top_right: rails[7], bottom_rear: rails[0], bottom_front: rails[1], posts, rails }
}

fn gantry_end(
    kit: &mut Kit,
    lay: &Layout,
    plan: &BeltPlan,
    (y_rail, block): (&GuideRail, &GuideCarriage),
    idler: &IdlerPulley,
    gantry: usize,
    (sx, host): (f32, usize),
) -> usize {
    let (fr, hw, h, print) = (&lay.fr, lay.hw, lay.h, lay.print);
    let BeltPlan { beam_y, y_a, y_b, x_g, r, .. } = *plan;
    let hc = block.height();
    let x = sx * (hw - 10.0 * MM);
    let rm = kit.put(
        0,
        format!("{y_rail:?}"),
        |rng| y_rail.build(rng),
        Affine3A::from_translation(Vec3::new(x, h, -0.5 * y_rail.length * MM)),
        &[host],
    );
    let (zs, _) = y_rail.holes();
    let d = 3.0 * MM;
    for &z in &zs {
        let at = Vec3::new(x, h + 0.5 * y_rail.section().1, z - 0.5 * y_rail.length * MM);
        let sc = kit.cap_screw(0, d / MM, length_into(Metric::of(d / MM), 0.5 * y_rail.section().1, 1.5), at, Vec3::NEG_Y, &[rm]);
        kit.t_nut(0, d / MM, at.with_y(h), Vec3::Y, Vec3::Z, &[sc]);
    }
    let car = kit.put(gantry, format!("{block:?}"), |rng| block.build(rng), Affine3A::from_translation(Vec3::new(x, h, 0.0)), &[rm]);
    let (g_lo, g_hi) = if sx < 0.0 { (-r, r) } else { (r, -r) };
    let inner = sx * (hw - 10.0 * MM - 16.0 * MM);
    let base = Sdf::rounded_box(
        Vec3::new(0.5 * (x + inner), h + hc + 3.0 * MM, 0.0),
        Vec3::new((x - inner).abs() + 16.0 * MM, 6.0 * MM, 44.0 * MM),
        2.0 * MM,
    );
    let cheek = Sdf::rounded_box(Vec3::new(inner, beam_y + 6.0 * MM, 0.0), Vec3::new(8.0 * MM, 36.0 * MM, 44.0 * MM), 2.0 * MM);
    let posts_sdf = Sdf::union_all([(g_lo, y_a), (g_hi, y_b)].map(|(dz, y)| {
        let c = Vec3::new(sx * x_g, y, dz);
        Sdf::cylinder(c.with_y(y - 9.0 * MM), c.with_y(y - 4.5 * MM), 5.0 * MM)
            | Sdf::cylinder(c.with_y(y + 4.5 * MM), c.with_y(y + 7.0 * MM), 5.0 * MM)
    }));
    let arms = Sdf::rounded_box(
        Vec3::new(0.5 * (inner + sx * x_g), y_b + 6.0 * MM, 0.0),
        Vec3::new((inner - sx * x_g).abs() + 10.0 * MM, 3.0 * MM, 30.0 * MM),
        1.0 * MM,
    ) | Sdf::rounded_box(
        Vec3::new(0.5 * (inner + sx * x_g), y_a - 7.5 * MM, 0.0),
        Vec3::new((inner - sx * x_g).abs() + 10.0 * MM, 3.0 * MM, 30.0 * MM),
        1.0 * MM,
    );
    let beam_cut = Sdf::cuboid(
        Vec3::new(inner - 10.0 * MM, beam_y - 10.2 * MM, -10.2 * MM),
        Vec3::new(inner + 10.0 * MM, beam_y + 10.2 * MM, 10.2 * MM),
    );
    let axles = Sdf::union_all(
        [g_lo, g_hi].map(|dz| Sdf::cylinder(Vec3::new(sx * x_g, h, dz), Vec3::new(sx * x_g, y_b + 10.0 * MM, dz), 1.6 * MM)),
    );
    let end_sdf = (base | cheek | posts_sdf | arms) - beam_cut - axles;
    let em = kit.put(
        gantry,
        format!("gantry end {sx} {} {:.4}", print.0, fr.w),
        |rng| printed_part("gantry_end", "Gantry end block, printed", &end_sdf, print.1, rng),
        Affine3A::IDENTITY,
        &[car],
    );
    let (holes, thread) = block.holes();
    for q in holes.into_iter().step_by(2) {
        kit.cap_screw(
            gantry,
            thread / MM,
            length_into(Metric::of(thread / MM), 6.0 * MM, 1.5),
            Vec3::new(x + q.x, h + hc + 6.0 * MM, q.z),
            Vec3::NEG_Y,
            &[em],
        );
    }
    for (dz, y) in [(g_lo, y_a), (g_hi, y_b)] {
        let c = Vec3::new(sx * x_g, y - 4.0 * MM, dz);
        let im = kit.small(gantry, format!("{idler:?}"), |rng| idler.build(rng), Affine3A::from_translation(c), &[em]);
        kit.cap_screw(gantry, 3.0, 20.0, c.with_y(y + 7.0 * MM), Vec3::NEG_Y, &[im]);
    }
    em
}

fn gantry_beam(kit: &mut Kit, lay: &Layout, beam_y: f32, x_rail: &GuideRail, gantry: usize, ends: &[usize]) -> (usize, f32, usize) {
    let hw = lay.hw;
    let prof = |length: f32| lay.profile(length);
    let beam_len = 2.0 * (hw - 10.0 * MM - 16.0 * MM) - 8.0 * MM;
    let beam = kit.profile(gantry, &prof(beam_len), Vec3::new(-0.5 * beam_len, beam_y, 0.0), Vec3::X, Vec3::Y, ends);
    for sx in [-1.0f32, 1.0] {
        kit.button_screw(gantry, 5.0, 25.0, Vec3::new(sx * (hw - 10.0 * MM - 12.0 * MM), beam_y, 0.0), Vec3::X * -sx, &[beam]);
    }
    let rail_frame =
        Affine3A::from_cols(Vec3::Y.into(), Vec3::Z.into(), Vec3::X.into(), Vec3::new(-0.5 * x_rail.length * MM, beam_y, 10.0 * MM).into());
    let xm = kit.put(gantry, format!("{x_rail:?}"), |rng| x_rail.build(rng), rail_frame, &[beam]);
    let (zs, _) = x_rail.holes();
    let d = 3.0 * MM;
    for &z in &zs {
        let at = rail_frame.transform_point3(Vec3::new(0.0, 0.5 * x_rail.section().1, z));
        let sc = kit.cap_screw(gantry, d / MM, length_into(Metric::of(d / MM), 0.5 * x_rail.section().1, 1.5), at, Vec3::NEG_Z, &[xm]);
        kit.t_nut(gantry, d / MM, at.with_z(10.0 * MM), Vec3::Z, Vec3::X, &[sc]);
    }
    (beam, beam_len, xm)
}

fn xy_motors(kit: &mut Kit, lay: &Layout, plan: &BeltPlan, bars: &FrameBars, pulley: &TimingPulley) -> Vec<usize> {
    let (hw, hd, h, print) = (lay.hw, lay.hd, lay.h, lay.print);
    let BeltPlan { y_a, y_b, x_g, z_m, .. } = *plan;
    let (rails, top_left, top_right) = (&bars.rails, bars.top_left, bars.top_right);
    let mut motor = Stepper::nema(17, kit.rng);
    motor.connector = true;
    motor.dual = false;
    motor.length = 40.0 * MM;
    let face_dy = 12.0 * MM;
    let mut pulleys_m = Vec::new();
    for (sx, y) in [(-1.0f32, y_a), (1.0, y_b)] {
        let c = Vec3::new(sx * x_g, y - face_dy, z_m);
        let plate = Sdf::rounded_box(c + Vec3::Y * 2.5 * MM, Vec3::new(46.0 * MM, 5.0 * MM, 46.0 * MM), 2.0 * MM);
        let legs = Sdf::rounded_box(
            Vec3::new(sx * (hw - 10.0 * MM), 0.5 * (h + c.y + 5.0 * MM), z_m),
            Vec3::new(20.0 * MM, c.y + 5.0 * MM - h, 20.0 * MM),
            2.0 * MM,
        ) | Sdf::rounded_box(
            Vec3::new(0.5 * (sx * (hw - 10.0 * MM) + c.x), c.y + 2.5 * MM, z_m),
            Vec3::new((hw - 10.0 * MM - x_g).abs() + 20.0 * MM, 5.0 * MM, 20.0 * MM),
            2.0 * MM,
        ) | Sdf::rounded_box(
            Vec3::new(c.x, 0.5 * (h + c.y + 5.0 * MM), -hd + 10.0 * MM),
            Vec3::new(20.0 * MM, c.y + 5.0 * MM - h, 20.0 * MM),
            2.0 * MM,
        ) | Sdf::rounded_box(
            Vec3::new(c.x, c.y + 2.5 * MM, 0.5 * (-hd + 10.0 * MM + z_m)),
            Vec3::new(20.0 * MM, 5.0 * MM, (z_m + hd - 10.0 * MM).abs() + 20.0 * MM),
            2.0 * MM,
        );
        let mount = (plate | legs) - Sdf::cylinder(c - Vec3::Y * MM, c + Vec3::Y * 6.0 * MM, 11.5 * MM);
        let mm = kit.put(
            0,
            format!("xy motor mount {sx} {:.4} {}", c.y, print.0),
            |rng| printed_part("motor_mount", "XY motor mount, printed", &mount, print.1, rng),
            Affine3A::IDENTITY,
            &[rails[4], if sx < 0.0 { top_left } else { top_right }],
        );
        {
            let p = Vec3::new(sx * (hw - 10.0 * MM), c.y + 5.0 * MM, z_m);
            let len = length_into(Metric::of(5.0), c.y + 5.0 * MM - h, 1.0);
            let sc = kit.button_screw(0, 5.0, len, p, Vec3::NEG_Y, &[mm]);
            kit.t_nut(0, 5.0, p.with_y(h), Vec3::Y, if p.z > -hd + 11.0 * MM { Vec3::Z } else { Vec3::X }, &[sc]);
        }
        let motor_at = basis(Vec3::Y, Vec3::X * -sx, c);
        let mot = kit.boxed(0, format!("stepper {motor:?}"), |rng| motor.build(rng), motor_at, &[mm]);
        for hole in motor.holes().into_iter().step_by(2) {
            kit.cap_screw(0, 3.0, 10.0, motor_at.transform_point3(hole) + Vec3::Y * 5.0 * MM, Vec3::NEG_Y, &[mot]);
        }
        let (pm, _) = motor_pulley(kit, 0, motor_at, pulley, face_dy, &[mot]);
        pulleys_m.push(pm);
        let post = |y: f32| Vec3::new(sx * (hw - 28.0 * MM), y, -hd + 28.0 * MM);
        stepper_cable(kit, 0, motor_at, &motor, &[post(0.75 * h), post(0.4 * h), post(60.0 * MM)], mot);
    }
    pulleys_m
}

fn corner_idlers(kit: &mut Kit, lay: &Layout, plan: &BeltPlan, bars: &FrameBars, idler: &IdlerPulley) -> Vec<usize> {
    let (hw, h, print) = (lay.hw, lay.h, lay.print);
    let BeltPlan { y_a, y_b, x_o, z_r, z_f, .. } = *plan;
    let (top_left, top_right) = (bars.top_left, bars.top_right);
    let mut corner_idlers = Vec::new();
    for (sx, y) in [(1.0f32, y_a), (-1.0, y_b)] {
        for z in [z_r, z_f] {
            let c = Vec3::new(sx * x_o, y - 4.0 * MM, z);
            let block_sdf = Sdf::rounded_box(
                Vec3::new(sx * (hw - 10.0 * MM), 0.5 * (h + y + 10.0 * MM), z),
                Vec3::new(20.0 * MM, y + 10.0 * MM - h, 16.0 * MM),
                2.0 * MM,
            ) | Sdf::rounded_box(
                Vec3::new(0.5 * (sx * (hw - 10.0 * MM) + c.x), y + 8.5 * MM, z),
                Vec3::new((hw - 10.0 * MM - x_o).abs() + 14.0 * MM, 3.0 * MM, 16.0 * MM),
                1.0 * MM,
            ) | Sdf::rounded_box(
                Vec3::new(0.5 * (sx * (hw - 10.0 * MM) + c.x), y - 8.5 * MM, z),
                Vec3::new((hw - 10.0 * MM - x_o).abs() + 14.0 * MM, 3.0 * MM, 16.0 * MM),
                1.0 * MM,
            );
            let block_sdf = block_sdf - Sdf::cylinder(c.with_y(y - 12.0 * MM), c.with_y(y + 12.0 * MM), 1.6 * MM);
            let host = if sx < 0.0 { top_left } else { top_right };
            let bm = kit.small(
                0,
                format!("corner idler {sx} {z:.4} {y:.4} {}", print.0),
                |rng| printed_part("idler_mount", "Corner idler mount, printed", &block_sdf, print.1, rng),
                Affine3A::IDENTITY,
                &[host],
            );
            let p = Vec3::new(sx * (hw - 10.0 * MM), y + 10.0 * MM, z);
            let sc = kit.button_screw(0, 5.0, length_into(Metric::of(5.0), y + 10.0 * MM - h, 1.0), p, Vec3::NEG_Y, &[bm]);
            kit.t_nut(0, 5.0, p.with_y(h), Vec3::Y, Vec3::Z, &[sc]);
            let im = kit.small(0, format!("{idler:?}"), |rng| idler.build(rng), Affine3A::from_translation(c), &[bm]);
            kit.cap_screw(0, 3.0, 20.0, c.with_y(y + 10.0 * MM), Vec3::NEG_Y, &[im]);
            corner_idlers.push(im);
        }
    }
    corner_idlers
}

fn belt_lines(plan: &BeltPlan) -> (Vec<Vec2>, Vec<Vec2>) {
    let BeltPlan { x_g, x_o, r, z_r, z_f, z_m, .. } = *plan;
    let clamp = 19.0 * MM;
    let line_a = belt_line(
        Vec2::new(-clamp, 0.0),
        &[
            Wrap { center: Vec2::new(-x_g, -r), radius: r, side: -1.0 },
            Wrap { center: Vec2::new(-x_g, z_m), radius: r, side: -1.0 },
            Wrap { center: Vec2::new(x_o, z_r), radius: r, side: -1.0 },
            Wrap { center: Vec2::new(x_o, z_f), radius: r, side: -1.0 },
            Wrap { center: Vec2::new(x_g, r), radius: r, side: 1.0 },
        ],
        Vec2::new(clamp, 0.0),
    );
    let line_b = belt_line(
        Vec2::new(clamp, 0.0),
        &[
            Wrap { center: Vec2::new(x_g, -r), radius: r, side: 1.0 },
            Wrap { center: Vec2::new(x_g, z_m), radius: r, side: 1.0 },
            Wrap { center: Vec2::new(-x_o, z_r), radius: r, side: 1.0 },
            Wrap { center: Vec2::new(-x_o, z_f), radius: r, side: 1.0 },
            Wrap { center: Vec2::new(-x_g, r), radius: r, side: -1.0 },
        ],
        Vec2::new(-clamp, 0.0),
    );
    (line_a, line_b)
}

fn bed_lift(kit: &mut Kit, lay: &Layout, plan: &BeltPlan, nozzle: Vec3, bottom_rear: usize) -> Lift {
    let (b, hd, black, print) = (lay.b, lay.hd, lay.black, lay.print);
    let beam_y = plan.beam_y;
    let bed = HeatedBed::square(b, kit.rng);
    let sheet = BuildSheet::for_bed(bed.size, kit.rng);
    let gap = 10.0 * MM;
    let carrier_t = 5.0 * MM;
    let sheet_top = beam_y + nozzle.y - 0.2 * MM;
    let carrier_y = sheet_top - sheet.thickness() - bed.top() + bed.bottom() - gap - carrier_t;
    let bed_z = 10.0 * MM + nozzle.z;
    let z_rod = -hd + 32.0 * MM;
    let z_travel = (carrier_y - 140.0 * MM).clamp(0.05, b + 10.0 * MM);
    let z_axis = kit.a.joint("z", Joint::prismatic("z", 0, 0, Vec3::NEG_Y, 0.0..z_travel).spread(1.0).held());
    let size = Vec2::new(b + 30.0 * MM, (bed_z + 0.5 * b + 15.0 * MM) - (z_rod + 12.0 * MM));
    let carrier_c = Vec3::new(0.0, carrier_y, 0.5 * ((bed_z + 0.5 * b + 15.0 * MM) + (z_rod + 12.0 * MM)));
    let face = if black { finish::anodized(kit.rng, Some(Vec3::splat(0.03))) } else { finish::anodized(kit.rng, None) };
    let rod_x = 0.5 * b - 30.0 * MM;
    let mut cuts = vec![Cut::clearance(Vec2::new(0.0, -(z_rod - carrier_c.z)), 10.0)];
    for sx in [-1.0f32, 1.0] {
        cuts.push(Cut::hole(Vec2::new(sx * rod_x, -(z_rod - carrier_c.z)), 15.4 * MM));
    }
    let carrier = LaserPlate {
        shape: PlateShape::Rect { corner: Corner::Fillet(8.0 * MM) },
        w: size.x,
        h: size.y,
        thickness: carrier_t,
        finish: PlateFinish { name: "EN AW-6061, anodized".into(), face, edge: None },
        cuts,
    };
    let cm = kit.put(
        z_axis,
        format!("bed carrier {:.4} {:.4}", size.x, size.y),
        |rng| carrier.build(rng),
        Affine3A::from_translation(carrier_c),
        &[bottom_rear],
    );
    let bushing = LinearBushing::for_shaft(8.0, LinearBushingStyle::Long, kit.rng).expect("LM8LUU");
    let (od, blen) = bushing.outside();
    for sx in [-1.0f32, 1.0] {
        let c = Vec3::new(sx * rod_x, carrier_y + carrier_t + 0.5 * blen, z_rod);
        let housing = Sdf::rounded_box(c, Vec3::new(od + 10.0 * MM, blen + 2.0 * MM, od + 10.0 * MM), 3.0 * MM)
            - Sdf::cylinder(c - Vec3::Y * blen, c + Vec3::Y * blen, 0.5 * od + 0.1 * MM);
        let hm = kit.small(
            z_axis,
            format!("z bushing housing {:.4} {}", blen, print.0),
            |rng| printed_part("bushing_clamp", "Z bushing housing, printed", &housing, print.1, rng),
            Affine3A::IDENTITY,
            &[cm],
        );
        kit.small(z_axis, format!("{bushing:?}"), |rng| bushing.build(rng), Affine3A::from_translation(c), &[hm]);
        for dx in [-1.0f32, 1.0] {
            kit.cap_screw(z_axis, 3.0, 10.0, Vec3::new(c.x + dx * (0.5 * od + 2.5 * MM), carrier_y, z_rod), Vec3::Y, &[hm]);
        }
    }
    let bed_frame = Affine3A::from_translation(Vec3::new(0.0, 0.0, bed_z));
    super::slinger::place_bed(kit, z_axis, bed_frame, &bed, &sheet, carrier_y + carrier_t, gap, cm);

    Lift { axis: z_axis, carrier: cm, carrier_y, carrier_t, rod_x, z_rod }
}

fn z_rods(kit: &mut Kit, lay: &Layout, lift: &Lift, bars: &FrameBars) {
    let (hd, h, print) = (lay.hd, lay.h, lay.print);
    let (rod_x, z_rod) = (lift.rod_x, lift.z_rod);
    let (bottom_rear, rails) = (bars.bottom_rear, &bars.rails);
    let rod_len = h - 40.0 * MM;
    for sx in [-1.0f32, 1.0] {
        let rod = LinearShaft::new(8.0, (rod_len / MM).round(), kit.rng);
        let mut holders = Vec::new();
        for (y, rail) in [(20.0 * MM, bottom_rear), (h - 20.0 * MM, rails[4])] {
            let top = y > 0.5 * h;
            let hy = if top { y - 6.0 * MM } else { y + 6.0 * MM };
            let holder =
                Sdf::rounded_box(
                    Vec3::new(sx * rod_x, hy, 0.5 * (-hd + 20.0 * MM + z_rod + 10.0 * MM)),
                    Vec3::new(24.0 * MM, 12.0 * MM, z_rod + 10.0 * MM + hd - 20.0 * MM),
                    2.0 * MM,
                ) - Sdf::cylinder(Vec3::new(sx * rod_x, hy - 7.0 * MM, z_rod), Vec3::new(sx * rod_x, hy + 7.0 * MM, z_rod), 4.05 * MM);
            let hm = kit.small(
                0,
                format!("z rod holder {sx} {top} {:.4}", h),
                |rng| printed_part("rod_holder", "Z rod holder, printed", &holder, print.1, rng),
                Affine3A::IDENTITY,
                &[rail],
            );
            let face = Vec3::new(sx * rod_x, if top { h - 20.0 * MM } else { 20.0 * MM }, -hd + 10.0 * MM);
            let head_p = face + Vec3::Y * if top { -12.0 * MM } else { 12.0 * MM };
            let sc = kit.button_screw(0, 5.0, 10.0, head_p, Vec3::Y * if top { 1.0 } else { -1.0 }, &[hm]);
            kit.t_nut(0, 5.0, face, Vec3::Y * if top { -1.0 } else { 1.0 }, Vec3::X, &[sc]);
            holders.push(hm);
        }
        kit.put(0, format!("{rod:?}"), |rng| rod.build(rng), Affine3A::from_translation(Vec3::new(sx * rod_x, 20.0 * MM, z_rod)), &holders);
    }
}

fn z_drive(kit: &mut Kit, lay: &Layout, lift: &Lift, bottom_rear: usize) {
    let (hd, h, print) = (lay.hd, lay.h, lay.print);
    let Lift { axis: z_axis, carrier: cm, carrier_y, carrier_t, z_rod, .. } = *lift;
    let mut zmotor = Stepper::nema(17, kit.rng);
    zmotor.connector = true;
    zmotor.dual = false;
    zmotor.length = 40.0 * MM;
    let mount_y = 26.0 * MM + zmotor.length;
    let zc = Vec3::new(0.0, mount_y, z_rod);
    let zmount = Sdf::rounded_box(zc + Vec3::Y * 2.5 * MM, Vec3::new(46.0 * MM, 5.0 * MM, 46.0 * MM), 2.0 * MM)
        | Sdf::rounded_box(
            Vec3::new(0.0, 0.5 * (20.0 * MM + mount_y), -hd + 10.0 * MM),
            Vec3::new(30.0 * MM, mount_y - 20.0 * MM, 20.0 * MM),
            2.0 * MM,
        )
        | Sdf::rounded_box(
            Vec3::new(0.0, mount_y + 2.5 * MM, 0.5 * (-hd + 10.0 * MM + z_rod)),
            Vec3::new(30.0 * MM, 5.0 * MM, (z_rod + hd - 10.0 * MM).abs() + 10.0 * MM),
            2.0 * MM,
        );
    let zmount = zmount - Sdf::cylinder(zc - Vec3::Y * MM, zc + Vec3::Y * 6.0 * MM, 11.5 * MM);
    let zm = kit.put(
        0,
        format!("z motor mount {:.4} {}", h, print.0),
        |rng| printed_part("motor_mount", "Z motor mount, printed", &zmount, print.1, rng),
        Affine3A::IDENTITY,
        &[bottom_rear],
    );
    let zp = Vec3::new(0.0, 20.0 * MM + 5.0 * MM, -hd + 10.0 * MM);
    let zsc = kit.button_screw(0, 5.0, 10.0, zp.with_y(30.0 * MM), Vec3::NEG_Y, &[zm]);
    kit.t_nut(0, 5.0, zp.with_y(20.0 * MM), Vec3::Y, Vec3::X, &[zsc]);
    let zmotor_at = basis(Vec3::Y, Vec3::X, zc);
    let zmot = kit.boxed(0, format!("stepper {zmotor:?}"), |rng| zmotor.build(rng), zmotor_at, &[zm]);
    for hole in zmotor.holes().into_iter().step_by(2) {
        kit.cap_screw(0, 3.0, 10.0, zmotor_at.transform_point3(hole) + Vec3::Y * 5.0 * MM, Vec3::NEG_Y, &[zmot]);
    }
    let coupling = BellowsCoupling::with_bores(5.0, 8.0, kit.rng).expect("5–8 mm bellows coupling");
    let c_y = mount_y + 6.0 * MM;
    let cpl = kit.boxed(0, format!("{coupling:?}"), |rng| coupling.build(rng), Affine3A::from_translation(zc.with_y(c_y)), &[zmot]);
    let mut screw = LeadScrew::new(8.0, 2.0, 4, 300.0, kit.rng);
    let screw_y = c_y + coupling.length() - coupling.insertion();
    screw.length = ((h - 30.0 * MM - screw_y) / MM).round();
    screw.ends = None;
    let lead = kit.put(0, format!("{screw:?}"), |rng| screw.build(rng), Affine3A::from_translation(zc.with_y(screw_y)), &[cpl]);
    let mut nut = LeadScrewNut::for_screw(&screw, kit.rng);
    nut.style = NutStyle::Flanged;
    nut.holes = 4;
    let nm = kit.small(
        z_axis,
        format!("{nut:?}"),
        |rng| nut.build(rng),
        Affine3A::from_rotation_translation(Quat::from_rotation_x(PI), zc.with_y(carrier_y)),
        &[cm, lead],
    );
    if let Some((_, _, centers)) = nut.bolt_holes() {
        for c in centers.into_iter().step_by(2) {
            kit.cap_screw(z_axis, 3.0, 10.0, zc.with_y(carrier_y + carrier_t) + Vec3::new(c.x, 0.0, -c.y), Vec3::NEG_Y, &[nm]);
        }
    }
    stepper_cable(kit, 0, zmotor_at, &zmotor, &[Vec3::new(-40.0 * MM, 40.0 * MM, -hd + 50.0 * MM)], zmot);
}

fn electronics_plate(kit: &mut Kit, lay: &Layout, bars: &FrameBars) -> (usize, End, Vec3, Affine3A) {
    let (fr, hw, hd, print) = (&lay.fr, lay.hw, lay.hd, lay.print);
    let (rails, bottom_front) = (&bars.rails, bars.bottom_front);
    let base_t = 3.0 * MM;
    let base_face = finish::anodized(kit.rng, Some(Vec3::splat(0.03)));
    let (plate_z, plate_d) = (33.0 * MM, fr.d - 70.0 * MM);
    let on_plate = |p: Vec3| Vec2::new(p.x, -(p.z - plate_z));
    let psu = EnclosedPsu { model: *kit.rng.choose(&[PsuModel::W350, PsuModel::W150]), cover: kit.rng.chance(0.6), volts: 24 };
    let psu_screw = if psu.model == PsuModel::W150 { 3.0 } else { 4.0 };
    let ps = psu.size();
    let floor = 20.0 * MM + base_t;
    let psu_at =
        Affine3A::from_rotation_translation(Quat::from_rotation_y(FRAC_PI_2), Vec3::new(hw - 25.0 * MM - 0.5 * ps.z, floor, 15.0 * MM));
    let psu_holes: Vec<Vec3> =
        psu.mount_holes().into_iter().take(4).filter(|(_, dir)| dir.y > 0.5).map(|(at, _)| psu_at.transform_point3(at)).collect();
    let mut plate_screws: Vec<(Vec3, Vec3)> = Vec::new();
    for sx in [-1.0f32, 1.0] {
        for sz in [-1.0f32, 1.0] {
            plate_screws.push((Vec3::new(sx * (hw - 10.0 * MM), 20.0 * MM, plate_z + sz * 0.3 * plate_d), Vec3::Z));
        }
        plate_screws.push((Vec3::new(sx * 0.3 * fr.w, 20.0 * MM, hd - 10.0 * MM), Vec3::X));
    }
    let mut cuts: Vec<Cut> = plate_screws.iter().map(|(p, _)| Cut::clearance(on_plate(*p), 5.0)).collect();
    cuts.extend(psu_holes.iter().map(|p| Cut::clearance(on_plate(*p), psu_screw)));
    let base_plate = LaserPlate {
        shape: PlateShape::Rect { corner: Corner::Fillet(3.0 * MM) },
        w: fr.w - 4.0 * MM,
        h: plate_d,
        thickness: base_t,
        finish: PlateFinish { name: "EN AW-5754, black anodized".into(), face: base_face, edge: None },
        cuts,
    };
    let bp = kit.put(
        0,
        format!("base plate {:.4} {}", fr.w, psu_screw),
        |rng| base_plate.build(rng),
        Affine3A::from_translation(Vec3::new(0.0, 20.0 * MM, plate_z)),
        &[rails[2], rails[3], bottom_front],
    );
    for (at, slot) in plate_screws {
        let sc = kit.button_screw(0, 5.0, 10.0, at + Vec3::Y * base_t, Vec3::NEG_Y, &[bp]);
        kit.t_nut(0, 5.0, at, Vec3::Y, slot, &[sc]);
    }
    let pm = kit.boxed(0, format!("{psu:?}"), |rng| psu.build(rng), psu_at, &[bp]);
    for at in psu_holes {
        kit.cap_screw(0, psu_screw, 8.0, at - Vec3::Y * base_t, Vec3::Y, &[pm]);
    }
    psu_wiring(kit, &psu, psu_at, pm);
    let box_at = Affine3A::from_cols(
        Vec3::Z.into(),
        Vec3::Y.into(),
        Vec3::NEG_X.into(),
        Vec3::new(-hw + 25.0 * MM + 28.0 * MM, floor, 10.0 * MM).into(),
    );
    let (ebox, entry, across) = electronics_box(kit, 0, box_at, print.1, &[bp]);
    (ebox, entry, across, box_at)
}

fn display(kit: &mut Kit, slot: Vec3, rail: usize, color: Vec3) {
    let mut unit = DisplayUnit::new(
        *kit.rng.choose(&[DisplayStyle::Graphic12864, DisplayStyle::Character2004, DisplayStyle::Touch, DisplayStyle::Touch]),
        kit.rng,
    );
    unit.case = true;
    let s = unit.size();
    let tilt: f32 = 0.5;
    let back = slot + Vec3::new(0.0, 0.5 * s.y * tilt.cos() + 8.0 * MM, 24.0 * MM);
    let at = Affine3A::from_rotation_translation(Quat::from_rotation_x(-tilt), back);
    let foot = Sdf::rounded_box(slot + Vec3::new(0.0, 0.0, 2.5 * MM), Vec3::new(50.0 * MM, 20.0 * MM, 5.0 * MM), 2.0 * MM);
    let arm = Sdf::rounded_box(Vec3::ZERO, Vec3::new(0.7 * s.x, 30.0 * MM, 4.0 * MM), 1.5 * MM)
        .transform(at * Affine3A::from_translation(Vec3::new(0.0, 0.0, -2.0 * MM)));
    let strut = Sdf::union_all([-15.0f32, 15.0].map(|dx| {
        Sdf::capsule(slot + Vec3::new(dx * MM, 0.0, 4.0 * MM), at.transform_point3(Vec3::new(dx * MM, 0.0, -3.0 * MM)), 4.0 * MM)
    }));
    let bracket = foot | arm | strut;
    let bm = kit.small(
        0,
        format!("display bracket {:?} {color:?}", slot.to_array().map(|v| (v * 1e4) as i32)),
        |rng| printed_part("display_bracket", "Display bracket, printed", &bracket, color, rng),
        Affine3A::IDENTITY,
        &[rail],
    );
    let p = slot + Vec3::Z * 5.0 * MM;
    let sc = kit.button_screw(0, 5.0, 10.0, p, Vec3::NEG_Z, &[bm]);
    kit.t_nut(0, 5.0, slot, Vec3::Z, Vec3::X, &[sc]);
    let u = unit;
    let dm = kit.boxed(0, format!("{unit:?}"), |rng| u.build(rng), at, &[bm]);
    for hh in unit.mount_holes() {
        kit.cap_screw(0, 3.0, 8.0, at.transform_point3(hh - Vec3::Z * 4.0 * MM), at.transform_vector3(Vec3::Z), &[dm]);
    }
    display_cables(kit, &unit, at, dm);
}

fn side_spool(kit: &mut Kit, face: Vec3, spool: &FilamentSpool, color: Vec3, rail: usize) {
    let w = spool.width();
    let len = w + 30.0 * MM;
    let block = Sdf::rounded_box(face + Vec3::new(8.0 * MM, 0.0, 0.0), Vec3::new(16.0 * MM, 20.0 * MM, 40.0 * MM), 2.0 * MM)
        - Sdf::cylinder(face + Vec3::new(2.0 * MM, 0.0, 0.0), face + Vec3::new(17.0 * MM, 0.0, 0.0), 4.05 * MM)
        - Sdf::cylinder(face + Vec3::new(-MM, 0.0, 12.0 * MM), face + Vec3::new(17.0 * MM, 0.0, 12.0 * MM), 2.8 * MM);
    let bm = kit.put(
        0,
        format!("spool block {color:?}"),
        |rng| printed_part("spool_holder", "Spool holder block, printed", &block, color, rng),
        Affine3A::IDENTITY,
        &[rail],
    );
    let p = face + Vec3::new(16.0 * MM, 0.0, 12.0 * MM);
    let sc = kit.button_screw(0, 5.0, 20.0, p, Vec3::NEG_X, &[bm]);
    kit.t_nut(0, 5.0, face + Vec3::Z * 12.0 * MM, Vec3::X, Vec3::Z, &[sc]);
    let rod = LinearShaft::new(8.0, (len / MM).round(), kit.rng);
    let rm = kit.put(
        0,
        format!("{rod:?}"),
        |rng| rod.build(rng),
        Affine3A::from_rotation_translation(Quat::from_rotation_z(-FRAC_PI_2), face + Vec3::X * 2.0 * MM),
        &[bm],
    );
    let axis_y = face.y + 4.0 * MM - 0.5 * spool.hub_bore();
    let center = Vec3::new(face.x + 16.0 * MM + 0.5 * w + 4.0 * MM, axis_y, face.z);
    let spin = kit.a.joint("spool", Joint::revolute("spool", 0, 0, Vec3::X, center, -PI..PI));
    let s = *spool;
    let at = along(center, Vec3::X);
    let sm = kit.put(spin, format!("{spool:?}"), |rng| s.build(rng), at, &[rm]);
    kit.a.collide(sm, vec![hull::transformed(&hull::cylinder(spool.radius(), -0.5 * w, 0.5 * w), at)]);
}

fn enclosure(kit: &mut Kit, fr: &Box3, posts: &[usize], color: Vec3) {
    let (hw, hd, h) = (0.5 * fr.w, 0.5 * fr.d, fr.h);
    let t = 3.0 * MM;
    let tint = *kit.rng.choose(&[Vec3::new(0.93, 0.94, 0.95), Vec3::new(0.6, 0.62, 0.66), Vec3::new(0.9, 0.55, 0.3)]);
    let acrylic = || Material::glass(1.49).tint(tint).roughness(0.02);
    let panel = |w: f32, ph: f32, holes: Vec<Vec2>| LaserPlate {
        shape: PlateShape::Rect { corner: Corner::Fillet(4.0 * MM) },
        w,
        h: ph,
        thickness: t,
        finish: PlateFinish { name: "PMMA 3 mm".into(), face: acrylic(), edge: None },
        cuts: holes.into_iter().map(|c| Cut::clearance(c, 5.0)).collect(),
    };
    let stand = |n: Vec3, center: Vec3| -> Affine3A {
        let x = Vec3::Y.cross(n).normalize();
        Affine3A::from_cols(x.into(), n.into(), Vec3::NEG_Y.into(), center.into())
    };
    let ph = h - 4.0 * MM;
    for (n, center, w, pa, pb) in [
        (Vec3::NEG_X, Vec3::new(-hw, 0.5 * h, 0.0), fr.d, posts[0], posts[3]),
        (Vec3::X, Vec3::new(hw, 0.5 * h, 0.0), fr.d, posts[1], posts[2]),
        (Vec3::NEG_Z, Vec3::new(0.0, 0.5 * h, -hd), fr.w, posts[0], posts[1]),
    ] {
        let off = 0.5 * w - 10.0 * MM;
        let rise = 0.5 * ph - 30.0 * MM;
        let corners: Vec<Vec2> =
            [(-1.0f32, -1.0f32), (1.0, -1.0), (-1.0, 1.0), (1.0, 1.0)].map(|(s, u)| Vec2::new(s * off, u * rise)).into();
        let pl = panel(w, ph, corners.clone());
        let at = stand(n, center);
        let pm = kit.put(0, format!("panel {w:.4} {ph:.4} {tint:?}"), |rng| pl.build(rng), at, &[pa, pb]);
        let x = Vec3::Y.cross(n).normalize();
        for c in corners {
            let face = center + x * c.x + Vec3::Y * c.y;
            let sc = kit.button_screw(0, 5.0, 10.0, face + n * t, -n, &[pm]);
            kit.t_nut(0, 5.0, face, n, Vec3::Y, &[sc]);
        }
    }
    let axis = Vec3::new(-hw, 0.0, hd + t + 1.0 * MM);
    let door = kit.a.joint("door", Joint::revolute("door", 0, 0, Vec3::NEG_Y, axis, 0.0..1.9));
    let dpl = panel(fr.w - 4.0 * MM, ph, Vec::new());
    let door_at = stand(Vec3::Z, Vec3::new(0.0, 0.5 * h, hd + 1.0 * MM));
    let mut hinges = Vec::new();
    for y in [0.2 * h, 0.8 * h] {
        let fixed = Sdf::rounded_box(Vec3::new(-hw + 10.0 * MM, y, hd + 2.0 * MM), Vec3::new(20.0 * MM, 30.0 * MM, 4.0 * MM), 1.5 * MM)
            | Sdf::cylinder(Vec3::new(axis.x, y - 15.0 * MM, axis.z), Vec3::new(axis.x, y, axis.z), 4.0 * MM);
        let hm = kit.small(
            0,
            format!("hinge fixed {y:.4} {color:?}"),
            |rng| printed_part("door_hinge", "Door hinge, frame half, printed", &fixed, color, rng),
            Affine3A::IDENTITY,
            &[posts[3]],
        );
        let p = Vec3::new(-hw + 10.0 * MM, y - 8.0 * MM, hd + 4.0 * MM);
        let sc = kit.button_screw(0, 5.0, 10.0, p, Vec3::NEG_Z, &[hm]);
        kit.t_nut(0, 5.0, p.with_z(hd), Vec3::Z, Vec3::Y, &[sc]);
        hinges.push(hm);
    }
    let dm = kit.put(door, format!("door {:.4} {tint:?}", fr.w), |rng| dpl.build(rng), door_at, &hinges);
    for y in [0.2 * h, 0.8 * h] {
        let moving = Sdf::rounded_box(
            Vec3::new(-hw + 14.0 * MM, y + 8.0 * MM, hd + 1.0 * MM + t + 2.0 * MM),
            Vec3::new(28.0 * MM, 14.0 * MM, 4.0 * MM),
            1.5 * MM,
        ) | Sdf::cylinder(Vec3::new(axis.x, y, axis.z), Vec3::new(axis.x, y + 15.0 * MM, axis.z), 4.0 * MM);
        let hm = kit.small(
            door,
            format!("hinge door {y:.4} {color:?}"),
            |rng| printed_part("door_hinge", "Door hinge, door half, printed", &moving, color, rng),
            Affine3A::IDENTITY,
            &[dm],
        );
        kit.cap_screw(
            door,
            3.0,
            bolt_length(3.0, t + 4.0 * MM),
            Vec3::new(-hw + 18.0 * MM, y + 8.0 * MM, hd + t + 5.0 * MM),
            Vec3::NEG_Z,
            &[hm],
        );
    }
    let mut handle = crate::families::handling::PullHandle::sample(kit.rng);
    handle.centers = 96.0;
    handle.height = 28.0;
    let hd2 = handle.clone();
    let hat =
        Affine3A::from_cols(Vec3::Y.into(), Vec3::Z.into(), Vec3::X.into(), Vec3::new(hw - 30.0 * MM, 0.5 * h, hd + 1.0 * MM + t).into());
    let hm = kit.put(door, format!("{handle:?}"), |rng| hd2.build(rng), hat, &[dm]);
    for s in [-1.0f32, 1.0] {
        kit.cap_screw(
            door,
            handle.thread().d,
            length_into(Metric::of(handle.thread().d), t, 1.5),
            Vec3::new(hw - 30.0 * MM, 0.5 * h + s * 48.0 * MM, hd + 1.0 * MM),
            Vec3::Z,
            &[hm],
        );
    }
}
