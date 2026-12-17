use std::f32::consts::FRAC_PI_2;

use glam::{Affine3A, Quat, Vec2, Vec3};
use rrender_model::Rng;

use super::head::{Belts, Carriage, PrintHead};
use super::parts::{
    bed_leads, bowden, bowden_extruder, closed_belt, display_cables, electronics_box, endstop, gt2_loop, loom, motor_pulley, printed_part,
    psu_wiring, spool_holder, stepper_cable,
};
use super::{Kit, bolt_length};
use crate::Joint;
use crate::assemblies::fasteners;
use crate::assembly::Assembly;
use crate::cabling::Via;
use crate::families::bearings::{LinearBushing, LinearBushingStyle, LinearShaft};
use crate::families::electrical::Stepper;
use crate::families::housings::{CornerBracket, Cut, LaserPlate, PlateFinish, PlateShape, SlotSystem, VSlotProfile};
use crate::families::nuts::KnurledNut;
use crate::families::printing::{
    BuildSheet, DisplayStyle, DisplayUnit, EccentricSpacer, EnclosedPsu, FilamentSpool, HeatedBed, PsuModel, VWheel, WheelStyle,
    plain_wheel_spacer, print_color,
};
use crate::families::screws::length_into;
use crate::families::springs::{CompressionSpring, SpringFinish};
use crate::families::transmission::{
    BellowsCoupling, IdlerPulley, IdlerStyle, JawCoupling, LeadScrew, LeadScrewNut, NutStyle, TimingPulley,
};
use crate::finish;
use crate::mesh::{Corner, along, basis};
use crate::metric::{MM, Metric};
use crate::sdf::Sdf;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Frame {
    VSlot,
    Rods,
}

pub fn bed_slinger(rng: &mut Rng) -> Assembly {
    let frame_kind = if rng.chance(0.6) { Frame::VSlot } else { Frame::Rods };
    let bed_side = *rng.choose(&[180.0, 220.0, 235.0, 235.0, 250.0, 300.0]) * MM;
    let black = rng.chance(0.6);
    let print = print_color(rng);
    let dual_z = frame_kind == Frame::Rods || rng.chance(0.4);
    let name = format!(
        "Bed-slinger 3D printer, {:.0}×{:.0} mm bed, {} frame, {}",
        bed_side / MM,
        bed_side / MM,
        if frame_kind == Frame::VSlot { "V-groove profile" } else { "smooth-rod" },
        if dual_z { "dual Z" } else { "single Z" }
    );
    let mut kit = Kit::new("bed_slinger_printer", name, rng);
    build(&mut kit, frame_kind, bed_side, black, print, dual_z);
    kit.finish()
}

struct Layout {
    kind: Frame,
    black: bool,
    dual_z: bool,
    color: Vec3,
    bed: f32,
    xs: f32,
    depth: f32,
    zu: f32,
    height: f32,
}

fn build(kit: &mut Kit, kind: Frame, bed_side: f32, black: bool, print: (&'static str, Vec3), dual_z: bool) {
    let b = bed_side;
    let lay = Layout {
        kind,
        black,
        dual_z,
        color: print.1,
        bed: b,
        xs: 0.5 * b + 75.0 * MM,
        depth: 1.65 * b + 80.0 * MM,
        zu: -0.12 * b,
        height: b + 230.0 * MM,
    };
    let Layout { xs, depth, zu, .. } = lay;
    let half_d = 0.5 * depth;
    let FrameBars { base, sides, middle, uprights, top_bar, top_y } = frame_bars(kit, &lay);

    let wheel = VWheel::new(if kit.rng.chance(0.85) { WheelStyle::Solid } else { WheelStyle::Xtreme }, kit.rng);
    let mut head_spec = head_spec(kind, wheel, kit.rng);
    let nozzle = head_spec.nozzle();
    let bed = HeatedBed::square(b, kit.rng);
    let sheet = BuildSheet::for_bed(bed.size, kit.rng);
    let gap = 10.0 * MM;
    let plate_y = 56.0 * MM;
    let carriage_t = 4.0 * MM;
    let bed_y = plate_y + carriage_t + gap - bed.bottom();
    let sheet_y = bed_y + bed.top();
    let sheet_top = sheet_y + sheet.thickness();

    let (rail_z, gantry_y0) = match kind {
        Frame::VSlot => (zu + 21.1 * MM + 5.0 * MM + 10.0 * MM, sheet_top + 0.2 * MM - nozzle.y),
        Frame::Rods => (zu + 30.0 * MM, sheet_top + 0.2 * MM - nozzle.y),
    };
    let bed_z = rail_z + nozzle.z;
    let travel_y = 0.5 * b - 5.0 * MM;
    let y_axis = kit.a.joint("y", Joint::prismatic("y", 0, 0, Vec3::Z, -travel_y..travel_y).spread(1.0));
    let bed_frame = Affine3A::from_translation(Vec3::new(0.0, 0.0, bed_z));
    if kind == Frame::Rods {
        y_rods(kit, &lay, plate_y, print.1, &base);
    }
    let bed_first = bed_carriage(kit, y_axis, &lay, &wheel, bed_frame, plate_y, carriage_t, middle.unwrap_or(base[0]), &base);
    place_bed(kit, y_axis, bed_frame, &bed, &sheet, plate_y + carriage_t, gap, bed_first);
    let pulley = TimingPulley::gt2(20, 5.0, kit.rng);
    let idler = smooth_idler(&pulley, kit.rng);
    y_drive(kit, &lay, &pulley, &idler, plate_y, bed_first, &base);

    let z_travel = (b - 10.0 * MM).min(top_y - 60.0 * MM - gantry_y0 - 80.0 * MM).max(0.05);
    let z_axis = kit.a.joint("z", Joint::prismatic("z", 0, 0, Vec3::Y, 0.0..z_travel).spread(1.0).held());
    let (_, x_ends) = gantry(kit, z_axis, &lay, &wheel, gantry_y0, rail_z, &uprights);

    let x_len = 2.0 * xs
        + match kind {
            Frame::VSlot => 2.0 * (10.0 * MM + wheel.seat_distance() + 14.0 * MM),
            Frame::Rods => -40.0 * MM,
        };
    let head_half = 50.0 * MM;
    let x_travel = (0.5 * x_len - head_half - 45.0 * MM).max(0.05);
    let x_axis = kit.a.joint("x", Joint::prismatic("x", z_axis, 0, Vec3::X, -x_travel..x_travel).spread(1.0));
    x_drive(kit, z_axis, &lay, &pulley, &idler, gantry_y0, rail_z, x_len, &x_ends);
    head_spec.print = print;
    let head_at = Affine3A::from_translation(Vec3::new(0.0, gantry_y0, rail_z));
    let (fit, head_first) = super::head::build(&head_spec, kit, x_axis, head_at, &x_ends);

    let box_at = basis(Vec3::Z, Vec3::NEG_X, Vec3::new(-xs - 10.0 * MM, 30.0 * MM, -0.25 * depth));
    let (ebox, entry, across) = electronics_box(kit, 0, box_at, print.1, &[sides[0]]);
    match kind {
        Frame::VSlot => {
            let x_at = basis(Vec3::X, Vec3::Y, Vec3::new(-0.5 * x_len + 52.0 * MM, gantry_y0 + 10.0 * MM, rail_z));
            endstop(kit, z_axis, x_at, true, &x_ends, &[]);
            let y_at = basis(Vec3::Z, Vec3::Y, Vec3::new(10.0 * MM, 40.0 * MM, -half_d + 45.0 * MM));
            let via = [Vec3::new(10.0 * MM, 45.0 * MM, -half_d + 25.0 * MM), Vec3::new(-xs + 25.0 * MM, 45.0 * MM, -half_d + 25.0 * MM)];
            endstop(kit, 0, y_at, true, &[middle.unwrap_or(base[0])], &via);
            let riser_top = gantry_y0 - 45.0 * MM - 14.0 * MM;
            let rz = zu + 23.0 * MM;
            let riser = Sdf::rounded_box(
                Vec3::new(-xs, 0.5 * (40.0 * MM + riser_top), rz),
                Vec3::new(18.0 * MM, riser_top - 40.0 * MM, 16.0 * MM),
                2.0 * MM,
            );
            let rm = kit.put(
                0,
                format!("z endstop riser {riser_top:.4} {}", print.0),
                |rng| printed_part("endstop_mount", "Z endstop riser, printed", &riser, print.1, rng),
                Affine3A::IDENTITY,
                &[sides[0]],
            );
            let p = Vec3::new(-xs, 46.0 * MM, rz + 4.0 * MM);
            let sc = kit.button_screw(0, 5.0, 10.0, p, Vec3::NEG_Y, &[rm]);
            kit.t_nut(0, 5.0, p.with_y(40.0 * MM), Vec3::Y, Vec3::Z, &[sc]);
            endstop(kit, 0, basis(Vec3::Z, Vec3::Y, Vec3::new(-xs, riser_top, rz - 16.0 * MM)), false, &[rm], &[]);
        }
        Frame::Rods => {
            let x_at =
                basis(Vec3::X, Vec3::Y, Vec3::new(-(xs - 52.0 * MM) + 4.0 * MM, gantry_y0 + 0.5 * 45.0 * MM + 11.0 * MM, zu + 8.0 * MM));
            endstop(kit, z_axis, x_at, false, &x_ends, &[]);
        }
    }
    for s in [-1.0f32, 1.0] {
        let hole = box_at.transform_point3(Vec3::new(s * 66.0 * MM, 3.0 * MM, 0.0));
        let sc = kit.button_screw(0, 5.0, 10.0, hole, Vec3::X, &[ebox]);
        kit.t_nut(0, 5.0, hole.with_x(-xs - 10.0 * MM), Vec3::NEG_X, Vec3::Z, &[sc]);
    }
    psu(kit, &lay, uprights[1], print.1);
    display(kit, &lay, base[1], print.1);
    if b <= 235.0 * MM && kit.rng.chance(0.6) {
        let spool = FilamentSpool::with_size(*kit.rng.choose(&[0, 2, 2, 3]), kit.rng);
        let at = Affine3A::from_translation(Vec3::new(0.0, top_y + 10.0 * MM, zu));
        spool_holder(kit, 0, at, &spool, print.1, &[top_bar]);
    }
    if head_spec.extruder.is_none() {
        let face = Vec3::new(-xs - 10.0 * MM, top_y - 70.0 * MM, zu);
        let via = [Vec3::new(-xs - 20.0 * MM, 0.5 * face.y, zu - 30.0 * MM), Vec3::new(-xs - 20.0 * MM, 0.25 * face.y, zu - 30.0 * MM)];
        let (outlet, extruder) = bowden_extruder(kit, face, -1.0, print.1, uprights[0], &via);
        let mid =
            0.5 * (outlet.at + fit.filament.at) + Vec3::new(0.0, 0.25 * (outlet.at.y - fit.filament.at.y).abs() + 40.0 * MM, 30.0 * MM);
        bowden(kit, x_axis, outlet, mid, fit.filament, extruder, head_first);
    }
    let via = [
        Via::at(fit.cable.at + Vec3::new(0.0, 60.0 * MM, -40.0 * MM)).room(Vec3::splat(0.02)),
        Via::at(Vec3::new(-xs + 20.0 * MM, 0.5 * (fit.cable.at.y + 40.0 * MM), zu - 40.0 * MM)).room(Vec3::splat(0.04)),
    ];
    loom(kit, x_axis, &fit, &via, head_first);
    kit.wire_board(ebox, entry, across);
}

struct FrameBars {
    base: Vec<usize>,
    sides: Vec<usize>,
    middle: Option<usize>,
    uprights: Vec<usize>,
    top_bar: usize,
    top_y: f32,
}

fn frame_bars(kit: &mut Kit, lay: &Layout) -> FrameBars {
    let Layout { kind, black, xs, depth, zu, height, .. } = *lay;
    let half_d = 0.5 * depth;
    let prof = |modules: (u32, u32), length: f32| VSlotProfile { modules, length, black };
    let width = 2.0 * xs + 20.0 * MM;
    let mut base = Vec::new();
    for s in [-1.0f32, 1.0] {
        let z = s * (half_d - 10.0 * MM);
        base.push(kit.profile(0, &prof((1, 2), width), Vec3::new(-0.5 * width, 20.0 * MM, z), Vec3::X, Vec3::Y, &[]));
    }
    let rail_len = depth - 40.0 * MM;
    let mut sides = Vec::new();
    for s in [-1.0f32, 1.0] {
        let m = kit.profile(0, &prof((1, 2), rail_len), Vec3::new(s * xs, 20.0 * MM, -0.5 * rail_len), Vec3::Z, Vec3::Y, &[base[0]]);
        sides.push(m);
        for e in [-1.0f32, 1.0] {
            let at = Vec3::new(s * xs, 20.0 * MM, e * half_d);
            kit.button_screw(0, 5.0, 30.0, at, Vec3::Z * -e, &[m, base[if e < 0.0 { 0 } else { 1 }]]);
        }
    }
    let middle = if kind == Frame::VSlot {
        let m = kit.profile(0, &prof((2, 1), rail_len), Vec3::new(0.0, 30.0 * MM, -0.5 * rail_len), Vec3::Z, Vec3::Y, &[base[0], base[1]]);
        for e in [-1.0f32, 1.0] {
            kit.button_screw(0, 5.0, 30.0, Vec3::new(-10.0 * MM, 30.0 * MM, e * half_d), Vec3::Z * -e, &[m]);
        }
        Some(m)
    } else {
        None
    };

    let mut uprights = Vec::new();
    let bracket = CornerBracket::sample_for(SlotSystem::series(20.0).expect("20 mm"), kit.rng);
    for (k, s) in [-1.0f32, 1.0].into_iter().enumerate() {
        let u = kit.profile(0, &prof((1, 2), height), Vec3::new(s * xs, 40.0 * MM, zu), Vec3::Y, Vec3::Z, &[sides[k]]);
        uprights.push(u);
        for e in [-1.0f32, 1.0] {
            let at = basis(Vec3::Z * e, Vec3::Y, Vec3::new(s * xs, 40.0 * MM, zu + e * 20.0 * MM));
            let bm = kit.small(0, format!("{bracket:?}"), |rng| bracket.build(rng), at, &[u]);
            for hole in bracket.holes() {
                let mouth = at.transform_point3(hole.at);
                let axis = at.transform_vector3(hole.axis);
                let sc = kit.button_screw(0, bracket.bolt.d, 10.0, mouth, axis, &[bm]);
                kit.t_nut(
                    0,
                    bracket.bolt.d,
                    mouth + axis * (bracket.thickness() + 0.01 * MM),
                    -axis,
                    if axis.y.abs() > 0.5 { Vec3::Z } else { Vec3::Y },
                    &[sc],
                );
            }
        }
    }
    let top_y = 40.0 * MM + height - 10.0 * MM;
    let top_bar = kit.profile(
        0,
        &prof((1, 1), 2.0 * xs - 20.0 * MM),
        Vec3::new(-xs + 10.0 * MM, top_y, zu),
        Vec3::X,
        Vec3::Y,
        &[uprights[0], uprights[1]],
    );
    for s in [-1.0f32, 1.0] {
        kit.button_screw(0, 5.0, 30.0, Vec3::new(s * (xs + 10.0 * MM), top_y, zu), Vec3::X * -s, &[top_bar]);
    }
    FrameBars { base, sides, middle, uprights, top_bar, top_y }
}

fn smooth_idler(pulley: &TimingPulley, rng: &mut Rng) -> IdlerPulley {
    let finish = ("aluminium", finish::aluminium(rng, crate::finish::Grain::U));
    IdlerPulley { diameter: (pulley.pitch_diameter() / MM - 0.6).round(), width: 8.0, bore: 3.0, style: IdlerStyle::Flanged, finish }
}

fn head_spec(kind: Frame, wheel: VWheel, rng: &mut Rng) -> PrintHead {
    match kind {
        Frame::VSlot => {
            let carriage = Carriage::Wheels { wheel, spread: rng.range(&(20.0..26.0)) * MM };
            PrintHead::new(carriage, Belts::Loop { z: 14.5 * MM, pitch: 12.73 * MM }, rng)
        }
        Frame::Rods => PrintHead::new(Carriage::Rods { spacing: 45.0 * MM }, Belts::Loop { z: 0.0, pitch: 12.73 * MM }, rng),
    }
}

#[allow(clippy::too_many_arguments)]
fn bed_carriage(
    kit: &mut Kit,
    link: usize,
    lay: &Layout,
    wheel: &VWheel,
    at: Affine3A,
    plate_y: f32,
    t: f32,
    rail: usize,
    base: &[usize],
) -> usize {
    let (kind, black) = (lay.kind, lay.black);
    let size = lay.bed - 10.0 * MM;
    let half = 0.5 * size;
    let wz = half - 25.0 * MM;
    let wheel = *wheel;
    let seat = wheel.seat_distance();
    let mut cuts = Vec::new();
    let wheel_x = 20.0 * MM + seat;
    let rod_x = 0.5 * lay.bed - 40.0 * MM;
    match kind {
        Frame::VSlot => {
            for (sx, sz) in [(-1.0f32, -1.0f32), (-1.0, 1.0), (1.0, -1.0), (1.0, 1.0)] {
                cuts.push(if sx < 0.0 {
                    Cut::hole(Vec2::new(sx * wheel_x, -sz * wz), 7.2 * MM)
                } else {
                    Cut::clearance(Vec2::new(sx * wheel_x, -sz * wz), 5.0)
                });
            }
        }
        Frame::Rods => {}
    }
    let face = if black { finish::anodized(kit.rng, Some(Vec3::splat(0.03))) } else { finish::anodized(kit.rng, None) };
    let plate = LaserPlate {
        shape: PlateShape::Rect { corner: Corner::Fillet(6.0 * MM) },
        w: size,
        h: size,
        thickness: t,
        finish: PlateFinish { name: "EN AW-6061, anodized".into(), face, edge: None },
        cuts,
    };
    let after = match kind {
        Frame::VSlot => vec![rail],
        Frame::Rods => vec![base[0], base[1]],
    };
    let pm = kit.put(
        link,
        format!("bed carriage {size:.4} {kind:?}"),
        |rng| plate.build(rng),
        at * Affine3A::from_translation(Vec3::Y * plate_y),
        &after,
    );
    match kind {
        Frame::VSlot => {
            let hw = 0.5 * wheel.width();
            for (sx, sz) in [(-1.0f32, -1.0f32), (-1.0, 1.0), (1.0, -1.0), (1.0, 1.0)] {
                let c = Vec3::new(sx * wheel_x, 30.0 * MM, sz * wz);
                let mut deps = vec![pm];
                let mut y = plate_y;
                if sx < 0.0 {
                    let ecc = EccentricSpacer { length: 6.35 * MM, stainless: true };
                    let e = kit.small(link, format!("{ecc:?}"), |rng| ecc.build(rng), at * along(c.with_y(y), Vec3::NEG_Y), &deps);
                    deps = vec![e];
                    y -= ecc.length;
                }
                let plain = ((y - c.y - hw) / (0.05 * MM)).round() * 0.05 * MM;
                let s = kit.small(
                    link,
                    format!("wheel spacer {plain}"),
                    |rng| plain_wheel_spacer(plain, rng).build(rng),
                    at * along(c.with_y(y), Vec3::NEG_Y),
                    &deps,
                );
                let wm = kit.small(link, format!("{wheel:?}"), |rng| wheel.build(rng), at * Affine3A::from_translation(c), &[s]);
                let len = bolt_length(5.0, t + (plate_y - c.y - hw) + wheel.width());
                let sc = kit.button_screw(link, 5.0, len, at.transform_point3(c.with_y(plate_y + t)), Vec3::NEG_Y, &[wm]);
                kit.lock_nut(link, 5.0, at.transform_point3(c.with_y(c.y - hw)), Vec3::NEG_Y, &[sc]);
            }
        }
        Frame::Rods => {
            let bushing = LinearBushing::for_shaft(8.0, LinearBushingStyle::Lm, kit.rng).expect("LM8UU");
            let (od, len) = bushing.outside();
            let rod_y = plate_y - 0.5 * od - 2.0 * MM;
            for (sx, sz) in [(-1.0f32, -1.0f32), (-1.0, 1.0), (1.0, -1.0), (1.0, 1.0)] {
                let c = Vec3::new(sx * rod_x, rod_y, sz * wz);
                let clamp = Sdf::rounded_box(
                    Vec3::new(c.x, 0.5 * (rod_y + plate_y), c.z),
                    Vec3::new(od + 8.0 * MM, plate_y - rod_y + 0.5 * od, len + 2.0 * MM),
                    2.0 * MM,
                ) - Sdf::cylinder(c - Vec3::Z * (len + 4.0 * MM), c + Vec3::Z * (len + 4.0 * MM), 0.5 * od + 0.1 * MM)
                    - Sdf::cuboid(c + Vec3::new(-0.4 * od, -od, -len), c + Vec3::new(0.4 * od, -0.2 * od, len));
                let cm = kit.small(
                    link,
                    format!("bushing clamp {:.4} {:.4}", rod_y, plate_y),
                    |rng| printed_part("bushing_clamp", "LM8UU clamp, printed", &clamp, Vec3::splat(0.03), rng),
                    at,
                    &[pm],
                );
                kit.small(
                    link,
                    format!("{bushing:?}"),
                    |rng| bushing.build(rng),
                    at * Affine3A::from_translation(c) * Affine3A::from_rotation_x(FRAC_PI_2),
                    &[cm],
                );
                for dx in [-1.0f32, 1.0] {
                    kit.cap_screw(
                        link,
                        3.0,
                        12.0,
                        at.transform_point3(Vec3::new(c.x + dx * (0.5 * od + 1.5 * MM), plate_y + t, c.z)),
                        Vec3::NEG_Y,
                        &[cm],
                    );
                }
            }
        }
    }
    let clamp = Sdf::rounded_box(Vec3::new(0.0, plate_y - 4.5 * MM, 0.0), Vec3::new(14.0 * MM, 9.0 * MM, 28.0 * MM), 1.5 * MM)
        - Sdf::cuboid(Vec3::new(-3.4 * MM, plate_y - 3.0 * MM, -15.0 * MM), Vec3::new(3.4 * MM, plate_y - 0.6 * MM, 15.0 * MM));
    let cm = kit.small(
        link,
        format!("y belt clamp {plate_y:.4}"),
        |rng| printed_part("printed_belt_clamp", "Y belt clamp, printed", &clamp, Vec3::splat(0.03), rng),
        at,
        &[pm],
    );
    for dz in [-9.0 * MM, 9.0 * MM] {
        kit.cap_screw(link, 3.0, 12.0, at.transform_point3(Vec3::new(0.0, plate_y + t, dz)), Vec3::NEG_Y, &[cm]);
    }
    pm
}

fn y_rods(kit: &mut Kit, lay: &Layout, plate_y: f32, color: Vec3, base: &[usize]) {
    let half_d = 0.5 * lay.depth;
    let (od, _) = LinearBushing::for_shaft(8.0, LinearBushingStyle::Lm, kit.rng).expect("LM8UU").outside();
    let (rod_x, rod_y) = (0.5 * lay.bed - 40.0 * MM, plate_y - 0.5 * od - 2.0 * MM);
    let (depth, slot_y) = (16.0 * MM, 30.0 * MM);
    let rod = LinearShaft::new(8.0, ((lay.depth + 2.0 * depth - 4.0 * MM) / MM).round(), kit.rng);
    let rod_len = rod.length * MM;
    for sx in [-1.0f32, 1.0] {
        let x = sx * rod_x;
        let mut holders = Vec::new();
        for (k, sz) in [-1.0f32, 1.0].into_iter().enumerate() {
            let z = sz * (half_d + 0.5 * depth);
            let holder = Sdf::rounded_box(
                Vec3::new(x, 0.5 * (slot_y - 10.0 * MM + rod_y + 7.0 * MM), z),
                Vec3::new(22.0 * MM, rod_y + 7.0 * MM - slot_y + 10.0 * MM, depth),
                2.0 * MM,
            ) - Sdf::cylinder(Vec3::new(x, rod_y, z - depth), Vec3::new(x, rod_y, z + depth), 4.05 * MM);
            let hm = kit.small(
                0,
                format!("y rod holder {x:.4} {z:.4} {rod_y:.4}"),
                |rng| printed_part("rod_holder", "Y rod holder, printed", &holder, color, rng),
                Affine3A::IDENTITY,
                &[base[k]],
            );
            let face = Vec3::new(x, slot_y, sz * half_d);
            let sc = kit.button_screw(0, 5.0, 20.0, face + Vec3::Z * sz * depth, Vec3::Z * -sz, &[hm]);
            kit.t_nut(0, 5.0, face, Vec3::Z * sz, Vec3::X, &[sc]);
            holders.push(hm);
        }
        let r = rod.clone();
        kit.put(
            0,
            format!("{rod:?}"),
            |rng| r.build(rng),
            Affine3A::from_translation(Vec3::new(x, rod_y, -0.5 * rod_len)) * Affine3A::from_rotation_x(FRAC_PI_2),
            &holders,
        );
    }
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn place_bed(
    kit: &mut Kit,
    link: usize,
    at: Affine3A,
    bed: &HeatedBed,
    sheet: &BuildSheet,
    plate_top: f32,
    gap: f32,
    carriage: usize,
) -> usize {
    let bed_y = plate_top + gap - bed.bottom();
    let d = bed.screw_d / MM;
    let springs = kit.rng.chance(0.75);
    let spring = CompressionSpring::new(1.0, 8.0, gap / MM, SpringFinish::Bright);
    let spacer = gap + bed.bottom();
    let mut supports = Vec::new();
    for h in bed.holes() {
        let c = Vec3::new(h.x, plate_top, h.y);
        let m = match (springs, &spring) {
            (true, Some(sp)) => {
                let sp = sp.clone();
                kit.small(link, format!("{sp:?}"), |rng| sp.build(rng), at * Affine3A::from_translation(c), &[carriage])
            }
            _ => kit.small(
                link,
                format!("wheel spacer {spacer}"),
                |rng| plain_wheel_spacer(spacer, rng).build(rng),
                at * Affine3A::from_translation(c),
                &[carriage],
            ),
        };
        supports.push(m);
    }
    let b = *bed;
    let bed_at = at * Affine3A::from_translation(Vec3::Y * bed_y);
    let bm = kit.put(link, format!("{bed:?}"), |rng| b.build(rng), bed_at, &supports);
    bed_leads(kit, link, bed, bed_at, bm);
    let knob = KnurledNut { size: Metric::of(d), high: false, coating: crate::families::screws::Coating::Zinc };
    for h in bed.holes() {
        let top = bed_y + bed.thickness;
        let screw = crate::families::screws::CountersunkSocketScrew { size: Metric::of(d), length: 0.0, coating: kit.fasteners.coating };
        let head = screw.head_height();
        let len = bolt_length(d, bed.thickness + gap + 4.0 * MM + bed.bottom().abs());
        let s = kit.countersunk_screw(link, d, len.max(20.0), at.transform_point3(Vec3::new(h.x, top - head, h.y)), Vec3::NEG_Y, &[bm]);
        let k = knob.clone();
        kit.small(link, format!("{knob:?}"), |rng| k.build(rng), at * along(Vec3::new(h.x, plate_top - 4.0 * MM, h.y), Vec3::NEG_Y), &[s]);
    }
    let sh = *sheet;
    kit.put(link, format!("{sheet:?}"), |rng| sh.build(rng), at * Affine3A::from_translation(Vec3::Y * (bed_y + bed.top())), &[bm])
}

fn y_drive(kit: &mut Kit, lay: &Layout, pulley: &TimingPulley, idler: &IdlerPulley, plate_y: f32, carriage: usize, base: &[usize]) {
    let half_d = 0.5 * lay.depth;
    let axis_y = plate_y - 1.0 * MM - 0.5 * pulley.pitch_diameter() - 1.0 * MM;
    let z_r = -half_d - 18.0 * MM;
    let z_f = half_d + 14.0 * MM;
    let mut motor = Stepper::nema(17, kit.rng);
    motor.connector = true;
    motor.dual = false;
    let color = Vec3::splat(0.03);
    let face_x = -14.0 * MM;
    let motor_at = basis(Vec3::X, Vec3::Y, Vec3::new(face_x, axis_y, z_r));
    let mount =
        Sdf::rounded_box(
            Vec3::new(face_x - 2.5 * MM, axis_y, 0.5 * (z_r - 24.0 * MM - half_d)),
            Vec3::new(5.0 * MM, 46.0 * MM, -half_d - z_r + 24.0 * MM),
            2.0 * MM,
        ) | Sdf::rounded_box(Vec3::new(5.0 * MM, 20.0 * MM, -half_d - 2.5 * MM), Vec3::new(50.0 * MM, 40.0 * MM, 5.0 * MM), 2.0 * MM);
    let mount = mount - Sdf::cylinder(Vec3::new(face_x - 6.0 * MM, axis_y, z_r), Vec3::new(face_x + MM, axis_y, z_r), 11.5 * MM);
    let mm = kit.put(
        0,
        format!("y motor mount {:.4}", lay.depth),
        |rng| printed_part("motor_mount", "Y motor mount, printed", &mount, color, rng),
        Affine3A::IDENTITY,
        &[base[0]],
    );
    {
        let y = 30.0 * MM;
        let at = Vec3::new(5.0 * MM, y, -half_d - 5.0 * MM);
        let s = kit.button_screw(0, 5.0, 10.0, at, Vec3::Z, &[mm]);
        kit.t_nut(0, 5.0, at.with_z(-half_d), Vec3::NEG_Z, Vec3::X, &[s]);
    }
    let motor_m = kit.boxed(
        0,
        format!("stepper {motor:?}"),
        |rng| motor.build(rng),
        motor_at * Affine3A::from_translation(Vec3::X * -5.0 * MM),
        &[mm],
    );
    for h in motor.holes().into_iter().step_by(2) {
        kit.cap_screw(0, 3.0, 8.0, motor_at.transform_point3(h), Vec3::NEG_X, &[motor_m]);
    }
    let (pm, _) = motor_pulley(kit, 0, motor_at * Affine3A::from_translation(Vec3::X * -5.0 * MM), pulley, 19.0 * MM, &[motor_m]);
    let z_f = z_r + gt2_loop(pulley, z_f - z_r);
    let cheeks = Sdf::union_all([-1.0f32, 1.0].map(|s| {
        Sdf::rounded_box(
            Vec3::new(s * 8.0 * MM, axis_y - 4.0 * MM, 0.5 * (half_d + z_f + 10.0 * MM)),
            Vec3::new(4.0 * MM, 30.0 * MM, z_f + 10.0 * MM - half_d),
            1.5 * MM,
        )
    })) | Sdf::rounded_box(Vec3::new(0.0, 20.0 * MM, half_d + 2.5 * MM), Vec3::new(40.0 * MM, 40.0 * MM, 5.0 * MM), 2.0 * MM);
    let cheeks = cheeks - Sdf::cylinder(Vec3::new(-12.0 * MM, axis_y, z_f), Vec3::new(12.0 * MM, axis_y, z_f), 1.7 * MM);
    let im = kit.small(
        0,
        format!("y idler mount {:.4}", lay.depth),
        |rng| printed_part("idler_mount", "Y idler mount, printed", &cheeks, color, rng),
        Affine3A::IDENTITY,
        &[base[1]],
    );
    {
        let x = 14.0 * MM;
        let at = Vec3::new(x, 30.0 * MM, half_d + 5.0 * MM);
        let s = kit.button_screw(0, 5.0, 10.0, at, Vec3::NEG_Z, &[im]);
        kit.t_nut(0, 5.0, at.with_z(half_d), Vec3::Z, Vec3::X, &[s]);
    }
    let idler_at = Affine3A::from_translation(Vec3::new(-0.5 * idler.width * MM, axis_y, z_f)) * Affine3A::from_rotation_z(-FRAC_PI_2);
    let i2 = idler.clone();
    let idm = kit.small(0, format!("{idler:?}"), |rng| i2.build(rng), idler_at, &[im]);
    let ax = kit.cap_screw(0, 3.0, bolt_length(3.0, 20.0 * MM), Vec3::new(10.0 * MM, axis_y, z_f), Vec3::NEG_X, &[idm]);
    kit.lock_nut(0, 3.0, Vec3::new(-10.0 * MM, axis_y, z_f), Vec3::NEG_X, &[ax]);
    let belt_at = basis(Vec3::Z, Vec3::Y, Vec3::new(0.0, axis_y, 0.0));
    closed_belt(kit, 0, pulley, belt_at, &[Vec2::new(z_r, 0.0), Vec2::new(z_f, 0.0)], &[pm, idm, carriage]);
    stepper_cable(kit, 0, motor_at, &motor, &[Vec3::new(-lay.xs + 30.0 * MM, 25.0 * MM, -half_d + 30.0 * MM)], motor_m);
}

fn gantry(kit: &mut Kit, link: usize, lay: &Layout, wheel: &VWheel, y0: f32, rail_z: f32, uprights: &[usize]) -> (usize, Vec<usize>) {
    let Layout { kind, black, color, .. } = *lay;
    let xs = lay.xs;
    let zu = lay.zu;
    let mut plates = Vec::new();
    let mut nut_seats = Vec::new();
    match kind {
        Frame::VSlot => {
            let wheel = *wheel;
            let seat = wheel.seat_distance();
            let hw = 0.5 * wheel.width();
            let spacer = 6.35 * MM;
            let zb = zu + 10.0 * MM + hw + spacer;
            let t = 5.0 * MM;
            let half_w = 10.0 * MM + seat + 14.0 * MM;
            for (k, s) in [-1.0f32, 1.0].into_iter().enumerate() {
                let xc = s * xs;
                let wheels = [
                    Vec3::new(xc + s * (10.0 * MM + seat), y0 + 30.0 * MM, zu + 10.0 * MM),
                    Vec3::new(xc + s * (10.0 * MM + seat), y0 - 30.0 * MM, zu + 10.0 * MM),
                    Vec3::new(xc - s * (10.0 * MM + seat), y0, zu + 10.0 * MM),
                ];
                let cuts: Vec<Cut> = wheels
                    .iter()
                    .enumerate()
                    .map(|(j, w)| {
                        let p = Vec2::new(w.x - xc, -(w.y - y0));
                        if j == 2 { Cut::hole(p, 7.2 * MM) } else { Cut::clearance(p, 5.0) }
                    })
                    .chain([Cut::clearance(Vec2::new(-s * 4.0 * MM, 0.0), 5.0)])
                    .collect();
                let face = if black { finish::anodized(kit.rng, Some(Vec3::splat(0.03))) } else { finish::anodized(kit.rng, None) };
                let plate = LaserPlate {
                    shape: PlateShape::Rect { corner: Corner::Fillet(5.0 * MM) },
                    w: 2.0 * half_w,
                    h: 90.0 * MM,
                    thickness: t,
                    finish: PlateFinish { name: "EN AW-6061, anodized".into(), face, edge: None },
                    cuts,
                };
                let plate_at = Affine3A::from_cols(Vec3::X.into(), Vec3::Z.into(), Vec3::NEG_Y.into(), Vec3::new(xc, y0, zb).into());
                let pm = kit.put(link, format!("z plate {s} {black}"), |rng| plate.build(rng), plate_at, &[uprights[k]]);
                plates.push(pm);
                for (j, w) in wheels.iter().enumerate() {
                    let mut deps = vec![pm];
                    if j == 2 {
                        let ecc = EccentricSpacer { length: spacer, stainless: true };
                        deps = vec![kit.small(link, format!("{ecc:?}"), |rng| ecc.build(rng), along(w.with_z(zb), Vec3::NEG_Z), &deps)];
                    } else {
                        let at = along(w.with_z(zb), Vec3::NEG_Z);
                        deps = vec![kit.small(
                            link,
                            format!("wheel spacer {spacer}"),
                            |rng| plain_wheel_spacer(spacer, rng).build(rng),
                            at,
                            &deps,
                        )];
                    }
                    let wm = kit.small(link, format!("{wheel:?}"), |rng| wheel.build(rng), along(*w, Vec3::Z), &deps);
                    let len = bolt_length(5.0, t + spacer + wheel.width());
                    let sc = kit.button_screw(link, 5.0, len, w.with_z(zb + t), Vec3::NEG_Z, &[wm]);
                    kit.lock_nut(link, 5.0, w.with_z(w.z - hw), Vec3::NEG_Z, &[sc]);
                }
                nut_seats.push((pm, Vec3::new(xc - s * 35.0 * MM, y0 + 22.0 * MM, zu), zb));
            }
            let len = 2.0 * (xs + half_w);
            let rail = kit.profile(
                link,
                &VSlotProfile { modules: (1, 1), length: len, black },
                Vec3::new(-0.5 * len, y0, rail_z),
                Vec3::X,
                Vec3::Y,
                &plates,
            );
            for s in [-1.0f32, 1.0] {
                let x = s * (xs + 4.0 * MM);
                let sc = kit.countersunk_screw(link, 5.0, 12.0, Vec3::new(x, y0, zb), Vec3::Z, &[rail]);
                kit.t_nut(link, 5.0, Vec3::new(x, y0, rail_z - 10.0 * MM), Vec3::NEG_Z, Vec3::X, &[sc]);
            }
            plates.push(rail);
            lead_screws(kit, link, lay, &nut_seats, uprights, &[rail]);
            (plates[0], vec![rail])
        }
        Frame::Rods => {
            let bushing = LinearBushing::for_shaft(8.0, LinearBushingStyle::Lm, kit.rng).expect("LM8UU");
            let (od, blen) = bushing.outside();
            let spacing = 45.0 * MM;
            let mut ends = Vec::new();
            for (k, s) in [-1.0f32, 1.0].into_iter().enumerate() {
                let xr = s * (xs - 32.0 * MM);
                let xn = s * (xs - 52.0 * MM);
                let block = Sdf::rounded_box(
                    Vec3::new(0.5 * (xr + xn), y0, 0.5 * (zu - 12.0 * MM + rail_z + 10.0 * MM)),
                    Vec3::new((xr - xn).abs() + 26.0 * MM, spacing + 22.0 * MM, rail_z - zu + 22.0 * MM),
                    3.0 * MM,
                );
                let rod_hole = Sdf::cylinder(Vec3::new(xr, y0 - 50.0 * MM, zu), Vec3::new(xr, y0 + 50.0 * MM, zu), 0.5 * od + 0.1 * MM);
                let screw_hole = Sdf::cylinder(Vec3::new(xn, y0 - 50.0 * MM, zu), Vec3::new(xn, y0 + 50.0 * MM, zu), 6.0 * MM);
                let x_rods = Sdf::union_all([-1.0f32, 1.0].map(|v| {
                    Sdf::cylinder(
                        Vec3::new(xn - s * 15.0 * MM, y0 + v * 0.5 * spacing, rail_z),
                        Vec3::new(xn + s * 40.0 * MM, y0 + v * 0.5 * spacing, rail_z),
                        4.0 * MM,
                    )
                }));
                let belt = Sdf::cuboid(
                    Vec3::new(xn - 14.0 * MM, y0 - 12.0 * MM, rail_z - 6.0 * MM),
                    Vec3::new(xn + 14.0 * MM, y0 + 12.0 * MM, rail_z + 6.0 * MM),
                );
                let sdf = block - rod_hole - screw_hole - x_rods - belt;
                let em = kit.put(
                    link,
                    format!("x end {s} {:.4} {:.4}", y0, rail_z),
                    |rng| {
                        printed_part(
                            "x_end",
                            if s < 0.0 { "X end, motor side, printed" } else { "X end, idler side, printed" },
                            &sdf,
                            color,
                            rng,
                        )
                    },
                    Affine3A::IDENTITY,
                    &[uprights[k]],
                );
                for v in [-1.0f32, 1.0] {
                    kit.small(
                        link,
                        format!("{bushing:?}"),
                        |rng| bushing.build(rng),
                        Affine3A::from_translation(Vec3::new(xr, y0 + v * (0.5 * blen + 1.0 * MM), zu)),
                        &[em],
                    );
                }
                ends.push(em);
                nut_seats.push((em, Vec3::new(xn, y0 + 0.5 * spacing + 11.0 * MM, zu), 0.0));
            }
            let len = 2.0 * (xs - 52.0 * MM) + 2.0 * 30.0 * MM;
            let mut rods = Vec::new();
            for v in [-1.0f32, 1.0] {
                let rod = LinearShaft::new(8.0, len / MM, kit.rng);
                let r2 = rod.clone();
                rods.push(kit.put(
                    link,
                    format!("{rod:?}"),
                    |rng| r2.build(rng),
                    Affine3A::from_rotation_translation(
                        Quat::from_rotation_z(-FRAC_PI_2),
                        Vec3::new(-0.5 * len, y0 + v * 0.5 * spacing, rail_z),
                    ),
                    &ends,
                ));
            }
            lead_screws(kit, link, lay, &nut_seats, uprights, &rods);
            (ends[0], rods)
        }
    }
}

fn lead_screws(kit: &mut Kit, link: usize, lay: &Layout, seats: &[(usize, Vec3, f32)], uprights: &[usize], after: &[usize]) {
    let Layout { kind, dual_z, color, .. } = *lay;
    let xs = lay.xs;
    let top = 40.0 * MM + lay.height - 20.0 * MM;
    let mut motor = Stepper::nema(17, kit.rng);
    motor.length = 34.0 * MM;
    motor.connector = true;
    motor.dual = false;
    let coupling_kind = usize::from(kit.rng.chance(0.3));
    let bellows = BellowsCoupling::with_bores(5.0, 8.0, kit.rng).expect("5–8 mm bellows coupling");
    let jaw = JawCoupling::with_bores(5.0, 8.0, kit.rng).expect("5–8 mm jaw coupling");
    let screw_spec = LeadScrew::new(8.0, 2.0, 4, 300.0, kit.rng);
    let mut nut = LeadScrewNut::for_screw(&screw_spec, kit.rng);
    nut.style = NutStyle::Flanged;
    nut.holes = 4;
    for (k, &(host, seat, zb)) in seats.iter().enumerate() {
        if k == 1 && !dual_z {
            continue;
        }
        let s = if k == 0 { -1.0f32 } else { 1.0 };
        let axis = Vec3::new(seat.x, 0.0, lay.zu);
        let plate_y = 40.0 * MM;
        let mount = Sdf::rounded_box(
            Vec3::new(0.5 * (s * (xs + 10.0 * MM) + axis.x + s * -24.0 * MM), plate_y + 2.5 * MM, axis.z),
            Vec3::new((xs + 10.0 * MM - axis.x.abs() + 24.0 * MM).abs(), 5.0 * MM, 48.0 * MM),
            2.0 * MM,
        ) - Sdf::cylinder(axis.with_y(plate_y - MM), axis.with_y(plate_y + 6.0 * MM), 11.5 * MM);
        let mm = kit.put(
            0,
            format!("z motor mount {s} {:.4}", axis.x),
            |rng| printed_part("motor_mount", "Z motor mount, printed", &mount, color, rng),
            Affine3A::IDENTITY,
            &[uprights[k]],
        );
        let at = Vec3::new(s * xs, plate_y + 5.0 * MM, axis.z);
        let sc = kit.button_screw(0, 5.0, 10.0, at, Vec3::NEG_Y, &[mm]);
        kit.t_nut(0, 5.0, at.with_y(plate_y), Vec3::Y, Vec3::Z, &[sc]);
        let motor_at = basis(Vec3::Y, Vec3::X * -s, axis.with_y(plate_y));
        let mo = motor;
        let mot = kit.boxed(0, format!("stepper {motor:?}"), |rng| mo.build(rng), motor_at, &[mm]);
        for h in motor.holes() {
            kit.cap_screw(0, 3.0, 10.0, motor_at.transform_point3(h) + Vec3::Y * 5.0 * MM, Vec3::NEG_Y, &[mot]);
        }
        let c_y = plate_y + 6.0 * MM;
        let (cm, c_len, insertion) = if coupling_kind == 0 {
            let c = bellows;
            let (l, ins) = (c.length(), c.insertion());
            let c2 = c;
            (kit.boxed(0, format!("{c:?}"), |rng| c2.build(rng), Affine3A::from_translation(axis.with_y(c_y)), &[mot]), l, ins)
        } else {
            let c = jaw;
            let (l, ins) = (c.length(), c.insertion());
            let c2 = c;
            let at = Affine3A::from_translation(axis.with_y(c_y));
            let cm = kit.boxed(0, format!("{c:?}"), |rng| c2.build(rng), at, &[mot]);
            let [lower, upper] = c.set_screw_seats();
            if let Some(seat) = lower {
                let (screw, local) = kit.set_screw(&seat);
                fasteners::place(&mut kit.a, 0, screw, at * local, &[cm]);
            }
            if let Some(seat) = upper {
                let (screw, local) = kit.set_screw(&seat);
                fasteners::place_on_member(&mut kit.a, (cm, 1), screw, at * local, &[cm]);
            }
            (cm, l, ins)
        };
        let screw_y = c_y + c_len - insertion;
        let mut screw = screw_spec;
        screw.length = ((top - screw_y - 10.0 * MM) / MM).round();
        screw.ends = None;
        let sc2 = screw;
        let lead = kit.put(0, format!("{screw:?}"), |rng| sc2.build(rng), Affine3A::from_translation(axis.with_y(screw_y)), &[cm]);
        let bracket_y = seat.y;
        let n = nut;
        let mut deps = vec![host];
        deps.extend_from_slice(after);
        let nut_after = if kind == Frame::VSlot {
            let reach = Sdf::rounded_box(
                Vec3::new(0.5 * (axis.x + seat.x + s * 22.0 * MM), bracket_y - 4.0 * MM, 0.5 * (axis.z - 14.0 * MM + zb)),
                Vec3::new(30.0 * MM, 8.0 * MM, zb - axis.z + 14.0 * MM),
                2.0 * MM,
            ) - Sdf::cylinder(axis.with_y(bracket_y - 10.0 * MM), axis.with_y(bracket_y + MM), 5.5 * MM);
            let bm = kit.small(
                link,
                format!("nut bracket {s} {:.4} {:.4}", bracket_y, zb),
                |rng| printed_part("nut_bracket", "Lead nut bracket, printed", &reach, color, rng),
                Affine3A::IDENTITY,
                &deps,
            );
            kit.cap_screw(link, 3.0, 12.0, Vec3::new(seat.x + s * 16.0 * MM, bracket_y - 4.0 * MM, zb), Vec3::Z, &[bm]);
            bm
        } else {
            host
        };
        let nm = kit.small(
            link,
            format!("{nut:?}"),
            |rng| n.build(rng),
            Affine3A::from_rotation_translation(Quat::from_rotation_x(std::f32::consts::PI), axis.with_y(bracket_y)),
            &[nut_after, lead],
        );
        if let Some((_, _, centers)) = nut.bolt_holes() {
            for c in centers.into_iter().step_by(2) {
                kit.cap_screw(
                    link,
                    3.0,
                    10.0,
                    axis.with_y(bracket_y + nut.flange().map_or(3.5 * MM, |f| f.1)) + Vec3::new(c.x, 0.0, -c.y),
                    Vec3::NEG_Y,
                    &[nm],
                );
            }
        }
        stepper_cable(kit, 0, motor_at, &motor, &[Vec3::new(-xs + 30.0 * MM, 15.0 * MM, lay.zu - 30.0 * MM)], mot);
        if kind == Frame::Rods {
            let xr = s * (xs - 32.0 * MM);
            let rod_len = top - plate_y - 10.0 * MM;
            let rod = LinearShaft::new(8.0, (rod_len / MM).round(), kit.rng);
            let r2 = rod.clone();
            kit.put(
                0,
                format!("{rod:?}"),
                |rng| r2.build(rng),
                Affine3A::from_translation(Vec3::new(xr, plate_y + 5.0 * MM, lay.zu)),
                &[mm],
            );
            let holder = Sdf::rounded_box(
                Vec3::new(0.5 * (xr + s * (xs - 10.0 * MM)), top - 5.0 * MM, lay.zu),
                Vec3::new(30.0 * MM, 10.0 * MM, 20.0 * MM),
                2.0 * MM,
            ) - Sdf::cylinder(Vec3::new(xr, top - 12.0 * MM, lay.zu), Vec3::new(xr, top + MM, lay.zu), 4.05 * MM);
            let hm = kit.small(
                0,
                format!("z rod holder {s} {top:.4}"),
                |rng| printed_part("rod_holder", "Z rod holder, printed", &holder, color, rng),
                Affine3A::IDENTITY,
                &[uprights[k]],
            );
            let at = Vec3::new(s * (xs - 10.0 * MM) - s * 6.0 * MM, top - 5.0 * MM, lay.zu);
            let sc = kit.button_screw(0, 5.0, 10.0, at.with_x(s * (xs - 10.0 * MM) - s * 10.0 * MM), Vec3::X * s, &[hm]);
            kit.t_nut(0, 5.0, at.with_x(s * (xs - 10.0 * MM)), Vec3::X * -s, Vec3::Y, &[sc]);
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn x_drive(
    kit: &mut Kit,
    link: usize,
    lay: &Layout,
    pulley: &TimingPulley,
    idler: &IdlerPulley,
    y0: f32,
    rail_z: f32,
    x_len: f32,
    x_ends: &[usize],
) {
    let kind = lay.kind;
    let belt_z = match kind {
        Frame::VSlot => rail_z + 14.5 * MM,
        Frame::Rods => rail_z,
    };
    let x_m = -0.5 * x_len + 22.0 * MM;
    let x_i = 0.5 * x_len - 18.0 * MM;
    let x_i = x_m + gt2_loop(pulley, x_i - x_m);
    let mut motor = Stepper::nema(17, kit.rng);
    motor.length = 40.0 * MM;
    motor.connector = true;
    motor.dual = false;
    let face_z = belt_z + 14.0 * MM;
    let motor_at = basis(Vec3::NEG_Z, Vec3::Y, Vec3::new(x_m, y0, face_z));
    let color = Vec3::splat(0.03);
    let mount = Sdf::rounded_box(Vec3::new(x_m, y0, face_z - 2.5 * MM), Vec3::new(44.0 * MM, 44.0 * MM, 5.0 * MM), 2.0 * MM)
        | Sdf::rounded_box(
            Vec3::new(x_m - 10.0 * MM, y0 + 16.0 * MM, 0.5 * (rail_z - 10.0 * MM + face_z)),
            Vec3::new(24.0 * MM, 10.0 * MM, face_z - rail_z + 10.0 * MM),
            2.0 * MM,
        );
    let mount = mount - Sdf::cylinder(Vec3::new(x_m, y0, face_z - 6.0 * MM), Vec3::new(x_m, y0, face_z + MM), 11.5 * MM);
    let mm = kit.put(
        link,
        format!("x motor mount {:.4} {:.4}", x_m, face_z),
        |rng| printed_part("motor_mount", "X motor mount, printed", &mount, color, rng),
        Affine3A::IDENTITY,
        x_ends,
    );
    let mo = motor;
    let mot = kit.boxed(link, format!("stepper {motor:?}"), |rng| mo.build(rng), motor_at, &[mm]);
    for h in motor.holes().into_iter().step_by(2) {
        kit.cap_screw(link, 3.0, 10.0, motor_at.transform_point3(h) + Vec3::NEG_Z * 5.0 * MM, Vec3::Z, &[mot]);
    }
    let (pm, _) = motor_pulley(kit, link, motor_at, pulley, face_z - belt_z, &[mot]);
    let block = Sdf::rounded_box(Vec3::new(x_i + 2.0 * MM, y0 + 4.0 * MM, belt_z), Vec3::new(30.0 * MM, 36.0 * MM, 20.0 * MM), 2.0 * MM)
        - Sdf::cuboid(
            Vec3::new(x_i - 13.0 * MM, y0 - 10.0 * MM, belt_z - 4.5 * MM),
            Vec3::new(x_i + 10.0 * MM, y0 + 10.0 * MM, belt_z + 4.5 * MM),
        )
        - Sdf::cylinder(Vec3::new(x_i, y0, belt_z - 12.0 * MM), Vec3::new(x_i, y0, belt_z + 12.0 * MM), 1.7 * MM);
    let block = if kind == Frame::VSlot {
        block
            - Sdf::cuboid(
                Vec3::new(x_i - 20.0 * MM, y0 - 10.5 * MM, rail_z - 10.5 * MM),
                Vec3::new(x_i + 20.0 * MM, y0 + 10.5 * MM, rail_z + 10.5 * MM),
            )
    } else {
        block
    };
    let im = kit.small(
        link,
        format!("x idler block {x_i:.4} {belt_z:.4}"),
        |rng| printed_part("idler_mount", "X idler block, printed", &block, color, rng),
        Affine3A::IDENTITY,
        x_ends,
    );
    let idler_at = Affine3A::from_translation(Vec3::new(x_i, y0, belt_z - 0.5 * idler.width * MM)) * Affine3A::from_rotation_x(FRAC_PI_2);
    let i2 = idler.clone();
    let idm = kit.small(link, format!("{idler:?}"), |rng| i2.build(rng), idler_at, &[im]);
    let ax = kit.cap_screw(link, 3.0, bolt_length(3.0, 20.0 * MM), Vec3::new(x_i, y0, belt_z + 10.0 * MM), Vec3::NEG_Z, &[idm]);
    kit.lock_nut(link, 3.0, Vec3::new(x_i, y0, belt_z - 10.0 * MM), Vec3::NEG_Z, &[ax]);
    let belt_at = Affine3A::from_translation(Vec3::new(0.0, y0, belt_z));
    closed_belt(kit, link, pulley, belt_at, &[Vec2::new(x_m, 0.0), Vec2::new(x_i, 0.0)], &[pm, idm]);
    stepper_cable(kit, link, motor_at, &motor, &[Vec3::new(-lay.xs + 25.0 * MM, y0 - 40.0 * MM, lay.zu + 20.0 * MM)], mot);
}

fn psu(kit: &mut Kit, lay: &Layout, upright: usize, color: Vec3) {
    let psu =
        EnclosedPsu { model: *kit.rng.choose(&[PsuModel::W350, PsuModel::W350, PsuModel::W150]), cover: kit.rng.chance(0.6), volts: 24 };
    let s = psu.size();
    let x0 = lay.xs + 10.0 * MM + 1.0 * MM;
    let y_mid = 60.0 * MM + 0.5 * s.x;
    let at = basis(Vec3::Y, Vec3::X, Vec3::new(x0, y_mid, lay.zu));
    let p = psu;
    let pm = kit.boxed(0, format!("{psu:?}"), |rng| p.build(rng), at, &[upright]);
    psu_wiring(kit, &psu, at, pm);
    for e in [-1.0f32, 1.0] {
        let y = y_mid + e * (0.5 * s.x + 4.0 * MM);
        let clamp =
            Sdf::rounded_box(Vec3::new(x0 + 0.5 * (s.y + 3.0 * MM), y, lay.zu), Vec3::new(s.y + 3.0 * MM, 8.0 * MM, 30.0 * MM), 1.5 * MM)
                | Sdf::rounded_box(
                    Vec3::new(x0 + s.y + 1.5 * MM, y - e * 6.0 * MM, lay.zu),
                    Vec3::new(3.0 * MM, 12.0 * MM, 30.0 * MM),
                    1.0 * MM,
                );
        let clamp = clamp
            - Sdf::cylinder(Vec3::new(x0 - MM, y, lay.zu + 10.0 * MM), Vec3::new(x0 + s.y + 4.0 * MM, y, lay.zu + 10.0 * MM), 2.8 * MM);
        let cm = kit.small(
            0,
            format!("psu clamp {e} {y:.4}"),
            |rng| printed_part("psu_clamp", "PSU clamp, printed", &clamp, color, rng),
            Affine3A::IDENTITY,
            &[pm],
        );
        let at = Vec3::new(x0 + s.y + 3.0 * MM, y, lay.zu + 10.0 * MM);
        let sc = kit.button_screw(0, 5.0, length_into(Metric::of(5.0), s.y + 4.0 * MM, 1.0), at, Vec3::NEG_X, &[cm]);
        kit.t_nut(0, 5.0, at.with_x(lay.xs + 10.0 * MM), Vec3::X, Vec3::Y, &[sc]);
    }
}

fn display(kit: &mut Kit, lay: &Layout, crossbar: usize, color: Vec3) {
    let unit = DisplayUnit::new(
        *kit.rng.choose(&[DisplayStyle::Graphic12864, DisplayStyle::Graphic12864, DisplayStyle::Character2004, DisplayStyle::Touch]),
        kit.rng,
    );
    let mut unit = unit;
    unit.case = true;
    let s = unit.size();
    let z0 = 0.5 * lay.depth;
    let x = 0.5 * lay.bed + 0.5 * s.x + 8.0 * MM;
    let tilt = 0.45;
    let back = Vec3::new(x, 36.0 * MM, z0 + 26.0 * MM);
    let at = Affine3A::from_rotation_translation(Quat::from_rotation_x(-tilt), back);
    let foot = Sdf::rounded_box(Vec3::new(x, 20.0 * MM, z0 + 2.5 * MM), Vec3::new(50.0 * MM, 40.0 * MM, 5.0 * MM), 2.0 * MM);
    let arm = Sdf::rounded_box(Vec3::ZERO, Vec3::new(0.7 * s.x, 30.0 * MM, 4.0 * MM), 1.5 * MM)
        .transform(at * Affine3A::from_translation(Vec3::new(0.0, 0.0, -2.0 * MM)));
    let strut = Sdf::capsule(
        Vec3::new(x - 15.0 * MM, 20.0 * MM, z0 + 4.0 * MM),
        at.transform_point3(Vec3::new(-15.0 * MM, 0.0, -3.0 * MM)),
        4.0 * MM,
    ) | Sdf::capsule(
        Vec3::new(x + 15.0 * MM, 20.0 * MM, z0 + 4.0 * MM),
        at.transform_point3(Vec3::new(15.0 * MM, 0.0, -3.0 * MM)),
        4.0 * MM,
    );
    let bracket = foot | arm | strut;
    let bm = kit.small(
        0,
        format!("display bracket {x:.4}"),
        |rng| printed_part("display_bracket", "Display bracket, printed", &bracket, color, rng),
        Affine3A::IDENTITY,
        &[crossbar],
    );
    {
        let dx = 0.0;
        let p = Vec3::new(x + dx, 30.0 * MM, z0 + 5.0 * MM);
        let sc = kit.button_screw(0, 5.0, 10.0, p, Vec3::NEG_Z, &[bm]);
        kit.t_nut(0, 5.0, p.with_z(z0), Vec3::Z, Vec3::X, &[sc]);
    }
    let u = unit;
    let dm = kit.boxed(0, format!("{unit:?}"), |rng| u.build(rng), at * Affine3A::from_translation(Vec3::new(0.0, 0.0, 0.0)), &[bm]);
    for h in unit.mount_holes() {
        kit.cap_screw(0, 3.0, 8.0, at.transform_point3(h - Vec3::Z * 4.0 * MM), at.transform_vector3(Vec3::Z), &[dm]);
    }
    display_cables(kit, &unit, at, dm);
}
