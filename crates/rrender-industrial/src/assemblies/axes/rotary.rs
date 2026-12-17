use std::f32::consts::{FRAC_PI_2, PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;

use super::fastener_kit;
use crate::assemblies::fasteners::{self, length_in, screw_at};
use crate::assembly::Assembly;
use crate::families::bearings::CrossedRollerBearing;
use crate::families::electrical::ServoMotor;
use crate::families::motion::{MotorFlange, RotaryDrive, RotaryTableHousing, Turntable};
use crate::families::transmission::{BellowsCoupling, HubBore, Worm, WormSet, WormWheel};
use crate::mesh::{circle, circle_at, plate_xz, segments_for};
use crate::metric::{Fit, MM, Metric, at_most, half_mm};
use crate::{Part, hull};

fn hub_clearance(screw: &Metric) -> f32 {
    screw.clearance_hole(Fit::Medium)
}

pub(super) fn rotary_indexing_table(rng: &mut Rng) -> Assembly {
    let f = fastener_kit(rng);
    let bearing = CrossedRollerBearing { integral: true, size: 2 + rng.below(3) };
    let (bore, outer, width) = bearing.boundary();
    let (pcd_in, pcd_out, holes, hole) = bearing.holes().expect("an RU bearing has holes");
    let ring_screw = at_most(hole / MM - 0.4);
    let module = *rng.choose(&[1.0f32, 1.25, 1.5, 2.0]);
    let set = WormSet { module, starts: *rng.choose(&[1, 1, 2]), q: *rng.choose(&[8.0, 10.0, 12.0]), left_hand: false };
    let teeth = (((0.5 * outer - 6.0 * MM - 2.0 * module * MM) * 2.0 / (module * MM)) as u32).clamp(24, 80);
    let mut wheel = WormWheel::new(set, teeth, rng);
    wheel.hub_both_sides = false;
    wheel.bore = HubBore::plain(half_mm(0.6 * bore) / MM);
    wheel.set_screws.clear();
    let mut worm = Worm::new(set, rng);
    let servo = ServoMotor::flange(*rng.choose(if outer < 0.1 { &[40][..] } else { &[40, 60][..] }), rng);
    let flange = MotorFlange::of_servo(&servo);
    let journal = (worm.journal_diameter() / MM).floor();
    let coupling = BellowsCoupling::with_bores(flange.shaft / MM, journal, rng).expect("a bellows coupling for the worm");
    let mut housing = RotaryTableHousing::for_bearing(outer, RotaryDrive::Worm, flange.clone(), rng);
    housing.center_distance = set.center_distance(teeth);
    housing.worm_bore = half_mm((worm.tip_diameter() + 4.0 * MM).max(coupling.outer_diameter() + 3.0 * MM).max(flange.pilot + 0.2 * MM));
    let wall = 8.0 * MM;
    let grown = half_mm(housing.width.max(2.0 * (housing.center_distance + 0.5 * housing.worm_bore + wall)));
    housing.flange += grown - housing.width;
    housing.width = grown;
    housing.top_holes = holes;
    housing.top_pcd = pcd_out;
    housing.top_screw = ring_screw.d * MM;
    housing.seat_depth = width - 1.5 * MM;
    let (_, hub_top) = wheel.hub_span();
    let fw = wheel.width();
    let floor = 0.6 * housing.flange_thickness + 4.0 * MM;
    let worm_min = floor + 0.5 * housing.worm_bore + 2.0 * MM;
    let height = (worm_min + 0.5 * fw + (hub_top - fw) + width - 1.5 * MM).max(housing.height);
    housing.height = half_mm(height);
    let h = housing.height;
    let ring_top = h + 1.5 * MM;
    let wheel_y0 = ring_top - width - hub_top;
    housing.worm_height = wheel_y0 + 0.5 * fw;
    let cd = housing.center_distance;
    let w = housing.width;
    let motor_frame = housing.motor_frame();
    let motor_face = motor_frame.transform_point3(Vec3::ZERO).x;
    let (ins, lc) = (coupling.insertion(), coupling.length());
    let shaft_end = motor_face - flange.shaft_length;
    let coupling_x0 = shaft_end - 1.0 * MM - (lc - ins);
    let thread = worm.thread_length * MM;
    worm.bottom_length = (0.5 * w - 4.0 * MM - 0.5 * thread) / MM;
    worm.top_length = ((coupling_x0 + ins - 1.0 * MM - 0.5 * thread) / MM).max(2.0 * journal);

    worm.key_length = worm.key_length.min(0.8 * worm.top_length);

    let head = 0.5 * ring_screw.socket_head * MM;
    let inside = pcd_out - 2.0 * head - 4.0 * MM;
    let adapter = rng.chance(0.6).then(|| (half_mm(inside), half_mm(ring_screw.socket_height * MM + rng.range(&(3.0..8.0)) * MM)));
    let table_d = match adapter {
        Some(_) => half_mm(housing.width * rng.range(&(0.8..1.0))),
        None => half_mm(inside * rng.range(&(0.9..1.0))),
    };
    let table = Turntable::for_hub(table_d, pcd_in, holes, ring_screw.d * MM, half_mm(0.8 * bore), rng);

    let mut a = Assembly::new(
        "rotary_indexing_table",
        format!("Rotary indexing table Ø{:.0}, RU bearing, worm {}:1, servo {}", table_d / MM, teeth / set.starts, servo.flange),
    );
    let housing_part = a.part(housing.build(rng));
    let base = a.place(housing_part, Affine3A::IDENTITY, &[]);
    let along_x = Affine3A::from_rotation_z(-FRAC_PI_2);
    let worm_at = Affine3A::from_translation(Vec3::new(-0.5 * thread - worm.bottom_length * MM, housing.worm_height, cd)) * along_x;
    let worm_part = a.part(worm.build(rng));
    let worm_m = a.place(worm_part, worm_at, &[base]);
    a.collide(worm_m, vec![hull::transformed(&hull::cylinder(0.5 * worm.tip_diameter(), 0.0, worm.length()), worm_at)]);
    let coupling_at =
        Affine3A::from_translation(Vec3::new(coupling_x0 + lc, housing.worm_height, cd)) * Affine3A::from_rotation_z(FRAC_PI_2);
    let coupling_part = a.part(coupling.build(rng));
    let coupling_m = a.place(coupling_part, coupling_at, &[worm_m]);
    a.uncollided(coupling_m);
    let motor_part = a.part(servo.build(rng));
    let motor_m = a.place(motor_part, motor_frame, &[base, coupling_m]);
    let size = flange.metric();
    let back = (0.12 * servo.flange as f32 * MM).clamp(6.0 * MM, 14.0 * MM);
    let screw = f.cap_screw(&mut a, rng, size, length_in(size, back, 2.0 * size.d * MM));
    for h in flange.holes {
        let seat = motor_frame.transform_point3(h - Vec3::X * back);
        fasteners::place(&mut a, 0, screw, screw_at(seat, motor_frame.transform_vector3(Vec3::X)), &[motor_m]);
    }
    let reach = a.parts[motor_part].bounds().transform(&motor_frame);
    let cables = crate::assemblies::servo_cordsets(&mut a, &servo, motor_m, motor_frame, Vec3::X, rng);
    super::lay_cables(&mut a, &cables, (reach.max.x, reach.min.z - rng.range(&(20.0..80.0)) * MM), false, rng);

    let bearing_part = {
        let mut p = bearing.build(rng);
        for j in &mut p.articulation.joints {
            j.held = true;
        }
        p
    };
    let bp = a.part(bearing_part);
    let bearing_m = a.place(bp, Affine3A::from_translation(Vec3::Y * (ring_top - 0.5 * width)), &[base]);
    let screw =
        f.cap_screw(&mut a, rng, ring_screw, length_in(ring_screw, width, (1.6 * ring_screw.d * MM).min(housing.seat_depth + 6.0 * MM)));
    for k in 0..holes {
        let a_k = PI * (2.0 * k as f32 + 1.0) / holes as f32;
        let seat = Vec3::new(0.5 * pcd_out * a_k.cos(), ring_top, 0.5 * pcd_out * a_k.sin());
        fasteners::place(&mut a, 0, screw, screw_at(seat, Vec3::NEG_Y), &[bearing_m]);
    }
    let wheel_part = a.part(wheel.build(rng));
    let wheel_m = a.place_on_member(bearing_m, 1, wheel_part, Affine3A::from_translation(Vec3::Y * wheel_y0), &[bearing_m]);
    a.collide(wheel_m, vec![hull::cylinder(0.5 * wheel.outer_diameter(), wheel_y0, wheel_y0 + fw)]);
    let mut on_ring = wheel_m;
    let lift = adapter.map_or(0.0, |(_, h)| h);
    if let Some((od, h)) = adapter {
        let mut part = Part::new("table_adapter", format!("Table adapter ring Ø{:.0}×{:.0}", od / MM, h / MM));
        let m = part.material(crate::families::motion::Finish::aluminium(rng).material(rng, crate::finish::Grain::U));
        let clearance = 0.5 * hub_clearance(ring_screw);
        let mut cut = vec![circle(0.5 * bore + 1.0 * MM, segments_for(0.5 * bore))];
        cut.extend((0..holes).map(|k| {
            let a = TAU * k as f32 / holes as f32;
            circle_at(Vec2::new(a.cos(), a.sin()) * 0.5 * pcd_in, clearance, 20)
        }));
        part.add(m, &plate_xz(&circle(0.5 * od, segments_for(0.5 * od)), &cut, 0.0, h, 0.5 * MM));
        part.hulls(hull::ring(0.5 * bore + 1.0 * MM, 0.5 * od, 0.0, h, 8));
        let rp = a.part(part);
        on_ring = a.place_on_member(bearing_m, 1, rp, Affine3A::from_translation(Vec3::Y * ring_top), &[wheel_m]);
    }
    let table_part = a.part(table.build(rng));
    let (seats, hub) = table.hub_screw_seats();
    let first = seats[0];
    let turn = -(-first.z).atan2(first.x);
    let table_at = Affine3A::from_translation(Vec3::Y * (ring_top + lift)) * Affine3A::from_rotation_y(turn);
    let table_m = a.place_on_member(bearing_m, 1, table_part, table_at, &[on_ring]);
    let ct = table.thickness - seats[0].y;
    let screw = f.cap_screw(&mut a, rng, hub, length_in(hub, table.thickness - ct + lift + width, 1.2 * hub.d * MM));
    for s in seats {
        fasteners::place_on_member(&mut a, (bearing_m, 1), screw, screw_at(table_at.transform_point3(s), Vec3::NEG_Y), &[table_m]);
    }
    a
}
