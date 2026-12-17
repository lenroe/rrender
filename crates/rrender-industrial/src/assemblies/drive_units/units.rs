use std::f32::consts::{FRAC_PI_2, PI};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;

use super::reducer::{Input, reducer_with_input};
use super::{Pad, base_plate, bolt_for, kit, set_screws};
use crate::assemblies::fasteners::Fasteners;
use crate::assembly::{Assembly, Dressing};
use crate::cabling::{Cable, CableExit, End, Lay, layout};
use crate::families::drives::{BellHousing, Flange};
use crate::families::electrical::{IecFrame, IecMotor, IecMounting};
use crate::families::fluid::HydraulicPump;
use crate::families::screws::length_into;
use crate::families::transmission::JawCoupling;
use crate::finish;
use crate::mesh::along;
use crate::metric::{MM, Metric, round_mm};

const BOLTS: [f32; 6] = [16.0, 12.0, 10.0, 8.0, 6.0, 5.0];

pub fn motor_pump_unit(rng: &mut Rng) -> Assembly {
    let size = *rng.choose(&[71u32, 80, 80, 90, 100, 112]);
    let mut motor = IecMotor::frame(size, rng);
    motor.mounting = if rng.chance(0.55) { IecMounting::B35 } else { IecMounting::B5 };
    let motor_flange = Flange::of_motor(&motor).expect("a B5 flange");
    let mut pump = HydraulicPump::sample(rng);
    pump.kind = "gear pump";
    pump.size = (0.62 * size as f32 + rng.range(&(-8.0..8.0))).clamp(45.0, 85.0);
    pump.bare = rng.chance(0.5);
    let color = *rng.choose(&[Vec3::splat(0.03), Vec3::new(0.02, 0.1, 0.32), Vec3::new(0.45, 0.04, 0.03)]);
    pump.body = if pump.bare { finish::cast_aluminium(rng) } else { finish::paint(rng, color) };
    pump.flanged = false;
    let s = pump.size * MM;
    let (mount_y, pump_holes, hole_d) = pump.mounting();
    let pump_bolt = bolt_for(hole_d, &BOLTS);
    let pump_flange = Flange {
        name: "gear pump",
        outer: 2.0 * (0.85 * pump.size + 1.1 * pump_bolt.d + 3.0),
        pcd: 1.7 * pump.size,
        spigot: pump.pilot().expect("a gear pump") / MM,
        spigot_height: 5.0,
        holes: 2,
        screw: pump_bolt.d,
        tapped: false,
        angle: 0.0,
    };
    let (pump_d, pump_front, pump_len) = pump.shaft();
    let coupling = JawCoupling::with_bores(motor.shaft_diameter() / MM, pump_d / MM, rng).expect("a jaw coupling");
    let hub = coupling.hub(0);
    let (l1, jh) = hub.lengths();
    let len = l1 + jh;
    let total = 2.0 * len + 0.25 * jh - jh;
    let jaws = if coupling.size <= 40.0 { 3.0 } else { 4.0 };
    let x_shaft_end = motor.shaft_length();
    let x_hub_a = x_shaft_end - l1;
    let x_tip = x_hub_a + total - l1;
    let x_pump_face = x_tip + (pump_front + pump_len) - mount_y;
    let (x_flange, _, motor_holes) = motor.flange().expect("a flange");
    let length = (x_pump_face - x_flange) / MM;
    let mut bell = BellHousing::new(motor_flange, pump_flange, length, rng);
    bell.room = coupling.outer_diameter() / MM + 6.0;
    let h = motor.shaft_height();
    let b5 = motor.mounting == IecMounting::B5;
    bell.foot = if b5 || rng.chance(0.4) { Some(h / MM) } else { None };
    let fasteners = kit(rng);
    let mut unit = PumpUnit { motor, pump, bell, coupling, fasteners, h, x_flange, x_pump_face, x_hub_a, total, jaws, s };
    unit.assemble(rng, &motor_holes, &pump_holes, pump_bolt)
}

struct PumpUnit {
    motor: IecMotor,
    pump: HydraulicPump,
    bell: BellHousing,
    coupling: JawCoupling,
    fasteners: Fasteners,
    h: f32,
    x_flange: f32,
    x_pump_face: f32,
    x_hub_a: f32,
    total: f32,
    jaws: f32,
    s: f32,
}

impl PumpUnit {
    fn assemble(&mut self, rng: &mut Rng, motor_holes: &[Vec3; 4], pump_holes: &[Vec3], pump_bolt: &'static Metric) -> Assembly {
        let b5 = self.motor.mounting == IecMounting::B5;
        let mut a = Assembly::new(
            "motor_pump_unit",
            format!(
                "Motor-pump unit, IEC {} {}, bell housing {} to {:.0} mm gear pump, jaw coupling Ø{:.0}",
                self.motor.frame.size,
                self.motor.mounting.name(),
                self.bell.motor.name,
                self.pump.size,
                self.coupling.outer_diameter() / MM
            ),
        );
        let bell_frame = along(Vec3::X * self.x_pump_face, Vec3::NEG_X);
        let (mount_y, _, _) = self.pump.mounting();
        let pump_frame = along(Vec3::X * (self.x_pump_face + mount_y), Vec3::NEG_X);
        let motor_part = self.motor.build(rng);
        let motor_bounds = motor_part.bounds();
        let bell_part = self.bell.build(rng);
        let pump_part = self.pump.build(rng);
        let pump_bounds = pump_part.bounds();
        let t = round_mm((0.13 * self.h).clamp(10.0 * MM, 16.0 * MM));
        let x0 = motor_bounds.min.x - 15.0 * MM;
        let x1 = self.x_pump_face + (pump_bounds.max.y - mount_y) + 15.0 * MM;
        let half_z = (0.5 * self.motor.frame.a * MM + 30.0 * MM).max(0.5 * self.bell.motor.outer * MM + 10.0 * MM);
        let foot_bolt = self.motor.foot_pads().map(|(_, slot)| bolt_for(slot, &BOLTS));
        let bell_feet: Vec<Vec3> = self.bell.foot_holes().iter().map(|&p| bell_frame.transform_point3(p)).collect();
        let bell_bolt = Metric::of(self.bell.foot_bolt());
        let mut bolts: Vec<(Vec2, &'static Metric)> = Vec::new();
        if let Some(size) = foot_bolt {
            bolts.extend(self.motor.foot_holes().iter().map(|p| (Vec2::new(p.x, p.z), size)));
        }
        bolts.extend(bell_feet.iter().map(|p| (Vec2::new(p.x, p.z), bell_bolt)));
        let plate = base_plate(rng, Vec2::new(x0, -half_z), Vec2::new(x1, half_z), t, &bolts, &[]);
        let plate_part = a.part(plate);
        let base = a.place(plate_part, Affine3A::from_translation(Vec3::Y * -self.h), &[]);

        let motor_p = a.part(motor_part);
        let bell_p = a.part(bell_part);
        let (motor_m, bell_m) = if b5 {
            let bell_m = a.place(bell_p, bell_frame, &[base]);
            let motor_m = a.place(motor_p, Affine3A::IDENTITY, &[bell_m]);
            (motor_m, bell_m)
        } else {
            let motor_m = a.place(motor_p, Affine3A::IDENTITY, &[base]);
            let bell_m = a.place(bell_p, bell_frame, &[motor_m]);
            (motor_m, bell_m)
        };
        supply_cable(&mut a, &self.motor, Affine3A::IDENTITY, motor_m, -self.h, (Vec2::new(x0, -half_z), Vec2::new(x1, half_z)), t, rng);
        let hex = Fasteners { hex: true, ..self.fasteners };
        if let (Some((pad, _)), Some(size)) = (self.motor.foot_pads(), foot_bolt) {
            let bolts = hex.tapped(&mut a, rng, size, pad, t, true);
            for p in self.motor.foot_holes() {
                bolts.place(&mut a, 0, p + Vec3::Y * pad, Vec3::NEG_Y, &[motor_m]);
            }
        }
        if !bell_feet.is_empty() {
            let pad = self.bell.foot_pad();
            let bolts = hex.tapped(&mut a, rng, bell_bolt, pad, t, true);
            for &p in &bell_feet {
                bolts.place(&mut a, 0, p + Vec3::Y * pad, Vec3::NEG_Y, &[bell_m]);
            }
        }
        let tf = self.motor.flange_thickness().expect("a flange");
        let flange_bolt = Metric::of(self.bell.motor.screw);
        let length = length_into(flange_bolt, tf, 1.2);
        let bolt = self.fasteners.screw(&mut a, rng, flange_bolt, length);
        for p in motor_holes {
            let m = a.place(bolt, along(Vec3::new(self.x_flange - tf, p.y, p.z), Vec3::NEG_X), &[motor_m, bell_m]);
            a.uncollided(m);
        }
        let hub_a = a.part(self.coupling.hub(0).build(rng));
        let hub_b = a.part(self.coupling.hub(1).build(rng));
        let spider = a.part(self.coupling.spider_spec().build(rng));
        let axis = along(Vec3::X * self.x_hub_a, Vec3::X);
        let (l1, jh) = self.coupling.hub(0).lengths();
        let spider_y = l1 + jh - jh + 0.165 * jh;
        let ha = a.place(hub_a, axis, &[motor_m]);
        let sp =
            a.place(spider, axis * Affine3A::from_translation(Vec3::Y * spider_y) * Affine3A::from_rotation_y(0.5 * PI / self.jaws), &[ha]);
        let hb_at = axis
            * Affine3A::from_translation(Vec3::Y * self.total)
            * Affine3A::from_rotation_x(PI)
            * Affine3A::from_rotation_y(PI / self.jaws);
        let hb = a.place(hub_b, hb_at, &[sp]);
        for m in [ha, sp, hb] {
            a.uncollided(m);
        }
        let seat_a: Vec<_> = self.coupling.hub(0).set_screw_seat().into_iter().collect();
        set_screws(&mut a, rng, &self.fasteners, 0, axis, &seat_a, &[ha]);
        let pump_p = a.part(self.pump.build(rng));
        let pump_m = a.place(pump_p, pump_frame, &[bell_m, hb]);
        let seat_b: Vec<_> = self.coupling.hub(1).set_screw_seat().into_iter().collect();
        set_screws(&mut a, rng, &self.fasteners, 0, hb_at, &seat_b, &[pump_m]);
        let ft = 0.1 * self.s + 3.0 * MM;
        let length = length_into(pump_bolt, ft, 1.2);
        let bolt = self.fasteners.screw(&mut a, rng, pump_bolt, length);
        for p in pump_holes {
            let at = pump_frame.transform_point3(*p - Vec3::Y * ft);
            let m = a.place(bolt, along(at, Vec3::X), &[pump_m]);
            a.uncollided(m);
        }
        a
    }
}

pub fn motor_gear_unit(rng: &mut Rng) -> Assembly {
    let (reducer, input) = reducer_with_input(rng);
    let d = input.diameter / MM;
    let sizes: Vec<u32> = [63u32, 71, 80, 90]
        .into_iter()
        .filter(|&s| {
            let shaft = IecFrame::of(s).shaft_diameter();
            JawCoupling::size_for(d, shaft / MM).is_some() && shaft <= 2.0 * input.diameter
        })
        .collect();
    let size = *rng.choose(if sizes.is_empty() { &[63u32][..] } else { &sizes });
    let mut motor = IecMotor::frame(size, rng);
    motor.mounting = IecMounting::B3;
    let coupling = match JawCoupling::with_bores(d, motor.shaft_diameter() / MM, rng) {
        Some(c) => c,
        None => return motor_gear_unit(rng),
    };
    let fasteners = kit(rng);
    GearUnit { motor, coupling, input, fasteners }.assemble(reducer, rng)
}

struct GearUnit {
    motor: IecMotor,
    coupling: JawCoupling,
    input: Input,
    fasteners: Fasteners,
}

impl GearUnit {
    fn assemble(&mut self, reducer: Assembly, rng: &mut Rng) -> Assembly {
        let mut a = Assembly::new(
            "motor_gear_unit",
            format!(
                "Motor-gearbox unit: IEC {} B3 motor, jaw coupling Ø{:.0}, {}",
                self.motor.frame.size,
                self.coupling.outer_diameter() / MM,
                reducer.name
            ),
        );
        let h_motor = self.motor.shaft_height();
        let h_input = self.input.end.y;
        let axis_y = h_motor.max(h_input);
        let (riser_r, riser_m) = (axis_y - h_input, axis_y - h_motor);
        let (l1, jh) = self.coupling.hub(0).lengths();
        let total = 2.0 * (l1 + jh) + 0.25 * jh - jh;
        let jaws = if self.coupling.size <= 40.0 { 3.0 } else { 4.0 };
        let x = self.input.end.x;
        let z_hub = self.input.end.z - l1;
        let z_motor = z_hub + total - l1 + self.motor.shaft_length();
        let motor_frame = Affine3A::from_translation(Vec3::new(x, axis_y, z_motor)) * Affine3A::from_rotation_y(FRAC_PI_2);
        let motor_part = self.motor.build(rng);
        let mb = motor_part.bounds();
        let corners = [mb.min, mb.max, Vec3::new(mb.min.x, 0.0, mb.max.z), Vec3::new(mb.max.x, 0.0, mb.min.z)]
            .map(|p| motor_frame.transform_point3(p));
        let (fx0, fx1, fz0, fz1) = self.input.footprint;
        let x0 = corners.iter().map(|p| p.x).fold(fx0, f32::min) - 15.0 * MM;
        let x1 = corners.iter().map(|p| p.x).fold(fx1, f32::max) + 15.0 * MM;
        let z0 = fz0 - 15.0 * MM;
        let z1 = corners.iter().map(|p| p.z).fold(fz1, f32::max) + 15.0 * MM;
        let motor_feet: Vec<Vec3> = self.motor.foot_holes().iter().map(|&p| motor_frame.transform_point3(p)).collect();
        let (pad, slot) = self.motor.foot_pads().expect("feet");
        let motor_bolt = bolt_for(slot, &BOLTS);
        let flat = |p: &Vec3| Vec2::new(p.x, p.z);
        let reducer_bolts: Vec<(Vec2, &'static Metric)> = self.input.feet.iter().map(|p| (flat(p), self.input.foot_bolt)).collect();
        let motor_bolts: Vec<(Vec2, &'static Metric)> = motor_feet.iter().map(|p| (flat(p), motor_bolt)).collect();
        let footprint = |bolts: &[(Vec2, &'static Metric)], margin: f32| {
            let lo = bolts.iter().fold(Vec2::splat(f32::MAX), |m, b| m.min(b.0)) - Vec2::splat(margin);
            let hi = bolts.iter().fold(Vec2::splat(f32::MIN), |m, b| m.max(b.0)) + Vec2::splat(margin);
            (lo, hi)
        };
        let mut bolts = Vec::new();
        let mut pads = Vec::new();
        for (bolted, riser) in [(&reducer_bolts, riser_r), (&motor_bolts, riser_m)] {
            if riser > 0.5 * MM {
                let (min, max) = footprint(bolted, 20.0 * MM);
                pads.push(Pad { min, max, height: riser + 0.2 * MM, bolts: bolted.clone() });
            } else {
                bolts.extend(bolted.iter().copied());
            }
        }
        let plate = base_plate(rng, Vec2::new(x0, z0), Vec2::new(x1, z1), 14.0 * MM, &bolts, &pads);
        let plate_part = a.part(plate);
        let base = a.place(plate_part, Affine3A::IDENTITY, &[]);

        let members = a.insert(reducer, Affine3A::from_translation(Vec3::Y * riser_r), 0, &[base]);
        let housing = members[0];
        let input_link = a.articulation.links.iter().position(|l| l == "helical_gear_reducer_shaft_0").expect("the reducer's input link");
        let input_shaft = members.iter().copied().find(|&m| a.members[m].link == input_link).expect("the input shaft");
        let hex = Fasteners { hex: true, ..self.fasteners };
        let size = self.input.foot_bolt;
        let room = if riser_r > 0.5 * MM { 1.6 * size.d * MM } else { 14.0 * MM };
        let bolts = hex.tapped(&mut a, rng, size, self.input.foot_thickness, room, true);
        for &p in &self.input.feet {
            bolts.place(&mut a, 0, p + Vec3::Y * (riser_r + self.input.foot_thickness), Vec3::NEG_Y, &[housing]);
        }
        let axis = along(Vec3::new(x, axis_y, z_hub), Vec3::Z);
        let hub_a = a.part(self.coupling.hub(0).build(rng));
        let hub_b = a.part(self.coupling.hub(1).build(rng));
        let spider = a.part(self.coupling.spider_spec().build(rng));
        let ha = a.place_on(input_link, hub_a, axis, &[input_shaft]);
        let sp = a.place_on(
            input_link,
            spider,
            axis * Affine3A::from_translation(Vec3::Y * (l1 + 0.165 * jh)) * Affine3A::from_rotation_y(0.5 * PI / jaws),
            &[ha],
        );
        let hb_at =
            axis * Affine3A::from_translation(Vec3::Y * total) * Affine3A::from_rotation_x(PI) * Affine3A::from_rotation_y(PI / jaws);
        let hb = a.place_on(input_link, hub_b, hb_at, &[sp]);
        for m in [ha, sp, hb] {
            a.uncollided(m);
        }
        let seat_a: Vec<_> = self.coupling.hub(0).set_screw_seat().into_iter().collect();
        set_screws(&mut a, rng, &self.fasteners, input_link, axis, &seat_a, &[ha]);
        let under_motor = vec![base, hb];
        let motor_p = a.part(motor_part);
        let motor_m = a.place(motor_p, motor_frame, &under_motor);
        supply_cable(&mut a, &self.motor, motor_frame, motor_m, 0.0, (Vec2::new(x0, z0), Vec2::new(x1, z1)), 14.0 * MM, rng);
        let seat_b: Vec<_> = self.coupling.hub(1).set_screw_seat().into_iter().collect();
        set_screws(&mut a, rng, &self.fasteners, input_link, hb_at, &seat_b, &[motor_m]);
        let room = if riser_m > 0.5 * MM { 1.6 * motor_bolt.d * MM } else { 14.0 * MM };
        let bolts = hex.tapped(&mut a, rng, motor_bolt, pad, room, true);
        for &p in &motor_feet {
            bolts.place(&mut a, 0, p + Vec3::Y * pad, Vec3::NEG_Y, &[motor_m]);
        }

        a
    }
}

#[allow(clippy::too_many_arguments)]
fn supply_cable(a: &mut Assembly, motor: &IecMotor, at: Affine3A, m: usize, top: f32, plate: (Vec2, Vec2), depth: f32, rng: &mut Rng) {
    let cores = if rng.chance(0.7) { 4 } else { 5 };
    let section = if motor.frame.size >= 90 { 2.5 } else { 1.5 };
    let cable = Cable::multicore(cores, section, rng);
    let exit = motor.cable_exit(cable.diameter).placed(at);
    let lay = Lay::sample(Vec3::NEG_Y, rng);
    let r = 0.5 * cable.diameter;
    let out = Vec2::new(exit.dir().x, exit.dir().z).normalize_or(Vec2::Y);
    let (lo, hi) = plate;
    let c = 0.5 * (lo + hi);
    let reach = if out.x.abs() > out.y.abs() { 0.5 * (hi.x - lo.x) } else { 0.5 * (hi.y - lo.y) };
    let along = out.perp() * rng.range(&(-0.3..0.3)) * reach;
    let p = Vec2::new(exit.point().x, exit.point().z);
    let edge = c + out * (reach + r) + along + (p - c - out * (p - c).dot(out)) * 0.7;
    let edge = Vec3::new(edge.x, top + r, edge.y);
    let out3 = Vec3::new(out.x, 0.0, out.y);
    let path = layout::route(exit.end(2.0 * MM), &[], End::new(edge, -out3), &cable, &lay.with_floor(top), rng);
    a.dress(Dressing::new(cable.laid(&path, Vec3::Y, rng), &[m]));
    let away = (out3 + Vec3::new(-out.y, 0.0, out.x) * rng.range(&(-0.7..0.7))).normalize();
    let tail =
        layout::hang(End::new(edge, (away + Vec3::NEG_Y).normalize()), rng.range(&(0.4..0.9)), &cable, &lay.with_floor(top - depth), rng);
    let onward = CableExit::new(edge, out3, cable.diameter);
    a.dress(Dressing::new(cable.laid(&tail, Vec3::Y, rng), &[m]).external(onward, cable));
}
