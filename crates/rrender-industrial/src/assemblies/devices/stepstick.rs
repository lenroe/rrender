use std::f32::consts::PI;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;

use super::board::{BoardDesign, Comp};
use crate::assembly::Assembly;
use crate::families::electronics::{BoardHeatsink, ChipPassive, HeaderStyle, LeadlessIc, PinHeader, SmdIc, Trimmer, TrimmerStyle};
use crate::metric::MM;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StepStickDriver {
    A4988,
    Drv8825,
    Tmc2209,
}

pub const ROWS: f32 = 12.7 * MM;

pub fn stepstick_socket(rng: &mut Rng) -> PinHeader {
    let mut s = PinHeader::male(1, 8, rng);
    s.style = HeaderStyle::Female;
    s.color = glam::Vec3::splat(0.02);
    s
}

pub fn stepstick(driver: StepStickDriver, rng: &mut Rng) -> Assembly {
    let size = Vec2::new(20.32 * MM, 15.24 * MM);
    let mut d = BoardDesign::new(size, 0.0, rng);
    (d.mask, d.silk) = match driver {
        StepStickDriver::A4988 => {
            (if rng.chance(0.5) { Vec3::new(0.35, 0.02, 0.02) } else { Vec3::new(0.02, 0.2, 0.06) }, Vec3::splat(0.85))
        }
        StepStickDriver::Drv8825 => (Vec3::new(0.12, 0.02, 0.2), Vec3::splat(0.85)),
        StepStickDriver::Tmc2209 => (if rng.chance(0.5) { Vec3::splat(0.012) } else { Vec3::new(0.01, 0.06, 0.28) }, Vec3::splat(0.85)),
    };
    let header = d.line(Comp::Header(PinHeader::male(1, 8, rng)));
    for z in [-0.5 * ROWS, 0.5 * ROWS] {
        d.put_on(header, Affine3A::from_translation(Vec3::new(0.0, 0.0, z)) * Affine3A::from_rotation_x(PI), None);
    }
    d.keep_out(Vec2::new(-0.5 * size.x, -0.5 * size.y), Vec2::new(0.5 * size.x, -0.5 * ROWS + 1.0 * MM));
    d.keep_out(Vec2::new(-0.5 * size.x, 0.5 * ROWS - 1.0 * MM), Vec2::new(0.5 * size.x, 0.5 * size.y));
    let ic = match driver {
        StepStickDriver::Drv8825 => Comp::Smd(SmdIc::of("TSSOP-28", rng)),
        _ => Comp::Qfn(LeadlessIc::of("QFN-28 5×5", rng)),
    };
    let ic_height = ic.on().height();
    let ic = d.line(ic);
    let chip = d.put(ic, Vec2::new(-1.5 * MM, 0.0), 0, 0.2 * MM).expect("the driver fits between the rows");
    let sink = d.line(Comp::HeatSink(BoardHeatsink::chip(9.0 * MM, rng)));
    let on = d.placed[chip].at * Affine3A::from_translation(Vec3::Y * ic_height);
    d.put_on(sink, on, Some(chip));
    let mut sense = ChipPassive::resistor(if rng.chance(0.6) { "1206" } else { "2010" }, rng);
    sense.code = Some(if rng.chance(0.5) { "R100" } else { "R068" }.into());
    let sense = d.line(Comp::Chip(sense));
    for x in [6.5 * MM, 8.0 * MM] {
        let _ = d.put(sense, Vec2::new(x, 0.0), 1, 0.1 * MM).or_else(|| d.put(sense, Vec2::new(x, 2.0 * MM), 1, 0.1 * MM));
    }
    let trim = d.line(Comp::Trimmer(Trimmer::new(TrimmerStyle::Smd, rng)));
    let _ = d.put(trim, Vec2::new(-7.5 * MM, 1.5 * MM), 0, 0.2 * MM).or_else(|| d.put(trim, Vec2::new(-7.5 * MM, -1.5 * MM), 0, 0.2 * MM));
    let caps = [d.line(Comp::Chip(ChipPassive::capacitor("0805", rng))), d.line(Comp::Chip(ChipPassive::capacitor("0603", rng)))];
    for k in 0..rng.count(&(4..8)) {
        let target = Vec2::new(rng.range(&(-8.0..8.0)), rng.range(&(-4.0..4.0))) * MM;
        let _ = d.put_near(rng, caps[k as usize % 2], target, 3.0 * MM, 0.15 * MM, None);
    }
    d.what = match driver {
        StepStickDriver::A4988 => "1/16 microstep driver",
        StepStickDriver::Drv8825 => "1/32 microstep driver",
        StepStickDriver::Tmc2209 => "1/256 microstep silent driver",
    }
    .into();
    let mut a = Assembly::new("stepstick", format!("Stepper driver module, {}", d.what));
    d.add_to(&mut a, Affine3A::from_translation(Vec3::Y * 2.5 * MM), 0, &[], rng);
    a
}
