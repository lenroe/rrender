use rrender_industrial::families::bearings::{CrossedRollerBearing, GuideCarriage, GuideRail};
use rrender_industrial::families::electrical::{CableCarrier, ServoMotor, Stepper};
use rrender_industrial::families::motion::*;
use rrender_industrial::families::transmission::{BallNut, BallScrew, GT2};
use rrender_model::Rng;

mod common;

use common::assert_seeds_checked;

const MM: f32 = 0.001;

#[test]
fn flanges_match_the_motors() {
    for seed in 0..6 {
        let mut rng = Rng::new(seed);
        for size in [17, 23, 34] {
            let stepper = Stepper::nema(size, &mut rng);
            let f = MotorFlange::of_stepper(&stepper);
            assert_eq!(f.holes, stepper.holes());
            assert!((f.pilot - stepper.pilot_diameter()).abs() < 1e-6);
            assert_eq!(f.holes, MotorFlange::nema(size).holes);
        }
        let servo = ServoMotor::sample(&mut rng);
        let f = MotorFlange::of_servo(&servo);
        assert_eq!(f.holes, servo.holes());
        assert!(f.metric().clearance_hole(rrender_industrial::metric::Fit::Medium) <= servo.hole_diameter() + 1e-5);
    }
}

#[test]
fn motor_mounts_hold_the_motor_face_at_x_zero() {
    for seed in 0..16 {
        let mut rng = Rng::new(seed);
        let plate = MotorPlate::sample(&mut rng);
        let b = plate.build(&mut rng).bounds();
        assert!(b.min.x.abs() < 1e-4 && (b.max.x - plate.thickness).abs() < 1e-4, "{b:?}");
        for h in plate.motor_holes() {
            assert!(h.y.abs() < 0.5 * plate.height && h.z.abs() < 0.5 * plate.width);
        }
        let bracket = MotorBracket::sample(&mut rng);
        let b = bracket.build(&mut rng).bounds();
        assert!(b.min.y.abs() < 1e-4, "foot on y = 0: {b:?}");
        for h in bracket.motor_holes() {
            assert!(h.y > 0.0 && h.y < bracket.height, "{} hole at {h}", bracket.flange.name);
        }
        let (feet, _, _) = bracket.foot_holes();
        for p in feet {
            let along = if bracket.foot > 0.0 { p.x > bracket.thickness && p.x < bracket.foot } else { p.x < 0.0 && p.x > bracket.foot };
            assert!(along && p.z.abs() < 0.5 * bracket.width, "foot hole {p} of {:?}", bracket.foot);
        }
        let housing = CouplingHousing::sample(&mut rng);
        let b = housing.build(&mut rng).bounds();
        assert!(b.min.x > -0.5 * MM && b.max.x < housing.length() + 3.0 * MM, "{b:?}");
    }
}

#[test]
fn nut_housing_takes_the_nut_flange_screws() {
    for seed in 0..8 {
        let mut rng = Rng::new(seed);
        let screw = BallScrew::sample(&mut rng);
        let nut = BallNut::for_screw(&screw, &mut rng);
        let housing = NutHousing::for_ball_nut(&nut, 40.0 * MM, &mut rng);
        let (holes, m) = housing.flange_screws();
        let (_, hole_r, centres) = nut.bolt_holes();
        assert_eq!(holes.len(), centres.len());
        assert!(m.d * MM <= 2.0 * hole_r);
        assert!(housing.top() >= 40.0 * MM - 1e-6 && housing.top() > nut.body_radius());
        let b = housing.build(&mut rng).bounds();
        assert!(b.max.z.abs() < 1e-4 && (b.max.y - housing.top()).abs() < 1e-4, "{b:?}");
        for h in holes {
            assert!(h.x.abs() < 0.5 * housing.width && h.y < housing.top() && h.y > -housing.bottom);
        }
    }
}

#[test]
fn carriage_plates_and_rail_clamps_fit_their_carriages() {
    for seed in 0..8 {
        let mut rng = Rng::new(seed);
        let rail = GuideRail::new(20, false, 400.0, &mut rng).unwrap();
        let carriage = GuideCarriage::for_rail(&rail, &mut rng).unwrap();
        let plate = CarriagePlate::for_carriages(&carriage, &[-60.0 * MM, 60.0 * MM], &[-40.0 * MM, 40.0 * MM], &mut rng);
        let (screws, m) = plate.carriage_screws();
        assert_eq!(screws.len(), 16);
        assert!((m.d * MM - carriage.holes().1).abs() < 1e-6);
        for s in screws {
            assert!(s.x.abs() < 0.5 * plate.width && s.z.abs() < 0.5 * plate.length);
        }
        let clamp = RailClamp::for_rail(&rail, &carriage, &mut rng);
        assert!((clamp.height - carriage.height()).abs() < 1e-6);
        let part = clamp.build(&mut rng);
        let b = part.bounds();
        assert!(b.max.y >= clamp.height - 1e-4, "{b:?}");
        assert_eq!(part.articulation.joints.len(), 1);
    }
}

#[test]
fn a_sensor_bracket_holds_the_sensor_on_its_axis() {
    for seed in 0..4 {
        let mut rng = Rng::new(seed);
        let b = SensorBracket::sample(&mut rng);
        let (at, dir) = b.sensor_axis();
        assert_eq!(dir, glam::Vec3::NEG_X);
        let part = b.build(&mut rng);
        let face: Vec<f32> = part
            .pieces
            .iter()
            .flat_map(|p| p.mesh.positions.iter())
            .filter(|v| v.x.abs() < 1e-5)
            .map(|v| (v.y - at.y).hypot(v.z - at.z))
            .collect();
        let r = 0.5 * b.thread;
        assert!(face.iter().all(|&d| d > 0.9 * r), "material in the sensor's hole");
        assert!(face.iter().any(|&d| d < 1.2 * r + 0.5 * b.sensor_slot), "no hole edge round the axis");
    }
}

#[test]
fn belt_clamp_grips_the_belt() {
    let mut rng = Rng::new(3);
    let clamp = BeltClamp::for_belt(&GT2, 6.0 * MM, &mut rng);
    let (width, height) = clamp.channel();
    assert!(width > 6.0 * MM && height < clamp.belt_thickness);
    let b = clamp.build(&mut rng).bounds();
    assert!(b.min.y.abs() < 1e-4 && (b.max.x - b.min.x - clamp.width).abs() < 1e-4);
}

#[test]
fn cable_chain_bracket_pins_reach_the_first_link() {
    for seed in 0..8 {
        let mut rng = Rng::new(seed);
        let carrier = CableCarrier::sample(&mut rng);
        let bracket = CableChainBracket::for_carrier(&carrier, &mut rng);
        let b = bracket.build(&mut rng).bounds();
        let reach = 0.5 * carrier.inner_width + 2.0 * (0.12 * carrier.inner_height()).clamp(1.8 * MM, 4.0 * MM);
        assert!(b.max.x > 0.0 && b.max.x < 0.5 * carrier.inner_height() + 0.01, "{b:?}");
        let (screws, _) = bracket.screws();
        assert!(screws.iter().all(|s| s.x < 0.0), "the flange is behind the chain");
        assert!(b.max.z >= reach - 0.5 * MM, "{b:?} reach {reach}");
    }
}

#[test]
fn turntable_and_housing_share_the_axis() {
    for seed in 0..4 {
        let mut rng = Rng::new(seed);
        let table = Turntable::sample(&mut rng);
        let b = table.build(&mut rng).bounds();
        assert!(b.min.y.abs() < 1e-4 && (b.max.x + b.min.x).abs() < 1e-3);
        let housing = RotaryTableHousing::sample(&mut rng);
        let (top, seat, _) = housing.seat();
        assert!(seat < housing.width);
        let b = housing.build(&mut rng).bounds();
        assert!(b.min.y.abs() < 0.5 * MM && (b.max.y - top).abs() < 0.5 * MM, "{b:?} top {top}");
        let bearing = CrossedRollerBearing::for_outside(seat, true);
        let (d, o, _) = bearing.boundary();
        assert!(d < o && o < housing.width);
    }
}

#[test]
fn tapped_table_tops_stay_within_the_triangle_limit() {
    assert_seeds_checked("turntable", &[(108, "M10 grid"), (116, "M6 grid"), (202, "M8 grid"), (237_583, "M8 bolt circles")]);
    for seed in 0..300 {
        let table = Turntable::sample(&mut Rng::new(seed));
        if table.top == TableTop::Grid {
            let pitch = table.pitch / MM;
            assert!([20.0, 25.0, 40.0, 50.0].iter().any(|p| (pitch - p).abs() < 1e-3) || pitch % 25.0 < 1e-3, "seed {seed}: grid {pitch}");
        }
    }
}
