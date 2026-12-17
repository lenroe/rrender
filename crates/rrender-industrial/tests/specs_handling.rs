use glam::Vec3;
use rrender_industrial::families::handling::*;
use rrender_industrial::families::nuts::LiftingEyeNut;
use rrender_model::Rng;

mod common;

use common::{assert_deterministic, assert_near, assert_symmetry_holds, vertices};

const MM: f32 = 0.001;

#[test]
fn knobs_follow_their_thread_and_stud() {
    for seed in 0..8 {
        let rng = &mut Rng::new(seed);
        let mut knob = StarKnob::with_thread(8.0, rng).expect("M8 star knob");
        assert_eq!(knob.thread().d, 8.0);
        knob.mount = KnobMount::Stud(30.0);
        let part = knob.build(rng);
        let b = part.bounds();
        assert_near(b.min.y, -0.030, 0.1 * MM, "stud tip");
        assert_near(b.max.y, knob.height(), 0.1 * MM, "knob height");

        let knob = BallKnob::with_thread(10.0, rng).expect("M10 ball knob");
        let b = knob.build(rng).bounds();
        assert_near(b.max.y, knob.height(), 0.05 * MM, "ball knob height");
        assert_near(b.max.x - b.min.x, knob.size.0 * MM, 0.02 * knob.size.0 * MM, "ball diameter");
    }
}

#[test]
fn handles_span_their_centers() {
    let rng = &mut Rng::new(3);
    let mut handle = PullHandle::sample(rng);
    handle.form = PullHandleForm::Bar { diameter: 10.0 };
    handle.centers = 128.0;
    handle.height = 50.0;
    let b = handle.build(rng).bounds();
    let [left, right] = handle.holes();
    assert_near(right.x - left.x, 0.128, 1e-6, "hole centers");
    assert_near(b.max.x - b.min.x, 0.138, 0.2 * MM, "bar handle span");
    assert_near(b.max.y, 0.050, 0.1 * MM, "bar handle height");
    assert_near(b.min.y, 0.0, 1e-6, "mounting face");
    assert_eq!(handle.thread().d, 5.0);
}

#[test]
fn levelling_feet_stand_on_the_floor_with_their_spindle() {
    for seed in 0..6 {
        let rng = &mut Rng::new(seed);
        let mut foot = LevellingFoot::with_thread(12.0, rng).expect("M12 foot");
        foot.length = 80.0;
        let b = foot.build(rng).bounds();
        assert_near(b.min.y, 0.0, 1e-6, "floor");
        assert_near(b.max.y, foot.top(), 0.1 * MM, "spindle top");
        assert_near(foot.top() - foot.collar().1, 0.080, 1e-5, "thread length");
    }
}

#[test]
fn castors_report_their_mounting_face() {
    for seed in 0..6 {
        let rng = &mut Rng::new(seed);
        let mut castor = Castor::with_diameter(100.0, rng);
        castor.swivel = false;
        castor.brake = false;
        castor.mount = CastorMount::Plate { slots: false };
        let part = castor.build(rng);
        let b = part.bounds();
        assert_near(b.min.y, 0.0, 1e-5, "floor");
        assert_near(b.max.y, castor.mount_height(), 1e-5, "plate top");
        let plate = castor.plate_size();
        for h in castor.holes() {
            assert!(h.x.abs() < 0.5 * plate.x && h.z.abs() < 0.5 * plate.y, "{h} outside the plate");
            let r = 0.5 * castor.hole_diameter();
            let inside =
                vertices(&part).filter(|v| (v.y - h.y).abs() < 1e-4 && Vec3::new(v.x - h.x, 0.0, v.z - h.z).length() < 0.9 * r).count();
            assert_eq!(inside, 0, "plate material in the hole at {h}");
        }
        castor.mount = CastorMount::Stem { length: 25.0 };
        castor.swivel = true;
        let b = castor.build(rng).bounds();
        assert_near(b.max.y, castor.mount_height() + 0.025, 0.1 * MM, "stem end");
    }
}

#[test]
fn rubber_mounts_have_their_studs() {
    let rng = &mut Rng::new(5);
    let mut mount = RubberMount::sample(rng);
    mount.size = &RUBBER_MOUNT_SIZES[7];
    mount.kind = MountType::A;
    mount.shape = MountShape::Cylindrical;
    let b = mount.build(rng).bounds();
    assert_near(b.min.y, -mount.stud_length(), 0.1 * MM, "bottom stud");
    assert_near(b.max.y, mount.height() + mount.stud_length(), 0.1 * MM, "top stud");
    assert_eq!(mount.thread().d, 8.0);
}

#[test]
fn hinges_lie_on_their_backs() {
    for seed in 0..8 {
        let rng = &mut Rng::new(seed);
        let hinge = Hinge::sample(rng);
        let part = hinge.build(rng);
        let b = part.bounds();
        let back = if hinge.form == HingeForm::Profile { hinge.back() - 1.8 * MM } else { hinge.back() };
        assert_near(b.min.z, back, 0.01 * MM, "leaf back");
        assert_near(b.max.x, hinge.leaf_width(), 0.01 * MM, "leaf width");
        for h in hinge.holes() {
            assert!(h.x.abs() < hinge.leaf_width() && h.y.abs() < 0.5 * hinge.height * MM, "{h}");
        }
    }
}

#[test]
fn draw_latches_reach_their_hook() {
    let rng = &mut Rng::new(2);
    let mut latch = DrawLatch::sample(rng);
    latch.length = 75.0;
    latch.width = 30.0;
    let b = latch.build(rng).bounds();
    let hook = latch.hook();
    assert_near(hook.z, 0.075 - 0.12 * 0.030 - 2.0 * MM, 0.01 * MM, "hook");
    assert_near(b.max.z, hook.z + 2.0 * MM, 0.01 * MM, "bail's front");
    assert_near(b.min.y, 0.0, 1e-6, "base underside");
    assert!(latch.holes().iter().all(|h| h.z > 0.0 && h.z < latch.hook().z));
}

#[test]
fn toggle_clamps_bolt_down_and_clamp_where_they_say() {
    for seed in 0..6 {
        let rng = &mut Rng::new(seed);
        let mut clamp = ToggleClamp::sample(rng);
        clamp.kind = ToggleKind::Vertical;
        clamp.arm = 80.0;
        let part = clamp.build(rng);
        let b = part.bounds();
        assert_near(b.min.y, clamp.clamp_point().y.min(0.0), 0.01 * MM, "bottom");
        assert_eq!(clamp.thread().d, 8.0);
        let r = 0.5 * clamp.hole_diameter();
        for h in clamp.holes() {
            let inside = vertices(&part)
                .filter(|v| v.y < clamp.thickness() + 1e-5 && v.y > -1e-5 && Vec3::new(v.x - h.x, 0.0, v.z - h.z).length() < 0.9 * r)
                .count();
            assert_eq!(inside, 0, "base material in the hole at {h}");
        }
        let p = clamp.clamp_point();
        assert!(vertices(&part).any(|v| (v - p).length() < 1e-5), "no pad at {p}");
    }
}

#[test]
fn fixture_elements_report_their_lengths() {
    for seed in 0..6 {
        let rng = &mut Rng::new(seed);
        let pin = LocatingPin::sample(rng);
        let b = pin.build(rng).bounds();
        assert_near(b.max.y, pin.tip(), 0.01 * MM, "locating pin tip");
        assert_near(b.min.y, -pin.shank_length(), 0.01 * MM, "locating pin shank");

        let plunger = IndexingPlunger::with_thread(12.0, rng).expect("M12 plunger");
        let b = plunger.build(rng).bounds();
        assert_near(b.min.y, -plunger.pin_protrusion(), 0.01 * MM, "plunger pin");
        assert_eq!(plunger.thread(), (0.012, 0.0015));

        let qr = QuickReleasePin::sample(rng);
        assert_near(qr.build(rng).bounds().min.y, qr.tip(), 0.01 * MM, "ball-lock pin tip");

        let bushing = DrillBushing::for_bore(8.0, rng).expect("8 mm bushing");
        assert_eq!(bushing.outer, 12.0);
        let b = bushing.build(rng).bounds();
        assert_near(b.max.y - b.min.y, bushing.length * MM, 1e-5, "bushing length");
        let outer = bushing.head().map_or(0.5 * bushing.outer * MM, |h| h.0);
        assert_near(b.max.x, outer, 0.01 * MM, "bushing outside");

        let eye = LiftingEyeNut::with_thread(16.0, rng).expect("M16 eye nut");
        let b = eye.build(rng).bounds();
        assert_near(b.min.y, 0.0, 1e-6, "eye nut face");
        assert_near(b.max.y, eye.height(), 0.03 * eye.height(), "eye nut height");
        assert_near(b.max.z, eye.collar().0, 0.01 * MM, "collar radius");

        let lock = QuarterTurnLock::sample(rng);
        let part = lock.build(rng);
        let b = part.bounds();
        assert!(b.min.y < -lock.body_length(), "{b:?}");
        if lock.drive != LockDrive::Wing {
            assert_near(b.max.y, lock.flange().1, 1e-5, "flange height");
        }
        let flange = vertices(&part).filter(|v| v.y > 0.0).map(|v| Vec3::new(v.x, 0.0, v.z).length()).fold(0.0, f32::max);
        assert_near(flange, lock.flange().0, 0.01 * MM, "flange radius");
    }
}

#[test]
fn handwheels_have_their_bore() {
    for seed in 0..6 {
        let rng = &mut Rng::new(seed);
        let mut wheel = Handwheel::sample(rng);
        wheel.diameter = 160.0;
        wheel.bore = Handwheel::standard_bore(160.0);
        let part = wheel.build(rng);
        let bore = vertices(&part).map(|v| Vec3::new(v.x, 0.0, v.z).length()).fold(f32::MAX, f32::min);
        assert_near(bore, 0.5 * wheel.bore * MM, 0.01 * MM, "bore");
        let b = part.bounds();
        assert_near(b.max.x - b.min.x, 0.160, 0.005, "rim diameter");
        let hub_top = vertices(&part)
            .filter(|v| Vec3::new(v.x, 0.0, v.z).length() < 0.5 * wheel.bore * MM + 1.0 * MM)
            .map(|v| v.y)
            .fold(f32::MIN, f32::max);
        assert_near(hub_top, wheel.hub_length(), 0.01 * MM, "hub length");
    }
}

#[test]
fn clamping_levers_reach_out_along_x() {
    let rng = &mut Rng::new(9);
    let mut lever = ClampingLever::with_thread(10.0, rng).expect("M10 lever");
    lever.stud = Some(40.0);
    let b = lever.build(rng).bounds();
    assert_near(b.min.y, -0.040, 0.01 * MM, "stud");
    assert_near(b.max.x, lever.length(), 0.01 * lever.length(), "lever length");
}

#[test]
fn building_is_deterministic() {
    assert_deterministic(|r| StarKnob::sample(r).build(r));
    assert_deterministic(|r| Castor::sample(r).build(r));
    assert_deterministic(|r| ToggleClamp::sample(r).build(r));
    assert_deterministic(|r| Hinge::sample(r).build(r));
    assert_deterministic(|r| LevellingFoot::sample(r).build(r));
}

#[test]
fn castors_with_a_bolt_through_the_wheel_have_no_symmetry() {
    assert_symmetry_holds("castor", 0..24);
}
