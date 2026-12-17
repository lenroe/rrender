use glam::Vec3;
use rrender_industrial::Part;
use rrender_industrial::detail::Detail;
use rrender_industrial::families::screws::{
    self, CapScrew, CarriageBolt, Coating, CountersunkSocketScrew, HexBolt, MachineForm, MachineScrew, Stud, ThreadedRod,
};
use rrender_industrial::metric::{Fit, Metric};
use rrender_model::Rng;

mod common;

use common::{assert_deterministic, assert_near, assert_symmetry_holds, positions};

const MM: f32 = 0.001;

fn radius(p: &Vec3) -> f32 {
    p.x.hypot(p.z)
}

fn max_radius(part: &Part, ys: std::ops::Range<f32>) -> f32 {
    positions(part).iter().filter(|p| ys.contains(&p.y)).map(radius).fold(0.0, f32::max)
}

#[test]
fn a_cap_screw_follows_its_size_and_length() {
    for seed in 0..6 {
        let mut rng = Rng::new(seed);
        let mut s = CapScrew::sample(&mut rng);
        (s.size, s.length, s.coating) = (Metric::of(5.0), 16.0, Coating::BlackOxide);
        let part = s.build(&mut rng);
        let b = part.bounds();
        assert!(part.name.contains("M5") && part.name.contains("×16") && part.name.contains("black oxide"), "{}", part.name);
        assert_near(b.min.y, -0.016, 1e-5, "the point 16 mm under the bearing face");
        assert!(b.max.y > 0.96 * s.head_height() && b.max.y < s.head_height() + 0.2 * MM, "head top {} of {}", b.max.y, s.head_height());
        assert_near(b.max.x - b.min.x, s.bearing_diameter(), 0.02 * s.bearing_diameter(), "head diameter");
    }
}

#[test]
fn hex_bolts_and_countersunk_screws_sit_where_their_frames_say() {
    let mut rng = Rng::new(3);
    let mut bolt = HexBolt::sample(&mut rng);
    (bolt.size, bolt.length, bolt.full_thread) = (Metric::of(8.0), 40.0, false);
    let part = bolt.build(&mut rng);
    assert_near(part.bounds().min.y, -0.04, 1e-5, "bolt point");
    assert_near(bolt.thread_length(), 22.0 * MM, 1e-6, "b = 2d + 6");
    assert_near(part.bounds().max.z - part.bounds().min.z, bolt.across_flats(), 0.02 * bolt.across_flats(), "across flats");

    let mut csk = CountersunkSocketScrew::sample(&mut rng);
    (csk.size, csk.length) = (Metric::of(6.0), 20.0);
    let b = csk.build(&mut rng).bounds();
    assert_near(b.max.y, csk.head_height(), 1e-5, "flush top");
    assert_near(b.max.y - b.min.y, 0.02, 1e-5, "length includes the head");

    let mut pan = MachineScrew::sample(MachineForm::CrossPan, &mut rng);
    (pan.size, pan.length) = (Metric::of(4.0), 12.0);
    let b = pan.build(&mut rng).bounds();
    assert_near(b.min.y, -0.012, 1e-5, "machine screw point");
    assert!(b.max.y > 0.94 * pan.head_height() && b.max.y < 1.03 * pan.head_height(), "pan head {}", b.max.y);
}

#[test]
fn unified_machine_screws_take_inch_threads() {
    let mut rng = Rng::new(5);
    let mut rack = MachineScrew::sample(MachineForm::TorxPan, &mut rng);
    (rack.size, rack.length, rack.coating) = (Metric::unified("10-32"), 12.7, Coating::BlackZincNickel);
    let part = rack.build_with(Detail::Plain, &mut rng);
    assert!(part.name.starts_with("ASME B18.6.3 10-32 UNF×1/2\""), "{}", part.name);
    assert_near(part.bounds().min.y, -0.0127, 1e-5, "plain shank's point");
    assert_near(rack.bearing_diameter(), 9.4 * MM, 1e-6, "rack screw head");

    let mut drive = MachineScrew::sample(MachineForm::CrossCountersunk, &mut rng);
    (drive.size, drive.length) = (Metric::unified("6-32"), 4.7625);
    let b = drive.build(&mut rng).bounds();
    assert_near(b.max.y - b.min.y, 4.7625 * MM, 1e-5, "flat head length includes the head");

    let names: Vec<String> = (0..200).map(|s| MachineScrew::sample(MachineForm::CrossPan, &mut Rng::new(s)).build(&mut rng).name).collect();
    assert!(names.iter().any(|n| n.contains(" UN")) && !names.iter().any(|n| n.contains("M2.8") || n.contains("M4.8")));
}

#[test]
fn screw_washer_plate_and_nut_stack() {
    let size = Metric::of(8.0);
    let (washer, plate) = (size.washer().0, 0.012);
    let nut = size.nut_height();
    let grip = 2.0 * washer + plate;
    let length = screws::length_through(size, grip, nut);
    assert!(length * MM >= grip + nut + 2.0 * size.pitch * MM, "{length} mm");
    assert!(length * MM < grip + nut + 2.0 * size.pitch * MM + 0.005, "{length} mm is the shortest that does");
    assert_eq!(screws::length_into(size, 0.01, 1.5), 25.0);
    assert_near(size.clearance_hole(Fit::Medium), 9.0 * MM, 1e-7, "ISO 273 medium");
    assert_near(size.clearance_hole(Fit::Fine), 8.4 * MM, 1e-7, "ISO 273 fine");
    assert_near(size.counterbore().0, 15.0 * MM, 1e-7, "DIN 974");
    assert_near(size.tap_drill(), 6.75 * MM, 1e-7, "tap drill");
}

#[test]
fn rods_and_studs_start_at_the_origin() {
    let mut rng = Rng::new(5);
    let mut rod = ThreadedRod::sample(&mut rng);
    (rod.size, rod.length) = (Metric::of(8.0), 340.0);
    let b = rod.build(&mut rng).bounds();
    assert_near(b.min.y, 0.0, 1e-6, "rod start");
    assert_near(b.max.y, 0.34, 1e-5, "rod end");

    let mut stud = Stud::sample(&mut rng);
    (stud.size, stud.length, stud.metal_end) = (Metric::of(10.0), 60.0, 1.25);
    let part = stud.build(&mut rng);
    assert!(part.name.starts_with("DIN 939"), "{}", part.name);
    assert_near(part.bounds().min.y, -stud.metal_end_length(), 1e-5, "metal end");
    assert_near(part.bounds().max.y, 0.06, 1e-5, "nut end");
}

#[test]
fn a_carriage_bolt_has_a_square_neck_over_a_round_shank() {
    for seed in 0..6 {
        let mut rng = Rng::new(seed);
        let bolt = CarriageBolt::sample(&mut rng);
        let part = bolt.build(&mut rng);
        let (d, neck) = (bolt.size.d * MM, bolt.neck_depth());
        let corners = max_radius(&part, -1.01 * neck..-0.5 * neck);
        assert!(corners > 0.6 * d, "square neck {corners} of d {d}");
        assert!(max_radius(&part, -1.0..-1.3 * neck) < 0.53 * d, "round shank below the neck");
    }
}

#[test]
fn builds_are_deterministic() {
    let part = CapScrew::sample(&mut Rng::new(9));
    assert_deterministic(|r| part.build(r));
}

#[test]
#[should_panic(expected = "ISO 14579 has no size 24")]
fn a_torx_cap_screw_has_no_m24() {
    let mut rng = Rng::new(1);
    let mut s = CapScrew::sample_drive(&mut rng, true);
    s.size = Metric::of(24.0);
    s.build(&mut rng);
}

#[test]
fn coarse_plastic_threads_are_not_declared_symmetric() {
    assert_symmetry_holds("plastic_forming_screw", 0..24);
}
