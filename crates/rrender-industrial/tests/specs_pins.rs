use glam::Vec3;
use rrender_industrial::Part;
use rrender_industrial::families::pins::{
    BlindRivet, Circlip, ClevisPin, CoilInsert, DowelPin, ParallelKey, PlasticInsert, Standoff, StandoffStyle,
};
use rrender_industrial::metric::Metric;
use rrender_model::Rng;

mod common;

use common::{assert_deterministic, assert_near, assert_seeds_checked, positions};

const MM: f32 = 0.001;

fn radius(p: &Vec3) -> f32 {
    p.x.hypot(p.z)
}

fn max_radius(part: &Part, ys: std::ops::Range<f32>) -> f32 {
    positions(part).iter().filter(|p| ys.contains(&p.y)).map(radius).fold(0.0, f32::max)
}

#[test]
fn inserts_are_flush_at_the_origin() {
    let mut rng = Rng::new(2);
    let mut coil = CoilInsert::sample(&mut rng);
    (coil.size, coil.nominal) = (Metric::of(6.0), 1.5);
    let b = coil.build(&mut rng).bounds();
    assert_near(b.max.y, 0.0, 3e-5, "top coil flush (its rounded crest)");
    assert_near(b.min.y, -coil.length(), 3e-5, "bottom coil");

    let mut insert = PlasticInsert::sample(&mut rng);
    (insert.size, insert.length) = (Metric::of(3.0), 5.7);
    let b = insert.build(&mut rng).bounds();
    assert_near(b.max.y, 0.0, 1e-6, "insert flush");
    assert_near(b.min.y, -0.0057, 1e-6, "insert bottom");

    let mut standoff = Standoff::sample(&mut rng);
    (standoff.size, standoff.style, standoff.length, standoff.stud) = (Metric::of(3.0), StandoffStyle::MaleFemale, 12.0, 6.0);
    let b = standoff.build(&mut rng).bounds();
    assert_near(b.max.y, 0.012, 1e-6, "standoff top");
    assert_near(b.min.y, -0.006, 1e-6, "stud end");
    let female = Standoff::hex(Metric::unified("6-32"), 9.525, false, &mut rng);
    let part = female.build(&mut rng);
    assert!(part.name.starts_with("Hex standoff 6-32 UNC×3/8\" F-F"), "{}", part.name);
    assert_near(part.bounds().min.y, 0.0, 1e-6, "female bottom face");
    assert_near(part.bounds().max.y, 0.009525, 1e-6, "female top face");
}

#[test]
fn a_clevis_pin_is_drilled_where_it_says() {
    let mut rng = Rng::new(4);
    let mut pin = ClevisPin::sample(&mut rng);
    (pin.d, pin.length, pin.drilled, pin.hole_from_end) = (10.0, 40.0, true, 5.0);
    let part = pin.build(&mut rng);
    assert_near(part.bounds().min.y, -0.04, 1e-5, "pin end");
    let center = pin.hole_center();
    assert_near(center.y, -0.035, 1e-6, "hole 5 mm from the end");
    let r = 0.5 * pin.hole_diameter();
    let on_bore = positions(&part).iter().filter(|p| p.x.abs() < 0.003 && ((p.y - center.y).hypot(p.z) - r).abs() < 1e-5).count();
    assert!(on_bore > 16, "{on_bore} points on the split-pin hole");
}

#[test]
fn a_blind_rivets_flange_is_as_wide_as_it_says() {
    for seed in 0..6 {
        let mut rng = Rng::new(seed);
        let rivet = BlindRivet::sample(&mut rng);
        let (flange, _) = rivet.flange_size();
        assert_near(2.0 * max_radius(&rivet.build(&mut rng), 0.0..1.0), flange, 0.08 * flange, "rivet flange");
    }
}

#[test]
fn keys_and_rings_report_their_grooves() {
    for d in [12.0, 25.0, 40.0, 80.0] {
        let key = ParallelKey::for_shaft(d, 2.0 * d);
        let (t1, t2) = key.keyway_depths();
        let h = key.h * MM;
        assert!(t1 < h && t1 + t2 > h && t1 + t2 < h + 1.0 * MM, "{d} mm: t1 {t1}, t2 {t2}, h {h}");
    }
    for seed in 0..6 {
        let mut rng = Rng::new(seed);
        let ring = Circlip::sample(true, &mut rng);
        let inner = positions(&ring.build(&mut rng)).iter().map(radius).fold(f32::MAX, f32::min);
        assert!(2.0 * inner < ring.groove_diameter() && ring.groove_diameter() < ring.d1 * MM, "DIN 471 {}", ring.d1);
        let ring = Circlip::sample(false, &mut rng);
        let outer = max_radius(&ring.build(&mut rng), -1.0..1.0);
        assert!(2.0 * outer > ring.groove_diameter() && ring.groove_diameter() > ring.d1 * MM, "DIN 472 {}", ring.d1);
    }
}

#[test]
fn builds_are_deterministic() {
    let part = DowelPin::sample(&mut Rng::new(9));
    assert_deterministic(|r| part.build(r));
}

#[test]
fn tangless_coil_inserts_turn_end_over_end_onto_themselves() {
    assert_seeds_checked("coil_insert", &[(104, "M5×1D, tangless"), (123, "M10×3D, tangless")]);
    for seed in 0..40 {
        let mut rng = Rng::new(seed);
        let insert = CoilInsert::sample(&mut rng);
        let part = insert.build(&mut rng);
        assert!(part.symmetry.continuous.is_empty(), "seed {seed}: a helix is not round");
        assert_eq!(part.symmetry.discrete.len(), if insert.tanged { 0 } else { 1 }, "seed {seed}");
    }
}
