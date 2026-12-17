use glam::Vec3;
use rrender_industrial::families::screws::Coating;
use rrender_industrial::families::washers::{CupWasher, PlainWasher, Series, TabWasher};
use rrender_industrial::metric::Metric;
use rrender_model::Rng;

mod common;

use common::{assert_deterministic, assert_near, assert_seeds_checked, positions};

const MM: f32 = 0.001;

fn radius(p: &Vec3) -> f32 {
    p.x.hypot(p.z)
}

#[test]
fn a_plain_washer_is_exactly_as_thick_as_it_says() {
    for series in [Series::Normal, Series::Small, Series::Large] {
        let mut rng = Rng::new(11);
        let mut w = PlainWasher::sample(series, &mut rng);
        w.size = Metric::of(10.0);
        w.thickness = 1.8;
        let b = w.build(&mut rng).bounds();
        assert_near(b.min.y, 0.0, 1e-6, "lower face");
        assert_near(b.max.y, 1.8 * MM, 1e-6, "upper face");
        let outer = w.diameters().1;
        assert_near(b.max.x - b.min.x, outer, 0.015 * outer, "outside diameter");
    }
    let nominal = PlainWasher::new(Series::Normal, Metric::of(6.0), Coating::Zinc);
    assert_near(nominal.thickness(), Metric::of(6.0).washer().0, 1e-7, "ISO 7089 thickness");
}

#[test]
fn a_cup_washer_takes_an_inch_thread() {
    let mut rng = Rng::new(5);
    let washer = CupWasher::of(Metric::unified("12-24"), &mut rng);
    let part = washer.build(&mut rng);
    assert!(part.name.contains("12-24 UNC"), "{}", part.name);
    assert_near(part.bounds().max.x * 2.0, washer.outside(), 0.02 * washer.outside(), "cup washer outside");
}

#[test]
fn a_tab_washers_tang_is_as_wide_as_it_says() {
    for seed in 0..4 {
        let mut rng = Rng::new(seed);
        let w = TabWasher::sample(&mut rng);
        let (r_in, tang) = (0.5 * w.diameters().0, w.tang_width());
        let points = positions(&w.build(&mut rng));
        assert!(points.iter().any(|p| p.x > 0.0 && p.z.abs() < 0.4 * tang && radius(p) < r_in - 0.5 * MM), "the tang");
        assert!(
            points.iter().all(|p| p.z.abs() <= 0.55 * tang || p.z.abs() >= 0.8 * r_in || radius(p) > 0.98 * r_in),
            "nothing but the tang inside the bore"
        );
    }
}

#[test]
fn builds_are_deterministic() {
    let washer = PlainWasher::sample(Series::Normal, &mut Rng::new(9));
    assert_deterministic(|r| washer.build(r));
}

#[test]
fn large_spring_washers_collide_within_their_height() {
    assert_seeds_checked("spring_washer", &[(111, "DIN 127 B 30"), (237_583, "DIN 127 B 30")]);
}
