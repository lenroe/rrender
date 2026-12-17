use glam::Vec3;
use rrender_industrial::Part;
use rrender_industrial::families::nuts::{CageNut, ClinchNut, HexNut, KnurledNut, RivetNut, RivetNutHead, TSlotNut};
use rrender_industrial::metric::Metric;
use rrender_model::Rng;

mod common;

use common::{assert_checked, assert_deterministic, assert_near, positions};

const MM: f32 = 0.001;

fn radius(p: &Vec3) -> f32 {
    p.x.hypot(p.z)
}

fn max_radius(part: &Part, ys: std::ops::Range<f32>) -> f32 {
    positions(part).iter().filter(|p| ys.contains(&p.y)).map(radius).fold(0.0, f32::max)
}

#[test]
fn a_hex_nut_reports_its_height_and_width() {
    for seed in 0..6 {
        let mut rng = Rng::new(seed);
        let mut n = HexNut::sample(&mut rng);
        (n.size, n.pitch, n.din) = (Metric::of(8.0), 1.25, false);
        let b = n.build(&mut rng).bounds();
        assert_near(b.min.y, 0.0, 1e-6, "bearing face");
        assert!(b.max.y > 0.95 * n.height() && b.max.y < 1.04 * n.height(), "nut height {} of {}", b.max.y, n.height());
        assert_near(n.height(), Metric::of(8.0).nut_height(), 1e-7, "ISO 4032 m");
        assert_near(b.max.z - b.min.z, n.across_flats(), 0.02 * n.across_flats(), "across flats");
    }
}

#[test]
fn sheet_metal_nuts_sit_on_the_sheet_at_the_origin() {
    let mut rng = Rng::new(7);
    let mut rivet = RivetNut::sample(&mut rng);
    (rivet.size, rivet.head, rivet.length) = (Metric::of(6.0), RivetNutHead::Flat, 15.0);
    let b = rivet.build(&mut rng).bounds();
    assert_near(b.max.y, rivet.head_height(), 1e-5, "flat head on the sheet");
    assert_near(b.min.y, rivet.head_height() - 0.015, 1e-5, "body's end");

    let mut clinch = ClinchNut::sample(&mut rng);
    (clinch.size, clinch.code) = (Metric::of(5.0), 2);
    let b = clinch.build(&mut rng).bounds();
    assert_near(b.min.y, -clinch.shank_length(), 1e-6, "shank in the sheet");
    assert!(b.max.y > 0.9 * clinch.height() && b.max.y < 1.15 * clinch.height(), "head {}", b.max.y);

    let mut cage = CageNut::sample(&mut rng);
    cage.rail = 2.0;
    let part = cage.build(&mut rng);
    assert!(part.bounds().max.y > 0.0 && part.bounds().max.y < 1.0 * MM, "front plate {}", part.bounds().max.y);
    assert!(part.bounds().min.y < -2.0 * MM, "cage behind the rail");
}

#[test]
fn a_knurled_nut_is_as_wide_as_it_says() {
    for seed in 0..6 {
        let mut rng = Rng::new(seed);
        let nut = KnurledNut::sample(&mut rng);
        let part = nut.build(&mut rng);
        let knurl = 2.0 * max_radius(&part, 0.7 * nut.height()..1.0);
        assert_near(knurl, nut.knurl_diameter(), 0.06 * nut.knurl_diameter(), "over the knurl");
        assert!(2.0 * max_radius(&part, 0.0..1.0) >= 0.95 * nut.bearing_diameter(), "the collar");
    }
}

#[test]
fn t_slot_nuts_keep_their_thread_inside_their_neck() {
    for slot in [6.0, 8.0, 10.0, 12.0, 14.0, 18.0, 22.0] {
        for seed in 0..6 {
            let rng = &mut Rng::new(seed);
            let nut = TSlotNut { slot, ..TSlotNut::sample(rng) };
            assert_checked("t_slot_nut", &nut.build(rng));
        }
    }
}

#[test]
fn builds_are_deterministic() {
    let part = HexNut::sample(&mut Rng::new(9));
    assert_deterministic(|r| part.build(r));
}
