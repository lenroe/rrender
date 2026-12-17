use rrender_industrial::Part;
use rrender_industrial::families::seals::{
    BackupRing, BackupStyle, Elastomer, FlatGasket, GasketStyle, ORing, RadialShaftSeal, RodSeal, RodStyle, VRing,
};
use rrender_model::Rng;

mod common;

use common::{assert_deterministic, assert_near, assert_seeds_checked};

const MM: f32 = 0.001;

fn across(part: &Part) -> f32 {
    let b = part.bounds();
    b.max.x - b.min.x
}

#[test]
fn v_rings_and_back_up_rings_reach_where_they_say() {
    for seed in 0..4 {
        let mut rng = Rng::new(seed);
        let v = VRing::sample(&mut rng);
        let b = v.build(&mut rng).bounds();
        assert_near(b.min.y, 0.0, 1e-5, "the heel");
        assert!(b.max.y <= v.free_width() + 1e-6, "the lip beyond its free width");
        assert_near(b.max.y, v.free_width(), 0.03 * v.free_width(), "the lip's free width");

        let o = ORing::sample(&mut rng);
        let backup = BackupRing::for_o_ring(&o, BackupStyle::Solid, &mut rng);
        assert_eq!((backup.inner, backup.o_ring), (o.inner, o.section), "a back-up ring for its O-ring");
        let part = backup.build(&mut rng);
        let inside = part.pieces.iter().flat_map(|p| p.mesh.positions.iter()).map(|v| v.x.hypot(v.z)).fold(f32::MAX, f32::min);
        assert!(2.0 * inside >= o.inner_diameter() - 0.05 * MM, "the back-up ring clears the O-ring's bore");
    }
}

#[test]
fn o_ring_and_its_gland() {
    let mut rng = Rng::new(4);
    let o = ORing::with_inner(20.0, 2.5, &mut rng).expect("a metric section");
    let part = o.build(&mut rng);
    let b = part.bounds();
    assert_near(across(&part), o.outer_diameter(), 0.03 * 2.5 * MM, "outside diameter");
    assert_near(b.max.y - b.min.y, 2.5 * MM, 0.02 * 2.5 * MM, "section");
    assert!(o.gland_depth() < 2.5 * MM && o.gland_width() > 2.5 * MM);
    let on_groove = ORing::for_groove(25.0, 2.5, &mut rng).expect("a groove");
    assert!(on_groove.inner < 25.0 && on_groove.inner > 23.0);
    assert!(ORing::with_inner(20.0, 2.7, &mut rng).is_none());
}

#[test]
fn shaft_and_hydraulic_seals_fit_their_housings() {
    let mut rng = Rng::new(9);
    let mut seal = RadialShaftSeal::with_size(20.0, 35.0, &mut rng).expect("a DIN 3760 size");
    seal.elastomer = Elastomer::FkmBrown;
    let (shaft, bore, width) = seal.dimensions();
    let part = seal.build(&mut rng);
    let b = part.bounds();
    assert_near(across(&part), bore, 0.01 * MM, "bore");
    assert_near(b.min.y, 0.0, 1e-6, "air side");
    assert_near(b.max.y, width, 0.01 * MM, "width");
    assert!(part.name.contains("FKM"));
    assert!(shaft < bore);

    let rod = RodSeal::for_rod(40.0, &mut rng);
    let groove = rod.groove();
    let part = rod.build(&mut rng);
    let b = part.bounds();
    assert!(b.max.x <= 0.5 * groove.outer * 1.05 && b.max.y <= groove.height * 1.01, "inside its groove");
}

#[test]
fn flange_gasket_has_its_bolt_holes() {
    let mut rng = Rng::new(6);
    let gasket = FlatGasket::flange(50, true, &mut rng).expect("DN 50");
    assert_eq!(gasket.style, GasketStyle::Flange { dn: 50, full_face: true });
    let (holes, d) = gasket.holes();
    assert_eq!(holes.len(), 4);
    for h in &holes {
        assert_near(h.length(), 0.5 * 125.0 * MM, 1e-5, "bolt circle");
    }
    assert_near(d, 18.0 * MM, 1e-6, "bolt hole");
    let part = gasket.build(&mut rng);
    assert_near(across(&part), 165.0 * MM, 0.5 * MM, "outside diameter");
    assert_near(part.bounds().max.y, gasket.thickness * MM, 1e-5, "thickness");
}

#[test]
fn building_is_deterministic() {
    let seal = RadialShaftSeal::sample(&mut Rng::new(3));
    assert_deterministic(|r| seal.build(r));
    let gasket = FlatGasket::sample(&mut Rng::new(4));
    assert_deterministic(|r| gasket.build(r));
}

#[test]
fn the_o_ring_of_a_ptfe_seal_sits_at_mid_height_of_its_ring() {
    assert_seeds_checked("rod_seal", &[(174_231, "Step seal 25×40×12")]);
    let span = |part: &rrender_industrial::Part, piece: usize| {
        part.pieces[piece].positions().fold((f32::MAX, f32::MIN), |(lo, hi), p| (lo.min(p.y), hi.max(p.y)))
    };
    let mut seen = 0;
    for seed in 0..40 {
        let mut rng = Rng::new(seed);
        let seal = RodSeal::sample(&mut rng);
        if seal.style != RodStyle::StepSeal {
            continue;
        }
        let part = seal.build(&mut rng);
        let (ring, o_ring) = (span(&part, 0), span(&part, 1));
        assert_near(0.5 * (o_ring.0 + o_ring.1), 0.5 * (ring.0 + ring.1), 0.05 * MM, "O-ring height");
        assert!(o_ring.0 > ring.0 && o_ring.1 < ring.1, "seed {seed}: O-ring {o_ring:?} outside the ring {ring:?}");
        seen += 1;
    }
    assert!(seen > 5);
}
