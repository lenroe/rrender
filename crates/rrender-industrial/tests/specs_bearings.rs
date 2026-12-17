use glam::Vec3;
use rrender_industrial::Part;
use rrender_industrial::families::bearings::{
    CamFollower, Closure, DeepGroove, GuideCarriage, GuideRail, LinearModule, LinearShaft, MountedHousing, MountedUnit,
    PlummerBlockHousing, RodEnd, SinteredBushing, Tapered,
};
use rrender_model::Rng;

mod common;

use common::near;

const MM: f32 = 0.001;

fn radial_extent(part: &Part) -> (f32, f32) {
    let r = part.pieces.iter().flat_map(|p| p.mesh.positions.iter()).map(|v| Vec3::new(v.x, 0.0, v.z).length());
    r.fold((f32::MAX, 0.0f32), |(lo, hi), r| (lo.min(r), hi.max(r)))
}

#[test]
fn deep_groove_by_designation_and_bore() {
    let mut rng = Rng::new(1);
    let mut b = DeepGroove::designated("608", &mut rng).unwrap();
    b.closures = (Closure::Shield, Closure::Shield);
    let part = b.build(&mut rng);
    let bounds = part.bounds();
    let (inner, outer) = radial_extent(&part);
    assert!(near(outer, 11.0 * MM, 0.05 * MM), "outside radius {outer}");
    assert!(near(inner, 4.0 * MM, 0.05 * MM), "bore radius {inner}");
    assert!(near(bounds.min.y, -3.5 * MM, 0.05 * MM) && near(bounds.max.y, 3.5 * MM, 0.05 * MM), "{bounds:?}");
    assert!(part.name.starts_with("608"), "{}", part.name);

    for d in [3.0, 8.0, 12.0, 25.0, 80.0] {
        let b = DeepGroove::with_bore(d, &mut rng).unwrap();
        assert!(near(b.size.d, d * MM, 1e-6), "{d}: {:?}", b.size);
        let (inner, _) = radial_extent(&b.build(&mut rng));
        assert!(near(inner, 0.5 * d * MM, 0.05 * MM), "{d}: bore radius {inner}");
    }
    assert!(DeepGroove::with_bore(13.0, &mut rng).is_none());
    assert!(DeepGroove::designated("6299", &mut rng).is_none());
    assert_eq!(DeepGroove::designated("6204", &mut rng).unwrap().size.outer, 47.0 * MM);
}

#[test]
fn tapered_bearing_sits_on_its_cup_face() {
    let mut rng = Rng::new(2);
    let t = Tapered::designated("30205", &mut rng).unwrap();
    let bounds = t.build(&mut rng).bounds();
    assert!(near(bounds.min.y, 0.0, 0.01 * MM), "{bounds:?}");
    assert!(near(bounds.max.y, t.boundary().width, 0.01 * MM), "{bounds:?}");
    assert!(near(bounds.max.x, 26.0 * MM, 0.05 * MM), "{bounds:?}");
}

#[test]
fn rail_and_carriage_share_a_frame() {
    let mut rng = Rng::new(3);
    let rail = GuideRail::new(20, false, 340.0, &mut rng).unwrap();
    let bounds = rail.build(&mut rng).bounds();
    assert!(near(bounds.min.z, 0.0, 1e-5) && near(bounds.max.z, 0.34, 1e-5), "{bounds:?}");
    assert!(near(bounds.min.y, 0.0, 1e-5) && near(bounds.max.y, rail.section().1, 1e-5), "{bounds:?}");
    let (holes, bolt) = rail.holes();
    assert_eq!(holes.len(), 6);
    assert!(near(holes[0], 0.34 - holes[5], 1e-6) && near(holes[1] - holes[0], 0.06, 1e-6), "{holes:?}");
    assert!(near(bolt, 6.0 * MM, 1e-6));

    let carriage = GuideCarriage::for_rail(&rail, &mut rng).unwrap();
    let part = carriage.build(&mut rng);
    let b = part.bounds();
    assert!(near(b.max.y, carriage.height(), 0.05 * MM), "{b:?}");
    assert!(b.min.y > rail.section().1 * 0.1 && b.min.y < rail.section().1, "it straddles the rail: {b:?}");
    assert!(near(b.min.z, -0.5 * carriage.length(), 0.05 * MM), "{b:?}");
    assert!(near(2.0 * b.max.x, carriage.width(), 0.05 * MM), "{b:?}");
    let (holes, _) = carriage.holes();
    assert_eq!(holes.len(), 4);
    assert!(holes.iter().all(|h| near(h.y, carriage.height(), 1e-6)));
    let (z0, z1) = rail.travel(&carriage);
    assert!(near(z0 + z1, 0.34, 1e-6) && z1 > z0);
    assert!(GuideCarriage::for_rail(&GuideRail::new(35, false, 200.0, &mut rng).unwrap(), &mut rng).is_none());
}

#[test]
fn shafts_and_bushings_follow_their_length() {
    let mut rng = Rng::new(4);
    let shaft = LinearShaft::new(8.0, 340.0, &mut rng);
    let part = shaft.build(&mut rng);
    let b = part.bounds();
    assert!(near(b.min.y, 0.0, 1e-6) && near(b.max.y, 0.34, 1e-6), "{b:?}");
    assert!(near(radial_extent(&part).1, 4.0 * MM, 0.01 * MM));

    let mut bushing = SinteredBushing::with_bore(10.0, &mut rng).unwrap();
    bushing.length = 16.0;
    bushing.flange = None;
    let part = bushing.build(&mut rng);
    let b = part.bounds();
    assert!(near(b.min.y, 0.0, 1e-6) && near(b.max.y, 16.0 * MM, 1e-6), "{b:?}");
    let (inner, outer) = radial_extent(&part);
    assert!(near(inner, 5.0 * MM, 0.02 * MM) && near(outer, 0.5 * bushing.outer * MM, 0.02 * MM), "{inner} {outer}");
    assert!(SinteredBushing::with_bore(11.0, &mut rng).is_none());
}

#[test]
fn housings_put_the_shaft_where_they_say() {
    let mut rng = Rng::new(5);
    let unit = MountedUnit::with_bore(25.0, MountedHousing::Pillow, &mut rng).unwrap();
    let part = unit.build(&mut rng);
    assert!(near(part.bounds().min.y, 0.0, 1e-6));
    assert_eq!(unit.axis(), Vec3::Z);
    let center = unit.center();
    let from_axis = |v: &Vec3| Vec3::new(v.x, v.y - center.y, 0.0).length();
    let nearest = |link: usize| {
        part.pieces.iter().filter(|p| p.link == link).flat_map(|p| p.mesh.positions.iter()).map(from_axis).fold(f32::MAX, f32::min)
    };
    assert!(nearest(0) > 12.5 * MM, "housing {}", nearest(0));
    let at_bore = part
        .pieces
        .iter()
        .filter(|p| p.link == 1)
        .flat_map(|p| p.mesh.positions.iter())
        .filter(|v| near(from_axis(v), 12.5 * MM, 0.01 * MM));
    assert!(at_bore.count() > 100);
    let (holes, _) = unit.bolt_holes();
    assert_eq!(holes.len(), 2);

    let flange = MountedUnit::with_bore(25.0, MountedHousing::Square, &mut rng).unwrap();
    assert_eq!(flange.bolt_holes().0.len(), 4);
    let part = flange.build(&mut rng);
    let housing_bottom =
        part.pieces.iter().filter(|p| p.link == 0).flat_map(|p| p.mesh.positions.iter()).map(|v| v.y).fold(f32::MAX, f32::min);
    assert!(near(housing_bottom, 0.0, 1e-6), "{housing_bottom}");

    let block = PlummerBlockHousing::for_shaft(40.0, &mut rng).unwrap();
    assert!(near(block.bearing_seat(), 85.0 * MM, 1e-6) && near(block.center_height(), 60.0 * MM, 1e-6));
    assert!(near(block.build(&mut rng).bounds().min.y, 0.0, 1e-6));
}

#[test]
fn rod_end_shank_reaches_its_length() {
    let mut rng = Rng::new(6);
    for female in [true, false] {
        let mut r = RodEnd::with_bore(10.0, &mut rng).unwrap();
        r.female = female;
        let b = r.build(&mut rng).bounds();
        assert!(near(b.max.x, r.length(), 0.1 * MM), "female {female}: {b:?} vs {}", r.length());
        assert!(near(r.thread().0, 10.0 * MM, 1e-6));
    }
}

#[test]
fn cam_followers_and_modules_mount_where_they_say() {
    for seed in 0..4 {
        let mut rng = Rng::new(seed);
        let cam = CamFollower::stud(*rng.choose(&[16.0, 22.0, 32.0]), &mut rng).expect("an NUKR size");
        let (d, _, length) = cam.stud_thread().expect("a stud type");
        let part = cam.build(&mut rng);
        assert!(near(part.bounds().min.y, cam.seat() - length, 0.05 * MM), "stud end {} vs {}", part.bounds().min.y, cam.seat() - length);
        let tip = part.pieces.iter().flat_map(|p| p.mesh.positions.iter()).filter(|v| v.y < cam.seat() - 0.5 * length);
        assert!(near(2.0 * tip.map(|v| v.x.hypot(v.z)).fold(0.0, f32::max), d, 0.03 * d), "the stud's thread");

        let module = LinearModule::sample(&mut rng);
        let part = module.build(&mut rng);
        let points: Vec<Vec3> = part.pieces.iter().flat_map(|p| p.mesh.positions.iter().copied()).collect();
        let (holes, d) = module.carriage_holes();
        assert_eq!(holes.len(), 4);
        for h in holes {
            assert!(near(h.y, module.carriage_top().y, 1e-6), "on the carriage's top");
            let near_axis = |v: &&Vec3| v.y > h.y - 2.0 * MM && v.y <= h.y + 1e-5;
            let from_axis = |v: &Vec3| (v.x - h.x).hypot(v.z - h.z);
            assert!(points.iter().filter(near_axis).all(|v| from_axis(v) > 0.38 * d), "material in the hole at {h}");
            assert!(points.iter().filter(near_axis).any(|v| from_axis(v) < 0.6 * d), "no hole at {h}");
        }
    }
}

#[test]
fn builds_repeat() {
    let spec = DeepGroove::sample(&mut Rng::new(7));
    let (a, b) = (spec.build(&mut Rng::new(8)), spec.build(&mut Rng::new(8)));
    assert_eq!(a.name, b.name);
    assert_eq!(a.pieces.len(), b.pieces.len());
    for (p, q) in a.pieces.iter().zip(&b.pieces) {
        assert_eq!(p.mesh.positions, q.mesh.positions);
    }
    let rail = GuideRail::sample(&mut Rng::new(9));
    assert_eq!(rail.build(&mut Rng::new(10)).bounds(), rail.build(&mut Rng::new(10)).bounds());
}
