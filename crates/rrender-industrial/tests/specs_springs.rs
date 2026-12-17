use rrender_industrial::Part;
use rrender_industrial::families::springs::{
    CompressionSpring, DieLoad, DieSpring, DiscSpring, ExtensionSpring, Fitting, GasSpring, Hook, SpringFinish, SpringPlunger, WaveSpring,
};
use rrender_model::Rng;

mod common;

use common::{assert_deterministic, assert_near};

const MM: f32 = 0.001;

fn across(part: &Part) -> f32 {
    let b = part.bounds();
    b.max.x - b.min.x
}

#[test]
fn compression_spring_has_the_asked_size() {
    let spring = CompressionSpring::new(1.0, 10.0, 30.0, SpringFinish::Stainless).expect("a standard size");
    assert_near(spring.free_length(), 30.0 * MM, 0.05 * MM, "free length");
    let part = spring.build(&mut Rng::new(1));
    let b = part.bounds();
    assert_near(b.min.y, 0.0, 0.01 * MM, "bottom end plane");
    assert_near(b.max.y, spring.free_length(), 0.01 * MM, "top end plane");
    assert_near(across(&part), spring.outer_diameter(), 0.05 * MM, "outside diameter");
    assert!(CompressionSpring::new(1.0, 30.0, 30.0, SpringFinish::Bright).is_none(), "index 29 is out of range");
    assert!(CompressionSpring::new(1.0, 10.0, 4.0, SpringFinish::Bright).is_none(), "too short");
}

#[test]
fn overriding_a_sampled_spring_changes_its_geometry() {
    let mut rng = Rng::new(7);
    let mut spring = CompressionSpring::sample(&mut rng);
    spring.active = 6.5;
    spring.pitch = 2.0 * spring.wire;
    spring.cone = None;
    let before = spring.free_length();
    spring.pitch *= 1.5;
    assert!(spring.free_length() > before);
    let part = spring.build(&mut rng);
    assert_near(part.bounds().max.y, spring.free_length(), 0.01 * MM, "free length");
}

#[test]
fn die_spring_fits_its_hole_and_rod() {
    let spring = DieSpring::new(20.0, 51.0, DieLoad::Heavy).expect("an ISO 10243 size");
    let part = spring.build(&mut Rng::new(3));
    let b = part.bounds();
    assert_near(b.max.y - b.min.y, spring.free_length(), 0.2 * MM, "free length");
    let width = across(&part);
    assert!(width < spring.hole_diameter() && width > 0.95 * spring.hole_diameter(), "outside {width} in the hole");
    assert!(DieSpring::new(21.0, 51.0, DieLoad::Light).is_none());
}

#[test]
fn extension_spring_hooks_bear_inside_their_loops() {
    let mut rng = Rng::new(11);
    let mut spring = ExtensionSpring::sample(&mut rng);
    spring.hooks = (Hook::Center, Hook::Center);
    let (bottom, top) = spring.hook_points();
    let part = spring.build(&mut rng);
    let b = part.bounds();
    let d = spring.wire * MM;
    assert_near(b.max.y, top.y + d, 0.05 * d, "top loop's far end");
    assert_near(b.min.y, bottom.y - d, 0.05 * d, "bottom loop's far end");
}

#[test]
fn disc_and_wave_spring_heights_match() {
    let mut rng = Rng::new(5);
    let mut disc = DiscSpring::for_rod("B", 10.0, &mut rng).expect("a disc for a 10 mm rod");
    assert!(disc.inner >= 10.1);
    disc.stack = 4;
    let part = disc.build(&mut rng);
    assert_near(part.bounds().max.y, disc.height(), 0.05 * disc.thickness * MM, "stack height");
    assert_near(across(&part), disc.outer_diameter(), 0.01 * disc.outer_diameter(), "outside diameter");

    let single = DiscSpring::with_outer("A", 40.0, &mut rng).expect("EN 16983 A 40");
    assert_eq!((single.outer, single.stack), (40.0, 1));
    assert_near(across(&single.build(&mut rng)), 40.0 * MM, 0.4 * MM, "a 40 mm disc");
    assert!(DiscSpring::with_outer("A", 41.0, &mut rng).is_none(), "no 41 mm disc");

    let wave = WaveSpring::sample(&mut rng);
    let part = wave.build(&mut rng);
    assert_near(part.bounds().max.y, wave.free_height(), 0.01 * MM, "free height");
}

#[test]
fn gas_spring_mount_points_are_its_ends() {
    let mut rng = Rng::new(2);
    let mut spring = GasSpring::new(8.0, 18.0, 100.0, &mut rng).expect("a catalog size");
    spring.fittings = (Fitting::Thread, Fitting::Thread);
    let (bottom, top) = spring.mount_points();
    let part = spring.build(&mut rng);
    let b = part.bounds();
    assert_near(b.min.y, bottom.y, 0.01 * MM, "bottom stud's tip");
    assert_near(b.max.y, top.y, 0.01 * MM, "top stud's tip");
    assert_near(spring.extended_length(), top.y - bottom.y, 1e-6, "extended length");
}

#[test]
fn plungers_reach_where_they_say() {
    for seed in 0..4 {
        let mut rng = Rng::new(seed);
        let plunger = SpringPlunger::sample(&mut rng);
        let b = plunger.build(&mut rng).bounds();
        assert_near(b.min.y, -plunger.nose_reach(), 0.05 * MM, "the nose out of the front face");
    }
}

#[test]
fn building_is_deterministic() {
    let spring = CompressionSpring::sample(&mut Rng::new(1));
    assert_deterministic(|r| spring.build(r));
    let gas = GasSpring::sample(&mut Rng::new(2));
    assert_deterministic(|r| gas.build(r));
}
