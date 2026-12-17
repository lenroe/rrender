use glam::{Vec2, Vec3};
use rrender_industrial::assemblies::find;
use rrender_industrial::assembly::Assembly;
use rrender_model::Rng;

const MM: f32 = 0.001;

fn raw(kind: &str, seed: u64) -> Assembly {
    (find(kind).unwrap().generate)(&mut Rng::new(seed))
}

fn members<'a>(a: &'a Assembly, kinds: &'a [&str]) -> impl Iterator<Item = (usize, Vec3)> + 'a {
    a.members.iter().filter(move |m| kinds.contains(&a.parts[m.part].kind)).map(|m| (m.part, Vec3::from(m.at.translation)))
}

#[test]
fn gears_clear_the_shafts_they_are_not_on() {
    for seed in 0..8 {
        let a = raw("helical_gear_reducer", seed);
        let shafts: Vec<(Vec2, f32)> = members(&a, &["shaft"])
            .map(|(p, at)| {
                let b = a.parts[p].bounds();
                (Vec2::new(at.x, at.y), 0.5 * (b.max.x - b.min.x))
            })
            .collect();
        assert!(shafts.len() >= 2, "seed {seed}: {} shafts", shafts.len());
        for (p, at) in members(&a, &["spur_gear", "helical_gear"]) {
            let b = a.parts[p].bounds();
            let tip = 0.5 * (b.max.x - b.min.x).max(b.max.z - b.min.z);
            let axis = Vec2::new(at.x, at.y);
            for &(s, r) in &shafts {
                let d = s.distance(axis);
                assert!(d < 1e-4 || d > tip + r + 1.0 * MM, "seed {seed}: a gear of tip {tip} {d} m from a shaft of radius {r}");
            }
        }
    }
}

#[test]
fn shafts_turn_by_their_gears_ratios() {
    for seed in 0..6 {
        let a = raw("helical_gear_reducer", seed);
        let joints = &a.articulation.joints;
        assert_eq!(joints[0].name, "input");
        let output = joints.iter().find(|j| j.name == "output").expect("an output joint");
        let ratio: f32 =
            a.name.split("i = ").nth(1).and_then(|s| s.split(',').next()).and_then(|s| s.parse().ok()).expect("a ratio in the name");
        let multiplier = output.mimic.as_ref().expect("the output follows the input").multiplier.abs();
        assert!((1.0 / multiplier - ratio).abs() < 0.06 * ratio, "seed {seed}: 1/{multiplier} vs i = {ratio}");
    }
}

#[test]
fn belts_lie_in_their_pulleys_planes() {
    for seed in 0..6 {
        let a = raw("belt_drive", seed);
        let pulleys: Vec<f32> = members(&a, &["v_belt_pulley", "poly_v_pulley"]).map(|(_, at)| at.z).collect();
        assert_eq!(pulleys.len(), 2);
        assert!((pulleys[0] - pulleys[1]).abs() < 1e-5, "seed {seed}: pulleys out of line");
        let belts: Vec<_> = a.dressings.iter().filter(|d| d.part.name.contains("belt")).collect();
        assert!(!belts.is_empty(), "seed {seed}: no belt");
        for d in belts {
            let b = d.part.bounds();
            let (z, width) = (b.center().z, b.max.z - b.min.z);
            assert!(z > pulleys[0] && z < pulleys[0] + 0.12, "seed {seed}: a belt at {z} off its pulleys at {}", pulleys[0]);
            assert!(width < 0.05, "seed {seed}: {width}");
        }
    }
}
