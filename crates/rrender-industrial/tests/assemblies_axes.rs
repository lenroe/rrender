use glam::{Affine3A, Vec3};
use rrender_industrial::assemblies::family;
use rrender_industrial::assembly::Assembly;
use rrender_model::Rng;

const SEEDS: u64 = 5;

fn variants(name: &str) -> impl Iterator<Item = (u64, Assembly)> + '_ {
    let kind = family("axes").unwrap().iter().find(|k| k.name == name).unwrap_or_else(|| panic!("no kind {name}"));
    (0..SEEDS).map(move |seed| (seed, kind.generate(&mut Rng::new(seed * 31 + 5))))
}

fn members<'a>(a: &'a Assembly, kind: &'a str) -> impl Iterator<Item = Affine3A> + 'a {
    a.members.iter().filter(move |m| a.parts[m.part].kind == kind).map(|m| m.at)
}

fn off_axis(p: Vec3, at: Vec3, dir: Vec3) -> f32 {
    let d = p - at;
    (d - dir * d.dot(dir)).length()
}

#[test]
fn nuts_sit_on_their_screws() {
    for (name, screw, nut) in [("ball_screw_axis", "ball_screw", "ball_nut"), ("lead_screw_stage", "lead_screw", "lead_screw_nut")] {
        for (seed, a) in variants(name) {
            let s = members(&a, screw).next().unwrap_or_else(|| panic!("{name} seed {seed}: no screw"));
            let n = members(&a, nut).next().unwrap_or_else(|| panic!("{name} seed {seed}: no nut"));
            let (axis, origin) = (s.transform_vector3(Vec3::Y).normalize(), s.translation.into());
            let size = a.members.iter().find(|m| a.parts[m.part].kind == nut).map(|m| a.parts[m.part].size()).unwrap_or(0.0);
            let off = off_axis(n.translation.into(), origin, axis);
            assert!(off < 0.15 * size, "{name} seed {seed}: the nut is {off} m off the screw's axis");
            assert!(n.transform_vector3(Vec3::Y).normalize().dot(axis) > 0.9999, "{name} seed {seed}: the nut is not coaxial");
        }
    }
}

#[test]
fn slides_and_tables_are_held() {
    for name in ["ball_screw_axis", "lead_screw_stage", "belt_axis", "xy_table", "lifting_unit", "rotary_indexing_table"] {
        for (seed, a) in variants(name) {
            let part = a.build(&a.complete()).part;
            let held = part.articulation.joints.iter().filter(|j| j.held && j.spread > 0.0).count();
            let want = if name == "xy_table" { 2 } else { 1 };
            assert!(held >= want, "{name} seed {seed}: {held} held joints");
            for j in &part.articulation.joints {
                assert!(j.limits.start <= 0.0 && j.limits.end >= 0.0, "{name} seed {seed}: joint {} limits {:?}", j.name, j.limits);
            }
        }
    }
}

#[test]
fn the_belt_spans_its_pulleys() {
    for (seed, a) in variants("belt_axis") {
        let pulleys: Vec<Affine3A> = members(&a, "timing_pulley").collect();
        assert_eq!(pulleys.len(), 2, "seed {seed}");
        let belt = a.dressings.iter().find(|d| d.part.name.starts_with("Timing belt")).expect("a belt");
        let b = belt.part.bounds();
        let span = (b.max - b.min).z;
        let (p0, p1) = (Vec3::from(pulleys[0].translation), Vec3::from(pulleys[1].translation));
        let centers = (p1.z - p0.z).abs();
        assert!(span > centers && span < centers + 0.08, "seed {seed}: belt {span} m over pulleys {centers} m apart");
        for p in &pulleys {
            assert!(p.transform_vector3(Vec3::Y).normalize().abs_diff_eq(Vec3::X, 1e-4), "seed {seed}");
        }
    }
}

#[test]
fn the_table_rides_the_bearing_ring() {
    for (seed, a) in variants("rotary_indexing_table") {
        let built = a.build(&a.complete());
        let bearing = a.members.iter().position(|m| a.parts[m.part].kind == "crossed_roller_bearing").expect("a bearing");
        let table = a.members.iter().position(|m| a.parts[m.part].kind == "turntable").expect("a table");
        let link_of = |m: usize| built.members.iter().find(|b| b.member == m).unwrap().link;
        let ring = built.part.articulation.joints[built.members.iter().find(|b| b.member == bearing).unwrap().joints[0]].child;
        assert_eq!(link_of(table), ring, "seed {seed}: the table turns with the inner ring");
    }
}
