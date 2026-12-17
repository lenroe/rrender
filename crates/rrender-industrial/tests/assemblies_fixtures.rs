use glam::Vec3;
use rrender_industrial::assemblies::family;
use rrender_industrial::assembly::Assembly;
use rrender_model::Aabb;
use rrender_model::Rng;

fn boxes(a: &Assembly) -> Vec<Aabb> {
    a.members
        .iter()
        .map(|m| {
            let b = a.parts[m.part].bounds();
            let corners: Vec<Vec3> = (0..8)
                .map(|k| {
                    Vec3::new(
                        if k & 1 == 0 { b.min.x } else { b.max.x },
                        if k & 2 == 0 { b.min.y } else { b.max.y },
                        if k & 4 == 0 { b.min.z } else { b.max.z },
                    )
                })
                .map(|p| m.at.transform_point3(p))
                .collect();
            Aabb::from_points(&corners)
        })
        .collect()
}

fn overlap(a: &Aabb, b: &Aabb) -> f32 {
    let lo = a.min.max(b.min);
    let hi = a.max.min(b.max);
    let d = (hi - lo).max(Vec3::ZERO);
    d.x * d.y * d.z
}

fn volume(a: &Aabb) -> f32 {
    let d = a.max - a.min;
    d.x * d.y * d.z
}

fn fastener(kind: &str) -> bool {
    kind.contains("screw") || kind == "stud" || kind == "t_slot_bolt" || kind == "dowel_pin" || kind == "clamping_pin"
}

#[test]
fn fasteners_sit_in_what_they_fasten() {
    for kind in family("fixtures").expect("fixtures") {
        for seed in 0..8 {
            let a = kind.generate(&mut Rng::new(seed * 31 + 7));
            let b = boxes(&a);
            for (i, m) in a.members.iter().enumerate() {
                let part = &a.parts[m.part];
                if !fastener(part.kind) {
                    continue;
                }
                let inside: f32 = a
                    .members
                    .iter()
                    .enumerate()
                    .filter(|&(j, o)| j != i && !fastener(a.parts[o.part].kind))
                    .map(|(j, _)| overlap(&b[i], &b[j]))
                    .sum();
                assert!(inside > 0.25 * volume(&b[i]), "{} seed {seed}: {} (member {i}) floats", kind.name, part.name);
            }
        }
    }
}

#[test]
fn every_fixture_assembly_holds_its_parts_in_order() {
    for kind in family("fixtures").expect("fixtures") {
        for seed in 0..8 {
            let a = kind.generate(&mut Rng::new(seed * 13 + 3));
            assert!(a.members[0].after.is_empty(), "{}", kind.name);
            assert!(a.members.iter().skip(1).all(|m| !m.after.is_empty()), "{} seed {seed}: a member without a predecessor", kind.name);
            let b = a.build(&a.complete());
            assert!(b.part.hulls.len() <= 70, "{} seed {seed}: {} hulls", kind.name, b.part.hulls.len());
            assert!(b.part.triangle_count() <= 1_500_000, "{} seed {seed}: {} triangles", kind.name, b.part.triangle_count());
        }
    }
}
