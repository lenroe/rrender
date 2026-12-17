#![allow(dead_code)]

use glam::Vec3;
use rrender_industrial::Part;
use rrender_industrial::assembly::Assembly;
use rrender_model::{Aabb, Rng};

pub fn vertices(part: &Part) -> impl Iterator<Item = Vec3> + '_ {
    part.pieces.iter().flat_map(|p| p.positions())
}

pub fn positions(part: &Part) -> Vec<Vec3> {
    vertices(part).collect()
}

pub fn near(a: f32, b: f32, tolerance: f32) -> bool {
    (a - b).abs() <= tolerance
}

pub fn assert_near(a: f32, b: f32, tolerance: f32, what: &str) {
    assert!(near(a, b, tolerance), "{what}: {a} vs {b} (± {tolerance})");
}

pub fn same(a: &Part, b: &Part) -> bool {
    a.name == b.name
        && a.pieces.len() == b.pieces.len()
        && a.pieces.iter().zip(&b.pieces).all(|(p, q)| p.mesh.positions == q.mesh.positions && p.mesh.indices == q.mesh.indices)
}

pub fn assert_deterministic(build: impl Fn(&mut Rng) -> Part) {
    let (a, b) = (build(&mut Rng::new(1)), build(&mut Rng::new(1)));
    assert!(same(&a, &b), "{} built twice differs", a.name);
}

pub fn member_bounds(a: &Assembly, member: usize) -> Aabb {
    let m = &a.members[member];
    a.parts[m.part].bounds().transform(&m.at)
}

pub fn slice(part: &Part, y: f32) -> Vec<Vec3> {
    let mut cut = Vec::new();
    for piece in &part.pieces {
        let mesh = piece.placed();
        for t in mesh.indices.as_chunks::<3>().0 {
            for k in 0..3 {
                let (a, b) = (mesh.positions[t[k] as usize], mesh.positions[t[(k + 1) % 3] as usize]);
                if (a.y - y) * (b.y - y) < 0.0 {
                    cut.push(a.lerp(b, (y - a.y) / (b.y - a.y)));
                }
            }
        }
    }
    cut
}

pub fn half_width_at(part: &Part, y: f32) -> f32 {
    slice(part, y).iter().map(|p| p.x.abs()).fold(0.0, f32::max)
}

pub fn assert_checked(kind: &str, part: &Part) {
    let kind = rrender_industrial::find(kind).unwrap();
    let mut part = part.clone();
    part.recenter();
    let problems = rrender_industrial::check::part_problems(kind, 0, &part);
    assert!(problems.is_empty(), "{}", problems.join("\n"));
}

pub fn assert_symmetry_holds(kind: &str, seeds: std::ops::Range<u64>) {
    let kind = rrender_industrial::find(kind).unwrap();
    for seed in seeds {
        let part = kind.generate(&mut Rng::new(seed));
        let mut problems = rrender_industrial::check::part_problems(kind, seed, &part);
        problems.retain(|p| p.contains("symmetry") || p.contains("moves the surface") || p.contains("not round"));
        assert!(problems.is_empty(), "{}", problems.join("\n"));
    }
}

pub fn assert_seeds_checked(kind: &str, seeds: &[(u64, &str)]) {
    let kind = rrender_industrial::find(kind).unwrap();
    for &(seed, named) in seeds {
        let part = kind.generate(&mut Rng::new(seed));
        assert!(part.name.contains(named), "{} seed {seed} is now {:?}, not {named:?}: pick another seed", kind.name, part.name);
        let problems = rrender_industrial::check::part_problems(kind, seed, &part);
        assert!(problems.is_empty(), "{}", problems.join("\n"));
    }
}
