use glam::Vec3;
use rrender_industrial::assemblies;
use rrender_industrial::assembly::Assembly;
use rrender_model::Aabb;
use rrender_model::Rng;

mod common;

use common::member_bounds;

fn center(a: &Assembly, m: usize) -> Vec3 {
    member_bounds(a, m).center()
}

#[test]
fn held_parts_lie_within_their_holders() {
    for kind in assemblies::family("trays").unwrap() {
        for seed in 0..4u64 {
            let a = kind.generate(&mut Rng::new(seed * 31 + 7));
            let at = format!("{} seed {seed} ({})", kind.name, a.name);
            let h = if kind.name == "tape_and_reel" { a.dressings[0].part.bounds() } else { member_bounds(&a, 0) };
            let slack = 1.0e-3;
            let all = a.members.iter().enumerate().fold(Aabb::EMPTY, |b, (m, _)| b.union(member_bounds(&a, m)));
            assert!(all.min.y >= member_bounds(&a, 0).min.y - slack || kind.name == "tray_stack", "{at}: something below the base");
            for m in 1..a.members.len() {
                if a.members[m].part == a.members[0].part {
                    continue;
                }
                let c = center(&a, m);
                assert!(
                    c.x >= h.min.x - slack && c.x <= h.max.x + slack && c.z >= h.min.z - slack && c.z <= h.max.z + slack,
                    "{at}: member {m} ({}) at {c} outside its holder {h:?}",
                    a.parts[a.members[m].part].name
                );
                assert!(member_bounds(&a, m).min.y >= h.min.y - slack, "{at}: member {m} below its holder");
            }
        }
    }
}

#[test]
fn chips_sit_on_their_pockets_seats() {
    for seed in 0..4u64 {
        let a = assemblies::find("chip_tray").unwrap().generate(&mut Rng::new(seed));
        let tray = &a.members[0];
        let chips: Vec<_> = a.members.iter().skip(1).collect();
        assert!(!chips.is_empty(), "{}", a.name);
        assert!(chips.iter().all(|m| m.part == chips[0].part), "{}", a.name);
        let lowest = chips.iter().map(|m| m.at.translation.y).fold(f32::MAX, f32::min);
        let highest = chips.iter().map(|m| m.at.translation.y).fold(f32::MIN, f32::max);
        assert!((highest - lowest).abs() < 1e-5, "{}: chips at different heights", a.name);
        assert!(lowest > a.parts[tray.part].bounds().transform(&tray.at).min.y, "{}", a.name);
    }
}
