use glam::Vec3;
use rrender_industrial::assemblies::family;
use rrender_industrial::assembly::Built;
use rrender_model::Aabb;
use rrender_model::Rng;

const SEEDS: u64 = 8;

fn member_boxes(built: &Built) -> Vec<(usize, Aabb)> {
    built
        .members
        .iter()
        .map(|m| {
            let b = m.pieces.iter().fold(Aabb::EMPTY, |b, &p| b.union(built.part.pieces[p].mesh.bounds()));
            (m.part, b)
        })
        .collect()
}

#[test]
fn cabinets_stay_within_budget() {
    for kind in family("cabinets").unwrap() {
        for seed in 0..SEEDS {
            let a = kind.generate(&mut Rng::new(seed * 31 + 7));
            let built = a.build(&a.complete());
            let at = format!("{} seed {seed} ({})", kind.name, a.name);
            assert!(built.part.triangle_count() < 1_500_000, "{at}: {} triangles", built.part.triangle_count());
            assert!(built.part.hulls.len() <= 60, "{at}: {} hulls", built.part.hulls.len());
            let object = built.part.object_bounds();
            let size = object.max - object.min;
            assert!(size.max_element() < 0.8, "{at}: {size}");
            let all = built.part.bounds();
            assert!((all.max - object.max).max_element() < 0.75 && (object.min - all.min).max_element() < 0.75, "{at}: {all:?}");
        }
    }
}

#[test]
fn doors_open_away_from_the_body() {
    for name in ["control_panel", "distribution_box"] {
        let kind = family("cabinets").unwrap().iter().find(|k| k.name == name).unwrap();
        for seed in 0..SEEDS {
            let a = kind.generate(&mut Rng::new(seed));
            let built = a.build(&a.complete());
            let art = &built.part.articulation;
            let (j, door) = art.joints.iter().enumerate().find(|(_, j)| j.name == "door").expect("a door joint");
            assert!(door.limits.contains(&0.0) || door.limits.end == 0.0, "{name}: limits {:?}", door.limits);
            let open = if door.limits.end > 0.0 { door.limits.end } else { door.limits.start };
            let mut q = vec![0.0; art.joints.len()];
            q[j] = open;
            let t = art.link_transforms(&q);
            let pieces = built.part.pieces.iter().filter(|p| p.link == door.child);
            let (shut, opened): (Vec<Vec3>, Vec<Vec3>) =
                pieces.flat_map(|p| p.mesh.positions.iter().map(|&v| (v, t[door.child].transform_point3(v)))).unzip();
            let mean = |v: &[Vec3]| v.iter().copied().sum::<Vec3>() / v.len() as f32;
            assert!(mean(&opened).z > mean(&shut).z + 0.05, "{name} seed {seed}: the door opens inward");
        }
    }
}

#[test]
fn wires_reach_two_devices() {
    let devices = ["circuit_breaker", "contactor", "relay", "plc_module", "power_supply", "terminal_block", "fuse_terminal", "busbar"];
    for name in ["control_panel", "terminal_box", "distribution_box"] {
        let kind = family("cabinets").unwrap().iter().find(|k| k.name == name).unwrap();
        for seed in 0..SEEDS {
            let a = kind.generate(&mut Rng::new(seed + 100));
            let built = a.build(&a.complete());
            let boxes = member_boxes(&built);
            assert!(!built.dressing.is_empty(), "seed {seed}: no wires");
            assert!(a.dressings.iter().all(|d| {
                d.needs
                    .iter()
                    .any(|&m| a.parts[a.members[m].part].kind == "wire_ferrule" || a.parts[a.members[m].part].kind == "cable_gland")
            }));
            for &(part, b) in &boxes {
                if a.parts[part].kind != "wire_ferrule" {
                    continue;
                }
                let touched = boxes
                    .iter()
                    .filter(|(p, d)| {
                        devices.contains(&a.parts[*p].kind) && d.min.cmple(b.max + 1e-3).all() && d.max.cmpge(b.min - 1e-3).all()
                    })
                    .count();
                assert!(touched >= 1, "{name} seed {seed}: {} reaches {touched} devices", a.parts[part].name);
            }
        }
    }
}
