use glam::Vec3;
use rrender_industrial::assemblies::find;
use rrender_industrial::assembly::Assembly;
use rrender_model::Rng;

mod common;

use common::member_bounds;

const MM: f32 = 0.001;

fn members_of<'a>(a: &'a Assembly, kind: &'a str) -> impl Iterator<Item = usize> + 'a {
    (0..a.members.len()).filter(move |&m| a.parts[a.members[m].part].kind == kind)
}

#[test]
fn screws_end_inside_the_parts_they_hold() {
    for name in ["valve_terminal", "service_unit", "cylinder_unit", "hydraulic_block"] {
        let kind = find(name).expect("registered");
        for seed in 0..8 {
            let a = kind.generate(&mut Rng::new(seed));
            let floor = (0..a.members.len())
                .filter(|&m| a.parts[a.members[m].part].kind != "socket_cap_screw")
                .map(|m| member_bounds(&a, m).min.y)
                .fold(f32::MAX, f32::min);
            for m in members_of(&a, "socket_cap_screw") {
                let b = a.parts[a.members[m].part].bounds();
                let tip = a.members[m].at.transform_point3(Vec3::new(0.0, b.min.y, 0.0));
                assert!(tip.y >= floor - 0.2 * MM, "{name} seed {seed}: screw {m} ends at {} below {floor}", tip.y);
            }
        }
    }
}

#[test]
fn valves_sit_on_their_manifold() {
    let kind = find("valve_terminal").expect("registered");
    for seed in 0..8 {
        let a = kind.generate(&mut Rng::new(seed));
        let top = members_of(&a, "valve_manifold").map(|m| member_bounds(&a, m).max.y).fold(f32::MIN, f32::max);
        for m in members_of(&a, "terminal_valve") {
            let low = member_bounds(&a, m).min.y;
            assert!((low - top).abs() < 0.2 * MM, "seed {seed}: valve {m} at {low}, manifold top {top}");
        }
    }
}

#[test]
fn hydraulic_valves_stack_on_their_stations() {
    let kind = find("hydraulic_block").expect("registered");
    for seed in 0..10 {
        let a = kind.generate(&mut Rng::new(seed));
        let Some(block) = members_of(&a, "hydraulic_manifold").next() else { continue };
        let top = member_bounds(&a, block).max.y;
        for m in members_of(&a, "sandwich_valve") {
            let low = member_bounds(&a, m).min.y;
            assert!(low >= top - 1.0 * MM, "seed {seed}: a sandwich plate at {low} under the station at {top}");
        }
        for m in members_of(&a, "directional_valve") {
            let b = member_bounds(&a, m);
            assert!(b.min.y >= top - 2.0 * MM, "seed {seed}: a valve at {} under the station at {top}", b.min.y);
        }
    }
}

#[test]
fn rod_attachments_ride_on_the_rod() {
    let kind = find("cylinder_unit").expect("registered");
    for seed in 0..12 {
        let a = kind.generate(&mut Rng::new(seed));
        for m in members_of(&a, "rod_clevis") {
            let (host, link) = a.members[m].on.expect("on the cylinder's rod");
            assert_eq!(a.parts[a.members[host].part].kind, "pneumatic_cylinder");
            assert_eq!(a.parts[a.members[host].part].articulation.links[link], "rod_end");
        }
    }
}
