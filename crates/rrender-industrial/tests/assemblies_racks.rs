use rrender_industrial::assemblies::family;
use rrender_model::Rng;

#[test]
fn racks_stay_within_their_budgets() {
    for kind in family("racks").expect("the racks family") {
        for seed in 0..4u64 {
            let a = kind.generate(&mut Rng::new(seed * 31 + 7));
            let built = a.build(&a.complete());
            let at = format!("{} seed {seed} ({})", kind.name, a.name);
            let part = &built.part;
            assert!(part.distinct_triangle_count() <= 2_000_000, "{at}: {} distinct triangles", part.distinct_triangle_count());
            assert!(part.triangle_count() <= 50_000_000, "{at}: {} triangles", part.triangle_count());
            assert!(part.hulls.len() <= 60, "{at}: {} hulls", part.hulls.len());
            let object = part.object_bounds();
            let size = object.max - object.min;
            let limit = if kind.name == "server_rack" || kind.name == "open_frame_rack" { 2.4 } else { 1.0 };
            assert!(size.max_element() < limit, "{at}: {size} m");
            let all = part.bounds();
            let reach = (all.max - object.max).max(object.min - all.min).max_element();
            let most = if kind.name == "populated_switch" || kind.name == "patch_panel_assembly" { 0.7 } else { 0.05 };
            assert!(reach < most, "{at}: cords reach {reach} m out");
        }
    }
}

#[test]
fn cords_are_dressing_between_their_plugs() {
    for kind in family("racks").unwrap() {
        for seed in 0..3u64 {
            let a = kind.generate(&mut Rng::new(seed + 11));
            let at = format!("{} seed {seed}", kind.name);
            let flexible = ["patch_cord", "power_cord", "network_cable", "cable_tie"];
            assert!(a.members.iter().all(|m| !flexible.contains(&a.parts[m.part].kind)), "{at}");
            if kind.name == "server_rack" || kind.name == "open_frame_rack" || kind.name == "network_rack" {
                assert!(!a.dressings.is_empty(), "{at}: no cords");
            }
            let built = a.build(&a.complete());
            assert!(built.dressing.iter().all(|&p| built.part.pieces[p].dressing));
            for d in &a.dressings {
                assert!(d.needs.iter().all(|&m| m < a.members.len()), "{at}");
            }
            let present = a.partial(&mut Rng::new(seed));
            let partial = a.build(&present);
            let shown = a
                .dressings
                .iter()
                .filter(|d| d.shown(&present))
                .map(|d| d.part.pieces.iter().filter(|p| !p.is_empty()).count())
                .sum::<usize>();
            assert_eq!(partial.dressing.len(), shown, "{at}");
        }
    }
}

#[test]
fn servers_go_in_as_built() {
    let kind = family("racks").unwrap().iter().find(|k| k.name == "server_rack").unwrap();
    for seed in 0..3u64 {
        let a = kind.generate(&mut Rng::new(seed));
        assert!(a.parts.iter().all(|p| !p.name.contains("simplified") && !p.name.contains("coarse")), "seed {seed}");
        let count = |kind: &str| a.members.iter().filter(|m| a.parts[m.part].kind == kind).count();
        let servers = count("chassis_tub");
        assert!(servers >= 8 && count("rack_ear") == 2 * servers, "seed {seed}: {servers} servers, {} ears", count("rack_ear"));
        assert!(count("cross_pan_screw") > 10 * servers && count("cage_nut") >= 2 * servers, "seed {seed}");
        let built = a.build(&a.complete());
        let (mut open, mut n) = (Vec::new(), 0);
        for b in built.members.iter().filter(|b| ["drive_carrier", "server_psu", "top_cover", "io_module"].contains(&a.parts[b.part].kind))
        {
            for &j in &b.joints {
                let j = &built.part.articulation.joints[j];
                n += 1;
                if j.rest < 0.7 {
                    open.push(j.name.clone());
                }
            }
        }
        assert!(n >= 2 * servers && open.is_empty(), "seed {seed}: of {n} server joints, {open:?} not mostly shut");
    }
}

#[test]
fn doors_are_mostly_shut() {
    let kind = family("racks").unwrap().iter().find(|k| k.name == "server_rack").unwrap();
    let (mut closed, mut doors) = (0, 0);
    for seed in 0..8u64 {
        let a = kind.generate(&mut Rng::new(seed));
        let part = a.build(&a.complete()).part;
        for j in part.articulation.joints.iter().filter(|j| j.name.ends_with("_door")) {
            doors += 1;
            if j.rest >= 0.7 {
                closed += 1;
            }
        }
    }
    assert!(doors >= 16 && closed == doors, "{closed} of {doors} doors mostly shut");
}
