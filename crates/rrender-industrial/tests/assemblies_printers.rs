use glam::Vec3;
use rrender_industrial::assemblies::find;
use rrender_industrial::assembly::Assembly;
use rrender_model::Aabb;
use rrender_model::Rng;

const MM: f32 = 0.001;

fn bounds_of(a: &Assembly, kind: &str) -> Vec<Aabb> {
    a.members
        .iter()
        .filter(|m| a.parts[m.part].kind == kind)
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
                .collect();
            Aabb::from_points(&corners.iter().map(|&p| m.at.transform_point3(p)).collect::<Vec<_>>())
        })
        .collect()
}

fn printers() -> impl Iterator<Item = (String, Assembly)> {
    ["bed_slinger_printer", "corexy_printer"]
        .into_iter()
        .flat_map(|k| (0..5u64).map(move |seed| (format!("{k} seed {seed}"), find(k).unwrap().generate(&mut Rng::new(seed * 31 + 7)))))
}

#[test]
fn the_nozzle_meets_the_sheet() {
    for (at, a) in printers() {
        let nozzle = bounds_of(&a, "nozzle");
        let sheet = bounds_of(&a, "build_sheet");
        assert_eq!((nozzle.len(), sheet.len()), (1, 1), "{at}");
        let gap = nozzle[0].min.y - sheet[0].max.y;
        assert!((0.0..0.5 * MM).contains(&gap), "{at}: the nozzle {gap} m over the sheet");
        let c = sheet[0].center();
        let half = 0.5 * (sheet[0].max - sheet[0].min);
        let n = nozzle[0].center();
        assert!((n.x - c.x).abs() < 0.2 * half.x && (n.z - c.z).abs() < 0.3 * half.z, "{at}: nozzle at {n}, sheet at {c}");
    }
}

#[test]
fn lead_nuts_sit_on_their_screws() {
    for (at, a) in printers() {
        let screws = bounds_of(&a, "lead_screw");
        let nuts = bounds_of(&a, "lead_screw_nut");
        assert!(!screws.is_empty() && screws.len() == nuts.len(), "{at}: {} screws, {} nuts", screws.len(), nuts.len());
        for n in &nuts {
            let c = n.center();
            let on = screws.iter().any(|s| {
                let sc = s.center();
                (sc.x - c.x).abs() < 0.3 * MM && (sc.z - c.z).abs() < 0.3 * MM && c.y > s.min.y && c.y < s.max.y
            });
            assert!(on, "{at}: a nut at {c} on no screw");
        }
    }
}

#[test]
fn printers_stand_on_the_floor_and_fit_a_bench() {
    for (at, a) in printers() {
        let b = a.build(&a.complete()).part.bounds();
        let size = b.max - b.min;
        assert!(size.max_element() < 0.8, "{at}: {size} m");
        let frame = bounds_of(&a, "extrusion_profile").into_iter().map(|p| p.min.y).fold(f32::MAX, f32::min);
        assert!(b.min.y > frame - 1.0 * MM, "{at}: {} below the frame's {}", b.min.y, frame);
    }
}

fn dressings_named(a: &Assembly, name: &str) -> Vec<Aabb> {
    a.dressings.iter().filter(|d| d.part.name.starts_with(name)).map(|d| d.part.bounds()).collect()
}

#[test]
fn belts_reach_their_pulleys() {
    for (at, a) in printers() {
        let belts = dressings_named(&a, "Timing belt");
        let pulleys = bounds_of(&a, "timing_pulley");
        assert!(belts.len() >= 2 && pulleys.len() >= 2, "{at}");
        for p in &pulleys {
            let hit = belts.iter().any(|b| {
                b.min.x <= p.max.x
                    && b.max.x >= p.min.x
                    && b.min.y <= p.max.y
                    && b.max.y >= p.min.y
                    && b.min.z <= p.max.z
                    && b.max.z >= p.min.z
            });
            assert!(hit, "{at}: a pulley at {} without a belt", p.center());
        }
    }
}
