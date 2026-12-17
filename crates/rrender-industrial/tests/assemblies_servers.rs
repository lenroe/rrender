use glam::Vec3;
use rrender_industrial::assemblies::servers::{ServerSpec, rack_server};
use rrender_industrial::families::datacenter::{HOLE_SPACING, PANEL_WIDTH, U};
use rrender_model::Rng;

const MM: f32 = 0.001;

fn specs() -> impl Iterator<Item = (u64, ServerSpec)> {
    (0..8u64).map(|seed| {
        let mut rng = Rng::new(seed * 31 + 7);
        let spec = if seed % 3 == 2 {
            ServerSpec::storage(2 + 2 * (seed % 2) as u32, &mut rng)
        } else {
            ServerSpec::compute(1 + (seed % 3) as u32, &mut rng)
        };
        (seed, spec)
    })
}

#[test]
fn servers_hang_in_the_rack_frame() {
    for (seed, spec) in specs() {
        let a = rack_server(&spec, &mut Rng::new(seed));
        a.validate().unwrap();
        let built = a.build(&a.complete()).part;
        let b = built.bounds();
        let at = format!("seed {seed}: {} {b:?}", a.name);
        assert!(b.min.y > -0.5 * MM && b.max.y < spec.units() as f32 * U, "{at}");
        assert!(b.max.x - b.min.x <= PANEL_WIDTH + 0.5 * MM && (b.max.x + b.min.x).abs() < 1.0 * MM, "{at}");
        let behind = if spec.rails { 0.91 } else { spec.depth() + 30.0 * MM };
        assert!(b.max.z > 15.0 * MM && b.max.z < 50.0 * MM && b.min.z > -behind, "{at}");
        for h in spec.ear_holes() {
            assert!((h.x.abs() - 0.5 * HOLE_SPACING).abs() < 1e-5 && h.z == 0.0, "{at}: ear hole {h}");
        }
        assert!(built.hulls.len() <= 60, "{at}: {} hulls", built.hulls.len());
        assert!(built.distinct_triangle_count() <= 2_000_000, "{at}: {} distinct triangles", built.distinct_triangle_count());
        assert!(built.triangle_count() <= 50_000_000, "{at}: {} triangles", built.triangle_count());
    }
}

#[test]
fn servers_pull_out_on_their_rails() {
    let mut rng = Rng::new(3);
    let mut spec = ServerSpec::compute(1, &mut rng);
    spec.rails = true;
    let a = rack_server(&spec, &mut rng);
    let joints = &a.articulation.joints;
    let pull = joints.iter().position(|j| j.name == "pull").expect("pull joint");
    let rails = joints.iter().find(|j| j.name == "rails").expect("rails joint");
    assert_eq!(joints[pull].axis, Vec3::Z);
    assert!(joints[pull].held && joints[pull].limits.end > 0.5 * spec.rail_length());
    assert_eq!(rails.mimic.map(|m| (m.joint, m.multiplier)), Some((pull, 0.5)));
    let base = a.members.iter().filter(|m| m.link == 0).count();
    assert_eq!(base, 2, "the two outer members");
}

#[test]
fn covers_go_on_last_and_screws_hold_the_insides() {
    let mut rng = Rng::new(11);
    let spec = ServerSpec::compute(2, &mut rng);
    let a = rack_server(&spec, &mut Rng::new(1));
    let cover = a.members.iter().position(|m| a.parts[m.part].kind == "top_cover").unwrap();
    let of =
        |kind: &str| -> Vec<usize> { a.members.iter().enumerate().filter(|(_, m)| a.parts[m.part].kind == kind).map(|(k, _)| k).collect() };
    let dimms = of("dimm");
    assert!(!dimms.is_empty() && dimms.iter().all(|d| a.members[cover].after.contains(d)), "the cover after every DIMM");
    let after = |screws: &[usize], what: &[usize]| screws.iter().filter(|&&s| a.members[s].after.iter().any(|d| what.contains(d))).count();
    let (coolers, cards, m2) = (of("cpu_cooler"), of("pcie_card"), of("m2_ssd"));
    assert_eq!(after(&of("torx_pan_screw"), &coolers), 4 * coolers.len());
    let pan = of("cross_pan_screw");
    assert_eq!(after(&pan, &cards), cards.len());
    assert_eq!((m2.len(), after(&pan, &m2)), (1, 1));
    for kind in ["fan_wall", "server_backplane", "power_distribution_board", "pcie_riser"] {
        assert!(after(&pan, &of(kind)) >= 2, "{kind}");
    }
    let built = a.build(&a.complete());
    let b = |m: usize| built.members.iter().find(|b| b.member == m).unwrap();
    let base = b(coolers[0]).at.translation.y;
    for s in of("torx_pan_screw") {
        assert!(b(s).at.translation.y > base, "cooler screw below its cooler");
    }
}

#[test]
fn shelves_fill_every_bay() {
    let mut rng = Rng::new(5);
    let spec = ServerSpec::storage(2, &mut rng);
    let a = rack_server(&spec, &mut rng);
    let drives = a.members.iter().filter(|m| a.parts[m.part].kind == "disk_drive").count();
    assert_eq!(drives as u32, spec.tub.columns * spec.tub.rows);
    assert_eq!(a.members.iter().filter(|m| a.parts[m.part].kind == "io_module").count(), 2);
}
