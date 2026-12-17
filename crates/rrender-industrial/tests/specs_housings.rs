use std::f32::consts::FRAC_PI_2;

use glam::{Vec2, Vec3};
use rrender_industrial::families::housings::{
    AccessPanel, BoltHole, BoxMaterial, BracketStyle, Cut, EndCap, Entry, GearboxHousing, GuardPanel, JunctionBox, LaserPlate,
    MotorEndShield, PlasticHousing, PlateShape, PumpHousing, SheetBracket, TrayCover, ValveBody, Wall, WallBox, *,
};
use rrender_industrial::mesh::Corner;
use rrender_industrial::{Part, metric};
use rrender_model::Rng;

mod common;

use common::{assert_deterministic, assert_near, assert_seeds_checked, assert_symmetry_holds, same, vertices};

const MM: f32 = 0.001;

fn hole_is_open(part: &Part, hole: &BoltHole) {
    let r = 0.5 * hole.d;
    let mut wall = false;
    for v in vertices(part) {
        let along = (v - hole.at).dot(hole.axis);
        if along < -0.05 * MM || along > hole.depth + 0.05 * MM {
            continue;
        }
        let off = (v - hole.at - hole.axis * along).length();
        if along > 0.05 * MM && along < hole.depth - 0.05 * MM {
            assert!(off > r - 0.05 * MM, "{}: material at {v} inside hole {hole:?} ({:.3} mm off its axis)", part.name, off / MM);
        }
        wall |= (off - r).abs() < 0.05 * MM;
    }
    assert!(wall, "no wall for hole {hole:?}");
}

#[test]
fn end_cap_follows_its_bearing() {
    let mut rng = Rng::new(3);
    let cap = EndCap::with_bearing(62.0 * MM, &mut rng);
    let part = cap.build(&mut Rng::new(1));
    let b = part.bounds();
    assert!((b.min.y + cap.spigot_height).abs() < 1e-5, "spigot ends at {}", b.min.y);
    let spigot = vertices(&part).filter(|v| v.y < -0.5 * MM).map(|v| Vec2::new(v.x, v.z).length()).fold(0.0, f32::max);
    assert!((spigot - 31.0 * MM).abs() < 0.05 * MM, "spigot radius {spigot}");
    let inside = vertices(&part).filter(|v| v.y < -0.5 * MM).map(|v| Vec2::new(v.x, v.z).length()).fold(f32::MAX, f32::min);
    assert!((2.0 * inside - cap.spigot_bore()).abs() < 0.1 * MM, "spigot bore {} vs {}", 2.0 * inside, cap.spigot_bore());
    assert!((b.max.x - 0.5 * cap.flange_diameter()).abs() < 0.2 * MM);
    assert_eq!(cap.holes().len() as u32, cap.bolts);
    for h in cap.holes() {
        assert!((Vec2::new(h.at.x, h.at.z).length() - 0.5 * cap.bolt_circle()).abs() < 1e-6);
        hole_is_open(&part, &h);
    }
}

#[test]
fn end_shield_spigot_seat_and_lugs() {
    let shield = MotorEndShield::with_spigot(160.0 * MM, &mut Rng::new(7));
    let part = shield.build(&mut Rng::new(1));
    let b = part.bounds();
    assert!((b.min.y + shield.spigot_height).abs() < 1e-5);
    let spigot = vertices(&part).filter(|v| v.y < -0.5 * MM).map(|v| Vec2::new(v.x, v.z).length()).fold(0.0, f32::max);
    assert!((spigot - 80.0 * MM).abs() < 0.05 * MM, "spigot radius {spigot}");
    assert!((b.max.y - shield.top()).abs() < 0.5 * MM, "top {} vs {}", b.max.y, shield.top());
    let (d, y0, y1) = shield.bearing_seat();
    assert!((d - shield.bearing.1 * MM).abs() < 1e-6);
    let mut wall = false;
    for v in vertices(&part).filter(|v| v.y > y0 + 0.05 * MM && v.y < y1 + 0.01 * MM) {
        let r = Vec2::new(v.x, v.z).length();
        if v.y < y1 - 0.01 * MM {
            assert!(r > 0.5 * d - 0.05 * MM, "material at {v} in the seat");
        }
        wall |= (r - 0.5 * d).abs() < 0.05 * MM && (v.y - y1).abs() < 0.01 * MM;
    }
    assert!(wall);
    let hole = vertices(&part).filter(|v| v.y > y1 + 0.05 * MM).map(|v| Vec2::new(v.x, v.z).length()).fold(f32::MAX, f32::min);
    assert!((2.0 * hole - shield.shaft_hole()).abs() < 0.1 * MM, "shaft hole {} vs {}", 2.0 * hole, shield.shaft_hole());
    assert_eq!(shield.holes().len() as u32, shield.lugs);
    for h in shield.holes() {
        hole_is_open(&part, &h);
    }
}

#[test]
fn gearbox_takes_its_bores_and_center_distance() {
    let mut g = GearboxHousing::sample(&mut Rng::new(11));
    g.bores = vec![62.0 * MM, 47.0 * MM];
    g.distances = vec![120.0 * MM];
    let part = g.build(&mut Rng::new(4));
    let shafts = g.shafts();
    assert_eq!(shafts.len(), 2);
    assert!((shafts[1].x - shafts[0].x - 120.0 * MM).abs() < 1e-5);
    assert!(shafts.iter().all(|s| (s.y - g.height.max(g.min_height())).abs() < 1e-6));
    let (z0, z1) = g.seat();
    for (s, d) in shafts.iter().zip(&g.bores) {
        let r = 0.5 * d;
        let mut surface = false;
        for v in vertices(&part).filter(|v| v.z.abs() > z0 + 0.1 * MM && v.z.abs() < z1 - 0.1 * MM) {
            let off = Vec2::new(v.x - s.x, v.y - s.y).length();
            assert!(off > r - 0.05 * MM, "material at {v} in the bore around {s}");
            surface |= (off - r).abs() < 0.05 * MM;
        }
        assert!(surface);
    }
    let width = g.width();
    assert!((part.bounds().max.x - (0.5 * width + g.foot)).abs() < 0.5 * MM);
    for h in g.holes() {
        hole_is_open(&part, &h);
    }
    assert_eq!(g.split_holes().len() as u32, 2 * g.flange_bolts);
}

#[test]
fn valve_ports_at_its_ends() {
    for (dn, flanged) in [(40.0, true), (20.0, false)] {
        let v = ValveBody::new(dn, flanged, &mut Rng::new(2));
        let part = v.build(&mut Rng::new(1));
        let b = part.bounds();
        let half = 0.5 * v.face_to_face();
        assert!((b.max.x - half).abs() < 1e-4 && (b.min.x + half).abs() < 1e-4, "{b:?} vs ±{half}");
        let ports = v.ports();
        assert!((ports[0].at.x - half).abs() < 1e-6 && ports[0].dir == Vec3::X);
        let top = v.bonnet_face();
        let mouth = if flanged { 0.5 * v.stem_bore() + 0.1 * MM } else { 0.5 * v.stem_bore() + 10.0 * MM };
        assert!(vertices(&part).any(|p| (p.y - top).abs() < 1e-5 && Vec2::new(p.x, p.z).length() < mouth));
        assert!(vertices(&part).filter(|p| Vec2::new(p.x, p.z).length() < 0.5 * v.stem_bore() + 5.0 * MM).all(|p| p.y < top + 1e-5));
        for h in v.holes() {
            hole_is_open(&part, &h);
        }
        assert_eq!(v.holes().is_empty(), !flanged);
    }
}

#[test]
fn pump_nozzles_and_flanges() {
    let mut pump = PumpHousing::new(50.0, 32.0, &mut Rng::new(9));
    pump.suction_length = 90.0 * MM;
    let part = pump.build(&mut Rng::new(1));
    let b = part.bounds();
    let ports = pump.ports();
    assert!((b.max.z - 90.0 * MM).abs() < 1e-4 && (ports[0].at.z - 90.0 * MM).abs() < 1e-6);
    assert!((b.max.y - ports[1].at.y).abs() < 1e-4, "discharge face {} vs {}", ports[1].at.y, b.max.y);
    assert!((b.min.y - pump.base()).abs() < 1e-4);
    let (_, spigot, z) = pump.rear();
    assert!(
        vertices(&part).any(|v| (v.z - z).abs() < 1e-5 && (Vec2::new(v.x, v.y).length() - (0.5 * spigot - 0.5 * MM)).abs() < 0.05 * MM)
    );
    for h in pump.holes() {
        hole_is_open(&part, &h);
    }
}

#[test]
fn sampled_holes_are_open() {
    for seed in 0..12 {
        let rng = &mut Rng::new(seed * 31 + 5);
        let parts: Vec<(Part, Vec<BoltHole>)> = vec![
            {
                let s = EndCap::sample(rng);
                (s.build(rng), s.holes())
            },
            {
                let s = MotorEndShield::sample(rng);
                (s.build(rng), s.holes())
            },
            {
                let s = GearboxHousing::sample(rng);
                (s.build(rng), s.holes())
            },
            {
                let s = ValveBody::sample(rng);
                (s.build(rng), s.holes())
            },
            {
                let s = PumpHousing::sample(rng);
                (s.build(rng), s.holes())
            },
        ];
        for (part, holes) in &parts {
            for h in holes {
                hole_is_open(part, h);
            }
        }
    }
}

#[test]
fn castings_build_deterministically() {
    assert_deterministic(|r| GearboxHousing::sample(r).build(r));
    assert_deterministic(|r| EndCap::sample(r).build(r));
}

fn has_vertex_near(part: &Part, at: Vec3, tol: f32) -> bool {
    vertices(part).any(|v| v.distance(at) < tol)
}

fn material_in(part: &Part, at: Vec3, r: f32, y0: f32, y1: f32) -> bool {
    vertices(part).any(|v| Vec2::new(v.x - at.x, v.z - at.z).length() < r && v.y > y0 && v.y < y1)
}

fn assert_valid(part: &Part) {
    let mut volume = 0.0;
    for p in &part.pieces {
        let m = &p.mesh;
        assert!(m.indices.iter().all(|&i| (i as usize) < m.positions.len()), "{}", part.name);
        assert!(m.normals.iter().all(|n| (n.length() - 1.0).abs() < 1e-3), "{}", part.name);
        for t in m.indices.chunks(3) {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| m.positions[i as usize]);
            volume += a.dot(b.cross(c)) / 6.0;
        }
    }
    assert!(volume > 0.0, "{}: volume {volume}", part.name);
}

#[test]
fn junction_box_sizes_follow_the_spec() {
    for seed in 0..8 {
        let rng = &mut Rng::new(seed);
        let mut b = JunctionBox::sample(rng);
        b.width = 160.0 * MM;
        b.depth = 110.0 * MM;
        b.height = 80.0 * MM;
        b.lid_height = 20.0 * MM;
        b.open = false;
        let part = b.build(rng);
        assert_valid(&part);
        let bounds = part.bounds();
        assert!(bounds.min.y.abs() < 1e-5, "{}: base at {}", part.name, bounds.min.y);
        let size = bounds.max - bounds.min;
        let lugs = if b.lugs { 40.0 * MM } else { 0.0 };
        assert!((size.x - 0.16).abs() < 1e-3 + lugs, "{}: width {}", part.name, size.x);
        assert!((size.z - 0.11).abs() < 1e-3 + lugs, "{}: depth {}", part.name, size.z);
        let ribs = if b.lid_ribs >= 2 { 1.7 * MM } else { 0.0 };
        assert!((bounds.max.y - (b.lid_seat() + b.lid_height + ribs)).abs() < 1e-4, "{}: top {}", part.name, bounds.max.y);
    }
}

#[test]
fn body_and_lid_close_the_box() {
    let rng = &mut Rng::new(3);
    let mut b = JunctionBox::die_cast(rng);
    b.lid_ribs = 0;
    let body = b.build_body(rng);
    let lid = b.build_lid(rng);
    assert_valid(&body);
    assert_valid(&lid);
    assert!((body.bounds().max.y - b.body_height()).abs() < 1e-4, "rim {}", body.bounds().max.y);
    assert!(lid.bounds().min.y.abs() < 1e-5);
    assert!((lid.bounds().max.y - b.lid_height).abs() < 1e-4);
    assert!(b.lid_seat() > b.body_height() && b.lid_seat() < b.body_height() + MM);
    let middle = Vec3::ZERO;
    assert!(!material_in(&body, middle, 10.0 * MM, b.floor_top() + 0.1 * MM, b.body_height()), "body not hollow");
    let floor_x = vertices(&body).filter(|v| (v.y - b.floor_top()).abs() < 1e-6).map(|v| v.x).fold(0.0f32, f32::max);
    let inner = 0.5 * b.inner_size().x;
    assert!(floor_x >= inner - 1e-5 && floor_x < inner + MM, "floor reaches {floor_x}, inner {inner}");
    for (top, screw) in b.boss_tops().iter().zip(b.lid_screws()) {
        assert!(has_vertex_near(&body, *top + Vec3::X * 0.42 * b.screw.d * MM, 0.5 * MM), "boss top {top}");
        assert_eq!(screw.axis, Vec3::NEG_Y);
        assert!((screw.at.x - top.x).abs() < 1e-6 && (screw.at.z - top.z).abs() < 1e-6);
        assert!(screw.at.y > b.body_height() && screw.at.y < b.height + MM);
        assert_eq!(screw.thread.map(|t| t.d), Some(b.screw.d));
        let seat = screw.at - Vec3::Y * b.lid_seat();
        assert!(has_vertex_near(&lid, seat, 0.5 * b.head + 0.9 * MM), "lid recess at {seat}");
    }
}

#[test]
fn entries_and_floor_cuts_follow_the_spec() {
    let rng = &mut Rng::new(11);
    let mut b = JunctionBox::polymer(rng);
    b.width = 200.0 * MM;
    b.depth = 120.0 * MM;
    b.height = 90.0 * MM;
    b.lid_height = 20.0 * MM;
    b.lugs = true;
    b.entries = vec![Entry { wall: Wall::NegZ, along: 30.0 * MM, y: 35.0 * MM, d: 20.0 * MM, double: false }];
    b.floor_cuts = vec![Cut::hole(Vec2::new(-40.0 * MM, 0.0), 5.0 * MM), Cut::hole(Vec2::new(40.0 * MM, 0.0), 5.0 * MM)];
    let body = b.build_body(rng);
    assert_valid(&body);
    assert!(body.symmetry.is_empty());
    let entry = b.entry_holes()[0];
    assert_eq!(entry.axis, Vec3::Z);
    assert!((entry.at - Vec3::new(30.0 * MM, 35.0 * MM, -60.0 * MM)).length() < 1e-6);
    assert!(has_vertex_near(&body, entry.at + Vec3::new(10.0 * MM, 0.0, -0.3 * MM), 0.2 * MM));
    for x in [-40.0 * MM, 40.0 * MM] {
        assert!(!material_in(&body, Vec3::new(x, 0.0, 0.0), 2.4 * MM, -1.0, 1.0), "floor hole at {x}");
        assert!(has_vertex_near(&body, Vec3::new(x + 2.5 * MM, 0.0, 0.0), 0.2 * MM));
    }
    let lugs = b.lug_holes();
    assert_eq!(lugs.len(), 4);
    for h in &lugs {
        assert!(!material_in(&body, h.at, 0.45 * h.d, -1.0, 1.0), "lug hole at {}", h.at);
        assert!(has_vertex_near(&body, h.at + Vec3::X * 0.5 * h.d, 0.5 * MM), "lug hole rim at {}", h.at);
    }
    assert_eq!(b.holes().len(), 8);
    b.entries.push(Entry { wall: Wall::PosZ, along: -30.0 * MM, ..b.entries[0] });
    assert!(!b.build_body(rng).symmetry.is_empty());
    assert_eq!(b.material, BoxMaterial::Polymer);
}

#[test]
fn wall_box_interfaces_match_the_mesh() {
    let rng = &mut Rng::new(5);
    let mut b = WallBox::sample(rng);
    b.width = 300.0 * MM;
    b.height = 400.0 * MM;
    b.depth = 150.0 * MM;
    let part = b.build(rng);
    assert_valid(&part);
    let bounds = part.bounds();
    assert!(bounds.min.y.abs() < 1e-5 && (bounds.max.y - (0.15 + 7.0 * MM)).abs() < 1e-4, "{bounds:?}");
    let (hinge, axis) = b.hinge();
    let joint = &part.articulation.joints[0];
    assert_eq!(joint.origin, hinge);
    assert_eq!(joint.axis, axis);
    let (size, top) = b.mounting_plate();
    let plate_x = vertices(&part).filter(|v| (v.y - top.y).abs() < 1e-6).map(|v| v.x).fold(0.0f32, f32::max);
    assert!((plate_x - 0.5 * size.x).abs() < 0.5 * MM, "plate top reaches {plate_x}");
    for h in b.holes() {
        assert!(!material_in(&part, h.at, 0.45 * h.d, -1e-3, 3.0 * MM), "bracket hole at {}", h.at);
        assert!(has_vertex_near(&part, h.at + Vec3::X * 0.5 * h.d, 0.3 * MM));
    }
}

#[test]
fn plastic_housing_cuts_follow_the_spec() {
    let rng = &mut Rng::new(2);
    let mut h = PlasticHousing::sample(rng);
    h.width = 120.0 * MM;
    h.depth = 80.0 * MM;
    h.height = 25.0 * MM;
    h.assembled = false;
    h.cuts = vec![Cut::Rect { center: Vec2::new(-20.0 * MM, 0.0), size: Vec2::new(40.0 * MM, 30.0 * MM), radius: 2.0 * MM }];
    let shell = h.build(rng);
    assert_valid(&shell);
    assert!(!material_in(&shell, Vec3::new(-20.0 * MM, 0.0, 0.0), 12.0 * MM, -1.0, h.wall + 0.1 * MM), "window not open");
    assert!(vertices(&shell).any(|v| v.y.abs() < 1e-6 && v.x.abs() < 1e-5 && v.z.abs() < 15.0 * MM), "window edge");
    for top in h.boss_tops() {
        assert!(has_vertex_near(&shell, top + Vec3::X * 3.5 * MM, 0.5 * MM), "boss top {top}");
    }
    h.assembled = true;
    let both = h.build(rng);
    assert_valid(&both);
    let face = h.shell_frames()[1];
    assert!((face.transform_point3(Vec3::ZERO).y - (2.0 * h.height + 0.2 * MM)).abs() < 1e-6);
    assert!((both.bounds().max.y - (2.0 * h.height + 0.2 * MM)).abs() < 1e-3);
}

#[test]
fn enclosures_build_deterministically() {
    let rng = &mut Rng::new(9);
    let b = JunctionBox::sample(rng);
    let w = WallBox::sample(rng);
    let p = PlasticHousing::sample(rng);
    assert_deterministic(|r| b.build(r));
    assert_deterministic(|r| b.build_lid(r));
    assert_deterministic(|r| w.build(r));
    assert_deterministic(|r| p.build(r));
}

fn wall_at(part: &Part, hole: &BoltHole, r: f32, tol: f32, from: f32, to: f32) -> bool {
    vertices(part).any(|v| {
        let d = v - hole.at;
        let along = d.dot(hole.axis);
        let radial = (d - hole.axis * along).length();
        along >= from && along <= to && (radial - r).abs() <= tol
    })
}

#[test]
fn base_plate_takes_the_assemblys_holes() {
    let rng = &mut Rng::new(5);
    let m6 = metric::size(6.0).unwrap();
    let m5 = metric::size(5.0).unwrap();
    let mut plate = BasePlate::new(200.0 * MM, 120.0 * MM, 15.0 * MM, m6, rng);
    plate.top.push(Machining::Tapped { at: Vec2::new(40.0, 20.0) * MM, size: m5, depth: 8.0 * MM });
    plate.top.push(Machining::Pocket {
        at: Vec2::new(-40.0, 0.0) * MM,
        size: Vec2::new(50.0, 30.0) * MM,
        radius: 5.0 * MM,
        depth: 5.0 * MM,
        fillet: 1.0 * MM,
    });
    plate.bottom.push(Machining::Through { at: Vec2::new(0.0, -30.0) * MM, d: 6.6 * MM });
    let part = plate.build(rng);
    let b = part.bounds();
    assert_near(b.min.y, 0.0, 1e-6, "bottom face");
    assert_near(b.max.y, 0.015, 1e-6, "top face");
    assert_near(b.max.x - b.min.x, 0.2, 1e-6, "width");
    assert_near(b.max.z - b.min.z, 0.12, 1e-6, "depth");
    assert!(part.signed_volume() > 0.0);

    let holes = plate.holes();
    assert_eq!(holes.len(), 6);
    let tapped = holes.iter().find(|h| h.thread.is_some()).unwrap();
    assert_eq!(tapped.thread.unwrap().d, 5.0);
    assert_near(tapped.at.x, 0.04, 1e-6, "tapped x");
    assert_near(tapped.at.z, 0.02, 1e-6, "tapped z");
    assert_near(tapped.at.y, 0.015, 1e-6, "tapped mouth on top");
    assert!(wall_at(&part, tapped, 2.25 * MM, 0.35 * MM, 1.0 * MM, 7.0 * MM), "tapped hole wall");
    for cb in holes.iter().filter(|h| h.axis == Vec3::NEG_Y && h.thread.is_none()) {
        assert_near(cb.d, m6.clearance_hole(metric::Fit::Medium), 1e-6, "clearance");
        assert_near(cb.at.y - cb.depth, 0.0, 1e-6, "through");
        assert!(wall_at(&part, cb, 0.5 * cb.d, 0.05 * MM, 0.0, cb.depth), "counterbored hole wall");
        assert!(
            vertices(&part)
                .any(|v| (v.y - cb.at.y).abs() < 1e-6 && (Vec2::new(v.x - cb.at.x, v.z - cb.at.z).length() - 0.5 * cb.d).abs() < 0.05 * MM)
        );
    }
    let through = holes.iter().find(|h| h.axis == Vec3::Y).unwrap();
    assert_near(through.at.z, -0.03, 1e-6, "through hole from below");
    assert!(wall_at(&part, through, 3.3 * MM, 0.05 * MM, 0.2 * MM, 15.0 * MM), "through hole wall");
}

#[test]
fn base_plate_symmetry_follows_its_holes() {
    let rng = &mut Rng::new(1);
    let m8 = metric::size(8.0).unwrap();
    let square = BasePlate::new(150.0 * MM, 150.0 * MM, 20.0 * MM, m8, rng);
    assert_eq!(square.build(rng).symmetry.discrete.len(), 3, "four corner holes on a square plate");
    let mut oblong = BasePlate::new(150.0 * MM, 100.0 * MM, 20.0 * MM, m8, rng);
    assert_eq!(oblong.build(rng).symmetry.discrete.len(), 1, "half turn");
    oblong.top.push(Machining::Dowel { at: Vec2::new(30.0, 10.0) * MM, d: 6.0 * MM, depth: 10.0 * MM });
    assert!(oblong.build(rng).symmetry.is_empty(), "an off-center dowel hole");
}

#[test]
fn manifold_ports_are_where_it_says() {
    let rng = &mut Rng::new(9);
    let mut block = ManifoldBlock::sample(rng);
    block.size = Vec3::new(120.0, 50.0, 90.0) * MM;
    block.valve = true;
    block.bolt = metric::size(8.0).unwrap();
    block.mounting = vec![Vec2::new(45.0, 30.0) * MM, Vec2::new(-45.0, -30.0) * MM];
    block.ports = vec![
        ManifoldPort { face: 0, at: Vec2::new(10.0, 0.0) * MM, thread: BSPP[1], plugged: false },
        ManifoldPort { face: 4, at: Vec2::new(-20.0, 5.0) * MM, thread: BSPP[2], plugged: true },
    ];
    let part = block.build(rng);
    let b = part.bounds();
    assert_near(b.min.y, 0.0, 1e-6, "bottom face");
    assert_near(b.max.y, 0.05, 0.1 * MM, "top");

    let ports = block.open_ports();
    assert_eq!(ports.len(), 5, "one open port and the valve's four");
    let side = &ports[0];
    assert_eq!(side.name, "G1/4");
    assert_eq!(side.dir, Vec3::X);
    assert_near(side.at.x, 0.06 - 0.6 * MM, 1e-6, "spot face floor");
    assert_near(side.at.y, 0.025, 1e-6, "port height");
    assert_near(side.at.z, -0.01, 1e-6, "port along the +X face (a = −z)");
    let spot = 0.5 * BSPP[1].spot * MM;
    assert!(
        vertices(&part)
            .any(|v| (v.x - side.at.x).abs() < 1e-6 && (Vec2::new(v.y - side.at.y, v.z - side.at.z).length() - spot).abs() < 0.05 * MM)
    );

    let holes = block.holes();
    assert_eq!(holes.len(), 6);
    let bolt = &holes[0];
    assert_near(bolt.at.y, 0.05, 1e-6, "mounting hole on top");
    assert!(wall_at(&part, bolt, 4.5 * MM, 0.05 * MM, 0.4 * MM, 50.0 * MM), "mounting hole wall");
    assert_eq!(holes.iter().filter(|h| h.thread.is_some_and(|t| t.d == 5.0)).count(), 4);
}

#[test]
fn heat_sink_holes_and_fins() {
    let rng = &mut Rng::new(2);
    let mut sink = HeatSink::sample(rng);
    sink.width = 80.0 * MM;
    sink.length = 60.0 * MM;
    sink.base = 6.0 * MM;
    sink.height = 30.0 * MM;
    sink.fins = Fins::Straight { count: 10, root: 2.0 * MM, tip: 1.2 * MM };
    sink.tap = metric::size(4.0).unwrap();
    sink.holes = vec![Vec2::new(-25.0, 15.0) * MM, Vec2::new(25.0, -15.0) * MM];
    let part = sink.build(rng);
    let b = part.bounds();
    assert_near(b.min.y, 0.0, 1e-6, "mounting face");
    assert_near(b.max.y, 0.03, 0.05 * MM, "fin tips");
    assert_near(b.max.x - b.min.x, 0.08, 1e-6, "width");
    let holes = sink.bolt_holes();
    assert_eq!(holes.len(), 2);
    for h in &holes {
        assert_eq!(h.axis, Vec3::Y);
        assert_near(h.depth, 4.5 * MM, 1e-6, "tap depth");
        assert!(wall_at(&part, h, 1.8 * MM, 0.35 * MM, 0.5 * MM, 4.0 * MM), "tapped from below");
    }
}

#[test]
fn spacers_follow_their_size() {
    let rng = &mut Rng::new(4);
    let spacer = RoundSpacer::for_screw(5.0, 20.0 * MM, rng);
    assert_near(spacer.bore, 5.5 * MM, 1e-6, "M5 clearance bore");
    let b = spacer.build(rng).bounds();
    assert_near(b.min.y, 0.0, 1e-6, "spacer bottom");
    assert_near(b.max.y, 0.02, 1e-6, "spacer length");
    assert_near(b.max.x - b.min.x, spacer.od, 0.01 * spacer.od, "spacer od");

    let mut sleeve = FlangedSleeve::sample(rng);
    sleeve.length = 25.0 * MM;
    let b = sleeve.build(rng).bounds();
    assert_near(b.max.y - b.min.y, 0.025, 1e-6, "sleeve length");
    assert_near(b.max.x - b.min.x, sleeve.flange, 0.01 * sleeve.flange, "flange");
}

#[test]
fn build_is_deterministic() {
    for seed in 0..6 {
        let s = BasePlate::sample(&mut Rng::new(seed));
        assert!(same(&s.build(&mut Rng::new(1)), &s.build(&mut Rng::new(2))));
        let s = ManifoldBlock::sample(&mut Rng::new(seed));
        assert!(same(&s.build(&mut Rng::new(1)), &s.build(&mut Rng::new(2))));
        let s = HeatSink::sample(&mut Rng::new(seed));
        assert!(same(&s.build(&mut Rng::new(1)), &s.build(&mut Rng::new(2))));
        let a = rrender_industrial::find("spacer").unwrap().generate(&mut Rng::new(seed));
        let b = rrender_industrial::find("spacer").unwrap().generate(&mut Rng::new(seed));
        assert!(same(&a, &b));
    }
}

fn around(part: &Part, hole: &BoltHole) -> Vec<(f32, f32)> {
    vertices(part)
        .map(|v| {
            let rel = v - hole.at;
            let s = rel.dot(hole.axis);
            (s, (rel - hole.axis * s).length())
        })
        .collect()
}

fn open_hole(part: &Part, hole: &BoltHole, what: &str) {
    let r = 0.5 * hole.d;
    let inside = |s: f32| s > 1e-5 && s < hole.depth - 1e-5;
    for (s, d) in around(part, hole) {
        assert!(!inside(s) || d >= r - 2e-5, "{what}: material {d} from the axis of a hole of radius {r}, {s} deep");
    }
    assert!(around(part, hole).iter().any(|&(s, d)| (-1e-5..hole.depth + 1e-5).contains(&s) && (d - r).abs() < 1e-4), "{what}: no wall");
}

#[test]
fn profiles_are_named_and_tabled() {
    let p = Profile::named("2040").expect("2040");
    assert_eq!((p.system.size, p.modules), (20.0, 2));
    assert_eq!(Profile::named("45×45").expect("45x45").system.slot, 10);
    assert_eq!(Profile::named("30x60").expect("30x60").name(), "30×60");
    assert!(Profile::named("2030").is_none() && Profile::named("5050").is_none());
    assert_eq!(SlotSystem::series(40.0).expect("40").core_thread().d, 8.0);
    assert_eq!(Section::named("l 40x40x4"), Some(Section::Angle { a: 40.0, b: 40.0, t: 4.0, r1: 6.0 }));
    assert_eq!(Section::named("UPN 80").expect("UPN 80").name(), "UPN 80");
    assert_eq!(Section::named("SHS 40×40×3").expect("SHS").name(), "SHS 40×40×3");
    assert!(Section::named("IPE 100").is_some() && Section::named("IPE 99").is_none());
    assert!(Section::all().all(|s| Section::named(&s.name()) == Some(s)));
}

#[test]
fn extrusions_follow_profile_and_length() {
    for (seed, name) in [(1, "2020"), (2, "2040"), (3, "4080"), (4, "4545")] {
        let rng = &mut Rng::new(seed);
        let profile = Profile::named(name).expect("profile");
        let mut e = Extrusion::new(profile, 0.34, rng);
        e.tapped = [seed % 2 == 0, true];
        let part = e.build(&mut Rng::new(seed));
        assert!(same(&part, &e.build(&mut Rng::new(seed))), "{name}: not deterministic");
        let b = part.bounds();
        assert_near(b.min.y, 0.0, 1e-6, "bottom end");
        assert_near(b.max.y, 0.34, 1e-6, "top end");
        let size = e.size();
        assert_near(b.max.x - b.min.x, size.x, 1e-5, "width along X");
        assert_near(b.max.z - b.min.z, size.y, 1e-5, "modules along Z");
        let slots = e.slots();
        assert_eq!(slots.len(), 2 + 2 * profile.modules as usize);
        let o = 0.5 * profile.system.opening_m();
        for slot in &slots {
            assert_near(slot.at.dot(slot.normal), 0.5 * if slot.normal.z != 0.0 { size.y } else { size.x }, 1e-6, "slot on its face");
            let lateral = slot.normal.cross(Vec3::Y);
            for side in [-1.0f32, 1.0] {
                let edge = slot.at + lateral * side * o;
                assert!(vertices(&part).any(|v| v.distance(edge) < 0.45 * MM), "{name}: no slot edge at {edge}");
            }
            let lip = profile.system.lip_m();
            for v in vertices(&part) {
                let depth = -(v - slot.at).dot(slot.normal);
                if depth > 1e-5 && depth < lip - 1e-5 {
                    assert!((v - slot.at).dot(lateral).abs() >= o - 1e-5, "{name}: material in the slot at {v}");
                }
            }
        }
        let tap = e.core_thread();
        let minor = metric::internal_minor(tap.d * MM, tap.pitch * MM);
        for c in e.cores() {
            assert!(vertices(&part).all(|v| Vec3::new(v.x - c.x, 0.0, v.z - c.z).length() >= minor - 1e-5), "{name}: core blocked");
        }
        let holes = e.end_holes();
        assert_eq!(holes.len(), profile.modules as usize * e.tapped.iter().filter(|&&t| t).count());
        for h in &holes {
            assert_eq!(h.thread.expect("tapped").d, profile.system.tap);
            assert!(
                around(&part, h).iter().any(|&(s, d)| s > 0.0 && s < h.depth && (d - 0.5 * h.d).abs() < 0.05 * MM),
                "{name}: no thread"
            );
        }
    }
}

#[test]
fn t_nuts_hang_in_the_slot() {
    let sys = SlotSystem::series(30.0).expect("30");
    assert!(TNut::for_thread(sys, 10.0, &mut Rng::new(1)).is_none());
    for seed in 0..6 {
        let nut = TNut::for_thread(sys, 6.0, &mut Rng::new(seed)).expect("M6");
        let part = nut.build(&mut Rng::new(seed));
        assert!(same(&part, &nut.build(&mut Rng::new(seed))));
        let b = part.bounds();
        assert_near(b.max.y, -0.2 * MM, 1e-5, "neck below the surface");
        assert_near(b.min.y, -(sys.depth_m() - 0.2 * MM), 1e-5, "bottom in the groove");
        assert_near(b.max.x - b.min.x, nut.length, 1e-5, "length along X");
        assert!(b.max.z <= 0.5 * sys.groove_m() && b.max.z > 0.5 * sys.opening_m());
        let shoulders = vertices(&part).filter(|v| v.z.abs() > 0.5 * sys.opening_m()).map(|v| v.y).fold(f32::MIN, f32::max);
        assert_near(shoulders, -sys.lip_m(), 1e-5, "shoulders against the lips");
        let thread = nut.thread();
        assert_eq!(thread.thread.expect("tapped").d, 6.0);
        assert_near(thread.at.y, b.max.y, 1e-6, "thread from the top");
        assert!(around(&part, &thread).iter().all(|&(s, d)| s < 1e-5 || s > thread.depth - 1e-5 || d >= 0.4 * thread.d));
    }
}

#[test]
fn corner_brackets_take_the_bolt_asked() {
    for seed in 0..6 {
        let rng = &mut Rng::new(seed);
        let mut bracket = CornerBracket::sample_for(SlotSystem::series(40.0).expect("40"), rng);
        bracket.bolt = metric::size(6.0).expect("M6");
        bracket.double = seed % 2 == 0;
        let part = bracket.build(rng);
        let holes = bracket.holes();
        assert_eq!(holes.len(), if bracket.double { 4 } else { 2 });
        for h in &holes {
            assert_near(h.d, 6.6 * MM, 1e-6, "M6 clearance");
            open_hole(&part, h, "bracket hole");
        }
        let b = part.bounds();
        assert_near(b.max.x, bracket.leg(), 1e-5, "leg along X");
        assert_near(b.max.y, bracket.leg(), 1e-5, "leg along Y");
        assert_near(b.min.y, -bracket.tongue().1, 1e-5, "tongue into the slot");
        assert_near(b.max.z - b.min.z, bracket.width(), 1e-5, "width");
    }
}

#[test]
fn end_caps_cover_their_profile() {
    let profile = Profile::named("3060").expect("3060");
    let cap = ProfileEndCap::sample_for(profile, &mut Rng::new(5));
    let part = cap.build(&mut Rng::new(5));
    let b = part.bounds();
    assert_near(b.max.y, cap.thickness, 1e-5, "plate on the end face");
    assert_near(b.max.x - b.min.x, 0.03, 1e-5, "module along X");
    assert_near(b.max.z - b.min.z, 0.06, 1e-5, "modules along Z");
    assert!(b.min.y < -profile.system.depth_m(), "pins into the cores");
}

#[test]
fn steel_profiles_run_along_y_with_their_holes() {
    let rng = &mut Rng::new(3);
    let section = Section::named("UPN 100").expect("UPN 100");
    let mut channel = SteelProfile::new(section, 0.5, rng);
    let d = section.punch_diameter().expect("punched");
    channel.punching = Some(Punching::even(0.5, 0.075, d, true));
    let part = channel.build(rng);
    let b = part.bounds();
    assert_near(b.min.y, 0.0, 1e-5, "start");
    assert_near(b.max.y, 0.5, 1e-5, "length");
    assert_near(b.max.x - b.min.x, 0.05, 1e-5, "flange width along X");
    assert_near(b.max.z - b.min.z, 0.1, 1e-5, "height along Z");
    let holes = channel.holes();
    assert_eq!(holes.len(), 2 * channel.punching.as_ref().expect("punched").at.len());
    for h in &holes {
        open_hole(&part, h, "web hole");
    }
    assert!(!part.symmetry.discrete.is_empty(), "evenly punched channel turns end for end");
    channel.punching = Some(Punching { d, at: vec![0.1, 0.2], double: false });
    assert!(channel.build(rng).symmetry.is_empty(), "holes off the middle break the symmetry");

    let mut angle = SteelProfile::new(Section::named("L 60×60×6").expect("L 60"), 0.3, rng);
    angle.punching = Some(Punching::even(0.3, 0.1, angle.section.punch_diameter().expect("punched"), false));
    let part = angle.build(rng);
    let b = part.bounds();
    assert_near(b.min.x, 0.0, 1e-5, "heel");
    assert_near(b.max.x, 0.06, 1e-5, "leg a along X");
    assert_near(b.min.z, -0.06, 1e-5, "leg b along -Z");
    for h in &angle.holes() {
        open_hole(&part, h, "leg hole");
    }
}

#[test]
fn welded_frames_put_their_tab_holes_where_they_say() {
    for seed in 0..6 {
        let rng = &mut Rng::new(seed);
        let mut frame = WeldedFrame::sample(rng);
        frame.w = 0.3;
        frame.d = 0.2;
        frame.tabs = Some(Tabs { thickness: 5.0 * MM, bolt: 8.0 });
        let part = frame.build(rng);
        assert!(same(&part, &frame.build(rng)));
        let b = part.bounds();
        assert!(b.max.y >= frame.height && b.max.y < frame.height + 0.6 * frame.wall + 0.6 * MM + 1e-4, "tube top {}", b.max.y);
        assert_near(b.min.y, -5.0 * MM, 1e-5, "tabs under the frame");
        let holes = frame.holes();
        assert_eq!(holes.len(), 4);
        for h in &holes {
            assert_near(h.d, 9.0 * MM, 1e-6, "M8 clearance");
            open_hole(&part, h, "tab hole");
            assert!(h.at.x.abs() > 0.15 + 0.5 * h.d && h.at.z.abs() > 0.1 + 0.5 * h.d, "tab hole at {} under the frame", h.at);
        }
    }
}

#[test]
fn the_catalog_keeps_its_frames() {
    for seed in 0..12 {
        let b = rrender_industrial::find("extrusion_profile").expect("kind").generate(&mut Rng::new(seed)).bounds();
        let (c, size) = (0.5 * (b.min + b.max), b.max - b.min);
        assert!(c.length() < 1e-5, "extrusion centered: {c}");
        for across in [size.y, size.z] {
            let modules = [20.0, 30.0, 40.0, 45.0, 60.0, 80.0, 90.0].map(|m| m * MM);
            assert!(modules.iter().any(|m| (across - m).abs() < 1e-4), "extrusion's section {across} across, along X");
        }
        let length = SteelProfile::sample(&mut Rng::new(seed)).length;
        let b = rrender_industrial::find("steel_profile").expect("kind").generate(&mut Rng::new(seed)).bounds();
        assert_near(b.max.x - b.min.x, length, 1e-5, "steel profile along X");
    }
}

fn has_rim(part: &Part, hole: &BoltHole) -> bool {
    let rim = vertices(part)
        .filter(|&v| {
            let d = v - hole.at;
            let along = d.dot(hole.axis);
            let across = (d - hole.axis * along).length();
            along.abs() < 0.02 * MM && (across - 0.5 * hole.d).abs() < 0.02 * MM
        })
        .count();
    rim >= 12
}

fn is_open(part: &Part, hole: &BoltHole) -> bool {
    vertices(part).all(|v| {
        let d = v - hole.at;
        let along = d.dot(hole.axis);
        let across = (d - hole.axis * along).length();
        !(along > 0.01 * MM && along < hole.depth - 0.01 * MM && across < 0.5 * hole.d - 0.05 * MM)
    })
}

fn symmetric(part: &Part) -> bool {
    let vs: Vec<Vec3> = vertices(part).collect();
    part.symmetry.discrete.iter().all(|t| vs.iter().all(|&v| vs.iter().any(|&w| t.transform_point3(v).distance(w) < 0.01 * MM)))
}

#[test]
fn l_bracket_follows_its_legs_and_cuts() {
    let mut rng = Rng::new(3);
    let mut s = SheetBracket::sample(&mut rng);
    s.style = BracketStyle::Angle { angle: FRAC_PI_2 };
    (s.thickness, s.radius, s.width, s.a, s.b, s.corner) = (2.0 * MM, 2.0 * MM, 40.0 * MM, 50.0 * MM, 30.0 * MM, 0.0);
    s.cuts = vec![
        vec![Cut::clearance(Vec2::new(25.0 * MM, 10.0 * MM), 5.0), Cut::clearance(Vec2::new(25.0 * MM, 30.0 * MM), 5.0)],
        vec![Cut::slot(Vec2::new(12.0 * MM, 15.0 * MM), Vec2::new(12.0 * MM, 25.0 * MM), 4.0)],
    ];
    let part = s.build(&mut rng);
    let b = part.bounds();
    assert!((b.min.x).abs() < 1e-5 && (b.max.x - 50.0 * MM).abs() < 1e-5, "{b:?}");
    assert!((b.min.y).abs() < 1e-5 && (b.max.y - 30.0 * MM).abs() < 1e-5, "{b:?}");
    assert!((b.min.z + 40.0 * MM).abs() < 1e-5 && b.max.z.abs() < 1e-5, "{b:?}");
    let holes = s.holes();
    assert_eq!(holes.len(), 3);
    let h = holes[0];
    assert!((h.at - Vec3::new(46.0 * MM - 25.0 * MM, 2.0 * MM, -10.0 * MM)).length() < 1e-5, "{h:?}");
    assert!((h.axis - Vec3::NEG_Y).length() < 1e-5 && (h.d - 5.5 * MM).abs() < 1e-6);
    for h in &holes[..2] {
        assert!(has_rim(&part, h) && is_open(&part, h), "{h:?}");
    }
    let slot = holes[2];
    let flanges = s.flanges();
    assert!((flanges[1].frame.n - Vec3::NEG_X).length() < 1e-5);
    assert!((slot.axis - Vec3::X).length() < 1e-5 && (slot.at.y - (4.0 * MM + 12.0 * MM)).abs() < 1e-5, "{slot:?}");
    assert!(is_open(&part, &slot));
    assert!(part.symmetry.is_empty());
}

#[test]
fn equal_brackets_keep_their_symmetry_only_with_matching_cuts() {
    let mut rng = Rng::new(5);
    let mut s = SheetBracket::sample(&mut rng);
    s.style = BracketStyle::Angle { angle: FRAC_PI_2 };
    (s.thickness, s.radius, s.width, s.a, s.b, s.corner) = (3.0 * MM, 3.0 * MM, 30.0 * MM, 40.0 * MM, 40.0 * MM, 5.0 * MM);
    let hole = Cut::clearance(Vec2::new(18.0 * MM, 10.0 * MM), 6.0);
    s.cuts = vec![vec![hole.clone()], vec![Cut::clearance(Vec2::new(18.0 * MM, 20.0 * MM), 6.0)]];
    let part = s.build(&mut rng);
    assert_eq!(part.symmetry.discrete.len(), 1);
    assert!(symmetric(&part));
    s.cuts[1] = vec![hole];
    assert!(s.build(&mut rng).symmetry.is_empty());
}

#[test]
fn sampled_bracket_holes_are_where_the_flanges_say() {
    for seed in 0..60 {
        let mut rng = Rng::new(seed);
        let s = SheetBracket::sample(&mut rng);
        let part = s.build(&mut rng);
        let flanges = s.flanges();
        assert_eq!(flanges.len(), s.cuts.len(), "seed {seed}: {:?}", s.style);
        for (f, cuts) in flanges.iter().zip(&s.cuts) {
            for c in cuts {
                if let Cut::Hole { at, d } = *c {
                    let h = BoltHole { at: f.at(at, s.thickness), axis: -f.frame.n, d, depth: s.thickness, thread: None };
                    assert!(has_rim(&part, &h) && is_open(&part, &h), "seed {seed} {:?}: {h:?}", s.style);
                }
            }
        }
        assert_eq!(s.holes().len(), s.cuts.iter().flatten().filter(|c| matches!(c, Cut::Hole { .. } | Cut::Slot { .. })).count());
    }
}

#[test]
fn nema17_motor_plate() {
    let mut rng = Rng::new(7);
    let mut plate = LaserPlate::new(PlateShape::Rect { corner: Corner::Fillet(4.0 * MM) }, 60.0 * MM, 60.0 * MM, 4.0 * MM, &mut rng);
    let p = 15.5 * MM;
    plate.cuts = [Vec2::new(p, p), Vec2::new(-p, p), Vec2::new(-p, -p), Vec2::new(p, -p)]
        .into_iter()
        .map(|at| Cut::clearance(at, 3.0))
        .chain([Cut::hole(Vec2::ZERO, 22.0 * MM)])
        .collect();
    let part = plate.build(&mut rng);
    let b = part.bounds();
    assert!((b.max - Vec3::new(30.0, 4.0, 30.0) * MM).length() < 1e-5 && (b.min - Vec3::new(-30.0, 0.0, -30.0) * MM).length() < 1e-5);
    let holes = plate.holes();
    assert_eq!(holes.len(), 5);
    assert!((holes[0].at - Vec3::new(p, 4.0 * MM, -p)).length() < 1e-6 && (holes[0].d - 3.4 * MM).abs() < 1e-6);
    for h in &holes {
        assert!(has_rim(&part, h) && is_open(&part, h), "{h:?}");
    }
    assert_eq!(part.symmetry.discrete.len(), 7);
    assert!(symmetric(&part));
    plate.cuts.push(Cut::clearance(Vec2::new(22.0 * MM, 0.0), 3.0));
    let part = plate.build(&mut rng);
    assert_eq!(part.symmetry.discrete.len(), 1, "the flip over the x axis stays");
    assert!(symmetric(&part));
}

#[test]
fn sampled_plates_are_symmetric_and_open_where_cut() {
    for seed in 0..40 {
        let mut rng = Rng::new(seed);
        let plate = LaserPlate::sample(&mut rng);
        let part = plate.build(&mut rng);
        if plate.shape != PlateShape::Round {
            assert!(symmetric(&part), "seed {seed}: {:?}", plate.shape);
        }
        for (c, h) in plate.cuts.iter().filter(|c| matches!(c, Cut::Hole { .. } | Cut::Slot { .. })).zip(plate.holes()) {
            assert!(is_open(&part, &h), "seed {seed}: {h:?}");
            if matches!(c, Cut::Hole { .. }) {
                assert!(has_rim(&part, &h), "seed {seed}: {h:?}");
            }
        }
    }
}

#[test]
fn tray_cover_flange_cuts() {
    let mut rng = Rng::new(2);
    let mut c = TrayCover::sample(&mut rng);
    (c.w, c.h, c.depth, c.thickness, c.radius, c.sides, c.vent, c.handle) =
        (200.0 * MM, 120.0 * MM, 25.0 * MM, 1.5 * MM, 1.5 * MM, [true; 4], None, None);
    c.cuts = Vec::new();
    c.flange_cuts = Default::default();
    c.flange_cuts[0] = vec![Cut::clearance(Vec2::new(12.0 * MM, 50.0 * MM), 4.0)];
    c.flange_cuts[2] = vec![Cut::clearance(Vec2::new(12.0 * MM, 50.0 * MM), 4.0)];
    let part = c.build(&mut rng);
    let holes = c.holes();
    assert_eq!(holes.len(), 2);
    let h = holes[0];
    assert!((h.axis - Vec3::NEG_Z).length() < 1e-5, "{h:?}");
    assert!((h.at.z - (c.radius + c.thickness)).abs() < 1e-5 && (h.at.y + c.radius + 12.0 * MM).abs() < 1e-5, "{h:?}");
    for h in &holes {
        assert!(has_rim(&part, h) && is_open(&part, h), "{h:?}");
    }
    assert_eq!(part.symmetry.discrete.len(), 1);
    assert!(symmetric(&part));
    c.flange_cuts[2].clear();
    assert!(c.build(&mut rng).symmetry.is_empty());
}

#[test]
fn access_panel_fasteners() {
    let mut rng = Rng::new(4);
    let mut a = AccessPanel::sample(&mut rng);
    (a.w, a.h, a.quarter_turn) = (200.0 * MM, 150.0 * MM, false);
    a.fasteners = vec![Vec2::new(-80.0 * MM, -55.0 * MM), Vec2::new(80.0 * MM, 55.0 * MM)];
    let part = a.build(&mut rng);
    let holes = a.holes();
    assert_eq!(holes.len(), 2);
    assert!((holes[0].at - Vec3::new(-80.0 * MM, 0.5 * a.thickness, 55.0 * MM)).length() < 1e-6);
    assert!((part.bounds().min.y - a.seat()).abs() < 1e-5);
    assert_eq!(part.symmetry.discrete.len(), 1);
    a.fasteners.pop();
    assert!(a.build(&mut rng).symmetry.is_empty());
}

#[test]
fn sheet_build_deterministically() {
    for seed in 0..8 {
        let s = SheetBracket::sample(&mut Rng::new(seed));
        assert_deterministic(|r| s.build(r));
        let p = LaserPlate::sample(&mut Rng::new(seed));
        assert_deterministic(|r| p.build(r));
        let c = TrayCover::sample(&mut Rng::new(seed));
        assert_deterministic(|r| c.build(r));
        let a = AccessPanel::sample(&mut Rng::new(seed));
        assert_deterministic(|r| a.build(r));
        let g = GuardPanel::sample(&mut Rng::new(seed));
        assert_deterministic(|r| g.build(r));
        let part = g.build(&mut Rng::new(1));
        let size = part.bounds().max - part.bounds().min;
        assert!((size.x - g.w).abs() < 1e-5 && (size.z - g.h).abs() < 1e-5, "{size}");
    }
}

#[test]
fn end_caps_with_a_split_pin_repeat_only_after_half_a_turn() {
    assert_symmetry_holds("profile_end_cap", 0..24);
}

#[test]
fn laser_plate_cuts_stay_inside_the_plate() {
    assert_seeds_checked("laser_plate", &[(103, "plate 55×55"), (106, "plate 68×68"), (110, "plate 198×188"), (118_798, "plate 163×163")]);
    let mut slotted = 0;
    for seed in 0..400 {
        let plate = LaserPlate::sample(&mut Rng::new(seed));
        if !matches!(plate.shape, PlateShape::Rect { .. }) {
            continue;
        }
        let inside = 0.5 * Vec2::new(plate.w, plate.h) - Vec2::splat(2.0 * MM);
        for cut in &plate.cuts {
            slotted += matches!(cut, Cut::Slot { .. }) as u32;
            assert!(
                cut.outline().iter().all(|p| p.abs().cmple(inside).all()),
                "seed {seed}: {cut:?} leaves a {}×{} plate",
                plate.w,
                plate.h
            );
        }
    }
    assert!(slotted > 40, "{slotted} slots");
}
