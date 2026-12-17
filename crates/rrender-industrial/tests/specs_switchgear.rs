use glam::{Vec2, Vec3};
use rrender_industrial::families::electrical::TerminalBlock;
use rrender_industrial::families::switchgear::*;
use rrender_model::Rng;

mod common;

use common::{near, vertices};

const MM: f32 = 0.001;

#[test]
fn end_plates_match_their_blocks() {
    for seed in 0..8 {
        let mut rng = Rng::new(seed);
        let block = TerminalBlock::sample(&mut rng);
        let plate = EndPlate::for_block(&block, &mut rng);
        let (b, p) = (block.build(&mut rng).bounds(), plate.build(&mut rng).bounds());
        assert!(near(p.max.x - p.min.x, plate.width(), 0.01 * MM), "thickness {}", p.max.x - p.min.x);
        assert!(near(p.min.y, b.min.y, 0.05 * MM) && near(p.max.y, b.max.y, 0.05 * MM), "length {:?} {:?}", p, b);
        assert!(near(p.max.z, b.max.z, 0.05 * MM) && near(p.min.z, 0.0, 0.01 * MM), "height {:?} {:?}", p, b);
    }
}

#[test]
fn end_brackets_hook_under_the_flanges() {
    for style in [EndBracketStyle::Screw, EndBracketStyle::Snap, EndBracketStyle::Steel] {
        for seed in 0..4 {
            let mut rng = Rng::new(seed);
            let s = EndBracket::new(style, &mut rng);
            let part = s.build(&mut rng);
            let b = part.bounds();
            assert!(near(b.max.x - b.min.x, s.width(), 0.05 * MM), "{style:?}: width {} of {}", b.max.x - b.min.x, s.width());
            assert!(near(b.max.z, s.height, 0.3 * MM), "{style:?}: height {}", b.max.z);
            let hooks = vertices(&part)
                .filter(|v| v.z < -1.5 * MM)
                .all(|v| v.y.abs() > 15.5 * MM || (style == EndBracketStyle::Steel && v.y.abs() < 6.0 * MM));
            assert!(hooks, "{style:?}: material below the flanges inside the hooks");
            assert!(vertices(&part).any(|v| v.z < -2.0 * MM && v.y.abs() > 16.0 * MM), "{style:?}: no hooks");
        }
    }
}

#[test]
fn fuse_terminals_open() {
    for style in [FuseStyle::Lever, FuseStyle::Carrier] {
        let mut rng = Rng::new(3);
        let s = FuseTerminal::new(style, &mut rng);
        let part = s.build(&mut rng);
        let b = part.bounds();
        assert!(near(b.max.x - b.min.x, s.width(), 0.1 * MM), "{style:?}: width {}", b.max.x - b.min.x);
        let a = &part.articulation;
        assert_eq!(a.joints.len(), 1);
        let j = &a.joints[0];
        assert!(j.held && j.limits.start == 0.0 && j.limits.end > 0.5, "{style:?}: limits {:?}", j.limits);
        let open = j.motion(j.limits.end);
        let moving: Vec<Vec3> = part.pieces.iter().filter(|p| p.link == 1).flat_map(|p| p.mesh.positions.iter().copied()).collect();
        let top = moving.iter().copied().fold(Vec3::splat(f32::MIN), Vec3::max);
        let top_open = moving.iter().map(|&v| open.transform_point3(v)).fold(Vec3::splat(f32::MIN), Vec3::max);
        assert!(top_open.z > top.z + 3.0 * MM, "{style:?}: opens to {} from {}", top_open.z, top.z);
    }
}

#[test]
fn markers_sit_in_the_groove() {
    let mut rng = Rng::new(5);
    let block = TerminalBlock::sample(&mut rng);
    let marker = TerminalMarker::for_blocks(block.width(), 10, &mut rng);
    let part = marker.build(&mut rng);
    let b = part.bounds();
    assert!(near(b.min.z, 0.0, 0.01 * MM), "foot {}", b.min.z);
    assert!(near(b.max.x - b.min.x, marker.width(), 0.5 * MM), "width {}", b.max.x - b.min.x);
    assert!(vertices(&part).filter(|v| v.z < 1.0 * MM).all(|v| v.y.abs() <= 3.0 * MM));
    assert!(near(marker.seat_on(&block).z, block.height - 1.2 * MM, 1e-6));
    assert_eq!(part.textures.len(), 1);
}

#[test]
fn comb_pins_reach_their_tips() {
    let mut rng = Rng::new(2);
    let s = CombBusbar::new(3, 6, &mut rng);
    let part = s.build(&mut rng);
    let b = part.bounds();
    assert!(near(b.min.y, 0.0, 0.01 * MM), "tips {}", b.min.y);
    assert!(b.max.x - b.min.x <= s.width() + 1.0 * MM, "width {}", b.max.x - b.min.x);
    for tip in s.pins() {
        assert!(vertices(&part).any(|v| v.y < 0.5 * MM && (v.x - tip.x).abs() < 3.0 * MM), "no pin at {tip}");
    }
}

#[test]
fn mounting_plate_holes_are_open() {
    let mut rng = Rng::new(9);
    let mut plate = CabinetPlate::new(0.3, 0.4, &mut rng);
    plate.holes.push(CabinetPlateHole::tapped(Vec2::new(0.05, -0.1), 5.0));
    let part = plate.build(&mut rng);
    let b = part.bounds();
    assert!(near(b.max.y, 0.0, 1e-5) && near(b.max.x - b.min.x, 0.3, 1e-4) && near(b.max.z - b.min.z, 0.4, 1e-4), "{b:?}");
    let slots = plate.fixings().map(|f| (Vec2::new(f.x, f.z), 0.5 * plate.fixing_width(), 2.0 * MM));
    for (at, r, long) in [(Vec2::new(0.05, -0.1), 0.5 * 4.2 * MM, 0.0)].into_iter().chain(slots) {
        let blocked = vertices(&part).any(|v| Vec2::new(v.x, v.z).distance(at) < r - 0.1 * MM);
        assert!(!blocked, "hole at {at} blocked");
        assert!(vertices(&part).any(|v| Vec2::new(v.x, v.z).distance(at) < r.hypot(long) + 0.1 * MM), "no hole at {at}");
    }
    plate.perforation = Some((12.5 * MM, 2.5 * MM));
    let part = plate.build(&mut rng);
    let b = part.bounds();
    assert!(near(b.max.y, 0.0, 1e-5) && near(b.max.x - b.min.x, 0.3, 1e-4), "{b:?}");
    assert!(part.name.contains("perforated"));
    let f = plate.fixings()[0];
    assert!(!vertices(&part).any(|v| Vec2::new(v.x, v.z).distance(Vec2::new(f.x, f.z)) < 0.5 * plate.fixing_width() - 0.1 * MM));
}

#[test]
fn filter_fans_fit_their_cutouts() {
    for size in 0..FAN_FRAMES.len() {
        for fan in [false, true] {
            let mut rng = Rng::new(size as u64);
            let s = FilterFan::with_size(size, fan, &mut rng);
            let part = s.build(&mut rng);
            let b = part.bounds();
            assert!(near(b.max.x - b.min.x, s.outer(), 0.1 * MM), "outer {}", b.max.x - b.min.x);
            assert!(near(b.min.y, -s.depth(), 0.1 * MM) && near(b.max.y, s.front_depth, 0.1 * MM), "{b:?}");
            let c = 0.5 * s.cutout();
            assert!(
                vertices(&part).filter(|v| v.y < -6.5 * MM).all(|v| v.x.abs() < c && v.z.abs() < c),
                "size {size}: wider than the cut-out"
            );
        }
    }
}

#[test]
fn stack_lights_stand_on_their_foot() {
    for seed in 0..10 {
        let mut rng = Rng::new(seed);
        let s = StackLight::sample(&mut rng);
        let part = s.build(&mut rng);
        let b = part.bounds();
        assert!(near(b.min.y, 0.0, 0.01 * MM), "seed {seed}: foot {}", b.min.y);
        assert!(near(b.max.y, s.height(), 0.2 * MM), "seed {seed}: height {} of {}", b.max.y, s.height());
        let (holes, d) = s.holes();
        for h in holes {
            let blocked = vertices(&part).any(|v| v.y < 2.0 * MM && Vec2::new(v.x - h.x, v.z - h.z).length() < 0.5 * d - 0.1 * MM);
            assert!(!blocked, "seed {seed}: hole at {h} blocked");
        }
    }
}
