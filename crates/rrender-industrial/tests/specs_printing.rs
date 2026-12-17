use glam::Vec3;
use rrender_industrial::families::housings::VSlotProfile;
use rrender_industrial::families::printing::{
    BlowerFan, BuildSheet, CoolingDuct, DisplayStyle, DisplayUnit, EnclosedPsu, Endstop, EndstopStyle, Extruder, ExtruderStyle,
    FilamentSpool, HeatedBed, Hotend, HotendStyle, SiliconeSock, VWheel, WheelStyle,
};
use rrender_model::Rng;

mod common;

use common::assert_seeds_checked;

const MM: f32 = 0.001;

#[test]
fn hotend_pieces_sit_in_their_block_and_heat_sink() {
    for seed in 0..16 {
        for style in [HotendStyle::V6, HotendStyle::Volcano, HotendStyle::Mk8] {
            let rng = &mut Rng::new(seed);
            let h = Hotend::new(style, rng);
            let (lo, hi) = h.block_extent();
            assert!((lo.y - h.nozzle.hex_top() - 0.5 * MM).abs() < 1e-5, "{style:?} seed {seed}");
            assert!(h.nozzle.length() > lo.y && h.nozzle.length() < hi.y, "{style:?} seed {seed}");
            let (s0, s1) = h.heatsink_extent();
            assert!(s0 > hi.y + 2.0 * MM && s1 > s0, "{style:?} seed {seed}");
            if let Some((g0, g1, d)) = h.groove() {
                assert!(g0 > s0 + h.heatsink.fins().1 && g1 < s1 && (d - 12.0 * MM).abs() < 1e-6, "{style:?} seed {seed}");
            }
            let members = h.members(rng);
            assert!(members.len() >= 6, "{style:?} seed {seed}");
            let part = h.build(rng);
            assert!(part.bounds().min.y > -1e-4, "{style:?} seed {seed}: below the nozzle's tip");
        }
    }
}

#[test]
fn socks_wrap_their_blocks() {
    for seed in 0..8 {
        let rng = &mut Rng::new(seed);
        let sock = SiliconeSock::sample(rng);
        let (lo, hi) = sock.block.extent();
        let b = sock.build(rng).bounds();
        assert!(b.min.cmple(lo).all() && b.max.cmpge(hi).all(), "seed {seed}: {b:?} round {lo} {hi}");
        assert!((b.max - b.min - (hi - lo)).max_element() < 2.0 * sock.wall + 0.5 * MM, "seed {seed}");
    }
}

#[test]
fn extruders_grip_the_filament_on_their_gear() {
    for style in [ExtruderStyle::Lever, ExtruderStyle::DualGearLever, ExtruderStyle::Geared] {
        let rng = &mut Rng::new(3);
        let e = Extruder::new(style, true, rng);
        let (gear, at) = e.gear();
        let axis = at.transform_point3(Vec3::ZERO);
        let off = e.path() - axis;
        assert!(off.x.abs() < 1e-5, "{style:?}: the groove's plane");
        let gap = Vec3::new(0.0, 0.0, off.z).length() - gear.grip_radius() - 0.875 * MM;
        assert!(gap.abs() < 0.2 * MM || style == ExtruderStyle::Geared, "{style:?}: {gap}");
        for (_, c) in e.couplers() {
            let p = c.transform_point3(Vec3::ZERO);
            assert!((p.x - e.path().x).abs() < 1e-5 && (p.z - e.path().z).abs() < 1e-5, "{style:?}");
        }
    }
}

#[test]
fn wheels_ride_on_profile_faces() {
    for style in [WheelStyle::Solid, WheelStyle::Mini, WheelStyle::Xtreme] {
        let rng = &mut Rng::new(1);
        let w = VWheel::new(style, rng);
        let part = w.build(rng);
        let r = 0.5 * (part.bounds().max.x - part.bounds().min.x);
        assert!((r - w.radius()).abs() < 0.2 * MM, "{style:?}: {r} vs {}", w.radius());
        assert!(w.seat_distance() < w.radius(), "{style:?}");
    }
    let p = VSlotProfile::new((1, 2), 0.3, &mut Rng::new(1));
    assert_eq!(p.slots().len(), 6);
    assert_eq!(p.cores().len(), 2);
    let b = p.build(&mut Rng::new(1)).bounds();
    assert!((b.max.x - b.min.x - 20.0 * MM).abs() < 1e-4 && (b.max.y - b.min.y - 40.0 * MM).abs() < 1e-4);
}

#[test]
fn beds_and_sheets_fit() {
    for seed in 0..12 {
        let rng = &mut Rng::new(seed);
        let bed = HeatedBed::sample(rng);
        let half = 0.5 * bed.size;
        for h in bed.holes() {
            assert!(h.x.abs() + 0.5 * bed.countersink() < half.x && h.y.abs() + 0.5 * bed.countersink() < half.y, "seed {seed}");
        }
        let sheet = BuildSheet::for_bed(bed.size, rng);
        let b = sheet.build(rng).bounds();
        assert!((b.max.y - b.min.y - sheet.thickness()).abs() < 0.2 * MM, "seed {seed}");
    }
}

#[test]
fn spools_hold_their_filament() {
    for seed in 0..12 {
        let rng = &mut Rng::new(seed);
        let s = FilamentSpool::sample(rng);
        assert!(s.filament_radius() < s.radius() - 4.0 * MM, "seed {seed}");
        let b = s.build(rng).bounds();
        assert!((b.max.x - b.min.x - 2.0 * s.radius()).abs() < 1.0 * MM, "seed {seed}");
        assert!(b.max.y - b.min.y < s.width() + 8.0 * MM, "seed {seed}");
    }
}

#[test]
fn blower_outlets_open_toward_x() {
    for size in 0..3 {
        let rng = &mut Rng::new(2);
        let f = BlowerFan::with_size(size, rng);
        let (mouth, inside) = f.outlet();
        let b = f.build(rng).bounds();
        assert!(mouth.x <= b.max.x + 1e-4 && mouth.x > 0.3 * b.max.x, "size {size}");
        assert!(inside.y < f.height() && inside.x < f.outlet_outside().x, "size {size}");
    }
}

fn points(part: &rrender_industrial::Part) -> Vec<Vec3> {
    part.pieces.iter().flat_map(|p| p.mesh.positions.iter().copied()).collect()
}

#[test]
fn duct_slots_blow_into_free_air() {
    for seed in 0..4 {
        let mut rng = Rng::new(seed);
        let duct = CoolingDuct::for_blower(0, &mut rng);
        let (slot, dir) = (duct.slot(), duct.slot_direction());
        assert!((dir.length() - 1.0).abs() < 1e-6 && (dir.x + dir.y * duct.drop.signum()).abs() < 1e-6 && dir.x > 0.0, "{dir}");
        let part = points(&duct.build(&mut rng));
        assert!(part.iter().any(|v| v.distance(slot) < 6.0 * MM), "the slot's lips round {slot}");
        for k in 1..=4 {
            let p = slot + dir * (4.0 * k as f32) * MM;
            assert!(part.iter().all(|v| v.distance(p) > 1.0 * MM), "duct in the air's way at {p}");
        }
    }
}

#[test]
fn endstops_trigger_where_they_say() {
    let mut rng = Rng::new(3);
    let optical = Endstop::new(EndstopStyle::Optical, &mut rng);
    let t = optical.trigger();
    let part = points(&optical.build(&mut rng));
    assert!(part.iter().all(|v| v.distance(t) > 0.8 * MM), "the slot at {t} is not clear");
    assert!(part.iter().any(|v| (v.x - t.x).abs() < 2.0 * MM && (v.y - t.y).abs() < 2.0 * MM && v.z > 0.5 * MM));
    assert!(part.iter().any(|v| (v.x - t.x).abs() < 2.0 * MM && (v.y - t.y).abs() < 2.0 * MM && v.z < -0.5 * MM));
    for (style, roller) in [(EndstopStyle::SwitchBoard, false), (EndstopStyle::SwitchBoard, true), (EndstopStyle::Housed, false)] {
        let mut switch = Endstop::new(style, &mut rng);
        switch.roller = roller;
        let t = switch.trigger();
        let part = points(&switch.build(&mut rng));
        assert!(part.iter().any(|v| (v.x - t.x).hypot(v.y - t.y) < 0.5 * MM && v.z.abs() < 2.5 * MM), "{style:?}: the lever's tip at {t}");
    }
}

fn leaves(part: &rrender_industrial::Part, exit: &rrender_industrial::cabling::CableExit, slack: f32) -> bool {
    let b = part.bounds();
    let (p, d) = (exit.point(), exit.dir());
    let near = p.cmpge(b.min - Vec3::splat(slack)).all() && p.cmple(b.max + Vec3::splat(slack)).all();
    let c = b.center();
    near && (p + d * 0.01 - c).length() > (p - c).length()
}

#[test]
fn cables_leave_their_parts_where_they_say() {
    for seed in 0..12 {
        let rng = &mut Rng::new(seed);
        for style in [EndstopStyle::SwitchBoard, EndstopStyle::Optical, EndstopStyle::Housed] {
            let e = Endstop::new(style, rng);
            let exit = e.cable_exit();
            assert!(leaves(&e.build(rng), &exit, 5.0 * MM), "{style:?} seed {seed}: {exit:?}");
        }
        let bed = HeatedBed::square(220.0 * MM, rng);
        let part = bed.build(rng);
        for exit in bed.cable_exits() {
            assert!(leaves(&part, &exit, 8.0 * MM) && exit.dir().z < -0.9, "seed {seed}: {exit:?}");
        }
        let mut display = DisplayUnit::sample(rng);
        for case in [false, true] {
            display.case = case;
            let part = display.build(rng);
            let exits = display.cable_exits();
            assert_eq!(exits.len(), if case && display.style == DisplayStyle::Touch { 1 } else { 2 });
            for exit in &exits {
                assert!(leaves(&part, exit, 0.1 * MM) && exit.dir().z < -0.99, "seed {seed} case {case}: {exit:?}");
            }
        }
        let psu = EnclosedPsu::sample(rng);
        let part = psu.build(rng);
        let exits = psu.wire_exits(3.0 * MM);
        assert_eq!(exits.len(), psu.terminals().len());
        for (exit, t) in exits.iter().zip(psu.terminals()) {
            assert!(leaves(&part, exit, 0.6 * MM) && exit.dir().x < -0.99, "seed {seed}: {exit:?}");
            assert!((exit.point().z - t.z).abs() < 1e-6 && exit.point().y < t.y, "seed {seed}: under its screw");
        }
        let blower = BlowerFan::sample(rng);
        let part = blower.build(rng);
        for exit in blower.cable_exits() {
            assert!(leaves(&part, &exit, 1.0 * MM) && exit.dir().x < -0.99, "seed {seed}: {exit:?}");
        }
        let h = Hotend::new(HotendStyle::V6, rng);
        let exits = h.lead_exits();
        assert_eq!(exits.len(), if h.thermistor.cartridge { 3 } else { 4 }, "seed {seed}");
        let (lo, hi) = h.block_extent();
        let side = if h.leads_plus_z { 1.0 } else { -1.0 };
        let face = if h.leads_plus_z { hi.z } else { lo.z };
        for exit in &exits {
            assert!((exit.dir().z - side).abs() < 1e-4, "seed {seed}: {exit:?}");
            assert!(side * (exit.point().z - face) > -MM, "seed {seed}: {exit:?} inside the block");
            assert!(exit.point().y > lo.y && exit.point().y < hi.y, "seed {seed}: {exit:?}");
        }
    }
}

#[test]
fn housed_endstops_collide_at_their_cable_grommet() {
    assert_seeds_checked("endstop", &[(105, "housed"), (110, "housed"), (123, "housed")]);
}
