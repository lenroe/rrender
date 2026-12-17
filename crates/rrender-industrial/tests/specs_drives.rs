use glam::{Vec2, Vec3};
use rrender_industrial::Part;
use rrender_industrial::cabling::Cable;
use rrender_industrial::cabling::kinds::{V_BELTS, belt_loop};
use rrender_industrial::cabling::path::length;
use rrender_industrial::families::drives::{
    AdapterFlange, ArmStyle, BellHousing, Breather, BreatherStyle, CapStyle, ConveyorDrum, ConveyorRoller, FF_FLANGES, FT_FLANGES, Flange,
    GearPort, HoleKind, Plate, PlateHole, RollerDrive, ShaftEndCap, SightGlass, SightGlassStyle, TorqueArm,
};
use rrender_industrial::families::electrical::IecMotor;
use rrender_industrial::families::transmission::{V_GROOVES, VBeltPulley, belt_length};
use rrender_model::Rng;

mod common;

use common::{assert_near, assert_seeds_checked, vertices};

const MM: f32 = 0.001;

#[test]
fn breathers_reach_from_their_thread_to_their_top() {
    let mut rng = Rng::new(3);
    for style in [BreatherStyle::Vent, BreatherStyle::Mushroom, BreatherStyle::Filler] {
        for name in ["M16×1.5", "G1/2", "M22×1.5"] {
            let port = GearPort::named(name).expect("in the table");
            let mut b = Breather::new(style, port, &mut rng);
            if style == BreatherStyle::Filler {
                b.dipstick = 80.0;
            }
            let part = b.build(&mut rng);
            let bounds = part.bounds();
            assert_near(bounds.min.y, b.bottom(), 0.3 * MM, &format!("{style:?} {name} bottom"));
            assert_near(bounds.max.y, b.top(), 0.5 * MM, &format!("{style:?} {name} top"));
            let below: f32 =
                vertices(&part).filter(|v| v.y < -MM && v.y > -port.length()).map(|v| Vec2::new(v.x, v.z).length()).fold(0.0, f32::max);
            assert!(below <= port.major_radius() + 0.05 * MM, "{style:?} {name}: thread out to {below}");
        }
    }
}

#[test]
fn sight_glasses_mount_where_they_say() {
    let mut rng = Rng::new(4);
    let glass = SightGlass::screw_in(GearPort::named("M27×2").expect("in the table"), &mut rng);
    let b = glass.build(&mut rng).bounds();
    assert_near(b.min.y, -glass.port.length(), 0.3 * MM, "screw-in thread");
    let flanged = SightGlass::new(SightGlassStyle::Flanged, &mut rng);
    let part = flanged.build(&mut rng);
    assert_near(part.bounds().max.x.max(-part.bounds().min.x), 0.5 * flanged.body * MM, 0.5 * MM, "flange");
    for h in flanged.holes() {
        assert!(Vec2::new(h.x, h.z).length() + 3.0 * MM < 0.5 * flanged.body * MM, "a screw hole off the flange");
        assert!(Vec2::new(h.x, h.z).length() - 3.0 * MM > 0.5 * flanged.spigot(), "a screw hole in the spigot");
    }
    let column = SightGlass::new(SightGlassStyle::Column, &mut rng);
    let part = column.build(&mut rng);
    let holes = column.holes();
    assert_near(holes[1].x - holes[0].x, column.centers * MM, 1e-5, "bolt centers");
    assert_near(part.bounds().min.y, -column.port.length(), 0.3 * MM, "bolts' threads");
}

#[test]
fn adapter_flanges_take_their_motor_and_sit_on_their_machine() {
    let mut rng = Rng::new(5);
    let machine = Flange::ff("FF165").expect("in the table");
    let mut built = 0;
    for motor in FF_FLANGES.iter().take(5).chain(&FT_FLANGES) {
        if !AdapterFlange::fit(*motor, machine) {
            continue;
        }
        built += 1;
        let a = AdapterFlange::new(*motor, machine, &mut rng);
        let part = a.build(&mut rng);
        let b = part.bounds();
        assert_near(b.max.y, a.motor_face(), 1e-5, "motor face");
        assert_near(b.min.y, -a.spigot_height(), 1e-5, "spigot");
        let recess = 0.5 * motor.spigot * MM;
        let depth = (motor.spigot_height + 0.5) * MM;
        let inside =
            vertices(&part).filter(|v| v.y > a.motor_face() - depth + 0.1 * MM && Vec2::new(v.x, v.z).length() < recess - 0.01 * MM);
        assert!(inside.count() == 0, "{}: metal in the recess", motor.name);
        for h in a.motor_holes() {
            assert_near(Vec2::new(h.x, h.z).length(), 0.5 * motor.pcd * MM, 1e-5, "motor hole circle");
        }
        assert!(a.machine_screw_seat() <= a.motor_face() + 1e-6);
        for h in a.machine_holes() {
            assert_near(h.y, 0.0, 1e-7, "machine holes on the machine face");
            assert_near(Vec2::new(h.x, h.z).length(), 0.5 * machine.pcd * MM, 1e-5, "machine hole circle");
        }
    }
    assert!(built >= 6, "only {built} motor flanges fit FF165");
    let motor = IecMotor::frame(80, &mut rng);
    if let Some(f) = Flange::of_motor(&motor) {
        let (_, spigot, holes) = motor.flange().expect("a flange");
        assert_near(f.spigot * MM, spigot, 1e-5, "the motor's spigot");
        assert_near(0.5 * f.pcd * MM, Vec2::new(holes[0].y, holes[0].z).length(), 1e-5, "the motor's hole circle");
        if let Some(a) = AdapterFlange::for_motor(&motor, machine, &mut rng) {
            assert_eq!(a.motor, f, "the adapter takes the motor's own flange");
            assert_eq!(a.machine, machine);
        }
    }
}

#[test]
fn bell_housings_span_their_length() {
    let mut rng = Rng::new(6);
    for _ in 0..4 {
        let bh = BellHousing::sample(&mut rng);
        let part = bh.build(&mut rng);
        let b = part.bounds();
        assert_near(b.min.y, 0.0, 0.2 * MM, "pump face");
        assert_near(b.max.y, bh.motor_face(), 0.2 * MM, "motor face");
        assert!(part.triangle_count() < 300_000, "{} triangles", part.triangle_count());
    }
}

#[test]
fn drums_and_rollers_turn_on_their_axles() {
    let mut rng = Rng::new(7);
    for _ in 0..6 {
        let drum = ConveyorDrum::sample(&mut rng);
        let part = drum.build(&mut rng);
        let b = part.bounds();
        assert_near(b.max.y, drum.axle_ends(), 0.3 * MM, "drum axle ends");
        assert_near(b.max.x.max(b.max.z), drum.outer_radius(), 1.0 * MM, "drum radius");
    }
    for _ in 0..6 {
        let roller = ConveyorRoller::sample(&mut rng);
        let part = roller.build(&mut rng);
        assert_eq!(part.articulation.joints.len(), 1, "a roller's tube turns");
        let b = part.bounds();
        assert_near(b.max.y, roller.axle_ends(), 0.3 * MM, "roller axle ends");
        let half = 0.5 * roller.between_frames();
        assert!(roller.axle_ends() > half, "the axle reaches into the frames");
        for v in vertices(&part).filter(|v| Vec2::new(v.x, v.z).length() > 0.8 * roller.radius()) {
            assert!(v.y.abs() < half, "{} at y {} beyond the frames at ±{half}", part.name, v.y);
        }
        if let RollerDrive::Sprockets { .. } = roller.drive {
            for (d, _) in roller.sprockets() {
                assert!(d > 2.0 * roller.radius(), "sprocket inside the tube");
            }
        }
    }
}

#[test]
fn a_v_belt_runs_on_its_pulleys_datum_line() {
    let mut rng = Rng::new(8);
    let a = VBeltPulley::new(&V_GROOVES[1], 125.0, 2, &mut rng);
    let b = VBeltPulley::new(&V_GROOVES[1], 250.0, 2, &mut rng);
    let center = 0.4;
    let section = V_BELTS.iter().find(|s| s.name == a.groove.name).expect("a section");
    let belt = Cable::v_belt(section);
    let inset = belt.belt_inset();
    let (ra, rb) = (0.5 * a.datum_diameter(), 0.5 * b.datum_diameter());
    let path = belt_loop(&[(Vec2::ZERO, ra - inset), (Vec2::new(center, 0.0), rb - inset)], glam::Affine3A::IDENTITY);
    assert_near(
        length(&path),
        belt_length(a.datum_diameter(), b.datum_diameter(), center) - std::f32::consts::TAU * inset,
        2.0 * MM,
        "length",
    );
    let part = belt.laid(&path, Vec3::Z, &mut rng);
    let radii: Vec<f32> = vertices(&part).filter(|v| v.x < -0.01).map(|v| v.truncate().length()).collect();
    let (lo, hi) = radii.iter().fold((f32::MAX, 0.0f32), |(lo, hi), &r| (lo.min(r), hi.max(r)));
    assert_near(hi, ra + section.datum_depth * MM, 0.3 * MM, "outside");
    assert_near(lo, ra + (section.datum_depth - section.height) * MM, 0.3 * MM, "inside");
    let width = part.bounds().max.z - part.bounds().min.z;
    assert_near(width, section.top * MM, 0.3 * MM, "width");
}

#[test]
fn end_caps_and_torque_arms_put_their_holes_where_they_say() {
    let mut rng = Rng::new(9);
    let plate = ShaftEndCap::new(CapStyle::EndPlate, 40.0, &mut rng);
    let part = plate.build(&mut rng);
    assert_near(part.bounds().max.y, plate.top(), 1e-5, "end plate top");
    assert!(plate.screw_seat() > 0.0 && plate.screw_seat() < plate.top());
    let cover = ShaftEndCap::new(CapStyle::Cover, 50.0, &mut rng);
    let part = cover.build(&mut rng);
    assert_near(part.bounds().max.y, cover.top(), 0.2 * MM, "cover top");
    for h in cover.holes() {
        let r = Vec2::new(h.x, h.z).length();
        assert!(r > 0.5 * cover.diameter * MM + 3.0 * MM && r < 0.5 * cover.outer * MM - 3.0 * MM, "cover hole at {r}");
    }
    let cup = ShaftEndCap::new(CapStyle::PressIn { collar: false }, 47.0, &mut rng);
    let b = cup.build(&mut rng).bounds();
    assert_near(b.max.x, 0.5 * 47.0 * MM, 0.05 * MM, "cup in its bore");
    for style in [ArmStyle::Plate, ArmStyle::Turnbuckle] {
        let arm = TorqueArm::new(style, 50.0, &mut rng);
        let part = arm.build(&mut rng);
        let eye = arm.eye();
        let near: f32 = vertices(&part)
            .filter(|v| (v.x - eye.x).abs() < 0.5 * arm.bush * MM)
            .map(|v| Vec2::new(v.x - eye.x, v.z).length())
            .fold(0.0, f32::max);
        assert!(near > 0.5 * arm.bush * MM, "{style:?}: nothing round the eye");
    }
}

#[test]
fn the_same_seed_makes_the_same_spec() {
    let a = format!("{:?}", BellHousing::sample(&mut Rng::new(11)).motor);
    let b = format!("{:?}", BellHousing::sample(&mut Rng::new(11)).motor);
    assert_eq!(a, b);
}

fn open_edges(part: &Part) -> usize {
    let mut cells: std::collections::HashMap<(i64, i64, i64), Vec<(Vec3, usize)>> = std::collections::HashMap::new();
    let mut count = 0;
    let mut weld = |v: Vec3| -> usize {
        let c = (v * 1e5).floor();
        let (x, y, z) = (c.x as i64, c.y as i64, c.z as i64);
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(found) = cells.get(&(x + dx, y + dy, z + dz)).and_then(|l| l.iter().find(|(p, _)| p.distance(v) < 5e-6)) {
                        return found.1;
                    }
                }
            }
        }
        let id = count;
        count += 1;
        cells.entry((x, y, z)).or_default().push((v, id));
        id
    };
    let mut edges = std::collections::HashMap::new();
    for p in &part.pieces {
        let ids: Vec<usize> = p.mesh.positions.iter().map(|&v| weld(v)).collect();
        for t in p.mesh.indices.chunks(3) {
            for k in 0..3 {
                let (a, b) = (ids[t[k] as usize], ids[t[(k + 1) % 3] as usize]);
                if a != b {
                    *edges.entry((a.min(b), a.max(b))).or_insert(0) += 1;
                }
            }
        }
    }
    edges.values().filter(|&&n| n == 1).count()
}

#[test]
fn machined_plates_are_closed() {
    for seed in 0..40 {
        let mut rng = Rng::new(seed);
        let a = AdapterFlange::sample(&mut rng);
        let part = a.build(&mut rng);
        assert_eq!(open_edges(&part), 0, "seed {seed}: {}", part.name);
    }
    for seed in 0..10 {
        let mut rng = Rng::new(seed);
        let cap = ShaftEndCap::new(CapStyle::EndPlate, 50.0, &mut rng);
        let part = cap.build(&mut rng);
        assert_eq!(open_edges(&part), 0, "seed {seed}: {}", part.name);
    }
    for n in [6u32, 8] {
        let holes = (0..n)
            .map(|k| PlateHole {
                at: Vec2::from_angle(std::f32::consts::TAU * (k as f32 + 0.5) / n as f32) * 0.07,
                kind: HoleKind::Through { r: 0.0033 },
                from_top: false,
            })
            .collect();
        let plate = Plate {
            outline: rrender_industrial::mesh::circle(0.085, 96),
            thickness: 0.022,
            chamfer: 0.001,
            recess: Some((0.026, 0.015)),
            spigot: None,
            bore: 0.02,
            holes,
        };
        let mut part = Part::new("test", "cover");
        let slot = part.material(rrender_model::Material::plastic(Vec3::ONE, 0.5));
        part.add(slot, &plate.shape(96));
        assert_eq!(open_edges(&part), 0, "cover with {n} holes");
    }
}

#[test]
fn every_vent_hole_of_a_breather_is_drilled() {
    assert_seeds_checked("breather", &[(100, "vent screw M10×1"), (106, "vent screw M27×2"), (121, "vent screw M24×1.5")]);
}
