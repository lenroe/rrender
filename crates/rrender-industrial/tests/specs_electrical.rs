use glam::{Vec2, Vec3};
use rrender_industrial::Part;
use rrender_industrial::families::electrical::*;
use rrender_model::Rng;

mod common;

use common::{assert_deterministic, assert_seeds_checked, near, same, vertices};

const MM: f32 = 0.001;

#[test]
fn stepper_face_shaft_and_holes() {
    for seed in 0..6 {
        let mut rng = Rng::new(seed);
        let mut s = Stepper::nema(17, &mut rng);
        s.length = 52.0 * MM;
        s.dual = false;
        let part = s.build(&mut rng);
        let b = part.bounds();
        assert!(near(b.max.x, s.shaft_length(), 0.1 * MM), "shaft end {} of {}", b.max.x, s.shaft_length());
        assert!(b.min.x < -s.length && b.min.x > -s.length - 4.0 * MM, "rear {}", b.min.x);
        assert!(near(b.max.z, 0.5 * s.width(), 0.3 * MM), "half width {}", b.max.z);
        assert_eq!(s.holes()[2], Vec3::new(0.0, 15.5 * MM, 15.5 * MM));
        for h in s.holes() {
            let hit =
                vertices(&part).any(|v| v.x.abs() < 0.4 * MM && Vec2::new(v.y - h.y, v.z - h.z).length() < 0.5 * s.thread() + 0.05 * MM);
            assert!(hit, "no hole at {h}");
        }
        let pilot = vertices(&part).filter(|v| near(v.x, 2.0 * MM, 0.01 * MM)).map(|v| v.y.hypot(v.z)).fold(0.0, f32::max);
        assert!(near(pilot, 0.5 * s.pilot_diameter(), 0.3 * MM), "pilot {pilot}");
    }
}

#[test]
fn iec_motor_feet_and_shaft() {
    let mut rng = Rng::new(3);
    let mut m = IecMotor::frame(80, &mut rng);
    m.mounting = IecMounting::B3;
    let part = m.build(&mut rng);
    let b = part.bounds();
    assert!(near(b.min.y, -m.shaft_height(), 0.01 * MM), "feet {} of {}", b.min.y, -m.shaft_height());
    assert!(near(b.max.x, m.shaft_length(), 0.1 * MM), "shaft {} of {}", b.max.x, m.shaft_length());
    let holes = m.foot_holes();
    assert_eq!(holes.len(), 4);
    assert!(near(holes[2].z - holes[1].z, 125.0 * MM, 1e-5) && near(holes[1].x - holes[0].x, 100.0 * MM, 1e-5));
    for h in holes {
        let blocked = vertices(&part).any(|v| v.y < -m.shaft_height() + 5.0 * MM && Vec2::new(v.x - h.x, v.z - h.z).length() < 2.0 * MM);
        assert!(!blocked, "foot hole at {h} is blocked");
    }
    m.mounting = IecMounting::B5;
    let (x, _, holes) = m.flange().unwrap();
    assert!(x < 0.0 && holes.iter().all(|h| h.x == x));
}

#[test]
fn din_devices_sit_on_the_rail() {
    let mut rng = Rng::new(7);
    let mut breaker = CircuitBreaker::with_poles(false, 3, &mut rng);
    breaker.module = 18.0 * MM;
    let b = breaker.build(&mut rng).bounds();
    assert!(near(b.max.x - b.min.x, 54.0 * MM, 0.05 * MM), "3 poles: {}", b.max.x - b.min.x);
    assert!(near(b.min.z, 0.0, 0.05 * MM), "back {}", b.min.z);
    assert!(b.max.z > breaker.depth && b.max.z < breaker.depth + 15.0 * MM);
    assert!(near(b.max.y, 0.5 * breaker.height, 0.05 * MM));

    for section in [1.5, 2.5, 4.0, 16.0] {
        let t = TerminalBlock::for_section(section, &mut rng);
        let b = t.build(&mut rng).bounds();
        assert!(near(b.max.x - b.min.x, t.width(), 0.1 * MM), "{section} mm²: {} of {}", b.max.x - b.min.x, t.width());
        assert!(b.min.z > -0.5 * MM && b.min.z < 0.05 * MM);
        assert!(near(b.max.z, t.height, 0.05 * MM) && near(b.max.y, 0.5 * t.length, 0.05 * MM));
        assert!(t.entries().iter().all(|e| e.y.abs() == 0.5 * t.length));
    }

    let mut supply = PowerSupply::rated(240, &mut rng);
    supply.metal = false;
    supply.width = 72.0 * MM;
    let b = supply.build(&mut rng).bounds();
    assert!(near(b.max.x - b.min.x, 72.0 * MM, 0.05 * MM));

    let heater = EnclosureHeater::rated(50, &mut rng);
    let b = heater.build(&mut rng).bounds();
    assert!(near(b.min.z, 0.0, 0.01 * MM), "heater back {}", b.min.z);

    let rail = DinRail::new(0.3, &mut rng);
    let at = rail.mount(0.1);
    assert!(at.transform_point3(Vec3::ZERO).abs_diff_eq(Vec3::new(0.0, rail.depth(), 0.1), 1e-6));
    assert!(at.transform_vector3(Vec3::X).abs_diff_eq(Vec3::Z, 1e-6) && at.transform_vector3(Vec3::Z).abs_diff_eq(Vec3::Y, 1e-6));
    let b = rail.build(&mut rng).bounds();
    assert!(near(b.max.y, rail.depth(), 1e-5) && near(b.max.z, 0.3, 1e-5) && near(b.max.x, 17.5 * MM, 0.01 * MM));
}

#[test]
fn boards_and_components() {
    let mut rng = Rng::new(11);
    let mut board = Board::new(Vec2::new(100.0, 60.0) * MM, &mut rng);
    board.thickness = 1.0 * MM;
    let bare = board.build(&mut rng);
    let b = bare.bounds();
    assert!(near(b.max.x, 50.0 * MM, 1e-5) && near(b.max.z, 30.0 * MM, 1e-5) && near(b.min.y, 0.0, 1e-6));
    assert!(near(b.max.y, 1.04 * MM, 1e-5), "the plated rings stand 0.04 mm proud: {}", b.max.y);
    let holes = board.holes();
    assert_eq!(holes.len(), 4);
    assert!(holes.iter().all(|h| near(h.x.abs(), 46.0 * MM, 1e-6) && near(h.z.abs(), 26.0 * MM, 1e-6)));

    let assembly = PcbAssembly::on(board, &mut rng);
    let placed = assembly.place(&mut Rng::new(5));
    assert!(placed.len() >= assembly.components.len() / 2);
    for (c, at) in &placed {
        let p = at.transform_point3(Vec3::ZERO);
        assert!(near(p.y, board.thickness, 1e-6));
        let fp = 0.5 * c.footprint();
        for corner in [Vec3::new(fp.x, 0.0, fp.y), Vec3::new(-fp.x, 0.0, fp.y), Vec3::new(fp.x, 0.0, -fp.y), Vec3::new(-fp.x, 0.0, -fp.y)] {
            let q = at.transform_point3(corner);
            assert!(
                q.x.abs() <= 50.0 * MM + 1e-5 && q.z <= 30.0 * MM + 1e-5 && q.z >= -31.0 * MM - 1e-5,
                "{} off the board at {q}",
                c.name()
            );
        }
        for h in &holes {
            assert!(Vec2::new(p.x - h.x, p.z - h.z).length() > 3.0 * MM, "{} over a hole", c.name());
        }
    }
    let part = assembly.build(&mut Rng::new(5));
    assert!(near(part.bounds().min.y, 0.0, 1e-6));
    assert!(same(&part, &assembly.build(&mut Rng::new(5))));

    let soic = Component::Ic(PACKAGES[0]);
    let ic = soic.build(&mut rng);
    let b = ic.bounds();
    let fp = soic.footprint();
    assert!(near(b.min.y, 0.0, 1e-6) && near(b.max.y, soic.height(), 0.02 * MM));
    assert!(near(b.max.z - b.min.z, fp.y, 0.05 * MM) && near(b.max.x - b.min.x, PACKAGES[0].length * MM, 0.05 * MM));
    assert!(!ic.hulls.is_empty());
    let qfp = Component::Ic(PACKAGES[6]).build(&mut rng);
    assert!(qfp.triangle_count() > ic.triangle_count());
}

#[test]
fn fans_and_glands_and_sensors() {
    let mut rng = Rng::new(2);
    let mut fan = AxialFan::side(80, &mut rng);
    fan.guard = false;
    let (side, depth) = fan.frame();
    let part = fan.build(&mut rng);
    let b = part.bounds();
    assert!(near(b.min.x, -0.5 * side, 0.01 * MM) && near(b.max.z, 0.5 * side, 0.01 * MM));
    assert!(near(b.min.y, 0.0, 1e-6) && near(b.max.y, depth, 0.01 * MM));
    assert!(near(fan.holes()[0].x, -35.75 * MM, 1e-6));
    for h in fan.holes() {
        let blocked = vertices(&part).any(|v| Vec2::new(v.x - h.x, v.z - h.z).length() < 0.4 * fan.hole_diameter());
        assert!(!blocked, "fan hole at {h} is blocked");
    }

    let gland = CableGland::metric(20, &mut rng);
    let b = gland.build(&mut rng).bounds();
    assert!(near(b.min.y, -gland.entry, 0.01 * MM), "entry {} of {}", b.min.y, gland.entry);
    assert!(CableGland::for_cable(11.0 * MM, &mut rng).unwrap().size.d == 20.0);

    let mut sensor = ProximitySensor::metric(18, &mut rng);
    sensor.shielded = true;
    sensor.length = 55.0 * MM;
    let b = sensor.build(&mut rng).bounds();
    assert!(near(b.max.y, 55.0 * MM, 0.3 * MM), "sensing face {}", b.max.y);
    let af = sensor.nut().0;
    assert!(b.max.x > 0.5 * af - 0.1 * MM && b.max.x < af / 3f32.sqrt() + 0.1 * MM, "{b:?}");

    let encoder = RotaryEncoder::sample(&mut Rng::new(4));
    let part = encoder.build(&mut rng);
    if !encoder.flange.hollow() {
        assert!(near(part.bounds().max.y, encoder.front() + encoder.shaft_length, 0.01 * MM));
    }
}

#[test]
fn panel_operators_clamp_their_panel() {
    for seed in 0..6 {
        let mut rng = Rng::new(seed);
        let mut button = Pushbutton::sample(&mut rng);
        button.mount.panel = 4.0 * MM;
        let part = button.build(&mut rng);
        let behind = vertices(&part).filter(|v| v.y < 0.0 && v.x.hypot(v.z) > 0.5 * PANEL_HOLE).map(|v| v.y).fold(f32::MIN, f32::max);
        assert!(near(behind, -4.0 * MM, 0.01 * MM), "seed {seed}: {behind}");
        let neck = vertices(&part).filter(|v| v.y < -MM && v.y > -4.0 * MM).map(|v| v.x.hypot(v.z)).fold(0.0, f32::max);
        assert!(neck < 0.5 * PANEL_HOLE, "seed {seed}: {neck}");
    }
}

#[test]
fn routing_parts() {
    let mut rng = Rng::new(9);
    let clip = PClip::for_diameter(16.0 * MM, &mut rng);
    let part = clip.build(&mut rng);
    let c = clip.bore();
    let inside = vertices(&part).map(|v| Vec2::new(v.x - c.x, v.y - c.y).length()).fold(f32::MAX, f32::min);
    assert!(near(inside, 8.0 * MM, 0.15 * MM), "P-clip bore {inside}");

    let carrier = CableCarrier::sample(&mut rng);
    assert!(carrier.bend_radius() > carrier.pitch());
    let u = CableCarrier { u_bend: true, lead: 2, links: carrier.in_u as usize + 4, ..carrier };
    let pins = u.pins();
    assert_eq!(pins.len(), u.links + 1);
    assert!(pins.windows(2).all(|w| near(w[0].distance(w[1]), u.pitch(), 1e-5)));
    let drop = -pins[pins.len() - 1].y;
    assert!(near(drop, 2.0 * u.bend_radius() * (0.5 * std::f32::consts::PI / u.in_u as f32).cos(), 1e-4), "{drop}");
    let part = u.build(&mut rng);
    let b = part.bounds();
    assert!(b.min.y < -drop && b.max.y > 0.0 && near(b.max.z - b.min.z, u.width() + 1.0 * MM, 0.2 * MM), "{b:?}");
}

#[test]
fn an_outrunners_bell_ends_where_its_shaft_leaves_it() {
    for seed in 0..4 {
        let mut rng = Rng::new(seed);
        let m = Outrunner::sample(&mut rng);
        let part = m.build(&mut rng);
        assert!(near(part.bounds().max.y, m.bell_top() + m.shaft_length, 1e-5), "shaft end");
        let bell = vertices(&part).filter(|v| Vec2::new(v.x, v.z).length() > 0.25 * m.diameter).map(|v| v.y).fold(f32::MIN, f32::max);
        assert!(near(bell, m.bell_top(), 0.05 * MM), "bell top {bell} vs {}", m.bell_top());
    }
}

#[test]
fn builds_are_deterministic() {
    assert_deterministic(|r| Stepper::sample(r).build(r));
    assert_deterministic(|r| ServoMotor::sample(r).build(r));
    assert_deterministic(|r| Outrunner::sample(r).build(r));
    assert_deterministic(|r| TerminalBlock::sample(r).build(r));
    assert_deterministic(|r| Relay::sample(r).build(r));
    assert_deterministic(|r| CircularConnector::sample(r).build(r));
    assert_deterministic(|r| CrimpTerminal::sample(r).build(r));
    assert_deterministic(|r| Busbar::sample(r).build(r));
    assert_deterministic(|r| EmergencyStop::sample(r).build(r));
    let inrunner = Inrunner::flange(57, &mut Rng::new(1));
    assert_deterministic(|r| inrunner.build(r));
}

fn leaves(part: &Part, exit: &rrender_industrial::cabling::CableExit) -> bool {
    let b = part.bounds();
    let inside = |p: Vec3, grow: f32| p.cmpge(b.min - Vec3::splat(grow)).all() && p.cmple(b.max + Vec3::splat(grow)).all();
    inside(exit.point(), 0.05 * MM) && !inside(exit.point() + exit.dir() * 2.0 * MM, 0.0)
}

fn placed(part: &Part) -> Vec<Vec3> {
    part.pieces.iter().flat_map(|p| p.mesh.positions.iter().map(move |v| p.at.transform_point3(*v))).collect()
}

fn ends_at(part: &Part, exit: &rrender_industrial::cabling::CableExit) -> bool {
    let reach = placed(part)
        .into_iter()
        .filter(|v| {
            let d = *v - exit.point();
            let t = d.dot(exit.dir());
            (d - exit.dir() * t).length() < 0.5 * exit.diameter && t > -20.0 * MM
        })
        .map(|v| (v - exit.point()).dot(exit.dir()))
        .fold(f32::MIN, f32::max);
    near(reach, 0.0, 0.3 * MM)
}

fn receptacle_reach(part: &Part, r: &Receptacle) -> (f32, bool) {
    let origin = r.plug.transform_point3(Vec3::ZERO);
    let out = r.out();
    let radius = 0.5 * r.size.thread().0;
    let along = |v: Vec3| {
        let d = v - origin;
        let t = d.dot(out);
        (t, (d - out * t).length())
    };
    let points = placed(part);
    let reach =
        points.iter().map(|v| along(*v)).filter(|(t, rr)| *rr <= radius + 0.1 * MM && *t > -MM).map(|(t, _)| t).fold(f32::MIN, f32::max);
    let clear = points.iter().map(|v| along(*v)).all(|(t, rr)| t <= reach + 0.01 * MM || rr > radius + 6.0 * MM || t > 60.0 * MM);
    (reach, clear)
}

fn mates(part: &Part, r: &Receptacle) -> bool {
    let d = r.size.thread().0;
    let (reach, clear) = receptacle_reach(part, r);
    let longest = (0.8 * d).min(11.0 * MM);
    reach > (0.7 * d).min(11.0 * MM) - 0.2 * MM && reach < longest + 0.2 * MM && clear
}

#[test]
fn cordsets_screw_onto_the_receptacles_the_parts_say() {
    for seed in 0..12 {
        let mut rng = Rng::new(seed);
        let mut servo = ServoMotor::sample(&mut rng);
        servo.connectors = if servo.flange > 40 { 1 + seed as u32 % 2 } else { 1 };
        let part = servo.build(&mut rng);
        let receptacles = servo.receptacles();
        assert_eq!(receptacles.len() as u32, servo.connectors);
        for (k, r) in receptacles.iter().enumerate() {
            assert!(mates(&part, r), "seed {seed}: servo {} connector {k}: {:?}", servo.flange, receptacle_reach(&part, r));
            assert!(part.articulation.links.iter().any(|l| *l == format!("connector_{k}")));
        }
        if let Some(r) = receptacles.get(1) {
            assert!(r.out().abs_diff_eq(Vec3::X, 1e-5), "seed {seed}: {}", r.out());
        }

        let mut sensor = ProximitySensor::sample(&mut rng);
        sensor.rear.connector = Some(if sensor.thread().0 <= 8.0 * MM { Circular::M8 } else { Circular::M12 });
        let part = sensor.build(&mut rng);
        let r = sensor.receptacle().unwrap();
        assert!(mates(&part, &r) && r.out().abs_diff_eq(Vec3::NEG_Y, 1e-5), "seed {seed}: proximity sensor");
        let mut sensor = PhotoelectricSensor::sample(&mut rng);
        sensor.rear.connector = Some(Circular::M12);
        let part = sensor.build(&mut rng);
        assert!(mates(&part, &sensor.receptacle().unwrap()), "seed {seed}: photoelectric sensor");
        sensor.rear.connector = None;
        assert!(sensor.receptacle().is_none());
        let mut encoder = RotaryEncoder::sample(&mut rng);
        encoder.rear.connector = Some(if seed % 2 == 0 { Circular::M12 } else { Circular::M23 });
        let part = encoder.build(&mut rng);
        let r = encoder.receptacle().unwrap();
        assert!(mates(&part, &r), "seed {seed}: encoder {:?}", receptacle_reach(&part, &r));

        let cordset = CircularConnector::mating(&r, &mut rng);
        assert!(!cordset.male && cordset.size == r.size);
        let part = cordset.build(&mut rng);
        assert!(leaves(&part, &cordset.cable_exit()), "seed {seed}: {} cordset", cordset.size.name());
        let cable = cordset.cable(&mut rng);
        assert!(cable.diameter == cordset.cable && cable.color == cordset.cable_color && cable.min_bend > 4.0 * cable.diameter);
    }
}

#[test]
fn cables_leave_where_the_parts_say() {
    for seed in 0..12 {
        let mut rng = Rng::new(seed);
        let fan = AxialFan::sample(&mut rng);
        let part = fan.build(&mut rng);
        let exits = fan.cable_exits();
        assert_eq!(exits.len(), fan.lead_colors().len());
        assert!(exits.iter().all(|e| leaves(&part, e)), "seed {seed}: fan");

        let mut stepper = Stepper::sample(&mut rng);
        stepper.connector = false;
        let part = stepper.build(&mut rng);
        assert!(stepper.cable_exits().iter().all(|e| leaves(&part, e)), "seed {seed}: stepper");
        stepper.connector = true;
        assert!(stepper.cable_exits().is_empty());
        let inrunner = Inrunner::sample(&mut rng);
        let part = inrunner.build(&mut rng);
        assert!(inrunner.cable_exits().iter().all(|e| leaves(&part, e)), "seed {seed}: inrunner");
        let outrunner = Outrunner::sample(&mut rng);
        let part = outrunner.build(&mut rng);
        assert!(outrunner.cable_exits().iter().all(|e| leaves(&part, e)), "seed {seed}: outrunner");

        let mut sensor = ProximitySensor::sample(&mut rng);
        sensor.rear.connector = None;
        let part = sensor.build(&mut rng);
        assert!(leaves(&part, &sensor.cable_exit().unwrap()), "seed {seed}: proximity sensor");
        let mut sensor = PhotoelectricSensor::sample(&mut rng);
        sensor.rear.connector = None;
        let part = sensor.build(&mut rng);
        assert!(leaves(&part, &sensor.cable_exit().unwrap()), "seed {seed}: photoelectric sensor");
        let mut encoder = RotaryEncoder::sample(&mut rng);
        encoder.rear.connector = None;
        let part = encoder.build(&mut rng);
        let exit = encoder.cable_exit().unwrap();
        let b = part.bounds();
        assert!(
            leaves(&part, &exit) || encoder.flange.hollow() && exit.point().cmpge(b.min).all() && exit.point().cmple(b.max).all(),
            "seed {seed}: encoder"
        );
        encoder.rear.connector = Some(Circular::M12);
        assert!(encoder.cable_exit().is_none());

        let cordset = CircularConnector::sample(&mut rng);
        let part = cordset.build(&mut rng);
        assert!(leaves(&part, &cordset.cable_exit()), "seed {seed}: cordset {}", cordset.angled);

        let motor = IecMotor::sample(&mut rng);
        let part = motor.build(&mut rng);
        let exit = motor.cable_exit(8.0 * MM);
        assert!(ends_at(&part, &exit) && exit.dir().abs_diff_eq(Vec3::Z, 1e-6), "seed {seed}: IEC {} motor", motor.frame.size);
        assert!(exit.point().y > 0.5 * motor.shaft_height(), "seed {seed}: the gland is in the box on top");

        let heater = EnclosureHeater::sample(&mut rng);
        assert!(leaves(&heater.build(&mut rng), &heater.cable_exit()), "seed {seed}: enclosure heater");
        let cartridge = CartridgeHeater::sample(&mut rng);
        let part = cartridge.build(&mut rng);
        assert!(cartridge.cable_exits().iter().all(|e| leaves(&part, e)), "seed {seed}: cartridge heater");
        let pack = LiIonPack::sample(&mut rng);
        let part = pack.build(&mut rng);
        assert!(pack.cable_exits().iter().all(|e| leaves(&part, e)), "seed {seed}: battery pack");
    }
}

#[test]
fn a_small_board_collides_up_to_its_tallest_component() {
    assert_seeds_checked("pcb_assembly", &[(120, "PCB assembly 32×23")]);
}
