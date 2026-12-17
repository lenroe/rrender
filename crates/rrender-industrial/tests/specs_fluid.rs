use glam::Vec3;
use rrender_industrial::Part;
use rrender_industrial::families::fluid::*;
use rrender_model::Rng;

mod common;

use common::assert_deterministic;

const MM: f32 = 0.001;

fn ring(part: &Part, at: Vec3, axis: Vec3, r0: f32, r1: f32, along: f32) -> usize {
    part.pieces
        .iter()
        .flat_map(|p| &p.mesh.positions)
        .filter(|&&p| {
            let v = p - at;
            let h = v.dot(axis);
            let r = (v - axis * h).length();
            h.abs() <= along && r >= r0 && r <= r1
        })
        .count()
}

fn port_is_there(part: &Part, port: &Port) -> bool {
    if port.male {
        ring(part, port.at + port.dir * 1.5 * MM, port.dir, 0.38 * port.d, 0.51 * port.d, 1.2 * MM) >= 8
    } else {
        ring(part, port.at, port.dir, 0.5 * port.d - 0.1 * MM, 0.5 * port.d + 0.8 * MM, 0.05 * MM) >= 8
    }
}

#[test]
fn a_pneumatic_cylinder_follows_its_bore_and_stroke() {
    let mut rng = Rng::new(1);
    let mut c = PneumaticCylinder::new(50.0, 100.0, &mut rng);
    c.tie_rods = false;
    c.rod_thread = RodThread { female: false, nut: None };
    assert_eq!(c.size.bore, 50.0);
    let part = c.build(&mut rng);
    let b = part.bounds();
    assert!(b.min.y.abs() < 0.1 * MM, "rear face at {}", b.min.y);
    let tip = c.rod_end() + 2.0 * c.kk().d;
    assert!((b.max.y - tip).abs() < 0.2 * MM, "rod tip at {} for {tip}", b.max.y);
    assert!((b.max.z - 0.5 * c.square()).abs() < 0.2 * MM);
    for p in c.ports().iter().chain(&c.mounting_threads()) {
        assert!(port_is_there(&part, p), "{} at {}", p.name, p.at);
    }
    let mut longer = c.clone();
    longer.stroke = 160.0;
    let d = longer.build(&mut rng).bounds().max.y - b.max.y;
    assert!((d - 60.0 * MM).abs() < 0.1 * MM, "{d}");
}

#[test]
fn compact_mini_and_hydraulic_cylinders_put_their_ports_and_pivots_where_they_say() {
    let mut rng = Rng::new(2);
    let mut c = CompactCylinder::new(40.0, 25.0, &mut rng);
    c.rod_thread = RodThread { female: false, nut: None };
    let part = c.build(&mut rng);
    for p in c.ports().iter().chain(&c.mounting_threads()) {
        assert!(port_is_there(&part, p), "compact {} at {}", p.name, p.at);
    }
    for at in c.rear_counterbores() {
        let r = 0.5 * c.screw().socket_head * MM + 0.4 * MM;
        assert!(ring(&part, at, Vec3::NEG_Y, r - 0.05 * MM, r + 0.05 * MM, 0.05 * MM) >= 8, "counterbore at {at}");
    }
    assert!((part.bounds().max.y - c.rod_end() - 1.8 * c.kk().d).abs() < 0.2 * MM);

    let mut m = MiniCylinder::new(20.0, 50.0, &mut rng);
    m.rear = MiniRear::Eye;
    let part = m.build(&mut rng);
    for p in m.ports().iter().chain(&m.noses()) {
        assert!(port_is_there(&part, p), "mini {} at {}", p.name, p.at);
    }
    let pivot = m.pivot().expect("an eye");
    assert!(ring(&part, pivot.at, pivot.axis, 0.5 * pivot.d - 0.05 * MM, 0.5 * pivot.d + 0.05 * MM, 10.0 * MM) >= 8);

    for (rear, rod_end) in [(CylinderEnd::Eye, CylinderEnd::Clevis), (CylinderEnd::Clevis, CylinderEnd::Eye)] {
        for welded in [false, true] {
            let mut h = HydraulicCylinder::new(63.0, 100.0, &mut rng);
            (h.rear, h.rod_end, h.welded) = (rear, rod_end, welded);
            let part = h.build(&mut rng);
            for p in h.ports() {
                assert!(port_is_there(&part, &p), "hydraulic {} at {}", p.name, p.at);
            }
            for pivot in [h.rear_pivot().expect("a rear pivot"), h.rod_pivot().expect("a rod pivot")] {
                let pin = ring(&part, pivot.at, pivot.axis, 0.5 * pivot.d - 0.1 * MM, 0.5 * pivot.d + 0.1 * MM, 40.0 * MM);
                assert!(pin >= 8, "pivot {pivot:?}");
            }
        }
    }
}

#[test]
fn fittings_put_their_ends_where_they_say() {
    let mut rng = Rng::new(3);
    use CompressionStyle as C;
    for style in [C::Union, C::Stud, C::Elbow, C::StudElbow, C::Tee, C::Bulkhead] {
        let mut f = CompressionFitting::new(false, 12.0, style, &mut rng);
        f.stub = None;
        let part = f.build(&mut rng);
        for p in f.ports() {
            let found =
                if p.male { port_is_there(&part, &p) } else { ring(&part, p.at, p.dir, 0.5 * p.d, 0.5 * p.d + 0.6 * MM, 0.05 * MM) >= 8 };
            assert!(found, "{style:?}: {} at {}", p.name, p.at);
        }
    }
    for _ in 0..12 {
        let t = ThreadedFitting::sample(&mut rng);
        let part = t.build(&mut rng);
        for p in t.ports() {
            assert!(port_is_there(&part, &p), "{:?}: {} at {}", t.style, p.name, p.at);
        }
    }
    use PushInStyle as P;
    for style in [P::Male, P::Union, P::MaleElbow, P::UnionElbow, P::Tee, P::Y, P::Bulkhead] {
        let f = PushInFitting::new(8.0, style, &mut rng);
        let part = f.build(&mut rng);
        for p in f.ports() {
            let found =
                if p.male { port_is_there(&part, &p) } else { ring(&part, p.at, p.dir, 0.5 * p.d, 0.5 * p.d + 0.5 * MM, 0.05 * MM) >= 8 };
            assert!(found, "{style:?}: {} at {}", p.name, p.at);
        }
    }
    for _ in 0..6 {
        let h = HoseFitting::sample(&mut rng);
        let part = h.build(&mut rng);
        let p = h.port();
        assert!(port_is_there(&part, &p), "{} ({:?}, {}°): {} at {}", part.name, h.end, h.bend, p.name, p.at);
        let q = QuickCoupling::sample(&mut rng);
        let part = q.build(&mut rng);
        for p in q.ports() {
            assert!(port_is_there(&part, &p), "{}: {} at {}", part.name, p.name, p.at);
        }
    }
}

#[test]
fn plugs_and_nipples_stand_on_their_bearing_face() {
    let mut rng = Rng::new(4);
    for size in &DIN_908 {
        let mut s = ScrewPlug::sample(&mut rng);
        (s.size, s.style, s.seal) = (size, PlugStyle::Din908, PlugSeal::None);
        let part = s.build(&mut rng);
        let b = part.bounds();
        assert!((b.min.y + s.thread_length()).abs() < 0.2 * MM, "{}: thread down to {}", part.name, b.min.y);
        assert!((b.max.y - size.k * MM).abs() < 0.2 * MM, "{}: collar up to {}", part.name, b.max.y);
        assert!(port_is_there(&part, &s.port()), "{}", part.name);
    }
    for thread in [NippleThread::M5, NippleThread::M6, NippleThread::M8x1, NippleThread::M10x1, NippleThread::R1_8] {
        let mut n = GreaseNipple::sample(&mut rng);
        n.thread = thread;
        let part = n.build(&mut rng);
        assert!((part.bounds().min.y + thread.spec().3 * MM).abs() < 0.1 * MM, "{}", part.name);
        assert!(port_is_there(&part, &n.port()), "{}", part.name);
    }
    let s = Silencer::sample(&mut rng);
    assert!(port_is_there(&s.build(&mut rng), &s.port()));
    let p = PressureSwitch::sample(&mut rng);
    let part = p.build(&mut rng);
    assert!(port_is_there(&part, &p.port()));
}

#[test]
fn flanges_and_clamps_have_their_holes_and_bores_where_they_say() {
    let mut rng = Rng::new(5);
    for style in FLANGE_TYPES {
        let f = PipeFlange::new(16, 50, style, &mut rng);
        let part = f.build(&mut rng);
        let (d, _, l, c, n) = f.dimensions();
        assert_eq!(f.bolt_holes().len(), n as usize);
        assert!((part.bounds().max.x - 0.5 * d).abs() < 0.3 * MM, "{}", part.name);
        for at in f.bolt_holes() {
            assert!(ring(&part, at, Vec3::Y, 0.5 * l - 0.05 * MM, 0.5 * l + 0.05 * MM, 0.5 * c) >= 8, "{}: hole at {at}", part.name);
        }
        assert!((f.face() - part.bounds().max.y).abs() < 0.1 * MM, "{}", part.name);
        let bottom = part.bounds().min.y;
        let points: Vec<Vec3> = part.pieces.iter().flat_map(|p| p.mesh.positions.iter().copied()).collect();
        let radius = |v: &Vec3| v.x.hypot(v.z);
        let pipe = 0.5 * f.pipe_od();
        match style {
            11 => {
                let end = points.iter().filter(|v| v.y < bottom + 4.0 * MM).map(radius).fold(0.0, f32::max);
                assert!((end - pipe).abs() < 0.05 * MM, "{}: weld end {end} vs {pipe}", part.name);
            }
            1 | 12 => {
                let bore = points.iter().map(radius).fold(f32::MAX, f32::min);
                assert!((bore - pipe - 0.5 * MM).abs() < 0.05 * MM, "{}: bore {bore} vs {pipe}", part.name);
            }
            _ => {}
        }
    }
    for style in ["threaded", "clamp", "split"] {
        let mut s = SaeFlange::sample(&mut rng);
        s.style = style;
        let part = s.build(&mut rng);
        for at in s.bolt_holes() {
            let r = 0.5 * s.bolt() + 0.3 * MM;
            assert!(ring(&part, at, Vec3::Y, r - 0.05 * MM, r + 0.05 * MM, 2.0 * MM) >= 8, "{}: hole at {at}", part.name);
        }
        if let Some(p) = s.port() {
            assert!(port_is_there(&part, &p), "{}", part.name);
        }
    }
    let c = HoseClamp::new(30.0, &mut rng);
    let part = c.build(&mut rng);
    let inner = part.pieces[0].mesh.positions.iter().map(|p| Vec3::new(p.x, 0.0, p.z).length()).fold(f32::MAX, f32::min);
    assert!((inner - 15.0 * MM).abs() < 0.2 * MM, "inside at {inner}");
    let t = TubeClamp::sample(&mut rng);
    let part = t.build(&mut rng);
    let below = t.base() - part.bounds().min.y;
    assert!((-0.01 * MM..2.0 * MM).contains(&below), "{}: {below}", part.name);
}

#[test]
fn valves_and_air_parts_put_their_ports_where_they_say() {
    let mut rng = Rng::new(6);
    for ng10 in [false, true] {
        let mut v = DirectionalValve::sample(&mut rng);
        v.ng10 = ng10;
        let part = v.build(&mut rng);
        for p in v.ports() {
            let at = p.at - p.dir * 4.0 * MM;
            assert!(ring(&part, at, p.dir, 0.5 * p.d - 0.05 * MM, 0.5 * p.d + 0.05 * MM, 2.5 * MM) >= 8, "port at {}", p.at);
        }
        let r = 0.5 * v.screw().d * MM + 0.3 * MM;
        for at in v.screw_holes() {
            assert!(ring(&part, at, Vec3::Y, r - 0.05 * MM, r + 0.05 * MM, 0.05 * MM) >= 8, "screw hole at {at}");
        }
    }
    let ball = BallValve::sample(&mut rng);
    let check = CheckValve::sample(&mut rng);
    let needle = NeedleValve::sample(&mut rng);
    let solenoid = SolenoidValve::sample(&mut rng);
    let pump = HydraulicPump::sample(&mut rng);
    let flow = FlowControlValve::sample(&mut rng);
    for (part, ports) in [
        (ball.build(&mut rng), ball.ports()),
        (check.build(&mut rng), check.ports()),
        (needle.build(&mut rng), needle.ports()),
        (solenoid.build(&mut rng), solenoid.ports()),
    ] {
        for p in ports {
            assert!(port_is_there(&part, &p), "{}: {} at {}", part.name, p.name, p.at);
        }
    }
    let part = pump.build(&mut rng);
    let (y, holes, d) = pump.mounting();
    for at in holes {
        assert!(ring(&part, at, Vec3::Y, 0.5 * d - 0.05 * MM, 0.5 * d + 0.05 * MM, 2.5 * MM) >= 8, "{}: hole at {at}", part.name);
    }
    let (shaft, from, reach) = pump.shaft();
    assert!(y <= from && (part.bounds().max.y - from - reach).abs() < 0.5 * MM, "{}", part.name);
    assert!(
        ring(&part, Vec3::new(0.0, from + 0.5 * reach, 0.0), Vec3::Y, 0.5 * shaft - 0.05 * MM, 0.5 * shaft + 0.05 * MM, 0.5 * reach) >= 8
    );
    let part = flow.build(&mut rng);
    for p in flow.ports().iter().filter(|p| p.male) {
        assert!(port_is_there(&part, p), "{}", part.name);
    }
}

#[test]
fn tubes_hoses_and_cables_leave_where_the_parts_say() {
    let mut rng = Rng::new(9);
    use PushInStyle as P;
    for style in [P::Male, P::Union, P::MaleElbow, P::UnionElbow, P::Tee, P::Y, P::Bulkhead] {
        let f = PushInFitting::new(6.0, style, &mut rng);
        let part = f.build(&mut rng);
        let exits = f.tube_exits();
        assert_eq!(exits.len(), f.ports().iter().filter(|p| !p.male).count(), "{style:?}");
        for e in exits {
            assert!((e.diameter - 6.0 * MM).abs() < 1e-6);
            assert!(ring(&part, e.point(), e.dir(), 0.5 * e.diameter, 0.5 * e.diameter + 0.5 * MM, 0.05 * MM) >= 8, "{style:?}: {e:?}");
        }
    }
    let flow = FlowControlValve::sample(&mut rng);
    let part = flow.build(&mut rng);
    for e in flow.tube_exits() {
        assert!(ring(&part, e.point(), e.dir(), 0.5 * e.diameter, 0.5 * e.diameter + 0.5 * MM, 0.05 * MM) >= 8, "{}", part.name);
    }
    for _ in 0..6 {
        let h = HoseFitting::sample(&mut rng);
        let part = h.build(&mut rng);
        let e = h.hose_exit();
        assert!((part.bounds().min.y - e.point().y).abs() < 0.05 * MM, "{}", part.name);
        let r = 0.5 * h.hose_od();
        assert!(ring(&part, e.point(), e.dir(), r, r + 0.2 * MM, 0.05 * MM) >= 8, "{}", part.name);
    }
    let gland =
        |part: &Part, e: &rrender_industrial::cabling::CableExit| ring(part, e.point(), e.dir(), 3.5 * MM, 3.7 * MM, 0.05 * MM) >= 8;
    for double in [false, true] {
        let v = DirectionalValve { double, ..DirectionalValve::sample(&mut rng) };
        let part = v.build(&mut rng);
        let exits = v.cable_exits();
        assert_eq!(exits.len(), if double { 2 } else { 1 });
        assert!(exits.iter().all(|e| gland(&part, e)), "{}", part.name);
        assert!(exits[0].dir().x > 0.99 && exits.iter().all(|e| e.diameter == 7.0 * MM));
    }
    let s = SolenoidValve::sample(&mut rng);
    assert!(gland(&s.build(&mut rng), &s.cable_exit()));
    let mut p = PressureSwitch::sample(&mut rng);
    p.style = "DIN";
    assert!(gland(&p.build(&mut rng), &p.cable_exit().expect("a DIN plug's cable")));
    p.style = "M12";
    assert!(p.cable_exit().is_none());
}

#[test]
fn building_is_deterministic() {
    assert_deterministic(|r| PneumaticCylinder::sample(r).build(r));
    assert_deterministic(|r| PushInFitting::sample(r).build(r));
    assert_deterministic(|r| DirectionalValve::sample(r).build(r));
}
