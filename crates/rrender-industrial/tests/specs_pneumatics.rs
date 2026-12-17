use glam::Vec3;
use rrender_industrial::Part;
use rrender_industrial::families::pneumatics::*;
use rrender_model::Rng;

mod common;

use common::{assert_seeds_checked, assert_symmetry_holds, near};

const MM: f32 = 0.001;

fn bounds(p: &Part) -> (Vec3, Vec3) {
    let b = p.bounds();
    (b.min, b.max)
}

#[test]
fn suction_cups_stand_on_their_lip_up_to_their_fitting() {
    for seed in 0..40 {
        let mut rng = Rng::new(seed);
        let cup = SuctionCup::sample(&mut rng);
        let part = cup.build(&mut rng);
        let (lo, hi) = bounds(&part);
        assert!(near(lo.y, 0.0, 0.05 * MM), "seed {seed}: lip at {}", lo.y);
        let tip = match cup.port().kind {
            PortKind::PushIn { .. } => hi.y - 2.5 * MM,
            _ => hi.y,
        };
        assert!(near(tip, cup.height(), 3.0 * MM), "seed {seed} {}: top {} vs height {}", part.name, hi.y, cup.height());
        assert!(cup.seat() <= cup.height() + 1e-6 && cup.seat() > 0.0, "seed {seed}");
    }
}

#[test]
fn level_compensators_carry_the_cup_below_and_the_air_on_top() {
    for seed in 0..20 {
        let mut rng = Rng::new(seed);
        let c = LevelCompensator::sample(&mut rng);
        let (_, y0, y1) = c.sleeve();
        let c = c.clamp(0.5 * (y0 + y1), 4.0 * MM);
        let part = c.build(&mut rng);
        let (lo, hi) = bounds(&part);
        assert!(near(lo.y, 0.0, 0.05 * MM), "seed {seed}: foot at {}", lo.y);
        let (top, _) = c.supply_port().point();
        assert!(hi.y >= top.y - 0.5 * MM && hi.y <= top.y + 4.0 * MM, "seed {seed}: top {} vs port {}", hi.y, top.y);
        assert!(y0 > c.stroke, "seed {seed}: the plunger's travel hits the sleeve");
    }
}

#[test]
fn sensor_cables_leave_the_strain_relief_and_the_plug() {
    for seed in 0..12 {
        let mut rng = Rng::new(seed);
        let s = SlotSensor::sample(&mut rng);
        let exit = s.cable_exit();
        let (lo, hi) = bounds(&s.build(&mut rng));
        assert!(near(hi.x, exit.point().x, 0.05 * MM) && exit.dir().abs_diff_eq(Vec3::X, 1e-6), "seed {seed}: {hi} vs {exit:?}");
        assert!(exit.diameter < s.slot().0 && exit.point().y > lo.y && exit.point().y < hi.y, "seed {seed}");
        let plug = SensorPlug::new(exit.diameter, &mut rng);
        let (lo, hi) = bounds(&plug.build(&mut rng));
        let own = plug.cable_exit();
        assert!(near(lo.y, own.point().y, 0.05 * MM) && own.dir().abs_diff_eq(Vec3::NEG_Y, 1e-6), "seed {seed}: plug from {}", lo.y);
        assert!(near(hi.y, plug.length(), 0.1 * MM), "seed {seed}: plug up to {} vs {}", hi.y, plug.length());
        assert_eq!(own.diameter, exit.diameter);
        let r = plug.receptacle();
        let mouth = r.plug.transform_point3(Vec3::ZERO);
        assert!(r.out().abs_diff_eq(Vec3::Y, 1e-6) && near(hi.y - mouth.y, 5.0 * MM, 0.1 * MM), "seed {seed}: nose from {mouth}");
    }
}

#[test]
fn valve_terminals_line_up() {
    for seed in 0..12 {
        let mut rng = Rng::new(seed);
        let size = ValveSize::sample(&mut rng);
        let m = ValveManifold::bar(size, 2 + seed as u32 % 7, &mut rng);
        let part = m.build(&mut rng);
        let (lo, hi) = bounds(&part);
        let (h, d) = size.manifold_size();
        assert!(near(lo.x, 0.0, 0.1 * MM) && near(hi.x, m.length(), 0.1 * MM), "seed {seed}: {lo} {hi}");
        assert!(near(lo.y, 0.0, 0.1 * MM) && near(hi.y, h, 0.1 * MM));
        assert!(near(hi.z, 0.5 * d, 0.6 * MM));
        let v = TerminalValve::new(size, &mut rng);
        for k in 0..m.stations {
            let holes = m.valve_screws(k);
            for ((seat, _, grip), (hole, _, _)) in v.screws().iter().zip(&holes) {
                assert!(near(seat.z, hole.z, 1e-5) && near(seat.x + m.station_x(k), hole.x, 1e-5));
                assert!(near(*grip, seat.y, 1e-6));
            }
            for p in m.work_ports(k) {
                let (c, n) = p.point();
                assert!(near(c.z, 0.5 * d, 1e-5) && n.z > 0.99);
            }
        }
        for side in [Side::Left, Side::Right] {
            let plate = TerminalEndPlate::new(size, side, &mut rng);
            for ((s, _), (e, _)) in plate.screws().iter().zip(m.end_screws()) {
                assert!(near(s.y, e.y, 1e-5) && near(s.z, e.z, 1e-5));
            }
            let part = plate.build(&mut rng);
            let (lo, hi) = bounds(&part);
            match side {
                Side::Left => assert!(near(hi.x, 0.0, 0.1 * MM), "left plate reaches {}", hi.x),
                Side::Right => assert!(near(lo.x, 0.0, 0.1 * MM), "right plate starts {}", lo.x),
            }
            for p in plate.ports() {
                let (c, _) = p.point();
                assert!(c.y > 0.0 && c.y < plate.height().0);
            }
            let mut clipped = plate;
            clipped.din_rail = false;
            assert!(clipped.rail_clip().is_none());
            clipped.din_rail = true;
            let c = clipped.rail_clip().expect("a clip");
            let part = clipped.build(&mut rng);
            let below: Vec<Vec3> =
                part.pieces.iter().flat_map(|p| p.mesh.positions.iter().copied()).filter(|v| v.y < c.y - 0.1 * MM).collect();
            assert!(!below.is_empty(), "nothing under the rail's top face");
            let mid = below.iter().map(|v| v.x).sum::<f32>() / below.len() as f32;
            assert!(near(mid, c.x, 0.5 * MM), "clip at x {mid} vs {}", c.x);
            assert!(below.iter().any(|v| v.z.abs() > 17.5 * MM) && below.iter().any(|v| v.z.abs() < 17.0 * MM), "hooks and lips");
        }
    }
}

#[test]
fn service_modules_join_boss_to_boss() {
    for seed in 0..20 {
        let mut rng = Rng::new(seed);
        let m = ServiceModule::sample(&mut rng);
        let part = m.build(&mut rng);
        let (lo, hi) = bounds(&part);
        let [a, b] = m.side_ports();
        assert!(near(a.point().0.x, -m.half_width(), 1e-5) && near(b.point().0.x, m.half_width(), 1e-5));
        assert!(
            lo.x >= -m.half_width() - 0.3 * MM && hi.x <= m.half_width() + 0.3 * MM || m.function == ServiceFunction::ShutOff,
            "seed {seed} {}: {lo} {hi}",
            part.name
        );
        let (top, bottom) = m.extent();
        assert!(hi.y <= top + 2.0 * MM && lo.y >= bottom - 2.0 * MM, "seed {seed} {}: {lo} {hi} vs {top} {bottom}", part.name);
        let jaw = ServiceLink::new(m.series, LinkForm::FrontJaw, &mut rng);
        for (seat, dir, _, len) in jaw.screws() {
            assert!(dir.z < -0.99 && len > 0.5 * m.series.width * MM);
            assert!(seat.y.abs() < m.series.boss().1);
        }
    }
}

#[test]
fn cylinder_mounts_bolt_to_the_square() {
    for seed in 0..30 {
        let mut rng = Rng::new(seed);
        let m = CylinderMount::sample(&mut rng);
        let part = m.build(&mut rng);
        let (lo, hi) = bounds(&part);
        for (seat, dir, _, grip) in m.cap_screws() {
            let h = 0.5 * m.size.tg * MM;
            assert!(near(seat.x.abs(), h, 1e-5) && near(seat.z.abs(), h, 1e-5) && dir.y > 0.99);
            assert!(near(seat.y + grip, 0.0, 1e-6));
        }
        match m.form {
            MountForm::ClevisBracket | MountForm::EyeBracket => assert!(near(lo.y, 0.0, 0.1 * MM), "{}: {lo}", part.name),
            _ => assert!(hi.y <= 0.1 * MM, "{}: reaches {}", part.name, hi.y),
        }
        if let Some((c, axis, d, width)) = m.pin() {
            assert!(axis.x > 0.99 && d > 0.0 && width > d);
            assert!(c.y > lo.y && c.y < hi.y);
        }
    }
}

#[test]
fn rod_clevises_take_the_rod_below() {
    for seed in 0..20 {
        let mut rng = Rng::new(seed);
        let c = RodClevis::sample(&mut rng);
        let part = c.build(&mut rng);
        let (lo, hi) = bounds(&part);
        assert!(near(lo.y, 0.0, 0.1 * MM), "{}: {lo}", part.name);
        let (p, _, _, _) = c.pin();
        assert!(p.y > c.thread_depth() && p.y <= hi.y + 0.1 * MM, "{}", part.name);
    }
}

#[test]
fn hydraulic_blocks_hold_their_stations_and_cavities() {
    for seed in 0..20 {
        let mut rng = Rng::new(seed);
        let m = HydraulicManifold::sample(&mut rng);
        let s = m.size();
        let part = m.build(&mut rng);
        let (lo, hi) = bounds(&part);
        assert!(near(lo.y, 0.0, 0.1 * MM) && near(hi.y, s.y, 0.6 * MM), "{}: {lo} {hi}", part.name);
        for f in m.station_faces() {
            let p = m.pattern.unwrap();
            for b in p.bolt_holes() {
                let q = f.transform_point3(Vec3::new(b.x, 0.0, b.y));
                assert!(q.x.abs() < 0.5 * s.x && q.z.abs() < 0.5 * s.z);
                for (h, d, _) in m.mount_holes() {
                    assert!(
                        Vec3::new(h.x - q.x, 0.0, h.z - q.z).length() > 0.5 * d + 0.5 * p.bolt * MM,
                        "{}: a mounting hole cuts a station's bolt",
                        part.name
                    );
                }
            }
        }
        for (f, cav) in m.cavities() {
            let c: Vec3 = f.translation.into();
            assert!(c.y <= s.y + 1e-5 && cav.depth * MM < s.x.max(s.y));
            let v = CartridgeValve::new(cav, CartridgeFunction::Solenoid, &mut rng);
            assert!(v.height() > 0.0);
        }
    }
}

#[test]
fn sandwich_plates_stack() {
    for seed in 0..10 {
        let mut rng = Rng::new(seed);
        let v = SandwichValve::sample(&mut rng);
        let part = v.build(&mut rng);
        let (lo, hi) = bounds(&part);
        assert!(near(lo.y, 0.0, 0.1 * MM) && near(hi.y, v.height(), 0.1 * MM) || hi.y > v.height(), "{}: {lo} {hi}", part.name);
        assert!(v.bolt_length(0.03, 2) > 2.0 * v.height());
    }
}

#[test]
fn gauges_screw_in_below_their_seat() {
    for seed in 0..12 {
        let mut rng = Rng::new(seed);
        let g = PressureGauge::sample(&mut rng);
        let part = g.build(&mut rng);
        let (lo, hi) = bounds(&part);
        assert!(lo.y < -5.0 * MM && hi.y > 0.02, "{}: {lo} {hi}", part.name);
        let (c, n) = g.dial_center();
        assert!(near(n.length(), 1.0, 1e-4) && c.y > 0.0);
    }
}

#[test]
fn ejectors_have_their_ports_on_their_faces() {
    for seed in 0..12 {
        let mut rng = Rng::new(seed);
        let e = VacuumEjector::sample(&mut rng);
        let part = e.build(&mut rng);
        let (lo, hi) = bounds(&part);
        assert!(near(lo.y, 0.0, 0.1 * MM), "{}: {lo}", part.name);
        for p in e.ports() {
            let (c, _) = p.point();
            assert!(
                c.cmpge(lo - Vec3::splat(0.1 * MM)).all() && c.cmple(hi + Vec3::splat(0.1 * MM)).all(),
                "{}: port {} at {c}",
                part.name,
                p.name
            );
        }
    }
}

#[test]
fn suction_cups_with_studs_repeat_only_as_often_as_their_studs() {
    assert_symmetry_holds("suction_cup", 0..24);
}

#[test]
fn oval_cups_collide_within_their_oval() {
    assert_seeds_checked("suction_cup", &[(105, "oval 25×75"), (117, "oval 30×90"), (122, "oval 8×28")]);
}
