use glam::{Vec2, Vec3};
use rrender_industrial::Part;
use rrender_industrial::families::electronics::*;
use rrender_model::Rng;

mod common;

use common::vertices;

const MM: f32 = 0.001;

fn check(what: &str, spec: &dyn OnBoard, build: &dyn Fn(&mut Rng) -> Part) {
    let part = build(&mut Rng::new(3));
    let again = build(&mut Rng::new(3));
    assert!(
        part.name == again.name && part.pieces.iter().zip(&again.pieces).all(|(a, b)| a.mesh.positions == b.mesh.positions),
        "{what}: not reproducible"
    );
    let b = part.bounds();
    let (lo, hi) = spec.extent();
    let at = format!("{what} ({}): bounds {b:?}, extent {lo}..{hi}", part.name);
    let tol = 0.35 * MM;
    let above: Vec<Vec3> = vertices(&part).filter(|v| v.y >= 0.0).collect();
    let (min, max) = above
        .iter()
        .fold((Vec2::splat(f32::MAX), Vec2::splat(f32::MIN)), |(a, c), v| (a.min(Vec2::new(v.x, v.z)), c.max(Vec2::new(v.x, v.z))));
    assert!(min.cmpge(lo - Vec2::splat(tol)).all() && max.cmple(hi + Vec2::splat(tol)).all(), "{at}: outside, {min}..{max}");
    assert!(
        min.cmple(lo + Vec2::splat(1.2 * MM)).all() && max.cmpge(hi - Vec2::splat(1.2 * MM)).all(),
        "{at}: does not fill it, {min}..{max}"
    );
    assert!((b.max.y - spec.height()).abs() < 0.6 * MM, "{at}: height {} of top {}", spec.height(), b.max.y);
    assert!(b.min.y >= -LEAD_BELOW - 0.7 * MM, "{at}: reaches {} below the board", b.min.y);
    let holes = spec.holes();
    for (c, d) in &holes {
        let hit = vertices(&part).any(|v| v.y < -MM && Vec2::new(v.x - c.x, v.z - c.y).length() < 0.5 * d);
        assert!(hit, "{at}: no lead in the hole at {c} (Ø{d})");
    }
    for v in vertices(&part).filter(|v| v.y < -MM) {
        let inside = holes.iter().any(|(c, d)| Vec2::new(v.x - c.x, v.z - c.y).length() < 0.5 * d + 0.05 * MM);
        assert!(inside, "{at}: a lead at {v} through no hole");
    }
    for (c, size) in spec.pads() {
        assert!(
            c.cmpge(lo - Vec2::splat(1.0 * MM)).all() && c.cmple(hi + Vec2::splat(1.0 * MM)).all() && size.min_element() > 0.0,
            "{at}: pad at {c}"
        );
    }
}

macro_rules! each {
    ($spec:ident, $seeds:expr, $make:expr) => {
        for seed in 0..$seeds {
            let mut rng = Rng::new(seed * 31 + 7);
            let $spec = $make(&mut rng);
            check(&format!("{} seed {seed}", stringify!($make)), &$spec, &|r| $spec.build(r));
        }
    };
}

#[test]
fn packages_match_their_interface() {
    for row in GULL_WING {
        let s = SmdIc::with(row, &mut Rng::new(1));
        check(row.name, &s, &|r| s.build(r));
    }
    for row in LEADLESS {
        let s = LeadlessIc::with(row, &mut Rng::new(1));
        check(row.name, &s, &|r| s.build(r));
    }
    for row in BGA {
        let s = BgaIc::with(row, &mut Rng::new(1));
        check(row.name, &s, &|r| s.build(r));
    }
    for row in DIP {
        let s = DipIc::with(row, &mut Rng::new(1));
        check(&format!("DIP-{}", row.pins), &s, &|r| s.build(r));
    }
    for style in [PowerStyle::To220, PowerStyle::To220Full, PowerStyle::To247, PowerStyle::To263, PowerStyle::To252] {
        let s = PowerPackage::new(style, &mut Rng::new(1));
        check(&format!("{style:?}"), &s, &|r| s.build(r));
    }
    each!(s, 24, SmallDiscrete::sample);
}

#[test]
fn outlines_match_the_parts() {
    let fits = |what: &str, o: PackageOutline, part: Part| {
        let b = part.bounds();
        assert!(b.min.y.abs() < 0.02 * MM, "{what}: seated at {}", b.min.y);
        assert!((b.max.y - o.height).abs() < 0.05 * MM, "{what}: top {} of height {}", b.max.y, o.height);
        assert!(
            (b.max.x - b.min.x - o.span.x).abs() < 0.1 * MM && (b.max.z - b.min.z - o.span.y).abs() < 0.1 * MM,
            "{what}: {b:?} of span {}",
            o.span
        );
        assert!(o.body.cmple(o.span + Vec2::splat(1e-6)).all() && o.standoff < o.height, "{what}: {o:?}");
    };
    for row in GULL_WING {
        let s = SmdIc::with(row, &mut Rng::new(1));
        fits(row.name, s.outline(), s.build(&mut Rng::new(2)));
    }
    for row in LEADLESS {
        let s = LeadlessIc::with(row, &mut Rng::new(1));
        fits(row.name, s.outline(), s.build(&mut Rng::new(2)));
    }
    for row in BGA {
        let s = BgaIc::with(row, &mut Rng::new(1));
        fits(row.name, s.outline(), s.build(&mut Rng::new(2)));
    }
    for style in [SmallStyle::Sot23(3), SmallStyle::Sot23(6), SmallStyle::Sot223, SmallStyle::Sod123, SmallStyle::Sma(2)] {
        let s = SmallDiscrete::new(style, &mut Rng::new(1));
        fits(&s.name(), s.outline(), s.build(&mut Rng::new(2)));
    }
    for row in CHIP_SIZES {
        let s = ChipPassive::capacitor(row.code, &mut Rng::new(1));
        fits(row.code, s.outline(), s.build(&mut Rng::new(2)));
    }
}

#[test]
fn passives_match_their_interface() {
    for row in CHIP_SIZES {
        let s = ChipPassive::resistor(row.code, &mut Rng::new(1));
        check(row.code, &s, &|r| s.build(r));
        let s = ChipPassive::capacitor(row.code, &mut Rng::new(1));
        check(row.code, &s, &|r| s.build(r));
    }
    each!(s, 12, Tantalum::sample);
    each!(s, 24, Electrolytic::sample);
    each!(s, 16, FilmCapacitor::sample);
    each!(s, 24, Inductor::sample);
    each!(s, 24, Crystal::sample);
    each!(s, 24, Axial::sample);
}

#[test]
fn connectors_and_devices_match_their_interface() {
    each!(s, 24, PinHeader::sample);
    each!(s, 16, UsbConnector::sample);
    each!(s, 12, Rj45Jack::sample);
    each!(s, 24, PcbTerminal::sample);
    each!(s, 12, DipSocket::sample);
    each!(s, 16, DSub::sample);
    each!(s, 24, Led::sample);
    each!(s, 16, PcbRelay::sample);
    each!(s, 24, BoardHeatsink::sample);
    each!(s, 16, Transformer::sample);
}

#[test]
fn trimmers_turn_and_fit() {
    for seed in 0..24 {
        let mut rng = Rng::new(seed);
        let t = Trimmer::sample(&mut rng);
        let part = t.build(&mut rng);
        assert_eq!(part.articulation.joints.len(), 1, "{}", part.name);
        let (lo, hi) = t.extent();
        let b = part.bounds();
        assert!(
            b.min.x >= lo.x - 0.4 * MM && b.max.x <= hi.x + 0.4 * MM && b.min.z >= lo.y - 0.4 * MM,
            "{}: {b:?} of {lo}..{hi}",
            part.name
        );
    }
}

#[test]
fn a_dip_sits_in_its_socket() {
    for (pins, row) in [(8, 7.62), (16, 7.62), (28, 15.24), (40, 15.24)] {
        let ic = DipIc::pins(pins, row * MM, &mut Rng::new(1));
        let socket = DipSocket::for_dip(pins, row * MM, false);
        assert_eq!(ic.holes().len(), socket.holes().len());
        for ((a, _), (b, _)) in ic.holes().iter().zip(&socket.holes()) {
            assert!(socket.holes().iter().any(|(c, _)| c.distance(*a) < 1e-5), "pin {a} of the DIP has no contact");
            let _ = b;
        }
        assert!(socket.seat().y > 2.0 * MM);
    }
}

#[test]
fn a_plug_sits_in_its_header() {
    for seed in 0..8 {
        let mut rng = Rng::new(seed);
        let mut header = PcbTerminal::new(TerminalStyle::Header, &mut rng);
        header.poles = 4;
        let plug = header.mating();
        let (h, p) = (header.build(&mut rng).bounds(), plug.build(&mut rng).bounds());
        assert!(p.min.y >= h.min.y && p.max.x <= h.max.x && p.min.x >= h.min.x, "plug {p:?} in header {h:?}");
        assert!(p.min.z < h.min.z + 1.0 * MM, "the plug reaches the header's front");
    }
}

#[test]
fn heat_sinks_take_their_transistor_and_fan() {
    let mut rng = Rng::new(5);
    let to220 = PowerPackage::new(PowerStyle::To220, &mut rng);
    let (hole, d) = to220.tab_hole().unwrap();
    assert!((d - 3.7 * MM).abs() < 1e-6 && (hole.z - to220.tab_face()).abs() < 1e-6);
    let mut sink = BoardHeatsink::extruded(&mut rng);
    sink.hole_height = hole.y;
    let part = sink.build(&mut rng);
    let blocked = vertices(&part).any(|v| v.z < 2.0 * MM && Vec2::new(v.x, v.y - hole.y).length() < 1.2 * MM);
    assert!(!blocked, "the transistor's screw hole is blocked");
    let fan = BoardHeatsink::for_fan(40.0, &mut rng);
    let holes = fan.fan_holes();
    assert_eq!(holes.len(), 4);
    assert!((holes[1].x - holes[0].x - 32.0 * MM).abs() < 1e-5);
    let part = fan.build(&mut rng);
    for h in holes {
        let blocked = vertices(&part)
            .any(|v| v.y > h.y - 5.0 * MM && Vec2::new(v.x - h.x, v.z - h.z).length() < 1.1 * MM && (v.x - h.x).abs() < 0.5 * MM);
        assert!(!blocked, "fan screw channel at {h} is blocked");
    }
}

#[test]
fn a_hooded_dsub_cable_leaves_its_hood() {
    let mut rng = Rng::new(3);
    for (k, &size) in DSUB_SIZES.iter().enumerate() {
        let plug = DSub::new(size, k % 2 == 0, true, &mut rng);
        let b = plug.build(&mut rng).bounds();
        let exit = plug.cable_exit().expect("a plug's cable");
        assert!((exit.point().z - b.max.z).abs() < 0.01 * MM && exit.dir() == Vec3::Z, "{b:?}");
        assert!(DSub::new(size, true, false, &mut rng).cable_exit().is_none());
    }
}
