use glam::{Vec2, Vec3};
use rrender_industrial::families::networking::*;
use rrender_industrial::metric::MM;
use rrender_model::Aabb;
use rrender_model::Rng;

mod common;

use common::{assert_seeds_checked, near};

#[test]
fn rack_parts_follow_eia_310() {
    let mut rng = Rng::new(11);
    assert!(near(U / MM, 44.45, 1e-4) && near(PANEL_WIDTH / MM, 482.6, 1e-3) && near(HOLE_SPACING / MM, 465.1, 1e-3));
    let mut rail = RackRail::sample(&mut rng);
    (rail.units, rail.holes, rail.left) = (20, RailHoles::Square, true);
    let holes = rail.holes();
    assert_eq!(holes.len(), 60);
    assert!(near((holes[1].y - holes[0].y) / MM, 15.875, 1e-3) && near((holes[3].y - holes[2].y) / MM, 12.7, 1e-3));
    assert!(near((holes[3].y - holes[0].y) / MM, 44.45, 1e-3));
    let b = rail.build(&mut rng).bounds();
    assert!(near(b.max.y, 20.0 * U, 1e-4) && near(b.max.x / MM, 0.5 * (465.1 - 450.0), 1e-3), "{b:?}");

    for units in 1..=3 {
        let mut panel = BlankingPanel::sample(&mut rng);
        (panel.units, panel.style) = (units, BlankingStyle::Steel);
        let b = panel.build(&mut rng).bounds();
        assert!(near((b.max.x - b.min.x) / MM, 482.6, 0.01), "{b:?}");
        assert!(near((b.max.y - b.min.y) / MM, units as f32 * 44.45 - 0.79, 0.01), "{b:?}");
        assert_eq!(panel.holes().len() as u32, 4 * units);
    }
    let switch = NetworkSwitch::with_ports(48, &mut rng);
    let part = switch.build(&mut rng);
    let b = part.bounds();
    assert!(near(b.max.x / MM, 241.3, 0.05) && b.max.y < U, "{b:?}");
    assert!(switch.width() < OPENING);
}

#[test]
fn transceivers_fit_their_cages() {
    let mut rng = Rng::new(3);
    for form in [FormFactor::Sfp, FormFactor::SfpPlus, FormFactor::Sfp28, FormFactor::Qsfp28, FormFactor::QsfpDd] {
        let body = form.body();
        let want = if form.port() == PortKind::Sfp { Vec2::new(13.4, 8.5) } else { Vec2::new(18.35, 8.5) };
        assert!(near(body.x / MM, want.x, 0.01) && near(body.y / MM, want.y, 0.01));
        let mut t = Transceiver::of(form, &mut rng);
        t.media = if form.port() == PortKind::Sfp { Media::DuplexLc } else { Media::Mpo { fibers: 12 } };
        let part = t.build(&mut rng);
        let inside: Vec<Vec3> =
            part.pieces.iter().filter(|p| p.link == 0).flat_map(|p| p.mesh.positions.iter().copied()).filter(|p| p.z < -MM).collect();
        let b = Aabb::from_points(&inside);
        let o = form.opening();
        assert!(b.max.x - b.min.x <= o.x + 1e-4, "{form:?}: {b:?} in {o}");
        assert!(-b.min.z <= form.cage_depth(), "{form:?}: {b:?}");
        if matches!(t.latch, Latch::Bail(_)) {
            assert_eq!(part.articulation.joints.len(), 1);
        }
        let mut cage = TransceiverCage::of(form, &mut rng);
        (cage.columns, cage.rows) = (4, 2);
        let ports = cage.ports();
        assert_eq!(ports.len(), 8);
        assert!(near(ports[1].at.translation.x - ports[0].at.translation.x, form.pitch(), 1e-5));
        assert!(ports.iter().all(|p| p.kind == form.port() && near(p.at.translation.z, 0.0, 1e-6)));
        assert!(ports[0].at.matrix3.y_axis.y < 0.0 && ports[4].at.matrix3.y_axis.y > 0.0);
    }
}

#[test]
fn plugs_and_jacks_follow_tia_568_and_iec_60320() {
    let mut rng = Rng::new(5);
    let mut plug = Rj45Plug::sample(&mut rng);
    (plug.boot, plug.shielded) = (None, false);
    let b = plug.build(&mut rng).bounds();
    assert!(near((b.max.x - b.min.x) / MM, 11.6, 0.1), "{b:?}");
    assert!(near(b.min.z, -plug.insertion(), 1e-4));
    let jack = KeystoneJack::sample(&mut rng);
    let b = jack.build(&mut rng).bounds();
    assert!(b.max.x - b.min.x <= 14.9 * MM && b.max.z <= 1.5 * MM, "{b:?}");
    assert_eq!(jack.port().kind, PortKind::Rj45);

    let mut panel = PatchPanel::with_ports(24, &mut rng);
    panel.style = PatchPanelStyle::Keystone;
    assert_eq!(panel.keystone_seats().len(), 24);
    panel.style = PatchPanelStyle::Fixed;
    assert_eq!(panel.ports().len(), 24);

    for c in [Coupler::C13, Coupler::C14, Coupler::C19, Coupler::C20] {
        assert_eq!(Coupler::for_port(c.port()), Some(c));
        assert_eq!(c.pins().len(), 3);
        let spec = PowerCordEnd::of(c, &mut rng);
        let end = spec.build(&mut rng).bounds();
        assert!(end.min.z < -8.0 * MM, "{c:?} reaches into its port");
        let exit = spec.cable_exit();
        let inside = |p: Vec3| p.cmpge(end.min - Vec3::splat(1e-4)).all() && p.cmple(end.max + Vec3::splat(1e-4)).all();
        assert!(inside(exit.point()) && !inside(exit.point() + exit.dir() * 1.0 * MM), "{c:?}: {exit:?} {end:?}");
    }
    let o = Coupler::C13.outline();
    let (lo, hi) = o.iter().fold((Vec2::MAX, Vec2::MIN), |(l, h), p| (l.min(*p), h.max(*p)));
    assert!(near((hi.x - lo.x) / MM, 24.0, 0.1) && near((hi.y - lo.y) / MM, 15.5, 0.1));

    for _ in 0..6 {
        let pdu = Pdu::sample(&mut rng);
        let outlets = pdu.outlets();
        assert_eq!(outlets.len() as u32, pdu.c13 + pdu.c19);
        let b = pdu.build(&mut rng).bounds();
        let inside = |p: Vec3| p.cmpge(b.min - Vec3::splat(1e-4)).all() && p.cmple(b.max + Vec3::splat(1e-4)).all();
        assert!(outlets.iter().all(|p| inside(p.at.translation.into())), "{:?}", pdu.mount);
        let exit = pdu.cable_exit();
        assert!(inside(exit.point()) && !inside(exit.point() + exit.dir() * 2.0 * MM), "{:?}", pdu.mount);
    }
}

#[test]
fn cabinets_hold_their_rails_doors_and_panels() {
    let mut rng = Rng::new(9);
    let frame = CabinetFrame::floor(42, &mut rng);
    let rails = frame.rails();
    assert_eq!(rails.len(), 4);
    assert!(near(rails[1].0.translation.x - rails[0].0.translation.x, HOLE_SPACING, 1e-5));
    assert!(near(rails[0].0.translation.z - rails[2].0.translation.z, frame.mounting_depth(), 1e-5));
    let b = frame.build(&mut rng).bounds();
    assert!(near(b.max.y, frame.height(), 1e-4) && b.max.y < 2.0 && near(b.max.x - b.min.x, frame.width, 1e-4));
    assert!(frame.base() + 42.0 * U < frame.height() - 40.0 * MM);
    let door = CabinetDoor::for_frame(&frame, &mut rng);
    let part = door.build(&mut rng);
    assert_eq!(part.articulation.joints.len(), 2);
    let b = part.bounds();
    assert!(near(b.max.y - b.min.y, frame.door_size().y, 0.002), "{b:?}");
    let wall = CabinetFrame::wall(12, &mut rng);
    assert!(wall.height() < 0.7 && wall.rails().len() >= 2);
    let side = CabinetPanel::for_frame(&frame, PanelRole::Side, &mut rng).build(&mut rng);
    assert!(near(side.bounds().max.y, frame.side_size().y, 1e-4));
}

#[test]
fn specs_build_the_same_part_twice() {
    let a = NetworkSwitch::with_ports(24, &mut Rng::new(1));
    let p = a.build(&mut Rng::new(2));
    let q = a.build(&mut Rng::new(2));
    assert_eq!(p.triangle_count(), q.triangle_count());
    assert_eq!(a.ports().len(), a.ports().len());
    assert!(a.ports().iter().filter(|p| p.kind == PortKind::Rj45).count() >= 24);
}

#[test]
fn uniboot_connectors_collide_along_their_boot() {
    assert_seeds_checked("fiber_connector", &[(112, "uniboot"), (118, "uniboot")]);
}
