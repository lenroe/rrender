use glam::{Vec2, Vec3};
use rrender_industrial::families::packaging::{
    AssortmentBox, AssortmentInsert, BlisterTray, CarrierTape, FoamInsert, Footprint, JedecTray, KittingTray, Layout, Outline,
    TRAY_PACKAGES, TapeReel,
};
use rrender_model::Rng;

mod common;

use common::{assert_deterministic, assert_near, assert_seeds_checked, positions};

const MM: f32 = 0.001;

#[test]
fn jedec_trays_hold_their_packages_and_stack() {
    for (i, package) in TRAY_PACKAGES.iter().enumerate() {
        let rng = &mut Rng::new(i as u64);
        let tray = JedecTray::for_package(*package, rng);
        let part = tray.build(rng);
        let b = part.bounds();
        let what = package.name;
        assert_near(b.max.x - b.min.x, JedecTray::LENGTH, 0.1 * MM, what);
        assert_near(b.max.z - b.min.z, JedecTray::WIDTH, 0.1 * MM, what);
        assert_near(b.min.y, 0.0, 0.01 * MM, what);
        assert_near(b.max.y, tray.height + 0.15 * MM, 0.01 * MM, what);
        let pockets = tray.pockets();
        assert_eq!(pockets.len() as u32, tray.matrix.0 * tray.matrix.1, "{what}");
        let p = tray.package;
        assert!(tray.pitch.x >= tray.pocket().x + 1.0 * MM && tray.pitch.y >= tray.pocket().y + 1.0 * MM, "{what}: pitch {:?}", tray.pitch);
        let field = 0.5 * tray.field();
        for q in &pockets {
            assert!(q.x.abs() + 0.5 * p.span.x < field.x && q.z.abs() + 0.5 * p.span.y < field.y, "{what}: pocket at {q}");
        }
        let top = tray.seat() + p.above_seat();
        assert_near(tray.stack_pitch() + tray.hold_down(), top + JedecTray::PLAY, 1e-6, what);
        assert!(tray.hold_down() > 0.0 && tray.hold_down() < tray.seat() - p.under_seat() - 0.7 * MM, "{what}");
        assert!(top <= tray.land() + 0.25 * MM, "{what}: package top {:.2} over the lands {:.2}", top / MM, tray.land() / MM);
    }
}

#[test]
fn blister_cavities_take_their_parts() {
    let rng = &mut Rng::new(4);
    let parts = [
        Footprint { size: Vec2::new(40.0, 20.0) * MM, depth: 15.0 * MM, round: false },
        Footprint { size: Vec2::splat(30.0 * MM), depth: 25.0 * MM, round: true },
        Footprint { size: Vec2::new(80.0, 12.0) * MM, depth: 10.0 * MM, round: false },
    ];
    let tray = BlisterTray::kit(&parts, rng);
    assert_eq!(tray.cavities.len(), parts.len());
    let part = tray.build(rng);
    let b = part.bounds();
    assert_near(b.min.y, 0.0, 0.01 * MM, "deepest floor");
    for (i, c) in tray.cavities.iter().enumerate() {
        let floor = tray.floor(i);
        assert_near(floor.y, tray.top() - parts[i].depth, 1e-6, "floor height");
        assert!(c.mouth.size().cmpge(parts[i].size).all(), "cavity {i} {:?} for {:?}", c.mouth.size(), parts[i].size);
        assert!(c.mouth.max().cmple(0.5 * tray.size).all() && c.mouth.min().cmpge(-0.5 * tray.size).all(), "cavity {i} off the tray");
        for d in &tray.cavities[i + 1..] {
            let apart = (c.mouth.center - d.mouth.center).abs() - c.mouth.half - d.mouth.half;
            assert!(apart.max_element() > 2.0 * MM, "cavities overlap");
        }
    }
    let grid = BlisterTray::grid(Vec2::new(297.0, 197.0) * MM, parts[0], rng);
    assert!(grid.cavities.len() >= 12, "{} cavities", grid.cavities.len());
}

#[test]
fn kitting_trays_and_inserts_fit() {
    let rng = &mut Rng::new(9);
    let tray = KittingTray::new(Vec2::new(400.0, 300.0) * MM, 120.0 * MM, rng);
    let part = tray.build(rng);
    let b = part.bounds();
    assert_near(b.max.x - b.min.x, 0.4, 0.2 * MM, "length");
    assert_near(b.max.z - b.min.z, 0.3, 0.2 * MM, "width");
    assert_near(b.max.y - b.min.y, 0.12, 0.2 * MM, "height");
    assert!(tray.inner().cmplt(Vec2::new(0.4, 0.3) - Vec2::splat(15.0 * MM)).all(), "{:?}", tray.inner());
    let center_floor = positions(&part).iter().any(|p| p.x.abs() < 1e-5 && p.z.abs() < 1e-5 && (p.y - tray.floor()).abs() < 1e-5);
    assert!(center_floor, "the floor's top at {:.2} mm", tray.floor() / MM);

    let outlines = [
        (Outline::Rect { size: Vec2::new(60.0, 30.0) * MM, radius: 2.0 * MM }, 20.0 * MM),
        (Outline::Circle { radius: 15.0 * MM }, 12.0 * MM),
        (Outline::Slot { length: 90.0 * MM, radius: 6.0 * MM }, 8.0 * MM),
    ];
    let (insert, placed) = FoamInsert::kit(tray.inner(), 40.0 * MM, &outlines, rng);
    assert!(placed.iter().all(Option::is_some), "{placed:?}");
    let foam = insert.build(rng);
    let fb = foam.bounds();
    assert_near(fb.max.x - fb.min.x, tray.inner().x, 0.1 * MM, "insert length");
    assert_near(fb.max.y, 40.0 * MM, 0.01 * MM, "insert height");
    for (i, (outline, depth)) in outlines.iter().enumerate() {
        let c = &insert.cutouts[placed[i].unwrap()];
        assert!(insert.floor(placed[i].unwrap()) <= 40.0 * MM - depth + 1e-6, "cut as deep as asked");
        let s = 0.5 * outline.size();
        assert!((c.center.abs() + s).cmple(0.5 * insert.size).all(), "cutout {i} off the insert");
    }
}

#[test]
fn assortment_boxes_have_their_compartments() {
    let rng = &mut Rng::new(2);
    let mut b = AssortmentBox::new(Vec2::new(330.0, 250.0) * MM, Layout::Fixed(vec![4, 3, 2]), rng);
    b.handle = true;
    b.latches = 2;
    let cells = b.compartments();
    assert_eq!(cells.len(), 9);
    let inner = b.inner();
    let area: f32 = cells.iter().map(|(_, s)| s.x * s.y).sum();
    assert!(area < inner.x * inner.y && area > 0.9 * inner.x * inner.y, "{area}");
    for (c, s) in &cells {
        assert!((c.abs() + 0.5 * *s).cmple(0.5 * inner + Vec2::splat(1e-5)).all(), "{c} {s}");
    }
    let part = b.build(rng);
    assert_eq!(part.articulation.links.len(), 5, "base, lid, two latches, handle");
    let bounds = part.bounds();
    assert_near(bounds.min.y, 0.0, 0.01 * MM, "floor");
    assert_near(bounds.max.x - bounds.min.x, 0.33, 0.1 * MM, "width");
    assert!(b.hinge().z < -0.125, "{}", b.hinge());

    let unit = Vec2::splat(inner.x / 6.0).min(Vec2::new(inner.x / 6.0, inner.y / 4.0));
    let insert = AssortmentInsert::for_cells(unit, (2, 1), b.base_height - b.floor() - 1.0 * MM, rng);
    let ib = insert.build(rng).bounds();
    assert!(ib.max.x - ib.min.x < 2.0 * unit.x && ib.max.z - ib.min.z < unit.y + 10.0 * MM, "{ib:?}");
}

#[test]
fn reels_and_tape_fit_their_parts() {
    let rng = &mut Rng::new(6);
    let reel = TapeReel::for_tape(12.0 * MM, rng);
    let rb = reel.build(rng).bounds();
    assert_near(rb.max.x - rb.min.x, reel.diameter, 0.5 * MM, "reel diameter");
    assert!(reel.inside > 12.0 * MM);
    let soic = CarrierTape::for_part(Vec3::new(5.0, 1.75, 6.2) * MM, false, rng);
    assert_near(soic.width, 12.0 * MM, 1e-6, "SOIC tape");
    assert_near(soic.pitch, 8.0 * MM, 1e-6, "SOIC pitch");
    let chip = CarrierTape::for_part(Vec3::new(1.6, 0.45, 0.8) * MM, true, rng);
    assert_near(chip.width, 8.0 * MM, 1e-6, "chip tape");
    assert!(chip.pitch <= 4.0 * MM);
    for mut tape in [soic, chip] {
        tape.pockets = 12;
        let part = tape.build(rng);
        let b = part.bounds();
        for i in 0..tape.pockets {
            let p: Vec3 = tape.pocket(i).translation.into();
            assert!(p.cmpge(b.min).all() && p.cmple(b.max).all(), "pocket {i} at {p:?}");
        }
        assert_near(b.max.x - b.min.x, 12.0 * tape.pitch, 0.01 * MM, "strip length");
        tape.curl = [8.0, 14.0];
        let part = tape.build(rng);
        let b = part.bounds();
        let at: Vec<Vec3> = (0..tape.pockets).map(|i| tape.pocket(i).translation.into()).collect();
        for (i, p) in at.iter().enumerate() {
            assert!(p.cmpge(b.min - Vec3::splat(1e-4)).all() && p.cmple(b.max + Vec3::splat(1e-4)).all(), "curled pocket {i} at {p:?}");
        }
        for w in at.windows(2) {
            assert_near(w[0].distance(w[1]), tape.pitch, 0.05 * tape.pitch, "pitch along the curl");
        }
        let last = tape.pocket(tape.pockets - 1).transform_vector3(Vec3::X);
        assert!(last.y < -0.1 && b.min.y < -0.005, "the strip curls under: {last}, {b:?}");
    }
}

#[test]
fn builds_are_deterministic() {
    let tray = JedecTray::sample(&mut Rng::new(11));
    assert_deterministic(|r| tray.build(r));
    let tape = CarrierTape { curl: [5.0, 9.0], ..CarrierTape::for_part(Vec3::new(5.0, 1.75, 6.2) * MM, false, &mut Rng::new(12)) };
    assert_deterministic(|r| tape.build(r));
}

#[test]
fn deep_vented_trays_enclose_their_volume() {
    assert_seeds_checked("jedec_tray", &[(211, "PLCC-44"), (229_664, "PLCC-44"), (237_583, "PLCC-84")]);
    for seed in 0..8 {
        let mut rng = Rng::new(seed);
        let tray = JedecTray::sample(&mut rng);
        let volume = tray.build(&mut rng).signed_volume();
        let outside = JedecTray::LENGTH * JedecTray::WIDTH * tray.height;
        assert!(volume > 0.25 * outside && volume < outside, "seed {seed}: {volume} m³ of {outside}");
    }
}
