use std::collections::HashMap;

use glam::{Vec2, Vec3};
use rrender_industrial::Part;
use rrender_industrial::families::consumables::{
    AdhesiveBottle, CapForm, Cartridge, CartridgeKind, EdgeProtection, FoamPad, FoamShape, HeatShrink, HeatShrinkForm, Nameplate,
    PanelClip, ProtectiveCap, PushRivet, Tray, TrayStyle, TubeEndCap, TubeSection,
};
use rrender_model::Rng;

mod common;

use common::{assert_seeds_checked, near, same, vertices};

const MM: f32 = 0.001;

#[test]
fn push_rivet_follows_its_grip_and_head() {
    let mut rng = Rng::new(3);
    let mut s = PushRivet::sample(&mut rng);
    s.hole = 6.0;
    s.grip = 20.0;
    s.head_d = 15.0;
    let part = s.build(&mut Rng::new(1));
    let b = part.bounds();
    assert!(near(b.min.y, -s.length(), 0.05 * MM), "{}", b.min.y);
    assert!(near(b.max.x, 7.5 * MM, 0.05 * MM), "{}", b.max.x);
    assert!(b.max.y > s.head_height() && b.max.y < s.head_height() + 2.0 * MM);
    let (lo, hi) = s.grip_range();
    assert!(lo < hi && hi < s.length());
    assert!(same(&part, &s.build(&mut Rng::new(1))));
}

#[test]
fn panel_clip_stem_reaches_its_length() {
    for seed in 0..4 {
        let mut rng = Rng::new(seed);
        let clip = PanelClip::sample(&mut rng);
        let b = clip.build(&mut rng).bounds();
        assert!(near(b.min.y, -clip.stem_length(), 0.05 * MM), "stem tip {} vs {}", b.min.y, -clip.stem_length());
    }
}

#[test]
fn protective_cap_fits_its_diameter() {
    let mut s = ProtectiveCap::new(CapForm::Cap, 20.0, &mut Rng::new(5));
    s.ribs = false;
    s.tab = false;
    s.dome = false;
    s.height = 18.0;
    let part = s.build(&mut Rng::new(2));
    let r = 0.5 * s.fit_diameter();
    let inside: Vec<Vec3> = vertices(&part).filter(|p| p.y > 0.5 * MM && p.y < s.seat() - 0.5 * MM).collect();
    assert!(inside.iter().all(|p| Vec2::new(p.x, p.z).length() > r - 0.01 * MM));
    assert!(inside.iter().any(|p| near(Vec2::new(p.x, p.z).length(), r, 0.01 * MM)));
    let b = part.bounds();
    assert!(near(b.min.y, 0.0, 1e-6) && near(b.max.y, 18.0 * MM, 0.05 * MM), "{:?}", b);
    assert!(near(b.max.x, s.flange_radius(), 0.05 * MM));
    for form in [CapForm::TaperedPlug, CapForm::FlangedPlug] {
        let s = ProtectiveCap::new(form, 12.0, &mut Rng::new(7));
        let b = s.build(&mut Rng::new(7)).bounds();
        assert!(near(b.max.x, s.flange_radius(), 0.05 * MM), "{form:?}");
        assert!(near(b.max.y, s.height * MM, 0.05 * MM), "{form:?}");
    }
}

#[test]
fn tube_end_cap_fits_its_tube() {
    let s = TubeEndCap::for_tube(TubeSection::Rectangular(60.0, 30.0), &mut Rng::new(9));
    let part = s.build(&mut Rng::new(9));
    let b = part.bounds();
    assert!(near(b.max.x, 30.0 * MM, 0.01 * MM) && near(b.max.z, 15.0 * MM, 0.01 * MM), "{:?}", b);
    assert!(near(b.min.y, -s.insert_depth(), 0.05 * MM));
    assert!(near(b.max.y, s.head_thickness(), 0.05 * MM));
    let below = vertices(&part).filter(|p| p.y < -MM).map(|p| p.x).fold(0.0f32, f32::max);
    assert!(below < 30.0 * MM - s.wall * MM + 0.5 * MM && below > 30.0 * MM - s.wall * MM, "{below}");
}

#[test]
fn edge_protection_takes_its_length_and_section() {
    let mut s = EdgeProtection::for_sheet(2.5, 120.0, &mut Rng::new(11));
    assert!(s.sheet.0 <= 2.5 && s.sheet.1 >= 2.5);
    s.bulb = false;
    s.length = 75.0;
    let part = s.build(&mut Rng::new(11));
    let b = part.bounds();
    assert!(near(b.max.z - b.min.z, 75.0 * MM, 1e-5));
    let section = s.section();
    assert!(near(b.max.x - b.min.x, section.x, 0.01 * MM) && near(b.max.y, section.y, 0.01 * MM), "{:?} {section}", b);
    assert!(!vertices(&part).any(|p| p.y.abs() < 1e-6 && p.x.abs() < 0.45 * s.slot_width()));
}

#[test]
fn foam_pad_and_heat_shrink_take_their_sizes() {
    let s = FoamPad::new(FoamShape::Rectangle, 40.0, 90.0, 6.0, &mut Rng::new(13));
    let b = s.build(&mut Rng::new(13)).bounds();
    assert!(near(b.max.x - b.min.x, 90.0 * MM, 1e-5) && near(b.max.z - b.min.z, 40.0 * MM, 1e-5));
    assert!(near(b.min.y, 0.0, 1e-6) && near(b.max.y, s.height(), 1e-5));

    let s = HeatShrink::new(12.7, 50.0, HeatShrinkForm::Round, &mut Rng::new(17));
    let part = s.build(&mut Rng::new(17));
    let b = part.bounds();
    assert!(near(b.max.z - b.min.z, 50.0 * MM, 1e-5));
    let radii: Vec<f32> = vertices(&part).map(|p| Vec2::new(p.x, p.y).length()).collect();
    assert!(near(radii.iter().copied().fold(0.0, f32::max), 6.35 * MM, 0.01 * MM));
    assert!(near(radii.iter().copied().fold(1.0, f32::min), 0.5 * s.bore(), 0.01 * MM));
    let s = HeatShrink::new(12.7, 50.0, HeatShrinkForm::Flat, &mut Rng::new(17));
    let b = s.build(&mut Rng::new(17)).bounds();
    assert!(near(b.max.x - b.min.x, s.flat_width(), 0.01 * MM));
}

#[test]
fn nameplate_holes_are_where_it_says() {
    let mut s = Nameplate::sample(&mut Rng::new(19));
    s.w = 100.0;
    s.h = 60.0;
    s.holes = Nameplate::standard_holes(100.0, 60.0, 4);
    let part = s.build(&mut Rng::new(19));
    let b = part.bounds();
    assert!(near(b.max.x, 0.1, 1e-5) && near(b.max.y, 0.06, 1e-5) && near(b.min.z, 0.0, 1e-6), "{:?}", b);
    let r = 0.5 * s.hole_diameter();
    for c in s.hole_centers() {
        let nearest = vertices(&part).map(|p| Vec2::new(p.x - c.x, p.y - c.y).length()).fold(1.0, f32::min);
        assert!(near(nearest, r, 0.01 * MM), "{nearest} vs {r}");
    }
    assert!(same(&part, &s.build(&mut Rng::new(19))));
}

#[test]
fn containers_match_their_dimensions() {
    let s = AdhesiveBottle::with_volume(50.0, &mut Rng::new(23));
    let b = s.build(&mut Rng::new(23)).bounds();
    assert!(b.max.x - b.min.x <= s.diameter() && b.max.x - b.min.x > s.diameter() - 0.5 * MM, "{:?} {}", b, s.diameter());
    assert!(b.min.y >= 0.0 && b.min.y < 0.5 * MM && near(b.max.y, s.height(), 0.05 * MM), "{:?} {}", b, s.height());

    let mut s = Cartridge::sample(&mut Rng::new(29));
    s.kind = CartridgeKind::Grease { metal_tube: true, pull_tab: false };
    let b = s.build(&mut Rng::new(29)).bounds();
    assert!(near(b.max.y, s.length(), 0.05 * MM) && near(b.min.y, 0.0, 0.05 * MM), "{:?}", b);
    s.kind = CartridgeKind::Caulk { radius: 24.0 * MM, length: 210.0 * MM, nozzle: false };
    let b = s.build(&mut Rng::new(29)).bounds();
    assert!(near(b.max.x - b.min.x, s.diameter(), 0.05 * MM), "{:?}", b);
}

fn assert_closed_mesh(part: &Part, at: &str) {
    let key = |p: Vec3| (p * 1e5).round().as_ivec3().to_array();
    let mut volume = 0.0;
    let mut edges: HashMap<([i32; 3], [i32; 3]), i32> = HashMap::new();
    for piece in &part.pieces {
        let m = &piece.mesh;
        assert_eq!(m.indices.len() % 3, 0, "{at}");
        assert!(m.indices.iter().all(|&i| (i as usize) < m.positions.len()), "{at}: index out of range");
        assert!(m.normals.iter().all(|n| (n.length() - 1.0).abs() < 1e-3), "{at}: normals not unit");
        for t in m.indices.chunks(3) {
            let [a, b, c] = [0, 1, 2].map(|k| m.positions[t[k] as usize]);
            volume += a.dot(b.cross(c)) / 6.0;
            for (p, q) in [(a, b), (b, c), (c, a)] {
                let (p, q) = (key(p), key(q));
                if p != q {
                    *edges.entry((p, q)).or_default() += 1;
                    *edges.entry((q, p)).or_default() -= 1;
                }
            }
        }
    }
    assert!(volume > 0.0, "{at}: encloses {volume} m³");
    let open = edges.values().filter(|&&n| n != 0).count();
    assert_eq!(open, 0, "{at}: {open} unmatched edges");
}

#[test]
fn trays_are_closed_and_their_pockets_empty() {
    for seed in 0..12u64 {
        for style in [TrayStyle::Compartments, TrayStyle::Blister, TrayStyle::Matrix] {
            let tray = Tray::sample_style(style, &mut Rng::new(seed));
            let part = tray.build(&mut Rng::new(seed));
            let at = format!("{style:?} seed {seed} ({})", part.name);
            assert_closed_mesh(&part, &at);
            assert!(part.triangle_count() < 300_000, "{at}");
            assert!(!part.hulls.is_empty(), "{at}");
            let b = part.bounds();
            let size = tray.size();
            assert!(near(b.min.y, 0.0, 1e-6) && near(b.max.y, tray.height(), 1e-5), "{at}: {:?}", b);
            assert!(near(b.max.x - b.min.x, size.x, 1e-5) && near(b.max.z - b.min.z, size.y, 1e-5), "{at}: {:?} {size}", b);
            let pockets = tray.pockets();
            assert_eq!(pockets.len() as u32, tray.rows * tray.columns, "{at}");
            for p in &pockets {
                let inside = |v: &Vec3| (v.x - p.center.x).abs() < 0.45 * p.floor.x && (v.z - p.center.z).abs() < 0.45 * p.floor.y;
                assert!(vertices(&part).filter(inside).all(|v| v.y <= p.center.y + 1e-6), "{at}: pocket not empty");
                assert!(
                    vertices(&part).any(|v| near(v.y, p.center.y, 1e-6) && near((v.x - p.center.x).abs(), 0.5 * p.floor.x, 1e-5)),
                    "{at}: no floor at {}",
                    p.center
                );
            }
        }
    }
}

#[test]
fn tray_layout_follows_overrides() {
    let mut tray = Tray::compartments(4, 3, Vec2::new(40.0, 30.0) * MM, 35.0 * MM, &mut Rng::new(31));
    tray.divider_drop = 5.0 * MM;
    let size = tray.size();
    assert!(near(size.x, 4.0 * tray.pitch.x + 2.0 * tray.rim.x, 1e-6));
    let part = tray.build(&mut Rng::new(31));
    assert_closed_mesh(&part, "compartments with dropped dividers");
    let grid_z = 1.5 * tray.pitch.y - 0.1 * MM;
    let divider_top = vertices(&part).filter(|v| v.x.abs() < 1e-4 && v.z.abs() < grid_z).map(|v| v.y).fold(0.0, f32::max);
    assert!(near(divider_top, tray.height() - 5.0 * MM, 1e-5), "{divider_top}");
    let p = tray.pockets();
    assert!(near(p[1].center.x - p[0].center.x, tray.pitch.x, 1e-6));
    assert!(near(p[0].depth, 30.0 * MM, 1e-6));
    assert!(same(&part, &tray.build(&mut Rng::new(31))));

    let jedec = Tray::matrix(14.0 * MM, &mut Rng::new(37));
    assert!(near(jedec.size().x, 0.3226, 1e-5) && near(jedec.size().y, 0.1359, 1e-5) && near(jedec.height(), 7.62 * MM, 1e-6));
    assert!(jedec.columns >= 15 && jedec.rows >= 6);
}

#[test]
fn both_barrels_of_a_dual_cartridge_are_open_to_the_same_depth() {
    assert_seeds_checked("cartridge", &[(223, "cartridge 50 ml 1:1"), (229_664, "cartridge 50 ml 1:1")]);
}
