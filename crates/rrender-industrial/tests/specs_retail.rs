use rrender_industrial::families::retail::art::{Align, Art, Ink, Panel, Type};
use rrender_industrial::families::retail::{BlisterPack, BlisterStyle, CartonStyle, Closure, FoldingCarton, Tin, TinStyle};
use rrender_model::Rng;

use glam::{Vec2, Vec3};

mod common;

use common::assert_seeds_checked;

const MM: f32 = 0.001;

fn carton_range(style: CartonStyle) -> (Vec3, Vec3) {
    let v = |x: f32, y: f32, z: f32| Vec3::new(x, y, z) * MM;
    match style {
        CartonStyle::Cereal => (v(140.0, 200.0, 45.0), v(230.0, 335.0, 80.0)),
        CartonStyle::Tea => (v(68.0, 68.0, 55.0), v(150.0, 150.0, 80.0)),
        CartonStyle::Medicine => (v(45.0, 85.0, 16.0), v(75.0, 135.0, 42.0)),
        CartonStyle::Cosmetic => (v(27.0, 90.0, 30.0), v(91.0, 190.0, 70.0)),
        CartonStyle::TissueFlat => (v(210.0, 62.0, 105.0), v(255.0, 112.0, 128.0)),
        CartonStyle::TissueCube => (v(108.0, 115.0, 108.0), v(122.0, 138.0, 122.0)),
        CartonStyle::GableTop => (v(55.0, 118.0, 50.0), v(95.0, 265.0, 100.0)),
        CartonStyle::AsepticBrick => (v(40.0, 80.0, 30.0), v(95.0, 195.0, 62.0)),
        CartonStyle::SleeveTray => (v(60.0, 16.0, 40.0), v(140.0, 45.0, 95.0)),
    }
}

#[test]
fn every_carton_style_has_real_sizes_and_builds_to_them() {
    for style in CartonStyle::ALL {
        for seed in 0..6 {
            let s = FoldingCarton::of_style(style, &mut Rng::new(seed));
            let (lo, hi) = carton_range(style);
            assert!(s.size.cmpge(lo - Vec3::splat(1e-5)).all() && s.size.cmple(hi + Vec3::splat(1e-5)).all(), "{style:?} {}", s.size);
            assert!((0.25..0.75).contains(&(s.board / MM)), "{style:?} board {}", s.board);
            let part = s.build(&mut Rng::new(seed));
            let b = part.bounds();
            let extent = b.max - b.min;
            let straw = if s.straw { 5.0 * MM } else { 0.0 };
            let reach = straw + 0.35 * s.cap;
            let tolerance = Vec3::new(2.0 * s.bow + 1.0 * MM, if s.torn { 120.0 * MM } else { 3.0 * MM }, 2.0 * s.bow + 1.0 * MM + reach);
            assert!((extent - s.size).abs().cmple(tolerance).all(), "{style:?} {seed}: {extent} vs {}", s.size);
            assert!(part.triangle_count() < 300_000);
            assert!(part.textures.len() >= 2, "{style:?} has no printed label");
        }
    }
}

#[test]
fn two_cartons_of_a_style_differ_in_size_and_label() {
    for style in CartonStyle::ALL {
        let (a, b) = (FoldingCarton::of_style(style, &mut Rng::new(1)), FoldingCarton::of_style(style, &mut Rng::new(2)));
        assert_ne!(a.size, b.size, "{style:?}");
        assert_ne!(a.label_seed, b.label_seed, "{style:?}");
    }
}

#[test]
fn a_tuck_end_lid_opens_and_its_dust_flaps_follow() {
    let s = FoldingCarton::of_style(CartonStyle::Medicine, &mut Rng::new(1));
    assert_eq!(s.style.closure(), Closure::ReverseTuck);
    let part = s.build(&mut Rng::new(1));
    let a = &part.articulation;
    assert_eq!(a.links, ["base", "lid", "flap_left", "flap_right"]);
    let q = a.resolve(&[2.0, 0.0, 0.0]);
    assert!((q[1] - 0.9).abs() < 1e-5 && (q[2] - 0.9).abs() < 1e-5, "{q:?}");
    let t = a.link_transforms(&q);
    let lid =
        part.pieces.iter().filter(|p| p.link == 1).flat_map(|p| p.positions()).map(|p| t[1].transform_point3(p).y).fold(0.0, f32::max);
    assert!(lid > s.size.y + 0.5 * s.size.z, "{lid}");
}

#[test]
fn closures_are_articulated_only_where_real_cartons_open() {
    for (style, joints) in [
        (CartonStyle::Cereal, 0),
        (CartonStyle::GableTop, 0),
        (CartonStyle::AsepticBrick, 0),
        (CartonStyle::TissueCube, 0),
        (CartonStyle::Tea, 3),
        (CartonStyle::SleeveTray, 1),
    ] {
        let s = FoldingCarton::of_style(style, &mut Rng::new(3));
        let part = s.build(&mut Rng::new(3));
        assert_eq!(part.articulation.links.len() - 1, joints, "{style:?}");
    }
}

#[test]
fn gable_roofs_fit_under_the_total_height() {
    for seed in 0..8 {
        let s = FoldingCarton::of_style(CartonStyle::GableTop, &mut Rng::new(seed));
        assert!(s.roof > 0.0 && s.fin > 6.0 * MM && s.fin < 13.0 * MM, "{s:?}");
        assert!((s.body_height() + s.roof + s.fin - s.size.y).abs() < 1e-6);
        assert!(s.body_height() > 0.5 * s.size.y, "{s:?}");
    }
}

#[test]
fn tissue_openings_fit_the_top_panel() {
    for seed in 0..8 {
        for style in [CartonStyle::TissueFlat, CartonStyle::TissueCube] {
            let s = FoldingCarton::of_style(style, &mut Rng::new(seed));
            assert!(s.opening.x < 0.8 * s.size.x && s.opening.y < 0.8 * s.size.z, "{style:?} {}", s.opening);
        }
    }
}

fn tin_range(style: TinStyle) -> (Vec3, Vec3) {
    let v = |x: f32, y: f32, z: f32| Vec3::new(x, y, z) * MM;
    match style {
        TinStyle::FoodCan | TinStyle::RingPullCan => (v(54.0, 56.0, 54.0), v(105.0, 184.0, 105.0)),
        TinStyle::Sardine => (v(95.0, 20.0, 55.0), v(135.0, 38.0, 78.0)),
        TinStyle::MintHinged => (v(55.0, 14.0, 30.0), v(105.0, 28.0, 68.0)),
        TinStyle::CookieRound => (v(140.0, 44.0, 140.0), v(240.0, 156.0, 240.0)),
        TinStyle::TeaCaddy => (v(60.0, 72.0, 45.0), v(105.0, 231.0, 105.0)),
        TinStyle::Polish => (v(45.0, 14.0, 45.0), v(92.0, 32.0, 92.0)),
    }
}

#[test]
fn every_tin_style_has_real_sizes_and_builds_to_them() {
    for style in TinStyle::ALL {
        for seed in 0..6 {
            let s = Tin::of_style(style, &mut Rng::new(seed));
            let (lo, hi) = tin_range(style);
            assert!(s.size.cmpge(lo - Vec3::splat(1e-5)).all() && s.size.cmple(hi + Vec3::splat(1e-5)).all(), "{style:?} {}", s.size);
            assert!((0.15..0.3).contains(&(s.wall / MM)), "{style:?} {}", s.wall);
            let part = s.build(&mut Rng::new(seed));
            let b = part.bounds();
            assert!((b.max.y - b.min.y - s.size.y).abs() < 3.0 * MM, "{style:?} {seed}: {b:?} vs {}", s.size);
            assert!((b.max.x - b.min.x - s.size.x).abs() < 7.0 * MM, "{style:?} {seed}: {b:?} vs {}", s.size);
            assert_eq!(part.articulation.is_rigid(), style != TinStyle::MintHinged, "{style:?}");
        }
    }
}

#[test]
fn food_cans_have_beads_seams_and_labels() {
    for seed in 0..8 {
        let s = Tin::of_style(TinStyle::FoodCan, &mut Rng::new(seed));
        assert!(s.beads >= 5, "{}", s.beads);
        assert!(s.seam.x > 2.5 * MM && s.seam.x < 3.6 * MM, "{}", s.seam);
        assert!(s.label_top > 0.8);
    }
}

#[test]
fn ring_pull_styles_carry_a_tab_and_others_do_not() {
    assert!(Tin::of_style(TinStyle::RingPullCan, &mut Rng::new(1)).ring_pull);
    assert!(Tin::of_style(TinStyle::Sardine, &mut Rng::new(1)).ring_pull);
    assert!(!Tin::of_style(TinStyle::MintHinged, &mut Rng::new(1)).ring_pull);
}

#[test]
fn two_tins_of_a_style_differ() {
    for style in TinStyle::ALL {
        let (a, b) = (Tin::of_style(style, &mut Rng::new(1)), Tin::of_style(style, &mut Rng::new(2)));
        assert_ne!(a.size, b.size, "{style:?}");
    }
}

#[test]
fn pharma_blisters_hold_one_tablet_per_cavity_on_a_card_that_fits_them() {
    for seed in 0..10 {
        let s = BlisterPack::of_style(BlisterStyle::PharmaCard, &mut Rng::new(seed));
        let p = s.pills.expect("pills");
        assert_eq!(s.count, p.cols * p.rows);
        assert!(s.card.x >= p.cols as f32 * p.pitch.x && s.card.y >= p.rows as f32 * p.pitch.y, "{}", s.card);
        assert!((0.25..0.4).contains(&(s.thickness / MM)));
        let part = s.build(&mut Rng::new(seed));
        let b = part.bounds();
        assert!((b.max.x - b.min.x - s.card.x).abs() < 0.5 * MM && (b.max.z - b.min.z - s.card.y).abs() < 0.5 * MM, "{b:?}");
        assert!(b.max.y - b.min.y <= s.thickness + p.dome + 0.1 * MM, "{b:?}");
    }
}

#[test]
fn retail_blisters_hang_from_their_cards_and_name_their_contents() {
    for style in [BlisterStyle::RetailCard, BlisterStyle::Clamshell, BlisterStyle::HangTab] {
        for seed in 0..6 {
            let mut s = BlisterPack::of_style(style, &mut Rng::new(seed));
            (s.contents, s.count) = ("hex_nut", 3);
            assert!(s.hanger);
            assert!(s.bubble.x < s.card.x && s.bubble.z < s.card.y, "{style:?}");
            let part = s.build(&mut Rng::new(seed));
            assert!(part.name.contains(" × "), "{}", part.name);
            let b = part.bounds();
            assert!(b.max.x - b.min.x >= s.card.x - 0.1 * MM && b.max.z - b.min.z >= s.card.y - 0.1 * MM, "{style:?}: {b:?}");
        }
    }
}

#[test]
fn cold_form_and_used_blisters_stay_consistent() {
    let (mut cold, mut used) = (0, 0);
    for seed in 0..60 {
        let s = BlisterPack::of_style(BlisterStyle::PharmaCard, &mut Rng::new(seed));
        let p = s.pills.expect("pills");
        assert!(p.used < (p.cols * p.rows).max(2), "{p:?}");
        cold += p.cold_form as u32;
        used += (p.used > 0) as u32;
        s.build(&mut Rng::new(seed));
    }
    assert!(cold > 0 && used > 0, "{cold} {used}");
}

#[test]
fn shouldered_cards_keep_their_overall_size() {
    for seed in 0..12 {
        let s = BlisterPack::of_style(BlisterStyle::HangTab, &mut Rng::new(seed));
        assert!(s.shoulder == 0.0 || (8.0..22.0).contains(&(s.shoulder / MM)), "{}", s.shoulder);
        let b = s.build(&mut Rng::new(seed)).bounds();
        assert!(b.max.z - b.min.z >= s.card.y - 0.1 * MM, "{b:?}");
    }
}

#[test]
fn sleeve_bands_leave_the_tray_exposed() {
    let (mut banded, mut full) = (0, 0);
    for seed in 0..30 {
        let s = FoldingCarton::of_style(CartonStyle::SleeveTray, &mut Rng::new(seed));
        assert!(s.band == 1.0 || (0.35..0.68).contains(&s.band), "{}", s.band);
        if s.band < 1.0 {
            banded += 1;
        } else {
            full += 1;
        }
        let b = s.build(&mut Rng::new(seed)).bounds();
        assert!((b.max.x - b.min.x - s.size.x).abs() < 1.6 * MM, "{b:?} vs {}", s.size);
    }
    assert!(banded > 0 && full > 0);
}

#[test]
fn art_panels_read_text_left_to_right_and_keep_ink_in_their_panel() {
    let mut art = Art::new(Vec2::new(0.1, 0.05), 400, Ink::new(Vec3::ONE, 0.6));
    let panel = Panel::new(Vec2::new(0.05, 0.0), Vec2::new(0.05, 0.05));
    art.on(panel);
    art.text(Vec2::new(0.005, 0.03), 0.02, Type::BOLD, Align::Left, "IH", Ink::new(Vec3::ZERO, 0.6));
    assert!(art.is_blank_between(Vec2::ZERO, Vec2::new(0.049, 0.05)));
    assert!(!art.is_blank_between(Vec2::new(0.05, 0.0), Vec2::new(0.1, 0.05)));
}

#[test]
fn clamshells_and_tissue_boxes_collide_over_all_of_their_height() {
    assert_seeds_checked("blister_pack", &[(105, "clamshell"), (109, "clamshell"), (123, "clamshell")]);
    assert_seeds_checked("folding_carton", &[(201, "cube tissue box"), (207, "flat tissue box"), (221_745, "flat tissue box")]);
}
