use std::collections::HashMap;
use std::f32::consts::PI;

use glam::Vec3;
use rrender_industrial::families::cookware::{
    Bowl, BowlStyle, FryingPan, Kettle, KettleHandle, KettleStyle, Mug, MugStyle, PanStyle, Plate, PlateStyle, Pot, PotStyle,
};
use rrender_model::Rng;

mod common;

use common::assert_seeds_checked;

const MM: f32 = 0.001;
const SAMPLES: u64 = 400;

fn spread<S: Copy + Eq + std::hash::Hash>(items: impl Iterator<Item = (S, f32)>) -> HashMap<S, (f32, f32)> {
    let mut out: HashMap<S, (f32, f32)> = HashMap::new();
    for (style, value) in items {
        let e = out.entry(style).or_insert((value, value));
        e.0 = e.0.min(value);
        e.1 = e.1.max(value);
    }
    out
}

fn assert_diverse<S: Copy + Eq + std::hash::Hash + std::fmt::Debug>(name: &str, values: HashMap<S, (f32, f32)>, styles: usize) {
    assert_eq!(values.len(), styles, "{name}: {values:?}");
    for (style, (lo, hi)) in values {
        assert!(hi > lo * 1.05, "{name} {style:?} is not parametric: {lo}..{hi}");
    }
}

#[test]
fn every_archetype_is_sampled_and_varies_in_size() {
    let rngs = || (0..SAMPLES).map(Rng::new);
    assert_diverse("pot", spread(rngs().map(|mut r| Pot::sample(&mut r)).map(|s| (s.style, s.diameter))), 7);
    assert_diverse("pan", spread(rngs().map(|mut r| FryingPan::sample(&mut r)).map(|s| (s.style, s.diameter))), 9);
    assert_diverse("kettle", spread(rngs().map(|mut r| Kettle::sample(&mut r)).map(|s| (s.style, s.radius))), 6);
    assert_diverse("plate", spread(rngs().map(|mut r| Plate::sample(&mut r)).map(|s| (s.style, s.diameter))), 7);
    assert_diverse("bowl", spread(rngs().map(|mut r| Bowl::sample(&mut r)).map(|s| (s.style, s.diameter))), 8);
    assert_diverse("mug", spread(rngs().map(|mut r| Mug::sample(&mut r)).map(|s| (s.style, s.diameter))), 8);
}

#[test]
fn pots_have_their_real_sizes_and_wear_their_lids() {
    for seed in 0..48 {
        let mut s = Pot::sample(&mut Rng::new(seed));
        let (r, h) = (0.5 * s.diameter, s.height);
        let cylinder = PI * r * r * h;
        assert!(s.capacity() > 0.55 * cylinder && s.capacity() < 1.15 * cylinder, "{seed} {:?}: {} of {cylinder}", s.style, s.capacity());
        assert!((130.0..340.0).contains(&(s.diameter / MM)), "{seed}: {} mm", s.diameter / MM);
        let lid = s.lid.clone();
        s.lid = None;
        let top_over_body = |p: &Pot| {
            let part = p.build(&mut Rng::new(seed));
            part.pieces
                .iter()
                .flat_map(|piece| piece.positions().collect::<Vec<_>>())
                .filter(|v| v.x.hypot(v.z) < r)
                .map(|v| v.y)
                .fold(0.0, f32::max)
        };
        let body_top = top_over_body(&s);
        if let Some(lid) = lid {
            s.lid = Some(lid);
            assert!(top_over_body(&s) > body_top + 0.04 * s.diameter, "{seed}: the lid's dome and knob over {body_top}");
        }
        let expected_wall = match s.style {
            PotStyle::DutchOven => 3.8..6.0,
            PotStyle::Earthenware => 5.0..9.0,
            PotStyle::CladSaucepan => 1.2..2.6,
            _ => 0.8..3.2,
        };
        assert!(expected_wall.contains(&(s.wall / MM)), "{seed} {:?}: wall {}", s.style, s.wall / MM);
    }
}

#[test]
fn pans_reach_past_their_rim_and_hold_some_oil() {
    for seed in 0..48 {
        let s = FryingPan::sample(&mut Rng::new(seed));
        let part = s.build(&mut Rng::new(seed));
        let b = part.bounds();
        assert!(b.max.x - b.min.x > 1.6 * s.diameter, "{seed}: {b:?} of {}", s.diameter);
        assert!((190.0..330.0).contains(&(s.diameter / MM)), "{seed}");
        let thick_enough = match s.style {
            PanStyle::CastIron | PanStyle::EnamelledIron | PanStyle::GrillPan => s.wall > 3.5 * MM,
            _ => s.wall > 1.5 * MM,
        };
        assert!(thick_enough, "{seed} {:?}: wall {}", s.style, s.wall / MM);
        assert!(s.capacity() > 0.15e-3, "{seed}: capacity {}", s.capacity());
    }
}

#[test]
fn a_kettles_bail_folds_only_when_it_folds() {
    for seed in 0..64 {
        let mut s = Kettle::sample(&mut Rng::new(seed));
        if !matches!(s.handle, KettleHandle::Bail(_)) {
            assert!(!s.folding, "{seed}: {:?} cannot fold", s.style);
            continue;
        }
        s.folding = false;
        assert!(s.build(&mut Rng::new(seed)).articulation.is_rigid(), "{seed}");
        s.folding = true;
        let part = s.build(&mut Rng::new(seed));
        let j = &part.articulation.joints[0];
        assert_eq!(j.axis, Vec3::X, "{seed}");
        assert!((j.origin.y - s.pivot()).abs() < 1e-6, "{seed}");
        let handle: Vec<Vec3> = part.pieces.iter().filter(|p| p.link == 1).flat_map(|p| p.positions()).collect();
        let rise = handle.iter().map(|p| p.y).fold(0.0, f32::max) - s.pivot();
        let t = part.articulation.link_transforms(&[1.35]);
        let folded: Vec<Vec3> = handle.iter().map(|&p| t[1].transform_point3(p)).collect();
        assert!(folded.iter().map(|p| p.y).fold(0.0, f32::max) < s.pivot() + 0.5 * rise, "{seed}: lower");
        assert!(folded.iter().map(|p| p.z.abs()).fold(0.0, f32::max) > 0.7 * rise, "{seed}: to the side");
        break;
    }
}

#[test]
fn kettles_hold_a_real_volume_and_have_their_parts() {
    for seed in 0..48 {
        let s = Kettle::sample(&mut Rng::new(seed));
        let litres = s.capacity() * 1000.0;
        assert!((0.3..5.5).contains(&litres), "{seed} {:?}: {litres} l", s.style);
        let part = s.build(&mut Rng::new(seed));
        let b = part.bounds();
        assert!(b.max.y - b.min.y > s.height, "{seed}: {b:?}");
        if s.style == KettleStyle::Electric {
            assert!(b.min.y < 0.0 || b.max.y - b.min.y > s.height + s.base_height, "{seed}: power base {b:?}");
        }
    }
}

#[test]
fn plates_take_their_sizes_and_foot_rings() {
    for seed in 0..48 {
        let s = Plate::sample(&mut Rng::new(seed));
        let b = s.build(&mut Rng::new(seed)).bounds();
        let round = !matches!(s.style, PlateStyle::Square | PlateStyle::Scalloped);
        if round {
            assert!((b.max.x - b.min.x - s.diameter).abs() < 0.03 * s.diameter, "plate {seed}: {b:?} of {}", s.diameter);
        }
        assert!((125.0..295.0).contains(&(s.diameter / MM)), "{seed}");
        let tall = b.max.y - b.min.y;
        assert!(tall > 0.04 * s.diameter && tall < 0.32 * s.diameter, "plate {seed} {:?}: {b:?}", s.style);
        assert!(s.well >= s.foot_height + s.thick, "plate {seed}: well under the foot ring");
    }
}

#[test]
fn bowls_hold_what_their_size_says_and_keep_a_foot() {
    for seed in 0..48 {
        let s = Bowl::sample(&mut Rng::new(seed));
        let b = s.build(&mut Rng::new(seed)).bounds();
        assert!(b.max.y - b.min.y >= s.height * 0.95 && b.max.y - b.min.y < s.height + 6.0 * MM, "bowl {seed} {:?}: {b:?}", s.style);
        assert!(s.capacity() > 0.18 * PI * (0.5 * s.diameter).powi(2) * s.height, "bowl {seed}");
        if s.style == BowlStyle::SteelMixing {
            assert_eq!(s.foot_height, 0.0, "bowl {seed}");
        }
    }
}

#[test]
fn mugs_hold_a_drink_and_have_a_handle_on_one_side() {
    for seed in 0..48 {
        let s = Mug::sample(&mut Rng::new(seed));
        let part = s.build(&mut Rng::new(seed));
        let b = part.bounds();
        let ml = s.capacity() * 1e6;
        assert!((110.0..900.0).contains(&ml), "mug {seed} {:?}: {ml} ml", s.style);
        let across = b.max.x - b.min.x;
        assert!(across > s.diameter + 0.75 * s.handle.reach, "mug {seed}: {b:?}");
        if s.style == MugStyle::Camp {
            assert!(s.wall < 2.0 * MM, "mug {seed}: camp wall");
        }
    }
}

#[test]
fn a_gooseneck_spout_collides_up_to_its_tip() {
    assert_seeds_checked("kettle", &[(110, "Gooseneck")]);
}
