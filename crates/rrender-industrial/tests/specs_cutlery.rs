use std::collections::HashSet;

use glam::Vec3;
use rrender_industrial::families::cutlery::{
    BowlShape, Fork, ForkStyle, Knife, KnifeForm, Ladle, LadleStyle, Pattern, Size, Spoon, SpoonStyle, Turner, TurnerStyle, Whisk,
    WhiskStyle,
};
use rrender_model::Rng;

mod common;

use common::{assert_seeds_checked, vertices};

const MM: f32 = 0.001;
const SEEDS: u64 = 200;

fn spread(values: &[f32]) -> f32 {
    values.iter().copied().fold(f32::MIN, f32::max) - values.iter().copied().fold(f32::MAX, f32::min)
}

#[test]
fn every_fork_style_and_pattern_appears_and_has_real_sizes() {
    let (mut styles, mut patterns) = (HashSet::new(), HashSet::new());
    let mut flat_lengths = Vec::new();
    for seed in 0..SEEDS {
        let f = Fork::sample(&mut Rng::new(seed));
        styles.insert(format!("{:?}", f.style));
        patterns.insert(format!("{:?}", f.handle.pattern));
        let (lo, hi) = f.size.fork_length();
        assert!(f.length >= lo * MM && f.length <= hi * MM, "{seed}: {} {:?}", f.length, f.size);
        assert!(f.thick_root > f.thick_tip, "{seed}: tines taper");
        assert!(f.tine_length > 0.15 * f.length && f.tine_length < 0.32 * f.length, "{seed}: tine {}", f.tine_length);
        assert!(f.head > 10.0 * MM && f.head < 45.0 * MM, "{seed}: head {}", f.head);
        if f.style == ForkStyle::Flatware {
            assert!(f.handle.thick_neck >= f.handle.thick_end, "{seed}: handle gets thicker towards the neck");
            flat_lengths.push(f.length);
        }
    }
    assert_eq!(styles.len(), 5, "{styles:?}");
    assert!(patterns.len() >= 8, "{patterns:?}");
    assert!(spread(&flat_lengths) > 30.0 * MM, "flatware forks all alike");
}

#[test]
fn forks_are_as_long_as_drawn_and_have_separate_tines() {
    for seed in 0..12 {
        let f = Fork::sample(&mut Rng::new(seed));
        let part = f.build(&mut Rng::new(seed));
        let b = part.bounds();
        assert!((b.max.x - b.min.x - f.length).abs() < 1.0 * MM, "{seed}: {b:?} vs {}", f.length);
        let middle = f.root_x() + 0.55 * f.tine_length;
        let z: Vec<f32> = vertices(&part).filter(|p| (p.x - middle).abs() < 2.0 * MM).map(|p| p.z).collect();
        let centers = f.tine_centers();
        for c in &centers {
            assert!(z.iter().any(|v| (v - c).abs() < 0.5 * f.tine_root), "{seed}: tine at {c}");
        }
        for w in centers.windows(2) {
            let gap = 0.5 * (w[0] + w[1]);
            assert!(z.iter().all(|v| (v - gap).abs() > 0.08 * f.tine_root), "{seed}: gap at {gap}");
        }
    }
}

#[test]
fn spoons_have_real_sizes_and_dished_bowls() {
    let mut styles = HashSet::new();
    let (mut shapes, mut table) = (HashSet::new(), Vec::new());
    for seed in 0..SEEDS {
        let s = Spoon::sample(&mut Rng::new(seed));
        styles.insert(format!("{:?}", s.style));
        shapes.insert(format!("{:?}", s.bowl_shape));
        if s.style == SpoonStyle::Flatware {
            if s.size == Size::Table {
                assert!(s.length >= 180.0 * MM && s.length <= 215.0 * MM, "{seed}: {}", s.length);
                assert!(s.bowl.y >= 30.0 * MM && s.bowl.y <= 60.0 * MM, "{seed}: bowl {}", s.bowl);
                table.push(s.bowl.x);
            }
            assert!(s.floor_thick >= s.rim_thick, "{seed}: floor is thickest");
        }
    }
    assert_eq!(styles.len(), 4, "{styles:?}");
    assert!(shapes.contains(&format!("{:?}", BowlShape::Round)) && shapes.len() == 5, "{shapes:?}");
    assert!(spread(&table) > 8.0 * MM, "table spoon bowls all alike");
    let s = (0..SEEDS).map(|seed| Spoon::sample(&mut Rng::new(seed))).find(|s| s.style == SpoonStyle::Flatware).expect("flatware spoon");
    let part = s.build(&mut Rng::new(0));
    let b = part.bounds();
    assert!((b.max.x - b.min.x - s.length).abs() < 1.0 * MM, "{b:?}");
    let start = s.length - s.bowl.x;
    let bowl: Vec<Vec3> = vertices(&part).filter(|p| p.x > start + 0.35 * s.bowl.x && p.x < start + 0.6 * s.bowl.x).collect();
    let rim = bowl.iter().filter(|p| p.z.abs() > 0.4 * s.bowl.y).map(|p| p.y).fold(f32::MIN, f32::max);
    let middle = bowl.iter().filter(|p| p.z.abs() < 2.0 * MM).map(|p| p.y).fold(f32::MIN, f32::max);
    assert!(rim - middle > 0.5 * s.bowl.z && rim - middle < 1.6 * s.bowl.z, "{} vs {}", rim - middle, s.bowl.z);
}

#[test]
fn knives_cover_every_form_and_steak_knives_are_serrated() {
    let mut forms = HashSet::new();
    for seed in 0..SEEDS {
        let k = Knife::sample(&mut Rng::new(seed));
        forms.insert(format!("{:?}", k.form));
        assert!(k.length >= 150.0 * MM && k.length <= 258.0 * MM, "{seed}: {}", k.length);
        assert!(k.spine > k.spine_tip, "{seed}: spine tapers");
        if k.form == KnifeForm::Steak {
            let s = k.serration.expect("steak knives are serrated");
            assert!(s.pitch >= 1.8 * MM && s.pitch <= 4.2 * MM && s.depth >= 0.5 * MM, "{seed}: {s:?}");
        }
    }
    assert_eq!(forms.len(), 6, "{forms:?}");
    for seed in 0..6 {
        let k = Knife::sample(&mut Rng::new(seed));
        let b = k.build(&mut Rng::new(seed)).bounds();
        assert!((b.max.x - b.min.x - k.length).abs() < 2.0 * MM, "{seed}: {b:?} vs {}", k.length);
        assert!(b.max.z - b.min.z >= 0.9 * k.width.min(k.grip.map_or(k.width, |g| g.width)), "{seed}: {b:?}");
    }
}

#[test]
fn ladles_hold_about_a_part_sphere_and_styles_differ() {
    let mut styles = HashSet::new();
    for seed in 0..SEEDS {
        let l = Ladle::sample(&mut Rng::new(seed));
        styles.insert(format!("{:?}", l.style));
        let hemisphere = 2.0 / 3.0 * std::f32::consts::PI * (l.radius - l.wall).powi(2) * (l.depth - l.wall);
        let capacity = l.capacity();
        assert!(capacity > 0.55 * hemisphere && capacity < 1.35 * hemisphere, "{seed}: {capacity} vs {hemisphere}");
        if l.style == LadleStyle::Silver {
            assert!(l.hook == 0.0 && l.end_width > l.width, "{seed}: silver ladles have a spatulate end and no hook");
        } else if l.style != LadleStyle::Wood {
            assert!(l.hook > 0.0, "{seed}: hook");
        }
    }
    assert_eq!(styles.len(), 7, "{styles:?}");
}

#[test]
fn turners_take_their_blade_sizes() {
    let mut styles = HashSet::new();
    for seed in 0..SEEDS {
        let t = Turner::sample(&mut Rng::new(seed));
        styles.insert(format!("{:?}", t.style));
        if t.style == TurnerStyle::Fish {
            assert!(t.blade.x >= 140.0 * MM && t.blade.x <= 215.0 * MM, "{seed}: fish turner {}", t.blade.x);
            assert!(t.slots >= 4, "{seed}: {}", t.slots);
        }
        let b = t.build(&mut Rng::new(seed)).bounds();
        assert!(b.max.x - b.min.x > t.blade.x + 0.4 * t.handle, "{seed}: {b:?}");
    }
    assert_eq!(styles.len(), 7, "{styles:?}");
}

#[test]
fn whisks_repeat_round_their_axis_and_cover_every_style() {
    let mut styles = HashSet::new();
    for seed in 0..SEEDS {
        let w = Whisk::sample(&mut Rng::new(seed));
        styles.insert(format!("{:?}", w.style));
    }
    assert_eq!(styles.len(), 6, "{styles:?}");
    let s = (0..SEEDS)
        .map(|seed| Whisk::sample(&mut Rng::new(seed)))
        .find(|s| s.style == WhiskStyle::Balloon && !s.hanging_ring)
        .expect("balloon");
    let part = s.build(&mut Rng::new(7));
    assert_eq!(part.symmetry.discrete.len() as u32, 2 * s.loops - 1);
    let b = part.bounds();
    assert!(b.max.y - b.min.y < 2.3 * s.radius, "{b:?} vs {}", s.radius);
    let again = s.build(&mut Rng::new(7));
    assert_eq!(part.name, again.name);
    assert_eq!(part.pieces[0].mesh.positions, again.pieces[0].mesh.positions);
}

#[test]
fn variants_of_one_style_differ_in_their_sizes() {
    fn check<K: Eq + std::hash::Hash + std::fmt::Debug>(values: Vec<(K, f32)>, floor: f32) {
        let mut groups: std::collections::HashMap<K, Vec<f32>> = std::collections::HashMap::new();
        for (key, value) in values {
            groups.entry(key).or_default().push(value);
        }
        for (key, group) in groups.into_iter().filter(|(_, g)| g.len() >= 6) {
            assert!(spread(&group) > floor, "{key:?}: {group:?}");
        }
    }
    let count = 400;
    check(
        (0..count)
            .map(|s| {
                let k = Knife::sample(&mut Rng::new(s));
                (format!("{:?}", k.form), k.length)
            })
            .collect(),
        10.0 * MM,
    );
    check(
        (0..count)
            .map(|s| {
                let l = Ladle::sample(&mut Rng::new(s));
                (format!("{:?}", l.style), l.radius)
            })
            .collect(),
        4.0 * MM,
    );
    check(
        (0..count)
            .map(|s| {
                let t = Turner::sample(&mut Rng::new(s));
                (format!("{:?}", t.style), t.blade.x)
            })
            .collect(),
        10.0 * MM,
    );
    check(
        (0..count)
            .map(|s| {
                let w = Whisk::sample(&mut Rng::new(s));
                (format!("{:?}", w.style), w.length)
            })
            .collect(),
        15.0 * MM,
    );
    check(
        (0..count)
            .map(|s| {
                let f = Fork::sample(&mut Rng::new(s));
                (format!("{:?}", f.handle.pattern), f.handle.end)
            })
            .collect(),
        2.0 * MM,
    );
}

#[test]
fn patterns_change_the_handle_outline() {
    let mut fiddle = None;
    let mut modern = None;
    for seed in 0..SEEDS {
        let f = Fork::sample(&mut Rng::new(seed));
        if f.style != ForkStyle::Flatware {
            continue;
        }
        match f.handle.pattern {
            Pattern::Fiddle if fiddle.is_none() => fiddle = Some(f),
            Pattern::Modern if modern.is_none() => modern = Some(f),
            _ => {}
        }
    }
    let (fiddle, modern) = (fiddle.expect("fiddle"), modern.expect("modern"));
    assert!(fiddle.handle.shoulder > 0.0 && modern.handle.shoulder == 0.0);
}

#[test]
fn ladle_bowls_and_fish_slices_collide_where_they_are_drawn() {
    assert_seeds_checked("ladle", &[(113, "Ladle")]);
    assert_seeds_checked("turner", &[(111, "Fish slice"), (158_393, "Fish slice"), (237_583, "Fish slice")]);
}
