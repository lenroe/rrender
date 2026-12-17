use std::collections::HashSet;
use std::f32::consts::TAU;

use glam::Vec3;
use rrender_industrial::Part;
use rrender_industrial::families::hand_tools::{
    AdjustableStyle, AdjustableWrench, BarClamp, BarForm, CombinationWrench, Hammer, HammerForm, KnifeForm, Pliers, PliersForm, Scissors,
    Screwdriver, SpringClamp, SpringForm, Tip, UtilityKnife,
};
use rrender_model::Rng;

const MM: f32 = 0.001;

fn link_points(part: &Part, link: usize, q: &[f32]) -> Vec<Vec3> {
    let t = part.articulation.link_transforms(q);
    part.pieces.iter().filter(|p| p.link == link).flat_map(|p| p.positions()).map(|p| t[link].transform_point3(p)).collect()
}

#[test]
fn pliers_scissors_and_spring_clamps_open_their_jaws() {
    for seed in 0..6 {
        let s = Pliers::sample(&mut Rng::new(seed));
        let part = s.build(&mut Rng::new(seed));
        let b = part.bounds();
        assert!((b.max.x - b.min.x - s.length).abs() < 0.03 * s.length, "pliers {seed} {:?}: {b:?} vs {}", s.form, s.length);
        let (rest, open) = (link_points(&part, 1, &[0.0]), link_points(&part, 1, &[0.4]));
        let tip = (0..rest.len()).filter(|&i| rest[i].x > 0.0).max_by(|&a, &b| rest[a].length().total_cmp(&rest[b].length())).unwrap();
        assert!(rest[tip].distance(open[tip]) > 0.3 * s.jaw(), "pliers {seed}");
    }
    let s = Scissors::sample(&mut Rng::new(2));
    let part = s.build(&mut Rng::new(2));
    let tip = |q: f32| link_points(&part, 1, &[q]).into_iter().map(|p| p.z).fold(1.0, f32::min);
    assert!(tip(1.0) < tip(0.0) - 0.3 * s.length * s.blade);
    for seed in 0..12 {
        let s = SpringClamp::sample(&mut Rng::new(seed));
        let part = s.build(&mut Rng::new(seed));
        let open = part.articulation.joints[0].limits.end;
        let rest = link_points(&part, 1, &[0.0]);
        let tip: Vec<usize> = (0..rest.len()).filter(|&i| rest[i].x > (s.jaw_share - 0.03) * s.length).collect();
        assert!(!tip.is_empty(), "{seed}");
        let jaw = |q: f32| {
            let points = link_points(&part, 1, &[q]);
            tip.iter().map(|&i| points[i].z).fold(1.0, f32::min)
        };
        assert!((jaw(0.0) - jaw(open) - s.opening).abs() < 0.3 * s.opening, "{seed} {:?}: {} {}", s.form, jaw(0.0), jaw(open));
    }
}

#[test]
fn an_adjustable_wrenchs_worm_turns_with_its_jaw() {
    let s = AdjustableWrench::sample(&mut Rng::new(4));
    let part = s.build(&mut Rng::new(4));
    let a = &part.articulation;
    let q = a.resolve(&[s.capacity, 0.0]);
    assert!((q[1] - s.capacity / s.pitch() * TAU).abs() < 1e-3, "{q:?}");
    let jaw = link_points(&part, 1, &[s.capacity, 0.0]).into_iter().filter(|p| p.x > 0.3 * s.capacity).map(|p| p.z).fold(-1.0, f32::max);
    assert!((jaw + s.capacity).abs() < 0.5 * MM, "{jaw}");
}

#[test]
fn pliers_stay_within_iso_5746_proportions() {
    const ISO_5746: [(f32, f32, f32); 7] = [
        (125.0, 20.0, 9.0),
        (140.0, 23.0, 10.0),
        (160.0, 25.0, 11.2),
        (180.0, 28.0, 12.5),
        (200.0, 32.0, 14.0),
        (220.0, 36.0, 16.0),
        (250.0, 40.0, 18.0),
    ];
    let mut forms = HashSet::new();
    for seed in 0..80 {
        let s = Pliers::sample(&mut Rng::new(seed));
        forms.insert(format!("{:?}", s.form));
        if s.form != PliersForm::Combination {
            continue;
        }
        let &(_, w3, t1) = ISO_5746.iter().min_by(|a, b| (a.0 - s.length / MM).abs().total_cmp(&(b.0 - s.length / MM).abs())).unwrap();
        assert!(s.head_width <= 1.05 * w3 * MM, "seed {seed}: head {} over {w3} mm", s.head_width / MM);
        assert!(s.thick <= 1.02 * t1 * MM, "seed {seed}: thick {} over {t1} mm", s.thick / MM);
        assert!(s.handle_gap > 0.03 && s.handle_gap < 0.09, "seed {seed}: gap {}", s.handle_gap);
    }
    assert_eq!(forms.len(), 6, "{forms:?}");
}

#[test]
fn adjustable_wrenches_have_iso_6787_capacity() {
    const SIZES: [(f32, f32, f32); 5] =
        [(150.0, 19.0, 21.0), (200.0, 24.0, 27.0), (250.0, 29.0, 31.0), (300.0, 34.0, 38.0), (375.0, 43.0, 50.0)];
    let mut styles = HashSet::new();
    for seed in 0..60 {
        let s = AdjustableWrench::sample(&mut Rng::new(seed));
        styles.insert(format!("{:?}", s.style));
        let &(_, low, high) = SIZES.iter().min_by(|a, b| (a.0 - s.length / MM).abs().total_cmp(&(b.0 - s.length / MM).abs())).unwrap();
        let widest = if s.style == AdjustableStyle::WideJaw { 1.5 * high } else { high };
        assert!(s.capacity >= 0.99 * low * MM && s.capacity <= 1.01 * widest * MM, "seed {seed}: {} of {}", s.capacity / MM, s.length / MM);
        assert!(s.worm_radius < 0.55 * s.thick, "seed {seed}: worm stands proud of the head");
    }
    assert_eq!(styles.len(), 5, "{styles:?}");
}

#[test]
fn scissors_cover_their_archetypes_and_blades_stay_flat() {
    let mut forms = HashSet::new();
    for seed in 0..40 {
        let s = Scissors::sample(&mut Rng::new(seed));
        forms.insert(format!("{:?}", s.form));
        assert!(s.thickness < 4.0 * MM, "seed {seed}");
        assert!(s.blade > 0.3 && s.blade < 0.62, "seed {seed}: {}", s.blade);
        let part = s.build(&mut Rng::new(seed));
        let b = part.bounds();
        assert!((b.max.x - b.min.x - s.length).abs() < 0.08 * s.length, "seed {seed}: {b:?} vs {}", s.length);
    }
    assert_eq!(forms.len(), 5, "{forms:?}");
}

#[test]
fn bar_clamps_slide_and_their_spindles_advance_by_their_pitch() {
    let mut forms = Vec::new();
    for seed in 0..24 {
        let s = BarClamp::sample(&mut Rng::new(seed));
        let part = s.build(&mut Rng::new(seed));
        forms.push(s.form);
        let joints = part.articulation.joints.len();
        match s.form {
            BarForm::QuickGrip => assert_eq!(joints, 1, "quick-release {seed}"),
            _ => {
                assert_eq!(joints, 2, "{seed}");
                let t = part.articulation.link_transforms(&[0.0, TAU]);
                assert!((t[2].translation.x + s.pitch()).abs() < 1e-6, "{seed}: {}", t[2].translation.x);
            }
        }
        let q = vec![-0.05; 1].into_iter().chain((1..joints).map(|_| 0.0)).collect::<Vec<_>>();
        let slid = part.articulation.link_transforms(&q);
        assert!((slid[1].translation.x + 0.05).abs() < 1e-6, "{seed}");
        let b = part.bounds();
        assert!(b.max.x >= s.length - 1e-4 && b.max.z > s.reach - 2.0 * MM, "{seed}: {b:?}");
        if s.form == BarForm::Pipe {
            assert!([21.3, 26.9].iter().any(|d| (s.bar.x / MM - d).abs() < 1e-3), "{seed}: {}", s.bar.x);
        }
    }
    for form in [BarForm::FClamp, BarForm::QuickGrip, BarForm::Pipe] {
        assert!(forms.contains(&form), "{form:?} never sampled");
    }
}

#[test]
fn spring_clamps_come_in_both_constructions_within_real_sizes() {
    let specs: Vec<SpringClamp> = (0..40).map(|seed| SpringClamp::sample(&mut Rng::new(seed))).collect();
    for form in [SpringForm::Molded, SpringForm::Windowed, SpringForm::Strip] {
        assert!(specs.iter().any(|s| s.form == form), "{form:?} never sampled");
    }
    for s in &specs {
        assert!((95.0 * MM..=235.0 * MM).contains(&s.length) && s.opening > 0.15 * s.length && s.opening < 0.27 * s.length, "{s:?}");
    }
    assert!(specs.windows(2).any(|w| w[0].form == w[1].form && (w[0].length - w[1].length).abs() > 5.0 * MM));
}

#[test]
fn rigid_tools_take_their_sizes() {
    for seed in 0..6 {
        let s = CombinationWrench::sample(&mut Rng::new(seed));
        let part = s.build(&mut Rng::new(seed));
        let b = part.bounds();
        assert!((b.max.x - b.min.x - s.length).abs() < 0.03 * s.length, "wrench {seed}: {b:?}");
        assert!(s.open_width > 2.0 * s.size && s.ring_diameter > 1.3 * s.size, "wrench {seed}");
        let center = Vec3::new(b.min.x + s.ring_radius(), 0.0, 0.0);
        let inside = part
            .pieces
            .iter()
            .flat_map(|p| p.positions())
            .filter(|p| glam::Vec2::new(p.x - center.x, p.z).length() < 0.49 * s.size)
            .count();
        assert_eq!(inside, 0, "wrench {seed}");
        let s = Screwdriver::sample(&mut Rng::new(seed));
        let part = s.build(&mut Rng::new(seed));
        let b = part.bounds();
        assert!((b.max.x - b.min.x - (s.handle.x + s.length)).abs() < 0.5 * MM, "screwdriver {seed}: {b:?}");
        assert_eq!(part.symmetry.discrete.is_empty(), s.marked, "screwdriver {seed}");
    }
}

#[test]
fn screwdriver_tips_use_standard_sizes() {
    let slotted = [(0.4, 2.5), (0.5, 3.0), (0.6, 3.5), (0.8, 4.0), (1.0, 5.5), (1.2, 6.5), (1.2, 8.0), (1.6, 10.0)];
    let mut kinds = [false; 7];
    for seed in 0..120 {
        let s = Screwdriver::sample(&mut Rng::new(seed));
        let k = match s.tip {
            Tip::Slotted(w) => {
                assert!(slotted.iter().any(|(t, b)| (w / MM - b).abs() < 1e-3 && (s.tip_thickness / MM - t).abs() < 1e-3), "{s:?}");
                0
            }
            Tip::Phillips(n) => {
                assert!(n <= 3, "{s:?}");
                1
            }
            Tip::Pozidriv(n) => {
                assert!((1..=3).contains(&n), "{s:?}");
                2
            }
            Tip::Torx(n) => {
                assert!([6, 8, 10, 15, 20, 25, 30, 40].contains(&n) && s.tip_thickness > 1.5 * MM && s.tip_thickness < 7.0 * MM, "{s:?}");
                3
            }
            Tip::Hex(af) => {
                assert!((2.0 * MM..=8.0 * MM).contains(&af), "{s:?}");
                4
            }
            Tip::Square(_) => 5,
            Tip::Nut(af) => {
                assert!((5.0 * MM..=13.0 * MM).contains(&af) && s.blade > 0.6 * af && s.blade < af + 3.0 * MM, "{s:?}");
                6
            }
        };
        kinds[k] = true;
        assert!(s.blade < s.handle.y && s.length > 15.0 * MM, "{s:?}");
    }
    assert!(kinds.iter().all(|&k| k), "{kinds:?}");
}

#[test]
fn hammers_take_their_nominal_sizes() {
    let forms = [
        HammerForm::Claw,
        HammerForm::Framing,
        HammerForm::BallPeen,
        HammerForm::CrossPeen,
        HammerForm::Club,
        HammerForm::RubberMallet,
        HammerForm::DeadBlow,
        HammerForm::SoftFace,
    ];
    let mut seen = Vec::new();
    for seed in 0..60 {
        let s = Hammer::sample(&mut Rng::new(seed));
        seen.push(s.form);
        let part = s.build(&mut Rng::new(seed));
        let b = part.bounds();
        assert!((b.max.x - b.min.x - s.length).abs() < 4.0 * MM, "{seed} {:?}: {b:?} vs {}", s.form, s.length);
        let span = b.max.z - b.min.z;
        assert!(span > 0.85 * s.head_length && span < 1.2 * s.head_length, "{seed} {:?}: {span} vs {}", s.form, s.head_length);
        assert!(!part.hulls.is_empty() && part.articulation.is_rigid(), "{seed}");
        let (lo, hi) = match s.form {
            HammerForm::Claw => (260.0, 720.0),
            HammerForm::Framing => (540.0, 830.0),
            HammerForm::BallPeen => (200.0, 930.0),
            HammerForm::CrossPeen => (190.0, 1040.0),
            HammerForm::Club => (950.0, 2100.0),
            HammerForm::RubberMallet => (200.0, 950.0),
            HammerForm::DeadBlow => (420.0, 1560.0),
            HammerForm::SoftFace => (280.0, 1050.0),
        };
        assert!(s.grams >= lo && s.grams <= hi, "{seed} {:?}: {} g", s.form, s.grams);
    }
    for form in forms {
        assert!(seen.contains(&form), "{form:?} never sampled");
    }
}

#[test]
fn hammers_of_one_form_differ_in_their_proportions() {
    let specs: Vec<Hammer> = (0..200).map(|seed| Hammer::sample(&mut Rng::new(seed))).collect();
    let claws: Vec<&Hammer> = specs.iter().filter(|s| s.form == HammerForm::Claw).collect();
    assert!(claws.len() >= 10, "{}", claws.len());
    let spread = |f: &dyn Fn(&Hammer) -> f32| {
        let v: Vec<f32> = claws.iter().map(|s| f(s)).collect();
        v.iter().copied().fold(f32::MIN, f32::max) / v.iter().copied().fold(f32::MAX, f32::min)
    };
    assert!(spread(&|s| s.length) > 1.15, "length");
    assert!(spread(&|s| s.head_length) > 1.15, "head length");
    assert!(spread(&|s| s.face) > 1.15, "face");
    assert!(spread(&|s| s.shape.neck) > 1.1, "neck");
    assert!(spread(&|s| s.shape.claw_drop) > 1.2, "claw drop");
    assert!(spread(&|s| s.section.y) > 1.15, "handle section");
    let shapes = |s: &Hammer| {
        [
            s.length,
            s.head_length,
            s.face,
            s.shape.neck,
            s.shape.height,
            s.shape.claw_drop,
            s.shape.claw_reach,
            s.shape.claw_split,
            s.section.y,
        ]
    };
    for (i, a) in claws.iter().enumerate() {
        for b in &claws[i + 1..] {
            let visible = shapes(a).iter().zip(shapes(b)).any(|(x, y)| (x / y - 1.0).abs() > 0.03);
            assert!(visible, "{a:?} and {b:?} look alike");
        }
    }
}

#[test]
fn a_utility_knifes_blade_slides_out_of_its_nose() {
    let mut forms = Vec::new();
    for seed in 0..30 {
        let s = UtilityKnife::sample(&mut Rng::new(seed));
        forms.push(s.form);
        let part = s.build(&mut Rng::new(seed));
        if s.form == KnifeForm::Fixed {
            assert!(part.articulation.is_rigid(), "{seed}");
            let b = part.bounds();
            assert!((b.max.x - b.min.x - (s.length + s.reach)).abs() < 1.5 * MM, "{seed}: {b:?}");
            continue;
        }
        let nose = |q: f32| link_points(&part, 1, &[q]).into_iter().map(|p| p.x).fold(-1.0, f32::max);
        assert!(nose(0.0) < s.length, "retracted {seed}");
        assert!((nose(s.reach) - nose(0.0) - s.reach).abs() < 1e-5 && nose(s.reach) > s.length + 0.5 * s.reach, "{seed}");
        if s.form == KnifeForm::SnapOff {
            assert!([9.0, 18.0, 25.0].iter().any(|h| (s.blade_height / MM - h).abs() < 1e-3), "{s:?}");
        } else {
            assert!((s.blade_height / MM - 19.0).abs() < 1e-3, "{s:?}");
        }
    }
    for form in [KnifeForm::SnapOff, KnifeForm::Retractable, KnifeForm::Fixed, KnifeForm::BoxCutter] {
        assert!(forms.contains(&form), "{form:?} never sampled");
    }
}
