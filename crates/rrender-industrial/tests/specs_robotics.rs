use rrender_industrial::families::robotics::{CycloidalDisc, FlexKind, Flexspline, ISO_9409, STRAIN_WAVE_SIZES, StrainWave, ToolFlange};
use rrender_industrial::metric::{Fit, Metric};
use rrender_model::Rng;

mod common;

use common::{assert_checked, assert_deterministic, assert_near, positions};

const MM: f32 = 0.001;

#[test]
fn strain_wave_sets_differ_by_two_teeth() {
    for size in STRAIN_WAVE_SIZES {
        for &ratio in StrainWave::ratios(size) {
            let g = StrainWave::new(size, ratio, FlexKind::Hat);
            assert_eq!(g.flexspline_teeth(), 2 * ratio, "{}", g.designation());
            assert_eq!(g.circular_spline_teeth(), g.flexspline_teeth() + 2, "{}", g.designation());
            assert_near(g.pitch_diameter(), size as f32 * 2.54 * MM, 1e-7, "the size is the pitch diameter in tenths of an inch");
            assert_near(g.module() * g.flexspline_teeth() as f32, g.pitch_diameter(), 1e-6, "module");
            assert_near(g.deflection(), g.module(), 1e-9, "one tooth height of deflection for two teeth of difference");
        }
    }
}

#[test]
fn silk_hat_flexsplines_bolt_through_their_brim() {
    let rng = &mut Rng::new(3);
    for size in STRAIN_WAVE_SIZES {
        let gear = StrainWave::new(size, StrainWave::ratios(size)[1], FlexKind::Hat);
        for holes in [12, 16, 24] {
            let flex = Flexspline { gear, holes, deflected: false };
            let (circle, count, screw) = flex.bolt_holes();
            let (inner, outer) = flex.brim();
            let hole = 0.5 * Metric::of(screw).clearance_hole(Fit::Medium);
            let at = format!("{} with {count} × M{screw}", gear.designation());
            assert_eq!(count, holes, "{at}");
            assert!(circle - hole > inner, "{at}: holes cut into the hat's wall");
            assert!(circle + hole < outer - 0.3 * MM, "{at}: holes break out of the brim");
            assert!(2.0 * circle * (std::f32::consts::PI / count as f32).sin() > 2.0 * hole + 0.5 * MM, "{at}: holes run into each other");
        }
        for &ratio in StrainWave::ratios(size) {
            let flex = Flexspline { gear: StrainWave::new(size, ratio, FlexKind::Hat), holes: 16, deflected: false };
            assert_checked("flexspline", &flex.build(rng));
        }
        let flex = Flexspline { gear, holes: 16, deflected: false };
        let part = flex.build(rng);
        let reach = positions(&part).iter().map(|p| p.x.hypot(p.z)).fold(0.0, f32::max);
        assert_near(reach, flex.brim().1, 0.05 * MM, "nothing beyond the brim");
        assert_near(part.bounds().max.y - part.bounds().min.y, flex.length(), 0.05 * MM, "length");
        assert_checked("flexspline", &part);
    }
}

#[test]
fn tool_flange_patterns_follow_iso_9409() {
    for iso in ISO_9409 {
        let holes = iso.holes();
        assert_eq!(holes.len(), iso.count as usize, "{}", iso.designation());
        for h in &holes {
            assert_near(h.length(), 0.5 * iso.pitch * MM, 1e-6, "on the pitch circle");
        }
        assert_near(iso.pin_at().length(), 0.5 * iso.pitch * MM, 1e-6, "the locating pin is on the pitch circle");
        assert!(
            holes.iter().all(|h| h.distance(iso.pin_at()) > 0.5 * (iso.screw + iso.pin) * MM),
            "{}: the pin runs into a screw",
            iso.designation()
        );
        assert_near(iso.spigot_radius(), 0.5 * iso.spigot * MM, 1e-7, "spigot");
        assert!(iso.spigot < iso.pitch - iso.screw && iso.pitch + iso.screw < iso.outer, "{}", iso.designation());
        assert!(iso.designation().starts_with(&format!("ISO 9409-1-{}-{}-M{}", iso.pitch, iso.count, iso.screw)), "{}", iso.designation());
    }
}

#[test]
fn tool_flanges_cover_the_robots_bolt_circle() {
    for seed in 0..8 {
        let rng = &mut Rng::new(seed);
        let flange = ToolFlange::sample(rng);
        let part = flange.build(rng);
        let b = part.bounds();
        let reach = 0.5 * (b.max.x - b.min.x).min(b.max.z - b.min.z);
        assert!(reach > 0.5 * (flange.robot.pitch + flange.robot.screw) * MM, "{}: the robot's screws miss the flange", part.name);
        assert!(flange.half_width() >= reach - 0.05 * MM, "{}: wider than its half width {}", part.name, flange.half_width());
    }
}

#[test]
fn cycloid_discs_have_one_lobe_per_tooth() {
    for seed in 0..8 {
        let rng = &mut Rng::new(seed);
        let disc = CycloidalDisc::sample(rng);
        let outline = disc.outline(24);
        assert_eq!(outline.len(), (24 * disc.lobes()) as usize);
        let (lo, hi) = outline.iter().map(|p| p.length()).fold((f32::MAX, 0.0f32), |(l, h), r| (l.min(r), h.max(r)));
        assert_near(hi, disc.outer_radius(), 0.01 * disc.outer_radius(), "outer radius");
        assert!(lo < hi && lo > disc.bore(), "lobes between {lo} and {hi} around a bore of {}", disc.bore());
        let crests = (0..outline.len())
            .filter(|&k| {
                let r = |j: usize| outline[j % outline.len()].length();
                r(k) >= r(k + outline.len() - 1) && r(k) > r(k + 1)
            })
            .count();
        assert_eq!(crests, disc.lobes() as usize, "one crest per lobe");
    }
}

#[test]
fn builds_are_deterministic() {
    let rng = &mut Rng::new(5);
    let flex = Flexspline::sample(rng);
    assert_deterministic(|r| flex.build(r));
    let disc = CycloidalDisc::sample(rng);
    assert_deterministic(|r| disc.build(r));
    let flange = ToolFlange::sample(rng);
    assert_deterministic(|r| flange.build(r));
}
