use std::f32::consts::{PI, TAU};

use glam::Vec2;
use rrender_industrial::families::glassware::drinking::{
    Relief, StemStyle, WallShape, WineForm, beer_mug, measuring_jug, shot_glass, tumbler, wine_glass,
};
use rrender_industrial::families::glassware::{
    BeerBottle, BeerMug, BeerShape, BottleClosure, Contents, JarForm, JugForm, LidStyle, MeasuringJug, MugForm, ScrewJar, Tumbler,
    TumblerForm, Vase, VaseForm, VaseSurface, WaterBottle, WaterForm, WineBottle, WineGlass, WineShape, capacity,
};
use rrender_model::Rng;

mod common;

use common::{assert_seeds_checked, near, same, vertices};

const MM: f32 = 0.001;

#[test]
fn a_tumbler_takes_its_sizes_and_holds_its_inside() {
    let mut s = Tumbler::new(TumblerForm::Water, &mut Rng::new(1));
    (s.height, s.rim, s.base, s.wall_rim, s.wall_low, s.sham) = (100.0 * MM, 80.0 * MM, 80.0 * MM, 2.0 * MM, 2.0 * MM, 8.0 * MM);
    (s.shape, s.relief, s.decors, s.seams, s.wobble) = (WallShape::Straight, Relief::Plain, Vec::new(), None, None);
    let part = s.build(&mut Rng::new(1));
    let b = part.bounds();
    assert!(b.max.y - b.min.y > 100.0 * MM && b.max.y - b.min.y < 102.0 * MM, "{b:?}");
    assert!(near(b.max.x, 40.0 * MM, 0.05 * MM) && near(b.min.z, -40.0 * MM, 0.3 * MM), "{b:?}");
    let cylinder = PI * (38.0 * MM).powi(2) * (100.0 - 8.0) * MM;
    assert!(s.capacity() < cylinder && s.capacity() > 0.96 * cylinder, "{} of {cylinder}", s.capacity());
    let floor = vertices(&part).filter(|p| Vec2::new(p.x, p.z).length() < 1e-4 && p.y > 2.0 * MM).map(|p| p.y).fold(1.0, f32::min);
    assert!(floor >= 8.0 * MM - 1e-4 && floor <= 8.0 * MM + s.dome + 1e-4, "{floor}");
    assert!(same(&part, &s.build(&mut Rng::new(1))));
}

#[test]
fn panels_cut_into_the_outside_only_and_repeat_around() {
    let mut s = Tumbler::new(TumblerForm::Rocks, &mut Rng::new(2));
    let (y0, y1) = (5.0 * MM, 0.9 * s.height);
    s.relief = Relief::Panels { count: 8, y0, y1, arch: 0.0, soft: 0.1 * MM };
    (s.decors, s.seams, s.wobble) = (Vec::new(), None, None);
    let part = s.build(&mut Rng::new(2));
    assert_eq!(part.symmetry.discrete.len(), 7);
    let y = 0.5 * s.height;
    let band: Vec<(f32, f32)> =
        vertices(&part).filter(|p| (p.y - y).abs() < 3.0 * MM).map(|p| (p.y, Vec2::new(p.x, p.z).length())).collect();
    let outer = band.iter().map(|b| b.1).fold(0.0, f32::max);
    let flats = band.iter().map(|b| b.1).filter(|&d| d > outer - 0.65 * s.wall_rim).fold(1.0, f32::min);
    assert!(flats < outer - 0.2 * MM, "flats {flats} of {outer}");
    let inner = s.turned().inner;
    let want = inner.iter().filter(|p| (p.y - y).abs() < 3.0 * MM).map(|p| p.x).fold(0.0, f32::max);
    let mut rings: std::collections::HashMap<i32, (f32, f32)> = std::collections::HashMap::new();
    for &(y, d) in band.iter().filter(|b| b.1 < want + 0.05 * MM) {
        let r = rings.entry((y * 1e5) as i32).or_insert((d, d));
        *r = (r.0.min(d), r.1.max(d));
    }
    assert!(!rings.is_empty() && rings.values().all(|(lo, hi)| hi - lo < 0.01 * MM), "round inside: {rings:?}");
}

#[test]
fn tumbler_forms_stay_in_their_real_size_ranges() {
    for &form in TumblerForm::DRINKING.iter().chain(&TumblerForm::SHOTS) {
        for seed in 0..12 {
            let s = Tumbler::new(form, &mut Rng::new(seed));
            let ml = s.capacity() * 1e6;
            let name = form.name();
            let shot = TumblerForm::SHOTS.contains(&form);
            let (lo, hi) = if shot { (8.0, 180.0) } else { (70.0, 900.0) };
            assert!(ml > lo && ml < hi, "{name} {seed}: {ml} ml");
            assert!(s.height > 40.0 * MM && s.height < 190.0 * MM, "{name} {seed}: {}", s.height);
            assert!(s.base <= s.rim + 1e-6 && s.wall_low >= s.wall_rim, "{name} {seed}");
            let floor = s.sham + s.dome;
            assert!(floor < 0.6 * s.height, "{name} {seed}: floor {floor} of {}", s.height);
        }
    }
    let nonic = Tumbler::new(TumblerForm::NonicPint, &mut Rng::new(4));
    assert!(matches!(nonic.shape, WallShape::Nonic { .. }));
    let rim = nonic.turned().outer.iter().map(|p| p.x).fold(0.0, f32::max);
    assert!(rim > 0.5 * nonic.rim + 1.0 * MM, "bulge {rim}");
}

#[test]
fn same_form_variants_differ_in_their_dimensions() {
    for &form in TumblerForm::DRINKING.iter().chain(&TumblerForm::SHOTS) {
        let (a, b) = (Tumbler::new(form, &mut Rng::new(1)), Tumbler::new(form, &mut Rng::new(2)));
        assert!((a.height - b.height).abs() > 0.2 * MM || (a.rim - b.rim).abs() > 0.2 * MM, "{}", form.name());
    }
    for form in WineForm::ALL {
        let (a, b) = (WineGlass::new(form, &mut Rng::new(1)), WineGlass::new(form, &mut Rng::new(2)));
        assert!((a.bowl_height - b.bowl_height).abs() > 0.2 * MM || (a.bowl - b.bowl).abs() > 0.2 * MM, "{}", form.name());
    }
    for form in MugForm::ALL {
        let (a, b) = (BeerMug::new(form, &mut Rng::new(1)), BeerMug::new(form, &mut Rng::new(2)));
        assert!((a.height - b.height).abs() > 0.2 * MM || (a.rim - b.rim).abs() > 0.2 * MM, "{}", form.name());
    }
    for form in JugForm::ALL {
        let (a, b) = (MeasuringJug::new(form, &mut Rng::new(1)), MeasuringJug::new(form, &mut Rng::new(2)));
        assert!((a.height - b.height).abs() > 0.2 * MM || (a.rim - b.rim).abs() > 0.2 * MM, "{}", form.name());
    }
}

#[test]
fn drinking_kinds_stay_under_the_triangle_limit_beyond_the_checked_variants() {
    type Generate = fn(&mut Rng) -> rrender_industrial::Part;
    let kinds: [(&str, Generate); 5] = [
        ("tumbler", tumbler),
        ("shot_glass", shot_glass),
        ("wine_glass", wine_glass),
        ("beer_mug", beer_mug),
        ("measuring_jug", measuring_jug),
    ];
    for (name, generate) in kinds {
        for variant in 0..60u64 {
            let part = generate(&mut Rng::new(variant * 7919 + 13));
            assert!(part.triangle_count() <= 300_000, "{name} #{variant}: {} triangles", part.triangle_count());
        }
    }
}

#[test]
fn capacity_sums_the_inside_as_frustums() {
    assert!((capacity(&[Vec2::new(1.0, 1.0), Vec2::new(1.0, 0.0), Vec2::new(0.0, 0.0)]) - PI).abs() < 1e-5);
}

#[test]
fn a_wine_glass_has_its_bowl_on_its_stem() {
    let mut s = WineGlass::new(WineForm::Bordeaux, &mut Rng::new(3));
    (s.foot_thickness, s.foot_rise, s.stem, s.bowl_height) = (3.0 * MM, 5.0 * MM, 80.0 * MM, 100.0 * MM);
    (s.stem_style, s.relief, s.decors) = (StemStyle::Pulled, Vec::new(), Vec::new());
    let part = s.build(&mut Rng::new(3));
    let b = part.bounds();
    let h = 3.0 * MM + 5.0 * MM + 80.0 * MM + 100.0 * MM;
    assert!(b.max.y - b.min.y > h - 0.5 * MM && b.max.y - b.min.y < h + 2.0 * MM, "{b:?}");
    assert!(near(b.max.x, 0.5 * s.foot.max(s.bowl), 1.5 * MM), "{b:?}");
    let floor = vertices(&part).filter(|p| Vec2::new(p.x, p.z).length() < 1e-4 && p.y > 50.0 * MM).map(|p| p.y).fold(1.0, f32::min);
    assert!(near(floor - b.min.y, s.bowl_bottom(), 1e-4), "{floor}");
    let stem = vertices(&part)
        .filter(|p| p.y - b.min.y > 30.0 * MM && p.y - b.min.y < 70.0 * MM)
        .map(|p| Vec2::new(p.x, p.z).length())
        .fold(0.0, f32::max);
    assert!(stem < 1.4 * s.stem_radius, "{stem}");
}

#[test]
fn wine_forms_hold_realistic_volumes() {
    for form in WineForm::ALL {
        for seed in 0..10 {
            let s = WineGlass::new(form, &mut Rng::new(seed));
            let ml = s.capacity() * 1e6;
            assert!(ml > 40.0 && ml < 1100.0, "{} {seed}: {ml} ml", form.name());
            assert!(s.wall_low >= s.wall * 0.7, "{} {seed}", form.name());
        }
    }
    let flute = WineGlass::new(WineForm::Flute, &mut Rng::new(1));
    let coupe = WineGlass::new(WineForm::Coupe, &mut Rng::new(1));
    assert!(flute.bowl_height > 2.0 * flute.bowl && coupe.bowl > 1.6 * coupe.bowl_height);
}

#[test]
fn beer_mugs_have_handles_and_realistic_volumes() {
    for form in MugForm::ALL {
        for seed in 0..8 {
            let s = BeerMug::new(form, &mut Rng::new(seed));
            let ml = s.capacity() * 1e6;
            assert!(ml > 180.0 && ml < 1800.0, "{} {seed}: {ml} ml", form.name());
            let part = s.build(&mut Rng::new(seed));
            let b = part.bounds();
            assert!(b.max.x > 0.5 * s.rim + 0.7 * s.handle.reach, "{} {seed}: handle {b:?}", form.name());
            assert!(s.handle.top > s.handle.bottom, "{} {seed}", form.name());
        }
    }
    let mass = BeerMug::new(MugForm::Mass, &mut Rng::new(2));
    assert!(mass.height > 185.0 * MM && mass.capacity() > 0.95e-3, "{}", mass.capacity());
}

#[test]
fn measuring_jugs_hold_their_nominal_volume() {
    for form in JugForm::ALL {
        for seed in 0..8 {
            let s = MeasuringJug::new(form, &mut Rng::new(seed));
            let nominal = s.ml * 1e-6;
            assert!(s.capacity() > nominal, "{} {seed}: {} of {nominal}", form.name(), s.capacity());
            assert!(s.capacity() < 1.7 * nominal, "{} {seed}: {} of {nominal}", form.name(), s.capacity());
            let b = s.build(&mut Rng::new(seed)).bounds();
            assert!(b.min.x < -0.5 * s.rim - 0.5 * s.spout_out, "{} {seed}: spout {b:?}", form.name());
            assert!(b.max.x > 0.5 * s.rim, "{} {seed}: handle {b:?}", form.name());
        }
    }
}

#[test]
fn bottles_reach_their_closures() {
    for seed in 0..24 {
        let s = WineBottle::sample(&mut Rng::new(seed));
        let b = s.build(&mut Rng::new(seed)).bounds();
        assert!(near(b.max.y, s.height(), 0.02 * MM), "wine {seed} {:?}: {b:?} vs {}", s.closure, s.height());
        assert!(near(b.max.x - b.min.x, s.diameter, 1.2 * MM), "wine {seed} width {}", b.max.x - b.min.x);
        assert!(near(b.max.z - b.min.z, s.diameter * s.flatten, 1.5 * MM), "wine {seed} depth {}", b.max.z - b.min.z);
        let s = BeerBottle::sample(&mut Rng::new(seed));
        let b = s.build(&mut Rng::new(seed)).bounds();
        assert!(near(b.max.y, s.top(), 0.1 * MM), "beer {seed}: {b:?} vs {}", s.top());
        let s = WaterBottle::sample(&mut Rng::new(seed));
        let b = s.build(&mut Rng::new(seed)).bounds();
        assert!(near(b.max.y, s.height(), 0.05 * MM), "water {seed} {:?}: {b:?} vs {}", s.form, s.height());
    }
}

fn scaled(value: f32, ml: f32) -> f32 {
    value / (ml / 750.0).cbrt() / MM
}

#[test]
fn wine_bottles_keep_the_dimensions_of_their_shape() {
    for seed in 0..200 {
        let s = WineBottle::sample(&mut Rng::new(seed));
        let (d, h, punt) = (scaled(s.diameter, s.ml), scaled(s.height, s.ml), scaled(s.punt, s.ml));
        let (ds, hs, ps) = match s.shape {
            WineShape::Bordeaux => (73.0..79.0, 295.0..316.0, 12.0..34.0),
            WineShape::Burgundy => (78.0..84.5, 288.0..306.0, 16.0..36.0),
            WineShape::Flute => (68.0..75.0, 325.0..358.0, 3.0..12.0),
            WineShape::Champagne => (86.0..92.0, 295.0..318.0, 22.0..40.0),
            WineShape::Bocksbeutel => (140.0..152.0, 195.0..215.0, 5.0..12.0),
        };
        assert!(ds.contains(&d) && hs.contains(&h) && ps.contains(&punt), "{seed} {:?}: {d} {h} {punt}", s.shape);
        assert!(s.base > s.wall, "{seed}: base {} wall {}", s.base, s.wall);
        assert!(s.shoulder < s.neck_start && s.neck_radius < s.collar_radius, "{seed}");
        assert_eq!(s.closure == BottleClosure::Foiled, s.shape == WineShape::Champagne, "{seed}");
        assert_eq!(s.flatten < 1.0, s.shape == WineShape::Bocksbeutel, "{seed}");
    }
}

#[test]
fn glass_has_a_real_wall_above_the_punt() {
    for seed in 0..12 {
        let mut s = WineBottle::sample(&mut Rng::new(seed));
        s.wine = None;
        s.closure = BottleClosure::ScrewCap;
        let part = s.build(&mut Rng::new(seed));
        let mut axis: Vec<f32> =
            vertices(&part).filter(|p| Vec2::new(p.x, p.z).length() < 1e-5 && p.y < 0.5 * s.height).map(|p| p.y).collect();
        axis.sort_by(f32::total_cmp);
        axis.dedup_by(|a, b| (*a - *b).abs() < 1e-5);
        assert!(near(axis[0], s.punt, 0.05 * MM), "{seed}: {axis:?} punt {}", s.punt);
        assert!(axis[1] - axis[0] > 0.8 * s.wall, "{seed}: {axis:?} wall {}", s.wall);
    }
}

#[test]
fn beer_bottles_and_crowns_keep_their_sizes() {
    for seed in 0..120 {
        let s = BeerBottle::sample(&mut Rng::new(seed));
        let (d, h) = (s.diameter / MM, s.height / MM);
        let (ds, hs) = match s.shape {
            BeerShape::Longneck => (57.5..62.5, 222.0..236.0),
            BeerShape::Steinie => (63.0..69.0, 176.0..196.0),
            BeerShape::Euro => (67.0..73.0, 218.0..262.0),
            BeerShape::Stubby => (61.0..68.0, 148.0..170.0),
            BeerShape::SwingTop => (60.0..74.0, 205.0..275.0),
            BeerShape::Belgian => (62.0..84.0, 208.0..300.0),
        };
        assert!(ds.contains(&d) && hs.contains(&h), "{seed} {:?}: {d} {h}", s.shape);
        assert!((12.0..14.5).contains(&(s.bead_radius / MM)), "{seed}: bead {}", s.bead_radius);
    }
}

#[test]
fn printed_or_embossed_objects_are_not_symmetric() {
    for seed in 0..40 {
        let s = WineBottle::sample(&mut Rng::new(seed));
        let part = s.build(&mut Rng::new(seed));
        assert_eq!(part.symmetry.is_empty(), s.label.is_some() || s.embossed.is_some(), "wine {seed}");
        let s = BeerBottle::sample(&mut Rng::new(seed));
        let part = s.build(&mut Rng::new(seed));
        assert_eq!(part.symmetry.is_empty(), s.label.is_some() || s.embossed.is_some() || s.shape == BeerShape::SwingTop, "beer {seed}");
        let s = WaterBottle::sample(&mut Rng::new(seed));
        let part = s.build(&mut Rng::new(seed));
        assert_eq!(part.symmetry.is_empty(), s.symmetry().is_empty(), "water {seed}");
        if s.form == WaterForm::Steel {
            assert_eq!(part.symmetry.discrete.len(), 1, "water {seed}");
        } else if !s.labelled && s.dents <= 0.25 * MM && s.petaloid {
            assert_eq!(part.symmetry.discrete.len() as u32, s.feet - 1, "water {seed}");
        }
    }
}

#[test]
fn every_archetype_is_sampled_with_its_own_sizes() {
    fn spread(values: &[(String, f32)]) {
        let mut groups: std::collections::HashMap<&str, Vec<f32>> = std::collections::HashMap::new();
        for (name, v) in values {
            groups.entry(name).or_default().push(*v);
        }
        for (name, group) in groups {
            let lo = group.iter().copied().fold(f32::MAX, f32::min);
            let hi = group.iter().copied().fold(f32::MIN, f32::max);
            assert!(hi - lo > 2.0 * MM, "{name}: {group:?} span too little");
        }
    }
    let seeds = 0..400u64;
    let wine: Vec<_> = seeds.clone().map(|s| WineBottle::sample(&mut Rng::new(s))).collect();
    let beer: Vec<_> = seeds.clone().map(|s| BeerBottle::sample(&mut Rng::new(s))).collect();
    let water: Vec<_> = seeds.clone().map(|s| WaterBottle::sample(&mut Rng::new(s))).collect();
    let jar: Vec<_> = seeds.clone().map(|s| ScrewJar::sample(&mut Rng::new(s))).collect();
    let vase: Vec<_> = seeds.map(|s| Vase::sample(&mut Rng::new(s))).collect();
    assert!(wine.iter().any(|s| s.shape == WineShape::Bocksbeutel) && wine.iter().any(|s| s.shape == WineShape::Champagne));
    assert!(beer.iter().any(|s| s.shape == BeerShape::SwingTop) && beer.iter().any(|s| s.foil_neck.is_some()));
    assert!(water.iter().any(|s| s.form == WaterForm::Squeeze) && water.iter().any(|s| s.form == WaterForm::Steel));
    assert!(
        jar.iter().any(|s| s.contents == Contents::Pickles)
            && jar.iter().any(|s| s.form == JarForm::Quilted)
            && jar.iter().any(|s| s.lid_style == LidStyle::Band)
    );
    assert!(
        vase.iter().any(|s| s.surface == VaseSurface::Cut)
            && vase.iter().any(|s| s.opaque.is_some())
            && vase.iter().any(|s| s.form == VaseForm::Organic)
    );
    spread(&wine.iter().map(|s| (format!("wine {:?} {}", s.shape, s.ml), s.height)).collect::<Vec<_>>());
    spread(&beer.iter().map(|s| (format!("beer {:?} {}", s.shape, s.ml), s.height)).collect::<Vec<_>>());
    spread(&water.iter().map(|s| (format!("water {:?} {}", s.form, s.ml), s.height)).collect::<Vec<_>>());
    spread(&jar.iter().map(|s| (format!("jar {:?}", s.form), s.height)).collect::<Vec<_>>());
    spread(&vase.iter().map(|s| (format!("vase {:?}", s.form), s.height)).collect::<Vec<_>>());
}

#[test]
fn water_bottles_keep_the_size_of_their_form() {
    for seed in 0..120 {
        let s = WaterBottle::sample(&mut Rng::new(seed));
        let k = (s.ml / 500.0).cbrt();
        assert!((55.0..85.0).contains(&(s.diameter / k / MM)), "{seed} {:?}: {}", s.form, s.diameter);
        assert!((150.0..241.0).contains(&(s.height / k / MM)), "{seed} {:?}: {}", s.form, s.height);
        match s.form {
            WaterForm::Eco => assert!(s.wall < 0.3 * MM, "{seed}"),
            WaterForm::Glass => assert!(s.wall > 2.0 * MM, "{seed}"),
            _ => {}
        }
        assert_eq!(
            s.ribs > 0.0,
            matches!(s.form, WaterForm::Ribbed | WaterForm::Eco) || (s.form == WaterForm::Sport && s.ribs > 0.0),
            "{seed}"
        );
        assert!((12.0..13.5).contains(&(s.neck_radius / MM)), "{seed}: PCO 1881 neck {}", s.neck_radius);
    }
}

#[test]
fn a_jars_lid_screws_up_its_thread() {
    for seed in 0..10 {
        let s = ScrewJar::sample(&mut Rng::new(seed));
        let part = s.build(&mut Rng::new(seed));
        let a = &part.articulation;
        assert_eq!(a.joints.len(), 1);
        let t = a.link_transforms(&[TAU]);
        assert!(near(t[1].translation.y, s.lid_pitch(), 1e-6), "{}", t[1].translation.y);
        let lid_low = part.pieces.iter().filter(|p| p.link == 1).flat_map(|p| p.positions()).map(|p| p.y).fold(1.0, f32::min);
        let glass_top = part.pieces.iter().filter(|p| p.link == 0).flat_map(|p| p.positions()).map(|p| p.y).fold(-1.0, f32::max);
        assert!(lid_low < glass_top - 5.0 * MM, "{seed}: {lid_low} {glass_top}");
    }
}

#[test]
fn a_jars_finish_fits_its_body_and_carries_a_thread() {
    for seed in 0..40 {
        let s = ScrewJar::sample(&mut Rng::new(seed));
        assert!(
            rrender_industrial::families::glassware::jars::JAR_FINISHES.iter().any(|f| near(*f * MM, s.finish, 1e-6)),
            "{seed}: finish {}",
            s.finish
        );
        let across = if s.hexagonal { s.diameter * 0.866 } else { s.diameter };
        assert!(s.finish < across, "{seed}: finish {} across {across}", s.finish);
        let part = s.build(&mut Rng::new(seed));
        let neck = 0.5 * s.finish - 1.4 * MM;
        let reach = part
            .pieces
            .iter()
            .filter(|p| p.link == 0)
            .flat_map(|p| p.positions())
            .filter(|p| p.y > s.height - s.neck + 3.0 * MM && p.y < s.height - 2.0 * MM)
            .map(|p| Vec2::new(p.x, p.z).length())
            .fold(0.0, f32::max);
        assert!(reach > neck + 0.4 * MM && reach < neck + 1.3 * MM, "{seed} {:?}: thread reach {reach} on neck {neck}", s.form);
    }
}

#[test]
fn vases_are_as_tall_as_drawn() {
    for seed in 0..24 {
        let s = Vase::sample(&mut Rng::new(seed));
        let b = s.build(&mut Rng::new(seed)).bounds();
        let slack = s.wall + 2.0 * MM;
        assert!(b.max.y > s.height - slack && b.max.y < s.height + s.rim_wave + slack, "{seed} {:?}: {b:?} vs {}", s.surface, s.height);
    }
}

#[test]
fn a_jar_of_pickles_has_no_symmetry() {
    assert_seeds_checked("screw_jar", &[(113, "quilted"), (115, "shouldered")]);
    for seed in 0..60 {
        let mut rng = Rng::new(seed);
        let jar = ScrewJar::sample(&mut rng);
        if jar.contents == Contents::Pickles {
            assert!(jar.build(&mut rng).symmetry.is_empty(), "seed {seed}");
        }
    }
}
