#![cfg(feature = "physics")]

use std::collections::HashSet;
use std::path::Path;

use rrender::scene::InstanceId;
use rrender::{Camera, Context, RenderSettings, Renderer, Scene};
use rrender_model::Rng;
use rrender_scenes::assets::ObjectLibrary;
use rrender_scenes::bop::BopScene;
use rrender_scenes::random_scene::RandomScene;
use rrender_scenes::stages::Objects;
use rrender_scenes::stages::industrial::{self, SetSize};
use rrender_scenes::tools::ScratchDir;

const VARIATIONS: u32 = 6;
const VIEWS: u32 = 2;
const MIN_VISIBLE: f32 = 0.1;

const FLOORS: &[(&str, f32, f32)] = &[
    ("table", 15.3, 8.0),
    ("room_table", 8.3, 4.7),
    ("shelf", 5.0, 3.5),
    ("bin", 4.1, 3.2),
    ("cell", 145.7, 8.8),
    ("counter", 9.0, 5.5),
    ("line", 104.5, 8.5),
    ("stores", 153.1, 11.9),
    ("machine", 87.1, 8.5),
    ("workbench", 66.3, 7.4),
    ("datacenter", 673.5, 13.9),
];

#[test]
fn every_stage_gives_views_with_visible_objects() {
    let assets = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../third_party");
    let mut library = ObjectLibrary::ycbv(assets.join("ycb"));
    library.entries.extend(ObjectLibrary::gso(assets.join("gso")).entries);
    if library.is_empty() {
        eprintln!("skipping: no objects in {} (run scripts/setup.sh)", assets.display());
        return;
    }
    let Ok(ctx) = Context::headless().map_err(|e| eprintln!("skipping GPU test: {e}")) else { return };
    let mut renderer = Renderer::new(&ctx);
    let mut rng = Rng::new(7);
    let mut scene = Scene::new();
    let objects = library.sample(60, &mut rng);
    let mut random = RandomScene::new(&mut scene, &objects, &assets).unwrap();
    let size = SetSize::default();
    let mut part_scene = Scene::new();
    let mut parts = industrial::object_set(Objects::Parts, size, &mut part_scene, &library, &assets, &mut rng).unwrap();
    let (mut hall_scene, mut hall_rng) = (Scene::new(), rng.clone());
    let mut hall = industrial::object_set(Objects::Datacenter, size, &mut hall_scene, &library, &assets, &mut hall_rng).unwrap();
    let intrinsics = Camera::from_intrinsics(1066.778, 1067.487, 313.4869, 241.8109, 640, 480);
    let out = ScratchDir::new("stage-data").unwrap();
    let settings = RenderSettings::ground_truth();
    let mut report = Vec::new();
    for kind in rrender_scenes::stages::STAGES {
        let (scene, random) = if kind.holds(Objects::Scanned) {
            (&mut scene, &mut random)
        } else if kind.holds(Objects::Datacenter) {
            (&mut hall_scene, &mut hall)
        } else {
            (&mut part_scene, &mut parts)
        };
        let (mut at_rest, mut images, mut no_view, mut visible, mut blank) = (0, 0, 0, 0, 0);
        let (mut fills, mut filled, mut mounts, mut mounted) = (0, 0, 0, 0);
        for v in 0..VARIATIONS {
            random.set_stage(scene, kind.build, &mut rng).unwrap();
            random.randomize(scene, &mut rng).unwrap();
            let objects = random.bop_objects(scene);
            at_rest += objects.len();
            let annotated: HashSet<InstanceId> = objects.into_iter().flat_map(|o| o.instances).collect();
            let stray = (0..scene.instances().len() as u32)
                .map(InstanceId)
                .filter(|&i| scene.instance(i).visible && scene.instance(i).semantic != 0 && !annotated.contains(&i))
                .count();
            assert_eq!(stray, 0, "{}: {stray} visible instances of models not annotated", kind.name);
            fills += random.stage().fills().len();
            filled += random.fill_copies();
            mounts += random.stage().mounts().len();
            mounted += random.mounted().count();
            let mut writer = BopScene::create(out.path(), v).unwrap();
            for _ in 0..VIEWS {
                let Some(camera) = random.sample_camera(&intrinsics, &mut rng) else {
                    no_view += 1;
                    continue;
                };
                random.randomize_view(scene, &camera, &mut rng);
                let objects = random.bop_objects(scene);
                writer.add_image(&mut renderer, scene, &camera, &settings, &objects).unwrap();
                let shown = writer.visible_fractions().iter().filter(|&&f| f >= MIN_VISIBLE).count();
                images += 1;
                visible += shown;
                blank += usize::from(shown == 0);
            }
        }
        assert!(kind.holds(Objects::Scanned) || fills == 0 || filled > 0, "{}: {fills} fills, none filled", kind.name);
        assert!(kind.holds(Objects::Scanned) || mounts == 0 || mounted > 0, "{}: {mounts} mounts, none filled", kind.name);
        let rest = at_rest as f32 / VARIATIONS as f32;
        let shown = visible as f32 / images.max(1) as f32;
        eprintln!(
            "{:12} at rest {rest:5.1}/variation ({:.1} in fills, {:.1} mounted of {:.1} mounts), {shown:5.1} visible/image, {no_view} views not found, {blank} images with none visible",
            kind.name,
            filled as f32 / VARIATIONS as f32,
            mounted as f32 / VARIATIONS as f32,
            mounts as f32 / VARIATIONS as f32
        );
        report.push((kind.name, rest, shown, no_view, blank));
    }
    for (name, rest, shown, no_view, blank) in report {
        let &(_, min_rest, min_shown) = FLOORS.iter().find(|f| f.0 == name).unwrap_or_else(|| panic!("no floors for stage {name}"));
        assert!(no_view == 0, "{name}: {no_view} of {} views not found", VARIATIONS * VIEWS);
        assert!(blank <= 1, "{name}: {blank} images without a visible object");
        assert!(rest >= min_rest, "{name}: {rest:.1} objects at rest per variation, expected at least {min_rest}");
        assert!(shown >= min_shown, "{name}: {shown:.1} visible objects per image, expected at least {min_shown}");
    }
}
