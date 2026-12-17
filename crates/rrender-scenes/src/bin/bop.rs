use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::time::Instant;

use rrender::{Context, RenderSettings, Renderer, Scene};
use rrender_model::Rng;
use rrender_scenes::assets::{ObjectLibrary, assets_dir};
use rrender_scenes::bop::{self, BopScene};
use rrender_scenes::random::{CameraRandomizer, SensorRandomizer};
use rrender_scenes::random_scene::RandomScene;
use rrender_scenes::stage::{denoised_settings, meter};
use rrender_scenes::stages::{Objects, STAGES, StageKind, find, industrial};
use rrender_scenes::tools::{Args, UsageError};

const USAGE: &str = "cargo bop [scenes] [images] [spp] [out] [stages]
  stages: a mix such as table:0.6,bin:0.4; every stage by default
  the run replaces train_pbr/ and models/ in out
  RRENDER_BOP_MASKS=compact (default): scene_mask.json and label_visib/, which the BOP toolkit does not read
  RRENDER_BOP_MASKS=per_object: mask/ and mask_visib/, one PNG per object, as the BOP toolkit expects
  RRENDER_BOP_SHARD=<n>: the scenes that share one pool of generated models, 1000 by default";
const SCENES_PER_POOL: u32 = 1000;
const PARTS_POOL: industrial::PoolSize = industrial::PoolSize { parts: 400, assemblies: 24, mounts: 4, racks: 4, household: 200 };
const DEFAULT_SPP: u32 = 16;
const NOISE_AT_BASE: f32 = 191.0 / 255.0;
const MAX_SPP_FACTOR: u32 = 8;
const MIN_VISIBLE: f32 = 0.1;
const REPLACED: [&str; 2] = ["train_pbr", "models"];

type Mix = Vec<(&'static StageKind, f32)>;

struct Options {
    scenes: u32,
    images: u32,
    spp: u32,
    out: PathBuf,
    mix: Mix,
    masks: bop::MaskFormat,
    scenes_per_pool: u32,
}

impl Options {
    fn parse() -> Result<Self, UsageError> {
        let mut args = Args::from_env(&[], &[])?;
        let scenes = args.next("scenes", 5)?;
        let images = args.next("images", 10)?;
        let spp = args.next("spp", DEFAULT_SPP)?;
        let out = PathBuf::from(args.next_text().unwrap_or_else(|| "out/bop".into()));
        let mix = match args.next_text() {
            Some(spec) => parse_mix(&spec)?,
            None => STAGES.iter().map(|s| (s, s.share)).collect(),
        };
        args.finish()?;
        let masks = match std::env::var("RRENDER_BOP_MASKS").as_deref() {
            Ok("per_object") => bop::MaskFormat::PerObject,
            Ok("compact") | Err(_) => bop::MaskFormat::Compact,
            Ok(other) => return Err(UsageError(format!("RRENDER_BOP_MASKS={other}: expected compact or per_object"))),
        };
        let scenes_per_pool = match std::env::var("RRENDER_BOP_SHARD") {
            Ok(n) => {
                n.parse::<u32>().ok().filter(|&n| n > 0).ok_or_else(|| UsageError(format!("RRENDER_BOP_SHARD={n}: expected a count")))?
            }
            Err(_) => SCENES_PER_POOL,
        };
        Ok(Self { scenes, images, spp, out, mix, masks, scenes_per_pool })
    }

    fn pool_size(&self, scans: bool) -> industrial::PoolSize {
        let held = |o: Objects| self.mix.iter().any(|m| m.0.holds(o));
        let parts = |n: usize| if held(Objects::Parts) { n } else { 0 };
        industrial::PoolSize {
            parts: parts(PARTS_POOL.parts),
            assemblies: parts(PARTS_POOL.assemblies),
            mounts: parts(PARTS_POOL.mounts),
            racks: if held(Objects::Datacenter) { PARTS_POOL.racks } else { 0 },
            household: if scans && held(Objects::Scanned) { PARTS_POOL.household } else { 0 },
        }
    }
}

fn parse_mix(spec: &str) -> Result<Mix, UsageError> {
    let mix = spec
        .split(',')
        .map(|part| {
            let (name, weight) = part.split_once(':').unwrap_or((part, "1"));
            let kind = find(name.trim()).ok_or_else(|| {
                let names: Vec<_> = STAGES.iter().map(|s| s.name).collect();
                UsageError(format!("unknown stage {name:?}; stages: {}", names.join(", ")))
            })?;
            let weight = weight.trim().parse::<f32>().ok().filter(|w| w.is_finite() && *w >= 0.0);
            Ok((kind, weight.ok_or_else(|| UsageError(format!("bad weight in {part:?}")))?))
        })
        .collect::<Result<Mix, UsageError>>()?;
    let used: Mix = mix.into_iter().filter(|m| m.1 > 0.0).collect();
    if used.is_empty() { Err(UsageError(format!("no stage of {spec:?} has a weight above 0"))) } else { Ok(used) }
}

fn available(objects: Objects, scans: bool) -> bool {
    scans || objects != Objects::Scanned
}

fn fillable(mix: Mix, scans: bool) -> (Mix, Vec<&'static str>) {
    let (kept, dropped): (Mix, Mix) = mix.into_iter().partition(|m| m.0.objects.iter().any(|&o| available(o, scans)));
    (kept, dropped.iter().map(|m| m.0.name).collect())
}

fn pick<'a, T>(items: &'a [T], weight: impl Fn(&T) -> f32, rng: &mut Rng) -> Option<&'a T> {
    let mut left = rng.f32() * items.iter().map(&weight).sum::<f32>();
    let mut weighted = items.iter().filter(|item| weight(item) > 0.0);
    let drawn = weighted.clone().find(|item| {
        left -= weight(item);
        left < 0.0
    });
    drawn.or_else(|| weighted.next_back())
}

fn replace_output(out: &Path) -> std::io::Result<Vec<&'static str>> {
    let old: Vec<&str> = REPLACED.into_iter().filter(|d| out.join(d).exists()).collect();
    for dir in &old {
        std::fs::remove_dir_all(out.join(dir))?;
    }
    Ok(old)
}

fn samples_for(noise: f32, base: u32) -> u32 {
    let k = (noise / NOISE_AT_BASE).powf(2.7).clamp(1.0, MAX_SPP_FACTOR as f32);
    (base as f32 * k).ceil() as u32
}

fn triangles(scene: &Scene) -> u64 {
    scene.meshes().map(|m| m.indices.len() as u64 / 3).sum()
}

fn main() -> ExitCode {
    rrender_scenes::tools::run(USAGE, run)
}

fn run() -> Result<(), Box<dyn std::error::Error>> {
    let mut options = Options::parse()?;
    let assets = assets_dir();
    let library = ObjectLibrary::discover(&assets);
    let scans = !library.is_empty();
    println!("{} scanned objects available in {}", library.len(), assets.display());
    let (mix, unfilled) = fillable(std::mem::take(&mut options.mix), scans);
    if !unfilled.is_empty() {
        eprintln!("no scanned objects (run scripts/setup.sh): leaving out {}", unfilled.join(", "));
    }
    if mix.is_empty() {
        return Err("none of the chosen stages can be filled without scanned objects".into());
    }
    options.mix = mix;
    if !cfg!(feature = "physics") {
        eprintln!("built without the `physics` feature: objects are scattered upright (add --features physics for settled piles)");
    }

    let ctx = Context::headless()?;
    if rrender::timing::enabled() {
        println!("adapter {}, hardware ray tracing {}", ctx.adapter_name(), ctx.hardware_ray_tracing());
    }
    let old = replace_output(&options.out)?;
    if !old.is_empty() {
        println!("replacing {} in {}", old.join(" and "), options.out.display());
    }
    let models = options.out.join("models");
    let cameras = CameraRandomizer::default();
    let mid = 0.5 * (cameras.fov.start + cameras.fov.end);
    let middle_camera = CameraRandomizer { fov: mid..mid, center: 0.0, aspect: 0.0, ..cameras.clone() }.sample(&mut Rng::new(0));
    bop::write_camera(&options.out, &middle_camera)?;

    let attribution = rrender_scenes::objaverse::Index::open(assets.join("objaverse")).ok();
    let mut run = Run { options, renderer: Renderer::new(&ctx), rng: Rng::new(1), tallies: BTreeMap::new() };
    let mut model_infos: BTreeMap<u32, bop::ModelInfo> = BTreeMap::new();
    let pool_size = run.options.pool_size(scans);
    let mut pool: Option<industrial::PartsPool> = None;
    let mut next_part_id = industrial::FIRST_PART_ID;
    let start = Instant::now();
    for s in 0..run.options.scenes {
        if s % run.options.scenes_per_pool == 0 {
            pool = None;
        }
        let weight = |o: &Objects| {
            let held = run.options.mix.iter().filter(|m| m.0.holds(*o)).map(|m| m.1).sum::<f32>();
            if available(*o, scans) { held } else { 0.0 }
        };
        let objects =
            *pick(&[Objects::Scanned, Objects::Parts, Objects::Datacenter], weight, &mut run.rng).expect("a stage that can be filled");
        let set_timer = rrender::timing::span("set");
        let drawn = Instant::now();
        let mut scene = Scene::new();
        let pool = pool.get_or_insert_with(|| {
            let pool = industrial::PartsPool::generate(pool_size, &mut next_part_id, &mut run.rng);
            println!(
                "pool {}: {} procedural models drawn in {:.1} s",
                s / run.options.scenes_per_pool,
                pool.models().count(),
                drawn.elapsed().as_secs_f64()
            );
            pool
        });
        let mut table = pool.object_set(objects, industrial::SetSize::default(), &mut scene, &library, &assets, &mut run.rng)?;
        if s == 0 && (table.assets.hdris.is_none() || table.assets.textures.is_none()) {
            eprintln!("no Poly Haven assets: procedural sky and plain platforms (run scripts/setup.sh)");
        }
        rrender::timing::count("set", triangles(&scene));
        if write_new_models(&models, &table, &scene, &mut model_infos)? {
            let ids: Vec<u32> = model_infos.keys().copied().collect();
            bop::write_models_info(&models, &model_infos.values().cloned().collect::<Vec<_>>())?;
            if let Some(index) = &attribution {
                index.write_attribution(&models, &ids)?;
            }
        }
        drop(set_timer);

        let kinds: Vec<&(&StageKind, f32)> = run.options.mix.iter().filter(|m| m.0.holds(objects)).collect();
        let kind = pick(&kinds, |m| m.1, &mut run.rng).expect("the objects were drawn for a stage").0;
        let at_rest = run.render_scene(s, kind, &mut table, &mut scene)?;
        println!(
            "scene {s}: {at_rest} objects at rest on the {}, {:.2} s/image",
            table.stage().name(),
            start.elapsed().as_secs_f64() / ((s + 1) * run.options.images) as f64
        );
    }
    let options = &run.options;
    println!("{} images in {:.1} s -> {}", options.scenes * options.images, start.elapsed().as_secs_f64(), options.out.display());
    rrender::timing::report(start.elapsed());
    print_tallies(&run.tallies);
    Ok(())
}

fn write_new_models(dir: &Path, table: &RandomScene, scene: &Scene, infos: &mut BTreeMap<u32, bop::ModelInfo>) -> rrender::Result<bool> {
    let new: Vec<_> = table.bop_models(scene).into_iter().filter(|(id, _)| !infos.contains_key(id)).collect();
    if new.is_empty() {
        return Ok(false);
    }
    let write_timer = rrender::timing::span("set.write_models");
    rrender::timing::count("set.write_models", new.len() as u64);
    let (rigid, jointed): (Vec<_>, Vec<_>) = new.iter().partition(|(id, _)| table.links(*id).is_none() && table.assembly(*id).is_none());
    let mut written = bop::write_model_files(dir, scene, &rigid)?;
    written.extend(bop::measure_models(scene, &jointed)?);
    drop(write_timer);
    let _t = rrender::timing::span("set.write_articulation");
    for mut info in written {
        info.symmetry = table.symmetry(info.obj_id).cloned().unwrap_or_default();
        if let (Some(links), Some((_, parts))) = (table.links(info.obj_id), new.iter().find(|m| m.0 == info.obj_id)) {
            if table.assembly(info.obj_id).is_some() {
                bop::write_urdf(dir, info.obj_id, &links.articulation)?;
            } else {
                bop::write_articulation(dir, info.obj_id, scene, parts, links)?;
            }
            info.links = Some(links.articulation.clone());
        }
        info.assembly = table.assembly(info.obj_id).map(|a| (**a).clone());
        infos.insert(info.obj_id, info);
    }
    Ok(true)
}

struct Run {
    options: Options,
    renderer: Renderer,
    rng: Rng,
    tallies: BTreeMap<&'static str, Tally>,
}

impl Run {
    fn render_scene(&mut self, id: u32, kind: &'static StageKind, table: &mut RandomScene, scene: &mut Scene) -> rrender::Result<usize> {
        let Self { options, renderer, rng, tallies } = self;
        let scene_timer = rrender::timing::span("scene");
        let stage_name = format!("stage.{}", kind.name);
        let stage_timer = rrender::timing::span(stage_name.as_str());
        rrender::timing::time("scene.set_stage", || table.set_stage(scene, kind.build, rng))?;
        rrender::timing::time("scene.randomize", || table.randomize(scene, rng))?;
        let at_rest = table.bop_objects(scene).len();
        rrender::timing::count("scene", triangles(scene));
        let tally = tallies.entry(kind.name).or_default();
        tally.scenes += 1;
        tally.at_rest += at_rest as u32;

        let settings = RenderSettings { depth_sensor: Some(SensorRandomizer::default().sample(rng)), ..denoised_settings(options.spp) };
        let intrinsics = CameraRandomizer::default().sample(rng);
        let mut writer = BopScene::create(options.out.join(REPLACED[0]), id)?;
        writer.exact_depth = true;
        writer.masks = options.masks;
        for _ in 0..options.images {
            let _view_timer = rrender::timing::span("view");
            let Some(camera) = table.sample_camera(&intrinsics, rng) else {
                tally.no_view += 1;
                continue;
            };
            table.randomize_view(scene, &camera, rng);
            let objects = table.bop_objects(scene);
            let scope = rrender::timing::scope("meter.");
            let metering = rrender::timing::time("view.meter", || meter(renderer, scene, &camera, table.exposure))?;
            drop(scope);
            writer.exposure = metering.exposure;
            let spp = samples_for(metering.sample_variance.sqrt(), options.spp);
            rrender::timing::count("view", spp as u64);
            rrender::timing::count(&stage_name, spp as u64);
            let view_settings = RenderSettings { samples_per_pixel: spp, ..settings.clone() };
            rrender::timing::time("view.add_image", || writer.add_image(renderer, scene, &camera, &view_settings, &objects))?;
            tally.add(writer.visible_fractions(), spp);
        }
        drop(stage_timer);
        rrender::timing::time("scene.write_json", || writer.finish())?;
        drop(scene_timer);
        Ok(at_rest)
    }
}

#[derive(Default)]
struct Tally {
    scenes: u32,
    images: u32,
    no_view: u32,
    samples: u32,
    at_rest: u32,
    annotated: u32,
    visible: u32,
    blank: u32,
}

impl Tally {
    fn add(&mut self, visible_fractions: &[f32], spp: u32) {
        let visible = visible_fractions.iter().filter(|&&f| f >= MIN_VISIBLE).count() as u32;
        self.images += 1;
        self.samples += spp;
        self.annotated += visible_fractions.len() as u32;
        self.visible += visible;
        self.blank += u32::from(visible == 0);
    }
}

fn print_tallies(tallies: &BTreeMap<&str, Tally>) {
    println!(
        "\nstage        scenes  images  no view  spp/image  at rest/scene  annotated/image  {MIN_VISIBLE}+ visible/image  images with none"
    );
    for (name, t) in tallies {
        let per = |n: u32, d: u32| n as f32 / d.max(1) as f32;
        println!(
            "{name:12} {:6}  {:6}  {:7}  {:9.1}  {:13.1}  {:15.1}  {:20.1}  {:16}",
            t.scenes,
            t.images,
            t.no_view,
            per(t.samples, t.images),
            per(t.at_rest, t.scenes),
            per(t.annotated, t.images),
            per(t.visible, t.images),
            t.blank
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_mix_names_stages_with_weights_and_mistakes_are_errors() {
        let mix = parse_mix("table:0.6, bin:0.4,cell:0").unwrap();
        assert_eq!(mix.iter().map(|m| (m.0.name, m.1)).collect::<Vec<_>>(), [("table", 0.6), ("bin", 0.4)]);
        assert_eq!(parse_mix("shelf").unwrap()[0].1, 1.0);
        for bad in ["cell:0", "table:-1", "table:nan", "table:much", "nowhere", ""] {
            assert!(parse_mix(bad).is_err(), "{bad:?}");
        }
    }

    #[test]
    fn stages_are_left_out_only_when_nothing_can_fill_them() {
        let mix = || parse_mix("table,room_table,cell,datacenter").unwrap();
        let names = |mix: &Mix| mix.iter().map(|m| m.0.name).collect::<Vec<_>>();
        let (kept, dropped) = fillable(mix(), true);
        assert_eq!((names(&kept), dropped.len()), (vec!["table", "room_table", "cell", "datacenter"], 0));
        let (kept, dropped) = fillable(mix(), false);
        assert_eq!((names(&kept), dropped), (vec!["table", "cell", "datacenter"], vec!["room_table"]));
        assert!(fillable(parse_mix("shelf,counter").unwrap(), false).0.is_empty());
    }

    #[test]
    fn picking_never_takes_a_weightless_item() {
        let mut rng = Rng::new(3);
        let weights = [0.0f32, 2.0, 0.0, 1.0, 0.0];
        let mut drawn = [0; 5];
        for _ in 0..3000 {
            let k = *pick(&[0usize, 1, 2, 3, 4], |&k| weights[k], &mut rng).unwrap();
            drawn[k] += 1;
        }
        assert_eq!((drawn[0], drawn[2], drawn[4]), (0, 0, 0));
        assert!(drawn[1] > 1800 && drawn[3] > 800, "{drawn:?}");
        assert!(pick(&[0usize, 1], |_| 0.0, &mut rng).is_none());
        assert!(pick(&[] as &[usize], |_| 1.0, &mut rng).is_none());
    }

    #[test]
    fn a_new_run_replaces_the_split_and_the_models_and_nothing_else() {
        let out = rrender_scenes::tools::ScratchDir::new("bop-replace").unwrap();
        for file in ["train_pbr/000000/scene_gt.json", "models/obj_000001.ply", "notes/mine.txt"] {
            std::fs::create_dir_all(out.path().join(file).parent().unwrap()).unwrap();
            std::fs::write(out.path().join(file), "x").unwrap();
        }
        std::fs::write(out.path().join("camera.json"), "{}").unwrap();
        assert_eq!(replace_output(out.path()).unwrap(), REPLACED);
        assert!(!out.path().join("train_pbr").exists() && !out.path().join("models").exists());
        assert!(out.path().join("notes/mine.txt").exists() && out.path().join("camera.json").exists());
        assert!(replace_output(out.path()).unwrap().is_empty());
    }
}
