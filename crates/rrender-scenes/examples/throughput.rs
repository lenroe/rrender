use std::path::{Path, PathBuf};
use std::time::Instant;

use glam::{Affine3A, Quat, Vec3};
use rrender::{Camera, Context, Environment, HdrImage, Outputs, RenderSettings, Renderer, Scene};
use rrender_model::{Material, Mesh, Rng, obj};
use rrender_scenes::assets::{ObjectLibrary, assets_dir};
use rrender_scenes::bop::{self, BopScene};
use rrender_scenes::random::CameraRandomizer;
use rrender_scenes::random_scene::{Composition, RandomScene};
use rrender_scenes::stages;
use rrender_scenes::tools::{self, Args, UsageError};

const USAGE: &str = "throughput render [out]
throughput dataset [scenes] [images] [spp] [bounces] [out]
  render: time one scene of the 21 YCB objects, and write it for scripts/bench_cycles.py
  dataset: time scenes of the same objects, dropped and written as BOP, as scripts/bench_blenderproc.py does";
const HDRI: &str = "polyhaven/hdris";
const TEXTURE_SIZE: u32 = 1024;
const BOUNCES: u32 = 8;
const SIZES: [(u32, u32); 2] = [(640, 480), (1920, 1080)];
const SAMPLES: [u32; 2] = [64, 1024];
const ROUNDS: u32 = 5;
const VFOV: f32 = 0.7;
const EYE: Vec3 = Vec3::new(0.35, 0.75, 1.0);
const TARGET: Vec3 = Vec3::new(0.0, 0.05, 0.0);
const LAMP: (Vec3, f32, f32) = (Vec3::new(-0.6, 1.6, 0.5), 0.5, 12.0);

fn main() -> std::process::ExitCode {
    tools::run(USAGE, run)
}

fn run() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = Args::from_env(&[], &[])?;
    let mode = args.next_text().unwrap_or_default();
    let library = ObjectLibrary::ycbv(assets_dir().join("ycb"));
    let ctx = Context::headless()?;
    println!("{}, hardware ray tracing {}, {} objects", ctx.adapter_name(), ctx.hardware_ray_tracing(), library.len());
    match mode.as_str() {
        "render" => {
            let out = PathBuf::from(args.next_text().unwrap_or_else(|| "out/throughput".into()));
            args.finish()?;
            render(&ctx, &library, &out)
        }
        "dataset" => {
            let (scenes, images) = (args.next("scenes", 8)?, args.next("images", 25)?);
            let (spp, bounces) = (args.next("spp", 50)?, args.next("bounces", 3)?);
            let out = PathBuf::from(args.next_text().unwrap_or_else(|| "out/throughput_bop".into()));
            args.finish()?;
            dataset(&ctx, &library, scenes, images, &RenderSettings::final_quality().spp(spp).bounces(bounces), &out)
        }
        other => Err(UsageError(format!("unknown mode {other:?}")).into()),
    }
}

fn pile(scene: &mut Scene, library: &ObjectLibrary) -> rrender::Result<RandomScene> {
    let mut pile = RandomScene::new(scene, &library.entries, assets_dir())?;
    let count = library.len() as u32;
    pile.composition = Composition { single_model_probability: 0.0, models: count..count + 1 };
    (pile.at_rest, pile.sparse_probability, pile.foreground.probability) = (count..count + 1, 0.0, 0.0);
    Ok(pile)
}

fn render(ctx: &Context, library: &ObjectLibrary, out: &Path) -> Result<(), Box<dyn std::error::Error>> {
    std::fs::create_dir_all(out)?;
    let mut dropped = Scene::new();
    let mut pile = pile(&mut dropped, library)?;
    pile.randomize(&mut dropped, &mut Rng::new(1))?;
    let poses: Vec<(u32, Affine3A)> =
        pile.bop_objects(&dropped).iter().map(|o| (o.obj_id, dropped.instance(o.instances[0]).transform * o.frame)).collect();

    let mut scene = Scene::new();
    let z_up = Affine3A::from_rotation_x(-std::f32::consts::FRAC_PI_2);
    let mut objects = Vec::new();
    for &(id, pose) in &poses {
        let entry = library.entries.iter().find(|e| e.obj_id == id).ok_or("a dropped object is not in the library")?;
        let model = obj::load_many_with(&[&entry.path], z_up, Some(TEXTURE_SIZE), None)?.remove(0);
        let model = scene.add_model(&model)?;
        for part in scene.instantiate(model, pose, id, &entry.name) {
            let material = scene.material_mut(scene.instance(part).material);
            (material.roughness, material.ior, material.metallic) = (0.5, 1.5, 0.0);
        }
        let pose = (pose * z_up).to_cols_array();
        objects.push(serde_json::json!({ "obj": std::fs::canonicalize(&entry.path)?, "pose": pose.to_vec() }));
    }
    let floor = scene.add_mesh(Mesh::plane(6.0, 1.0))?;
    let grey = scene.add_material(Material { roughness: 0.5, ..Material::diffuse(Vec3::splat(0.4)) });
    scene.material_mut(grey).ior = 1.5;
    scene.add_instance(floor, grey, Affine3A::IDENTITY);
    let (at, size, radiance) = LAMP;
    let panel = scene.add_mesh(Mesh::plane(size, 1.0))?;
    let glow = scene.add_material(Material::emissive(Vec3::ONE, radiance));
    scene.add_instance(panel, glow, Affine3A::from_rotation_translation(Quat::from_rotation_x(std::f32::consts::PI), at));
    let mut skies: Vec<PathBuf> = std::fs::read_dir(assets_dir().join(HDRI))?.map(|f| f.map(|f| f.path())).collect::<Result<_, _>>()?;
    skies.sort();
    let sky = skies.first().ok_or("no HDRI in third_party/polyhaven")?;
    scene.set_environment(Environment::Hdri { image: HdrImage::load(sky)?.into(), intensity: 1.0, rotation: 0.0 });

    let description = serde_json::json!({
        "objects": objects, "sky": std::fs::canonicalize(sky)?, "eye": EYE.to_array(), "target": TARGET.to_array(), "vfov": VFOV,
        "bounces": BOUNCES, "texture_size": TEXTURE_SIZE, "lamp": { "at": at.to_array(), "size": size, "radiance": radiance },
        "sizes": SIZES, "samples": SAMPLES, "rounds": ROUNDS,
    });
    std::fs::write(out.join("scene.json"), serde_json::to_string_pretty(&description)?)?;

    let mut renderer = Renderer::new(ctx);
    for (width, height) in SIZES {
        let camera = Camera::look_at(EYE, TARGET, Vec3::Y, VFOV, width, height);
        for spp in SAMPLES {
            let settings = RenderSettings::final_quality().spp(spp).bounces(BOUNCES).outputs(Outputs::COLOR);
            renderer.render(&scene, &camera, &settings)?;
            let mut times = Vec::new();
            for seed in 1..=ROUNDS {
                let start = Instant::now();
                let frame = renderer.render(&scene, &camera, &settings.clone().seed(seed))?;
                times.push(start.elapsed().as_secs_f64());
                if seed <= 2 {
                    let rgb: Vec<u8> = frame.color.iter().flat_map(|c| c[..3].iter().flat_map(|v| v.to_le_bytes())).collect();
                    std::fs::write(out.join(format!("rrender_{width}_{spp}_{seed}.f32")), rgb)?;
                }
            }
            times.sort_by(f64::total_cmp);
            println!("RESULT rrender {width} {height} {spp} {:.6}", times[times.len() / 2]);
        }
    }
    Ok(())
}

fn dataset(
    ctx: &Context,
    library: &ObjectLibrary,
    scenes: u32,
    images: u32,
    settings: &RenderSettings,
    out: &Path,
) -> Result<(), Box<dyn std::error::Error>> {
    let settings = RenderSettings { denoise: cfg!(feature = "oidn"), ..settings.clone() };
    let start = Instant::now();
    let mut scene = Scene::new();
    let mut pile = pile(&mut scene, library)?;
    let (mut renderer, mut rng) = (Renderer::new(ctx), Rng::new(1));
    pile.set_stage(&mut scene, stages::find("table").ok_or("no table stage")?.build, &mut rng)?;
    println!("RESULT load {:.3}", start.elapsed().as_secs_f64());
    let camera = CameraRandomizer { fov: 60.0..60.001, center: 0.0, aspect: 0.0, ..Default::default() }.sample(&mut rng);
    for s in 0..scenes {
        let build = Instant::now();
        pile.randomize(&mut scene, &mut rng)?;
        let build = build.elapsed().as_secs_f64();
        let shoot = Instant::now();
        let mut writer = BopScene::create(out.join("train_pbr"), s)?;
        (writer.masks, writer.exposure) = (bop::MaskFormat::PerObject, pile.exposure.unwrap_or(1.0));
        let objects = pile.bop_objects(&scene);
        for seed in 0..images {
            let view = pile.sample_camera(&camera, &mut rng).ok_or("no free view of the pile")?;
            writer.add_image(&mut renderer, &mut scene, &view, &settings.clone().seed(seed), &objects)?;
        }
        writer.finish()?;
        let shoot = shoot.elapsed().as_secs_f64();
        println!("RESULT scene {s} build {build:.3} images {shoot:.3} count {images} objects {}", objects.len());
    }
    rrender::timing::report(start.elapsed());
    Ok(())
}
