use glam::{Affine3A, Vec2, Vec3};
use rrender::{Camera, InstanceId, Light, ModelId, Scene};
use rrender_model::{Material, Mesh, Rng, Texture};
use rrender_scenes::assets::{ObjectLibrary, assets_dir};
use rrender_scenes::random_scene::RandomScene;
use rrender_scenes::stages::industrial::{self, SetSize};
use rrender_scenes::stages::{Objects, StageKind};
use rrender_scenes::usd::Playback;

pub(crate) const START_SIZE: (u32, u32) = (1280, 720);
const TABLETOP_SEED: u64 = 7;

pub(crate) struct Loaded {
    pub(crate) scene: Scene,
    pub(crate) camera: Camera,
    pub(crate) target: Vec3,
    pub(crate) randomizer: Option<(RandomScene, Rng)>,
    pub(crate) objects: Objects,
    pub(crate) scans: bool,
    pub(crate) playback: Option<Playback>,
}

impl Loaded {
    fn fixed(scene: Scene, camera: Camera, target: Vec3) -> Self {
        Self { scene, camera, target, randomizer: None, objects: Objects::Scanned, scans: false, playback: None }
    }
}

pub(crate) type Error = Box<dyn std::error::Error + Send + Sync>;

pub(crate) const DEFAULT: &str = "sphere_test";
pub(crate) const DATASET: &str = "dataset";

pub(crate) fn names() -> Vec<(&'static str, &'static str)> {
    let mut v: Vec<_> = rrender_scenes::SCENES.iter().map(|s| (s.name, s.description)).collect();
    v.push((DATASET, "Domain-randomized dataset scene (YCB-V + GSO, or industrial parts) on any stage"));
    v
}

pub(crate) fn display_name(name: &str) -> String {
    name.replace('_', " ")
}

pub(crate) fn named(name: &str) -> Result<Loaded, Error> {
    if name == DATASET {
        return random_table();
    }
    let Some(demo) = rrender_scenes::find(name) else {
        let all: Vec<_> = names().into_iter().map(|n| n.0).collect();
        return Err(format!("unknown scene {name:?}; use one of {}", all.join(", ")).into());
    };
    let (scene, camera) = (demo.build)(&assets_dir(), START_SIZE.0, START_SIZE.1)?;
    let target = camera.position() + camera.transform.transform_vector3(Vec3::NEG_Z).normalize() * camera.focus_distance.max(0.1);
    Ok(Loaded::fixed(scene, camera, target))
}

pub(crate) fn fillable(kind: &StageKind, scans: bool) -> bool {
    scans || kind.objects.iter().any(|&o| o != Objects::Scanned)
}

pub(crate) fn random_table() -> Result<Loaded, Error> {
    let seed = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_nanos() as u64);
    let mut rng = Rng::new(seed);
    let mut scene = Scene::new();
    let scans = !ObjectLibrary::discover(assets_dir()).is_empty();
    if !scans {
        eprintln!("no scanned objects (run scripts/setup.sh): showing the stages of industrial parts only");
    }
    let objects = if scans { Objects::Scanned } else { Objects::Parts };
    let table = object_set(&mut scene, objects, &mut rng)?;
    if table.assets.hdris.is_none() || table.assets.textures.is_none() {
        eprintln!("no Poly Haven assets: procedural sky and plain platforms (run scripts/setup.sh)");
    }
    let camera = Camera::look_at(Vec3::new(0.0, 0.9, 1.3), Vec3::ZERO, Vec3::Y, 0.8, START_SIZE.0, START_SIZE.1);
    Ok(Loaded { randomizer: Some((table, rng)), objects, scans, ..Loaded::fixed(scene, camera, Vec3::ZERO) })
}

pub(crate) fn object_set(scene: &mut Scene, objects: Objects, rng: &mut Rng) -> rrender::Result<RandomScene> {
    let assets = assets_dir();
    industrial::object_set(objects, SetSize::default(), scene, &ObjectLibrary::discover(&assets), &assets, rng)
}

pub(crate) fn single_file(path: &str, up: Affine3A, sky: bool) -> Result<Loaded, Error> {
    if rrender_scenes::usd::is_usd(path) {
        let loaded = rrender_scenes::usd::open(path, START_SIZE.0, START_SIZE.1)?;
        for w in loaded.playback.warnings.iter().take(20) {
            eprintln!("warning: {w}");
        }
        return Ok(Loaded { playback: Some(loaded.playback), ..Loaded::fixed(loaded.scene, loaded.camera, loaded.target) });
    }
    let mut scene = Scene::new();
    let cameras = if is_obj(path) {
        let model = scene.add_model(&rrender_model::obj::load(path, up)?)?;
        scene.instantiate(model, Affine3A::IDENTITY, 1, &file_name(path));
        Vec::new()
    } else {
        gltf_scene(&mut scene, path, up)?
    };
    let b = scene.bounds();
    let (center, radius) = if b.is_empty() { (Vec3::ZERO, 1.0) } else { (b.center(), (b.max - b.min).length() * 0.5) };
    let (width, height) = START_SIZE;
    let camera = cameras.first().copied().unwrap_or_else(|| {
        Camera::look_at(center + Vec3::new(0.0, 0.3, 1.0).normalize() * radius * 2.2, center, Vec3::Y, 0.8, width, height)
    });
    if sky {
        scene.set_environment(rrender::demo::default_sky());
    }
    Ok(Loaded::fixed(scene, camera, center))
}

pub(crate) fn obj_table(files: &[String], count: usize, up: Affine3A) -> Result<Loaded, Error> {
    if !files.iter().all(|f| is_obj(f)) {
        return Err("several files or --count: all files must be .obj".into());
    }
    let mut scene = Scene::new();
    let models = rrender_model::obj::load_many(files, up)?;
    let models = models.iter().map(|m| scene.add_model(m)).collect::<rrender::Result<Vec<_>>>()?;
    let (objects, half) = tabletop(&mut scene, &models, count, &mut Rng::new(TABLETOP_SEED));
    for (k, parts) in objects.iter().enumerate() {
        let name = format!("{} #{}", file_name(&files[k % files.len()]), k / files.len() + 1);
        for &p in parts {
            scene.instance_mut(p).name.clone_from(&name);
        }
    }
    let camera = Camera::look_at(Vec3::new(0.0, 1.1, 1.6) * half, Vec3::ZERO, Vec3::Y, 0.8, START_SIZE.0, START_SIZE.1);
    Ok(Loaded::fixed(scene, camera, Vec3::ZERO))
}

fn tabletop(scene: &mut Scene, models: &[ModelId], count: usize, rng: &mut Rng) -> (Vec<Vec<InstanceId>>, f32) {
    let floor = scene.add_mesh(Mesh::plane(40.0, 40.0)).expect("built-in assets are valid");
    let checker = scene.add_texture(Texture::checker(1024, 64, [200, 196, 188], [150, 146, 140])).expect("built-in assets are valid");
    let floor_mat = scene.add_material(Material::plastic(Vec3::ONE, 0.6).base_texture(checker));
    scene.add_instance(floor, floor_mat, Affine3A::IDENTITY);
    scene.set_environment(rrender::demo::default_sky());
    let objects: Vec<Vec<InstanceId>> = (0..count)
        .filter(|_| !models.is_empty())
        .map(|i| {
            let k = i % models.len();
            scene.instantiate(models[k], Affine3A::IDENTITY, k as u32 + 1, "")
        })
        .filter(|parts| !parts.is_empty())
        .collect();
    let half = 0.13 * (count as f32).sqrt() + 0.15;
    rrender_scenes::random::scatter_on_ground(scene, &objects, (Vec2::splat(-half), Vec2::splat(half)), 0.0, 200, rng);
    (objects, half)
}

fn gltf_scene(scene: &mut Scene, path: &str, up: Affine3A) -> Result<Vec<Camera>, Error> {
    use rrender_model::gltf::LightKind;
    let file = rrender_model::gltf::load(path, up)?;
    let model = scene.add_model(&file.model)?;
    for (id, name) in scene.instantiate(model, Affine3A::IDENTITY, 0, "").into_iter().zip(file.names) {
        scene.instance_mut(id).name = name;
    }
    for l in &file.lights {
        let (position, direction, color, intensity) = (l.position, l.direction, l.color, l.intensity);
        scene.add_light(match l.kind {
            LightKind::Directional => Light::Directional { direction, color, irradiance: intensity, angular_radius: 0.0 },
            LightKind::Point => Light::Point { position, color, intensity, radius: 0.0 },
            LightKind::Spot { inner_angle, outer_angle } => {
                Light::Spot { position, direction, color, intensity, inner_angle, outer_angle, radius: 0.0 }
            }
        });
    }
    Ok(file
        .cameras
        .iter()
        .map(|c| {
            let aspect = c.aspect.unwrap_or(16.0 / 9.0);
            Camera { transform: c.pose, ..Camera::perspective(c.yfov, START_SIZE.0, (START_SIZE.0 as f32 / aspect).round() as u32) }
        })
        .collect())
}

fn file_name(path: &str) -> String {
    let path = std::path::Path::new(path);
    let folder = |up: usize| path.ancestors().nth(up).and_then(|p| p.file_name());
    let name = match path.file_name().and_then(|n| n.to_str()) {
        Some("textured.obj") => folder(2),
        Some("model.obj") => folder(1),
        _ => path.file_stem(),
    };
    name.map_or_else(|| path.display().to_string(), |n| n.to_string_lossy().into_owned())
}

fn is_obj(path: &str) -> bool {
    std::path::Path::new(path).extension().is_some_and(|e| e.eq_ignore_ascii_case("obj"))
}
