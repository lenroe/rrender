use std::f32::consts::TAU;
use std::process::ExitCode;
use std::sync::Arc;
use std::time::Instant;

use glam::{Affine3A, Vec3};
use rrender::scene::{Environment, HdrImage, Light};
use rrender::{Camera, Context, InstanceId, ModelId, RenderSettings, Renderer, Scene};
use rrender_industrial::{FAMILIES, Part, assemblies};
use rrender_model::{Aabb, Material, Mesh, Model, Rng};
use rrender_scenes::assets::{HdriLibrary, assets_dir};
use rrender_scenes::stage::{denoised_settings, metered_exposure};
use rrender_scenes::tools::{Args, Canvas, Source, TileGrid, UsageError, fnv1a, framed, part_poses, posed_bounds, size_text};

const USAGE: &str = "cargo sheet <kind|family|parts|assemblies|all|list> [--review] [--tiles n] [--variant first] [--out path] [--spp n] [--px n] [--drop n]";
const LABEL_SCALE: u32 = 2;
const HEADER: u32 = 9 * LABEL_SCALE;
const REVIEW_VFOV: f32 = 0.3;
const REVIEW_MARGIN: f32 = 1.12;
const REVIEW_VIEWS: [(&str, Vec3, Vec3); 4] = [
    ("ISO", Vec3::new(0.6, 0.53, 0.6), Vec3::Y),
    ("FRONT +Z", Vec3::Z, Vec3::Y),
    ("SIDE +X", Vec3::X, Vec3::Y),
    ("TOP +Y", Vec3::Y, Vec3::NEG_Z),
];

fn main() -> ExitCode {
    rrender_scenes::tools::run(USAGE, run)
}

fn run() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = Args::from_env(&["tiles", "variant", "out", "spp", "px", "drop"], &["review"])?;
    let target = args.next_text().unwrap_or_else(|| "list".into());
    args.finish()?;
    if target == "list" {
        print_kinds();
        return Ok(());
    }
    let sources = Source::resolve(&target).filter(|sources| !sources.is_empty());
    let sources = sources.ok_or_else(|| UsageError(format!("{target}: no such kind; `cargo sheet list` lists them")))?;
    let review = args.has("review");
    let px: u32 = positive(args.get("px", 320)?, "--px")?;
    let out = args.text("out").map_or_else(|| format!("out/sheet/{target}.png"), str::to_string);
    let drop: Option<usize> = args.optional("drop")?;
    if review && drop.is_some() {
        return Err(UsageError("--drop does not apply to --review".into()).into());
    }
    let tiles = positive(args.get("tiles", if review { 4 } else { 16 })?, "--tiles")?;
    let sheet = Sheet { sources, tiles, first: args.get("variant", 0)?, out };
    let settings = denoised_settings(positive(args.get("spp", 64)?, "--spp")?);
    let ctx = if review { Context::headless_with(false)? } else { Context::headless()? };
    let renderer = Renderer::new(&ctx);
    if review {
        sheet.review(&mut Review { renderer, settings, light: Arc::new(studio_light()), px })?;
    } else {
        let hdris = HdriLibrary::open(assets_dir().join("polyhaven/hdris")).ok();
        sheet.sheet(&mut Studio { renderer, settings, hdris, px }, drop)?;
    }
    println!("-> {}", sheet.out);
    Ok(())
}

fn positive(n: u32, what: &str) -> Result<u32, UsageError> {
    if n > 0 { Ok(n) } else { Err(UsageError(format!("{what} must be at least 1"))) }
}

struct Sheet {
    sources: Vec<Source>,
    tiles: u32,
    first: u64,
    out: String,
}

impl Sheet {
    fn pick(&self, tile: u32) -> (Source, u64) {
        let n = self.sources.len() as u32;
        (self.sources[(tile % n) as usize], self.first + (tile / n) as u64)
    }

    fn build(&self, tile: u32, make: fn(&Source, u64) -> Part) -> (Source, u64, Part, f64) {
        let (source, variant) = self.pick(tile);
        let start = Instant::now();
        let part = make(&source, variant);
        (source, variant, part, start.elapsed().as_secs_f64() * 1000.0)
    }

    fn sheet(&self, studio: &mut Studio, drop: Option<usize>) -> Result<(), Box<dyn std::error::Error>> {
        let mut grid = TileGrid::square(self.tiles, (studio.px, studio.px));
        for t in 0..self.tiles {
            let (source, variant, part, made) = self.build(t, Source::mixed);
            let mut rng = view_stream(source.name(), variant);
            let (rgba, joints) = studio.tile(&part, drop, &mut rng)?;
            grid.paste(t, &rgba);
            let (x, y) = grid.corner(t);
            grid.canvas.label(x, y, LABEL_SCALE, &format!("{} #{variant}", source.name()));
            describe(source, variant, &part, made, &joints);
        }
        grid.canvas.save(&self.out)?;
        Ok(())
    }

    fn review(&self, review: &mut Review) -> Result<(), Box<dyn std::error::Error>> {
        let row = review.px + HEADER;
        let mut canvas = Canvas::new(REVIEW_VIEWS.len() as u32 * review.px, self.tiles * row, 255);
        for t in 0..self.tiles {
            let (source, variant, part, made) = self.build(t, Source::complete);
            let mut rng = view_stream(source.name(), variant);
            let (views, joints) = review.row(&part, &mut rng)?;
            let y = t * row;
            canvas.label(
                0,
                y,
                LABEL_SCALE,
                &format!("{} #{variant}  {}  {} tris  {}", source.name(), size_text(&part), part.triangle_count(), part.name),
            );
            for (k, (rgba, (name, ..))) in views.iter().zip(REVIEW_VIEWS).enumerate() {
                let x = k as u32 * review.px;
                canvas.paste(x, y + HEADER, review.px, rgba);
                canvas.label(x, y + HEADER, LABEL_SCALE, name);
            }
            describe(source, variant, &part, made, &joints);
        }
        canvas.save(&self.out)?;
        Ok(())
    }
}

fn describe(source: Source, variant: u64, part: &Part, made: f64, joints: &str) {
    println!(
        "{:22} #{variant:<3} {:60} {:8} tris {made:6.1} ms, {}{joints}",
        source.name(),
        part.name,
        part.triangle_count(),
        size_text(part)
    );
}

fn view_stream(name: &str, variant: u64) -> Rng {
    Rng::new(fnv1a(name.bytes()) ^ variant.wrapping_mul(7919))
}

fn print_kinds() {
    for (family, kinds) in FAMILIES {
        println!("{family}:");
        for k in *kinds {
            println!("  {:24} {}", k.name, k.description);
        }
    }
    for (family, kinds) in assemblies::ASSEMBLIES {
        println!("{family} (assemblies):");
        for k in *kinds {
            println!("  {:24} {}", k.name, k.description);
        }
    }
}

struct Posed {
    scene: Scene,
    built: Model,
    model: ModelId,
    parts: Vec<InstanceId>,
    bounds: Aabb,
    joints: String,
}

fn pose(part: &Part, rng: &mut Rng) -> rrender::Result<Posed> {
    let mut scene = Scene::new();
    let built = part.to_model();
    let model = scene.add_model(&built)?;
    let links = built.links();
    let q = links.as_ref().map_or_else(Vec::new, |l| l.articulation.sample(rng));
    let parts = scene.instantiate(model, Affine3A::IDENTITY, 1, part.kind);
    let posed = part_poses(links.as_ref(), &q, parts.len());
    let b = posed_bounds(&scene, &parts, &posed);
    let lift = Vec3::new(-b.center().x, -b.min.y, -b.center().z);
    for (&p, &t) in parts.iter().zip(&posed) {
        scene.instance_mut(p).transform = Affine3A::from_translation(lift) * t;
    }
    let joints = links.map_or_else(String::new, |l| {
        let v: Vec<String> = l.articulation.joints.iter().zip(&q).map(|(j, v)| format!("{} {v:.2}", j.name)).collect();
        format!(", joints: {}", v.join(", "))
    });
    Ok(Posed { scene, built, model, parts, bounds: Aabb { min: b.min + lift, max: b.max + lift }, joints })
}

fn add_floor(scene: &mut Scene, gray: f32) -> rrender::Result<()> {
    let floor = scene.add_mesh(Mesh::plane(40.0, 40.0))?;
    let material = scene.add_material(Material::plastic(Vec3::splat(gray), 0.6));
    scene.add_instance(floor, material, Affine3A::IDENTITY);
    Ok(())
}

struct Review {
    renderer: Renderer,
    settings: RenderSettings,
    light: Arc<HdrImage>,
    px: u32,
}

impl Review {
    fn row(&mut self, part: &Part, rng: &mut Rng) -> rrender::Result<(Vec<Vec<u8>>, String)> {
        let Posed { mut scene, bounds, joints, .. } = pose(part, rng)?;
        add_floor(&mut scene, 0.4)?;
        scene.set_environment(Environment::Hdri { image: self.light.clone(), intensity: 1.0, rotation: 0.0 });
        let mut views = Vec::with_capacity(REVIEW_VIEWS.len());
        for (_, direction, up) in REVIEW_VIEWS {
            let camera = framed(bounds, direction.normalize(), up, REVIEW_VFOV, (self.px, self.px), REVIEW_MARGIN);
            views.push(self.renderer.render(&scene, &camera, &self.settings)?.color_rgba8(1.0));
        }
        Ok((views, joints))
    }
}

fn studio_light() -> HdrImage {
    let (width, height) = (256u32, 128u32);
    let mut data = Vec::with_capacity((width * height) as usize);
    let in_box = |u: f32, v: f32, b: [f32; 4]| u >= b[0] && u < b[1] && v >= b[2] && v < b[3];
    for y in 0..height {
        for x in 0..width {
            let (u, v) = ((x as f32 + 0.5) / width as f32, (y as f32 + 0.5) / height as f32);
            let ambient = if v < 0.5 { 0.42 - 0.24 * (2.0 * v) } else { 0.06 };
            let radiance = if in_box(u, v, [0.08, 0.26, 0.12, 0.38]) {
                3.6
            } else if in_box(u, v, [0.58, 0.68, 0.18, 0.42]) {
                1.6
            } else {
                ambient
            };
            data.push(Vec3::splat(radiance));
        }
    }
    HdrImage { width, height, data }
}

struct Studio {
    renderer: Renderer,
    settings: RenderSettings,
    hdris: Option<HdriLibrary>,
    px: u32,
}

impl Studio {
    fn tile(&mut self, part: &Part, drop: Option<usize>, rng: &mut Rng) -> Result<(Vec<u8>, String), Box<dyn std::error::Error>> {
        let Posed { mut scene, built, model, parts, bounds, joints } = pose(part, rng)?;
        let b = match drop {
            Some(n) => drop_copies(&mut scene, part, &built, model, &parts, n, rng)?,
            None => bounds,
        };
        let camera = self.set_up(&mut scene, b, rng)?;
        let exposure = metered_exposure(&mut self.renderer, &scene, &camera)?;
        let rgba = self.renderer.render(&scene, &camera, &self.settings)?.color_rgba8(exposure);
        Ok((rgba, joints))
    }

    fn set_up(&mut self, scene: &mut Scene, b: Aabb, rng: &mut Rng) -> rrender::Result<Camera> {
        add_floor(scene, rng.range(&(0.25..0.6)))?;
        match self.hdris.as_mut() {
            Some(lib) => {
                lib.apply(scene, &(2.0..6.0), rng)?;
            }
            None => scene.set_environment(Environment::Color(Vec3::new(0.55, 0.6, 0.7))),
        }
        let center = Vec3::new(0.0, 0.5 * (b.max.y - b.min.y), 0.0);
        let radius = 0.5 * (b.max - b.min).length();
        let azimuth = rng.f32() * TAU;
        let elevation = rng.range(&(0.25..0.9));
        let dir = Vec3::new(azimuth.cos() * elevation.cos(), elevation.sin(), azimuth.sin() * elevation.cos());
        let key = Vec3::new((azimuth + 1.2).cos(), 1.3, (azimuth + 1.2).sin()) * radius * 6.0 + center;
        scene.add_light(Light::Point { position: key, color: Vec3::ONE, intensity: 4.0 * (radius * 6.0).powi(2), radius: radius * 1.5 });
        let vfov: f32 = 0.5;
        let distance = radius / (0.5 * vfov).sin() * 1.15;
        Ok(Camera::look_at(center + dir * distance, center, Vec3::Y, vfov, self.px, self.px))
    }
}

#[cfg(feature = "physics")]
fn drop_copies(
    scene: &mut Scene,
    part: &Part,
    built: &Model,
    model: ModelId,
    first: &[InstanceId],
    n: usize,
    rng: &mut Rng,
) -> rrender::Result<Aabb> {
    use rrender_scenes::physics::{DropObject, Physics};

    let links = built.links().map(Arc::new);
    let mut objects = vec![first.to_vec()];
    for k in 1..n {
        objects.push(scene.instantiate(model, Affine3A::IDENTITY, 1 + k as u32, part.kind));
    }
    let mut physics = Physics::new(None);
    physics.set_linked_hulls(&objects, &part.hulls, links.as_deref())?;
    let drops: Vec<DropObject> = objects
        .iter()
        .map(|parts| DropObject { parts: parts.clone(), links: links.as_ref().map(|l| (l.clone(), l.articulation.sample(rng))) })
        .collect();
    let half = 0.5 * part.size() * (n as f32).sqrt().max(1.0) * 0.8;
    let site = rrender_scenes::stage::Support::flat((glam::Vec2::splat(-half), glam::Vec2::splat(half)), 0.0);
    physics.start_drop_linked(scene, &drops, &site, rng)?.finish(scene);
    let b = objects.iter().flatten().filter(|&&p| scene.instance(p).visible).fold(Aabb::EMPTY, |b, &p| b.union(scene.world_bounds(p)));
    let shift = Vec3::new(b.center().x, 0.0, b.center().z);
    for &p in objects.iter().flatten() {
        let inst = scene.instance_mut(p);
        inst.transform = Affine3A::from_translation(-shift) * inst.transform;
    }
    Ok(Aabb { min: b.min - shift, max: b.max - shift })
}

#[cfg(not(feature = "physics"))]
fn drop_copies(_: &mut Scene, _: &Part, _: &Model, _: ModelId, _: &[InstanceId], _: usize, _: &mut Rng) -> rrender::Result<Aabb> {
    Err(rrender::Error::InvalidInput("--drop needs the physics feature".into()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn view_streams_depend_only_on_kind_and_variant() {
        assert_eq!(view_stream("fork", 3).next_u64(), view_stream("fork", 3).next_u64());
        assert_ne!(view_stream("fork", 3).next_u64(), view_stream("fork", 4).next_u64());
        assert_ne!(view_stream("fork", 3).next_u64(), view_stream("spoon", 3).next_u64());
    }
}
