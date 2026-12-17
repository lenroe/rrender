mod page;

use std::f32::consts::{FRAC_PI_2, TAU};
use std::path::{Path, PathBuf};
use std::process::ExitCode;

use glam::{Affine3A, Quat, Vec3};
use rrender::scene::{Environment, Light};
use rrender::{Camera, Context, InstanceId, RenderSettings, Renderer, Scene};
use rrender_industrial::assembly::Assembly;
use rrender_industrial::{FAMILIES, Kind, Part, assemblies};
use rrender_model::articulation::JointKind;
use rrender_model::{Aabb, Material, Mesh, Rng};
use rrender_scenes::assets::{HdriLibrary, assets_dir};
use rrender_scenes::stage::{denoised_settings, metered_exposure};
use rrender_scenes::tools::{Args, Canvas, Source, UsageError, fnv1a, framed, part_poses, posed_bounds, save_rgba};

const HERO: (u32, u32) = (1800, 1100);
const ASSEMBLY_HERO: (u32, u32) = (1440, 880);
const TILE: u32 = 360;
const STRIP: u32 = 3;
const ASSEMBLY_TILE: u32 = 400;

const USAGE: &str = "cargo catalog [render [out] [spp] [seed] [only]]
       cargo catalog html [out] [seed]
  only: a family, a kind, parts or assemblies";

fn main() -> ExitCode {
    rrender_scenes::tools::run(USAGE, run)
}

fn run() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = Args::from_env(&[], &[])?;
    let mode = args.next_text().unwrap_or_else(|| "render".into());
    match mode.as_str() {
        "render" => {
            let out = PathBuf::from(args.next_text().unwrap_or_else(|| "out/catalog".into()));
            let spp: u32 = args.next("spp", 256)?;
            let seed: u64 = args.next("seed", 1)?;
            let only = args.next_text();
            args.finish()?;
            render(&out, spp, seed, only.as_deref())
        }
        "html" => {
            let out = PathBuf::from(args.next_text().unwrap_or_else(|| "out/catalog".into()));
            let seed: u64 = args.next("seed", 1)?;
            args.finish()?;
            for family in families() {
                if out.join(format!("{}.jpg", family.name)).exists() {
                    let cards: Vec<page::Card> = family.kinds.iter().map(|k| page::Card::new(*k, &Drawn::new(*k, seed))).collect();
                    page::write_family(&out, &family, &cards)?;
                }
            }
            page::write_index(&out)?;
            println!("-> {}", out.join("index.html").display());
            Ok(())
        }
        other => Err(UsageError(format!("unknown mode {other:?}: render or html")).into()),
    }
}

fn joints_of(kind: &Kind) -> (Vec<(String, &'static str)>, f32) {
    const SEEDS: u64 = 24;
    let mut joints: Vec<(String, &'static str)> = Vec::new();
    let mut articulated = 0;
    for seed in 0..SEEDS {
        let part = kind.generate(&mut Rng::new(seed * 7919 + 13));
        if !part.articulation.is_rigid() {
            articulated += 1;
        }
        for j in &part.articulation.joints {
            let entry = (joint_name(&j.name), joint_kind(j));
            if !joints.contains(&entry) {
                joints.push(entry);
            }
        }
    }
    (joints, articulated as f32 / SEEDS as f32)
}

fn joint_kind(j: &rrender_model::articulation::Joint) -> &'static str {
    match j.kind {
        _ if j.mimic.is_some() => "coupled",
        _ if j.continuous() => "continuous",
        JointKind::Revolute => "revolute",
        JointKind::Prismatic => "prismatic",
        JointKind::Screw { .. } => "screw",
    }
}

fn joint_name(name: &str) -> String {
    name.trim_end_matches(|c: char| c.is_ascii_digit()).trim_end_matches('_').to_string()
}

fn joint_text(joints: &[(String, &str)], share: f32) -> String {
    if joints.is_empty() {
        return "rigid".into();
    }
    let list: Vec<String> = joints.iter().map(|(n, k)| format!("{n} ({k})")).collect();
    let some = if share < 0.99 { format!(" — in {:.0}% of variants", share * 100.0) } else { String::new() };
    format!("{}{some}", list.join(", "))
}

struct Family {
    name: &'static str,
    kinds: Vec<Source>,
}

impl Family {
    fn is_assembly(&self) -> bool {
        self.kinds.first().is_some_and(Source::is_assembly)
    }
}

fn families() -> Vec<Family> {
    FAMILIES
        .iter()
        .map(|(f, kinds)| Family { name: f, kinds: kinds.iter().map(Source::Part).collect() })
        .chain(assemblies::ASSEMBLIES.iter().map(|(f, kinds)| Family { name: f, kinds: kinds.iter().map(Source::Assembly).collect() }))
        .filter(|f| !f.kinds.is_empty())
        .collect()
}

fn variant_rng(seed: u64, name: &str, t: u32) -> Rng {
    Rng::new(fnv1a(name.bytes()) ^ seed.wrapping_mul(0x9e37_79b9_7f4a_7c15) ^ (u64::from(t) << 48))
}

enum Drawn {
    Part(Vec<Part>),
    Assembly { a: Box<Assembly>, partial: Vec<bool>, other: Box<Part> },
}

impl Drawn {
    fn new(item: Source, seed: u64) -> Self {
        match item {
            Source::Part(k) => Drawn::Part((0..STRIP).map(|t| k.generate(&mut variant_rng(seed, k.name, t))).collect()),
            Source::Assembly(k) => {
                let mut rng = variant_rng(seed, k.name, 0);
                let a = k.generate(&mut rng);
                let partial = a.partial(&mut rng);
                Drawn::Assembly { a: Box::new(a), partial, other: Box::new(item.generate(&mut variant_rng(seed, k.name, 1))) }
            }
        }
    }
}

struct Placed {
    instances: Vec<InstanceId>,
    local: Vec<Affine3A>,
    bounds: Aabb,
}

fn place(scene: &mut Scene, part: &Part, upright: bool, rng: &mut Rng) -> rrender::Result<Placed> {
    let model = part.to_model();
    let id = scene.add_model(&model)?;
    let instances = scene.instantiate(id, Affine3A::IDENTITY, 1, part.kind);
    let links = model.links();
    let q = links.as_ref().map_or_else(Vec::new, |l| l.articulation.sample(rng));
    let posed = part_poses(links.as_ref(), &q, instances.len());
    let b = posed_bounds(scene, &instances, &posed);
    let size = b.max - b.min;
    let lie = if !upright && size.y > 1.4 * size.x.max(size.z) { Affine3A::from_rotation_z(FRAC_PI_2) } else { Affine3A::IDENTITY };
    let turn = Affine3A::from_rotation_y(rng.range(&(-0.35..0.35))) * lie;
    let local: Vec<Affine3A> = posed.iter().map(|t| turn * *t).collect();
    let bounds = posed_bounds(scene, &instances, &local);
    Ok(Placed { local, instances, bounds })
}

fn pick(kind: &Source, target: f32, rng: &mut Rng) -> Part {
    let draws = if kind.is_assembly() { 2 } else { 6 };
    (0..draws)
        .map(|_| kind.generate(rng))
        .min_by(|a, b| (a.size().ln() - target.ln()).abs().total_cmp(&(b.size().ln() - target.ln()).abs()))
        .expect("at least two drawn")
}

fn backdrop(scene: &mut Scene, hdris: &mut Option<HdriLibrary>, center: Vec3, radius: f32, rng: &mut Rng) -> rrender::Result<()> {
    let floor = scene.add_mesh(Mesh::plane(400.0 * radius.max(0.05), 40.0))?;
    let floor_m = scene.add_material(Material::plastic(Vec3::splat(0.42), 0.55));
    scene.add_instance(floor, floor_m, Affine3A::IDENTITY);
    match hdris.as_mut() {
        Some(lib) => {
            lib.apply(scene, &(3.0..5.0), rng)?;
        }
        None => scene.set_environment(Environment::Color(Vec3::new(0.55, 0.6, 0.7))),
    }
    let d = radius * 4.0;
    let a = rng.f32() * TAU;
    for (angle, height, power, size) in [(a, 1.4, 6.0, 0.9), (a + 2.4, 0.9, 1.5, 1.4)] {
        let position = center + Vec3::new(angle.cos() * d, height * d, angle.sin() * d);
        scene.add_light(Light::Point { position, color: Vec3::ONE, intensity: power * d * d, radius: radius * size });
    }
    Ok(())
}

fn view_dir(azimuth: f32, elevation: f32) -> Vec3 {
    Quat::from_rotation_y(azimuth) * Vec3::new(0.0, elevation.sin(), elevation.cos())
}

fn tile_camera(bounds: Aabb, size: u32, elevation: std::ops::Range<f32>, azimuth: Option<f32>, rng: &mut Rng) -> Camera {
    let azimuth = azimuth.unwrap_or_else(|| rng.range(&(0.3..1.3)) + if rng.chance(0.5) { 0.0 } else { std::f32::consts::PI });
    framed(bounds, view_dir(azimuth, rng.range(&elevation)), Vec3::Y, 0.5, (size, size), 1.08)
}

struct Studio {
    renderer: Renderer,
    hero: RenderSettings,
    tile: RenderSettings,
    hdris: Option<HdriLibrary>,
}

impl Studio {
    fn tile(&mut self, part: &Part, upright: bool, size: u32, rng: &mut Rng) -> rrender::Result<Vec<u8>> {
        let mut scene = Scene::new();
        let p = place(&mut scene, part, upright, rng)?;
        let lift = Affine3A::from_translation(Vec3::new(-p.bounds.center().x, -p.bounds.min.y, -p.bounds.center().z));
        for (&inst, &l) in p.instances.iter().zip(&p.local) {
            scene.instance_mut(inst).transform = lift * l;
        }
        let bounds = p.bounds.transform(&lift);
        backdrop(&mut scene, &mut self.hdris, bounds.center(), 0.5 * (bounds.max - bounds.min).length(), rng)?;
        let camera = tile_camera(bounds, size, 0.35..0.75, None, rng);
        let exposure = metered_exposure(&mut self.renderer, &scene, &camera)?;
        Ok(self.renderer.render(&scene, &camera, &self.tile)?.color_rgba8(exposure))
    }

    fn assembly_views(&mut self, a: &Assembly, partial: &[bool], rng: &mut Rng) -> rrender::Result<[Vec<u8>; 3]> {
        let built = a.build(&a.complete());
        let part = &built.part;
        let mut scene = Scene::new();
        let model = scene.add_model(&part.to_model())?;
        let instances = scene.instantiate(model, Affine3A::IDENTITY, 1, part.kind);
        let links = part.articulation.link_transforms(&part.articulation.sample(rng));
        let offsets = a.explode(&built, &links);
        let mut member_of = vec![None; instances.len()];
        for (i, m) in built.members.iter().enumerate() {
            for &p in &m.pieces {
                member_of[p] = Some(i);
            }
        }
        let turn = Affine3A::from_rotation_y(rng.range(&(-0.35..0.35)));
        let pose = |explode: bool| -> Vec<Affine3A> {
            (0..instances.len())
                .map(|p| {
                    let by = match member_of[p] {
                        Some(m) if explode => offsets[m],
                        _ => Vec3::ZERO,
                    };
                    turn * Affine3A::from_translation(by) * links[part.pieces[p].link]
                })
                .collect()
        };
        let (complete, exploded) = (pose(false), pose(true));
        let (b, e) = (posed_bounds(&scene, &instances, &complete), posed_bounds(&scene, &instances, &exploded));
        let lift = |y: f32| Affine3A::from_translation(Vec3::new(-b.center().x, -y, -b.center().z));
        let complete: Vec<Affine3A> = complete.iter().map(|t| lift(b.min.y) * *t).collect();
        let exploded: Vec<Affine3A> = exploded.iter().map(|t| lift(e.min.y.min(b.min.y)) * *t).collect();
        let all = posed_bounds(&scene, &instances, &complete).union(posed_bounds(&scene, &instances, &exploded));
        backdrop(&mut scene, &mut self.hdris, all.center(), 0.5 * (all.max - all.min).length(), rng)?;
        let moves: Vec<Vec3> = offsets.iter().map(|o| turn.transform_vector3(*o)).collect();
        let shown = |azimuth: f32| {
            let dir = view_dir(azimuth, 0.55);
            moves.iter().map(|o| (*o - dir * o.dot(dir)).length() + 0.6 * o.dot(dir)).sum::<f32>()
        };
        let azimuths: Vec<f32> = (0..24).map(|i| i as f32 * TAU / 24.0).collect();
        let best = azimuths.iter().map(|&a| shown(a)).fold(0.0f32, f32::max);
        let good: Vec<f32> = azimuths.iter().copied().filter(|&a| shown(a) >= 0.9 * best).collect();
        let azimuth = rng.choose(&good) + rng.range(&(-0.1..0.1));
        let camera = tile_camera(all, ASSEMBLY_TILE, 0.3..0.55, Some(azimuth), rng);
        let view = |scene: &mut Scene, poses: &[Affine3A], shown: &dyn Fn(Option<usize>) -> bool| {
            for (p, (&inst, &t)) in instances.iter().zip(poses).enumerate() {
                let i = scene.instance_mut(inst);
                i.transform = t;
                i.visible = shown(member_of[p].map(|m| built.members[m].member));
            }
        };
        view(&mut scene, &complete, &|_| true);
        let exposure = metered_exposure(&mut self.renderer, &scene, &camera)?;
        let whole = self.renderer.render(&scene, &camera, &self.tile)?.color_rgba8(exposure);
        view(&mut scene, &exploded, &|m| m.is_some());
        let apart = self.renderer.render(&scene, &camera, &self.tile)?.color_rgba8(exposure);
        view(&mut scene, &complete, &|m| m.is_some_and(|m| partial[m]));
        let some = self.renderer.render(&scene, &camera, &self.tile)?.color_rgba8(exposure);
        Ok([whole, apart, some])
    }
}

fn made_of(a: &Assembly) -> Vec<(&'static str, usize)> {
    let mut kinds: Vec<(&'static str, usize)> = Vec::new();
    for m in &a.members {
        let kind = a.parts[m.part].kind;
        match kinds.iter_mut().find(|(k, _)| *k == kind) {
            Some((_, n)) => *n += 1,
            None => kinds.push((kind, 1)),
        }
    }
    kinds.sort_by_key(|&(_, n)| std::cmp::Reverse(n));
    kinds
}

fn save_strip(path: PathBuf, tiles: &[Vec<u8>], size: u32) -> image::ImageResult<()> {
    let mut canvas = Canvas::new(size * tiles.len() as u32, size, 0);
    for (t, tile) in tiles.iter().enumerate() {
        canvas.paste(t as u32 * size, 0, size, tile);
    }
    canvas.save(path)
}

fn render(out: &Path, spp: u32, seed: u64, only: Option<&str>) -> Result<(), Box<dyn std::error::Error>> {
    std::fs::create_dir_all(out.join("kinds"))?;
    let ctx = Context::headless()?;
    let hero = denoised_settings(spp);
    let mut studio = Studio {
        renderer: Renderer::new(&ctx),
        tile: RenderSettings { samples_per_pixel: (spp / 2).max(16), ..hero.clone() },
        hero,
        hdris: HdriLibrary::open(assets_dir().join("polyhaven/hdris")).ok(),
    };
    let mut rng = Rng::new(seed);
    let kind = only.filter(|o| families().iter().any(|f| f.kinds.iter().any(|k| k.name() == *o)));
    let selected = |f: &Family| match only {
        None => true,
        Some("parts") => !f.is_assembly(),
        Some("assemblies") => f.is_assembly(),
        Some(name) => name == f.name || f.kinds.iter().any(|k| k.name() == name),
    };
    let families: Vec<Family> = families().into_iter().filter(selected).collect();
    if families.is_empty() {
        return Err(format!("no family or kind {only:?}: a family's or kind's name, parts or assemblies").into());
    }
    for family in &families {
        let start = std::time::Instant::now();
        if kind.is_none() {
            render_family(&mut studio, out, family, &mut rng)?;
            let path = out.join(format!("{}.jpg", family.name));
            println!("{}: {} kinds, {:.1} s -> {}", family.name, family.kinds.len(), start.elapsed().as_secs_f64(), path.display());
        }
        let mut cards = Vec::new();
        for &k in &family.kinds {
            let drawn = Drawn::new(k, seed);
            if kind.is_none_or(|name| name == k.name()) {
                render_kind(&mut studio, out, k.name(), &drawn, seed)?;
            }
            cards.push(page::Card::new(k, &drawn));
        }
        println!("{}: kinds done, {:.1} s", family.name, start.elapsed().as_secs_f64());
        if out.join(format!("{}.jpg", family.name)).exists() {
            page::write_family(out, family, &cards)?;
        }
    }
    page::write_index(out)?;
    println!("-> {}", out.join("index.html").display());
    Ok(())
}

fn render_kind(studio: &mut Studio, out: &Path, name: &str, drawn: &Drawn, seed: u64) -> Result<(), Box<dyn std::error::Error>> {
    let rng = &mut variant_rng(seed, name, u32::MAX);
    match drawn {
        Drawn::Part(parts) => {
            let mut tiles = Vec::new();
            for part in parts {
                tiles.push(studio.tile(part, false, TILE, rng)?);
            }
            save_strip(out.join(format!("kinds/{name}.jpg")), &tiles, TILE)?;
        }
        Drawn::Assembly { a, partial, other } => {
            let [whole, apart, some] = studio.assembly_views(a, partial, rng)?;
            let second = studio.tile(other, true, ASSEMBLY_TILE, rng)?;
            save_strip(out.join(format!("kinds/{name}.jpg")), &[whole, apart], ASSEMBLY_TILE)?;
            save_strip(out.join(format!("kinds/{name}-states.jpg")), &[some, second], ASSEMBLY_TILE)?;
        }
    }
    Ok(())
}

fn render_family(studio: &mut Studio, out: &Path, family: &Family, rng: &mut Rng) -> Result<(), Box<dyn std::error::Error>> {
    let kinds = &family.kinds;
    let upright = family.is_assembly();
    let mut sizes: Vec<f32> = kinds.iter().map(|k| k.generate(rng).size()).collect();
    sizes.sort_by(f32::total_cmp);
    let target = sizes[sizes.len() / 2];
    let mut scene = Scene::new();
    let mut placed: Vec<Placed> = Vec::new();
    for k in kinds {
        let part = pick(k, target, rng);
        placed.push(place(&mut scene, &part, upright, rng)?);
    }
    let b = arrange_in_rows(&mut scene, &placed, 0.3 * target);
    let radius = 0.5 * (b.max - b.min).length();
    let center = Vec3::new(0.0, 0.25 * (b.max.y - b.min.y), 0.0);
    backdrop(&mut scene, &mut studio.hdris, center, radius, rng)?;
    let (width, height) = if upright { ASSEMBLY_HERO } else { HERO };
    let vfov: f32 = 0.42;
    let aspect = width as f32 / height as f32;
    let elevation: f32 = 0.72;
    let fit_width = 0.5 * (b.max.x - b.min.x) / (0.5 * vfov * aspect).tan();
    let fit_depth = 0.5 * ((b.max.z - b.min.z) * elevation.sin() + (b.max.y - b.min.y)) / (0.5 * vfov).tan();
    let distance = 1.08 * fit_width.max(fit_depth) + 0.5 * (b.max.z - b.min.z);
    let eye = center + Vec3::new(0.0, elevation.sin(), elevation.cos()) * distance;
    let camera = Camera::look_at(eye, center, Vec3::Y, vfov, width, height);
    let exposure = metered_exposure(&mut studio.renderer, &scene, &camera)?;
    let frame = studio.renderer.render(&scene, &camera, &studio.hero)?;
    save_rgba(out.join(format!("{}.jpg", family.name)), &frame.color_rgba8(exposure), width, height)?;
    Ok(())
}

fn arrange_in_rows(scene: &mut Scene, placed: &[Placed], gap: f32) -> Aabb {
    let mut order: Vec<usize> = (0..placed.len()).collect();
    order.sort_by(|&a, &b| {
        let h = |i: usize| placed[i].bounds.max.y - placed[i].bounds.min.y;
        h(b).total_cmp(&h(a))
    });
    let footprint: f32 = placed.iter().map(|p| (p.bounds.max.x - p.bounds.min.x + gap) * (p.bounds.max.z - p.bounds.min.z + gap)).sum();
    let row_width = (footprint * 1.9).sqrt();
    let (mut x, mut z, mut row_depth) = (0.0f32, 0.0f32, 0.0f32);
    let mut rows: Vec<Vec<usize>> = vec![Vec::new()];
    for &i in &order {
        let b = placed[i].bounds;
        let (w, d) = (b.max.x - b.min.x, b.max.z - b.min.z);
        if x > 0.0 && x + w > row_width {
            (x, z, row_depth) = (0.0, z + row_depth + gap, 0.0);
            rows.push(Vec::new());
        }
        rows.last_mut().expect("a row").push(i);
        let shift = Vec3::new(x - b.min.x, -b.min.y, z - b.min.z);
        for (&inst, &t) in placed[i].instances.iter().zip(&placed[i].local) {
            scene.instance_mut(inst).transform = Affine3A::from_translation(shift) * t;
        }
        x += w + gap;
        row_depth = row_depth.max(d);
    }
    let bounds_of = |scene: &Scene, ids: &[usize]| {
        ids.iter().flat_map(|&i| &placed[i].instances).fold(Aabb::EMPTY, |b, &p| b.union(scene.world_bounds(p)))
    };
    let shift_all = |scene: &mut Scene, ids: &[usize], by: Vec3| {
        for &inst in ids.iter().flat_map(|&i| &placed[i].instances) {
            let t = scene.instance(inst).transform;
            scene.instance_mut(inst).transform = Affine3A::from_translation(by) * t;
        }
    };
    for row in &rows {
        let b = bounds_of(scene, row);
        shift_all(scene, row, Vec3::new(-b.center().x, 0.0, 0.0));
    }
    let b = bounds_of(scene, &order);
    shift_all(scene, &order, Vec3::new(-b.center().x, 0.0, -b.center().z));
    bounds_of(scene, &order)
}
