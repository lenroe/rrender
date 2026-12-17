use std::collections::BTreeMap;
use std::f32::consts::TAU;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::time::Instant;

use glam::{Affine3A, Vec2, Vec3};
use serde_json::json;

use rrender::scene::{Environment, Light};
use rrender::{Camera, Context, RenderSettings, Renderer, Scene};
use rrender_model::{Material, Mesh, Model, Rng};
use rrender_scenes::assets::assets_dir;
use rrender_scenes::objaverse::{self, Appearance, GlbInfo, Index, Shape};
use rrender_scenes::physics::Physics;
use rrender_scenes::stage::{Support, denoised_settings, metered_exposure};
use rrender_scenes::tools::{Args, Canvas, ScratchDir};

const SECOND_ISLAND: f32 = 0.1;
const FLATNESS: f32 = 0.01;
const OPEN_EDGES: f32 = 0.6;
const DEGENERATE: f32 = 0.2;
const TRANSPARENT: f32 = 0.5;
const EMISSIVE: f32 = 0.3;
const TEXTURE_SIZE: u32 = 256;
const PROPORTIONS: f32 = 2.0;
const DETAIL: f32 = 100.0;
const MIN_TRIANGLES: usize = 200;
const OUTLIER_SAMPLE: usize = 4;
const DROPS: usize = 3;
const TILE: u32 = 192;
const VIEWS: usize = 6;
const LARGE_GLB: u64 = 15_000_000;

struct Checked {
    uid: String,
    category: String,
    obj_id: u32,
    size: f32,
    load: f64,
    decompose: f64,
    result: Result<(GlbInfo, Shape, Option<usize>), String>,
    reasons: Vec<String>,
}

const USAGE: &str = "cargo objaverse-check [dir] [out]";

fn main() -> ExitCode {
    rrender_scenes::tools::run(USAGE, run)
}

fn run() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = Args::from_env(&[], &[])?;
    let dir = args.next_text().map_or_else(|| assets_dir().join("objaverse"), PathBuf::from);
    let out = PathBuf::from(args.next_text().unwrap_or_else(|| "out/objaverse".into()));
    args.finish()?;
    let assets = dir.parent().unwrap_or(Path::new(".")).to_path_buf();
    let mut index = Index::open(&dir)?;
    let candidates: Vec<(String, String, u32)> = index
        .entries()
        .filter(|e| e.stage1.is_empty() && index.glb(e.uid).exists())
        .map(|e| (e.uid.to_string(), e.category.to_string(), e.obj_id))
        .collect();
    println!("{} downloaded objects pass stage 1", candidates.len());

    let start = Instant::now();
    let cache = assets.join("texture_cache");
    let collision_cache = assets.join("collision_cache");
    let mut checked: Vec<Checked> = rrender_model::par_map(&candidates, |(uid, category, obj_id)| {
        let size = objaverse::object_size(uid);
        let path = dir.join("glbs").join(format!("{uid}.glb"));
        let t = Instant::now();
        let loaded = GlbInfo::read(&path).and_then(|info| Ok((info, objaverse::load_normalized(&path, size, Some(&cache))?)));
        let load = t.elapsed().as_secs_f64();
        let t = Instant::now();
        let result = loaded.map_err(|e| e.to_string()).map(|(info, model)| {
            let rests = std::panic::catch_unwind(|| rest(&model, &collision_cache, uid)).ok().flatten();
            (info, Shape::measure(&model), rests)
        });
        let decompose = t.elapsed().as_secs_f64();
        Checked { uid: uid.clone(), category: category.clone(), obj_id: *obj_id, size, load, decompose, result, reasons: Vec::new() }
    });
    println!("checked in {:.0} s", start.elapsed().as_secs_f64());

    judge(&mut checked);
    for c in &checked {
        let measures = match &c.result {
            Ok((info, s, rests)) => json!({
                "size": c.size, "dims": s.size.to_array(), "triangles": s.triangles, "components": s.components,
                "islands": s.islands.iter().take(3).collect::<Vec<_>>(), "plane": s.plane, "flatness": s.flatness,
                "open_edges": s.open_edges, "degenerate": s.degenerate, "textured": s.surface.textured, "textures": s.textures,
                "texture_size": s.texture_size, "transparent": s.surface.transparent, "emissive": s.surface.emissive,
                "color_spread": s.surface.color_spread, "vertex_colored": s.surface.vertex_colored,
                "vertex_color_spread": s.surface.vertex_color_spread, "appearance": Appearance::of(&s.surface).name(), "upright": s.upright,
                "skins": info.skins, "animations": info.animations, "vertex_colors": info.vertex_colors,
                "rests": rests, "load_s": c.load, "physics_s": c.decompose,
            }),
            Err(e) => json!({ "error": e }),
        };
        let mut check = json!({ "reasons": c.reasons });
        check.as_object_mut().expect("an object").extend(measures.as_object().expect("an object").clone());
        index.set_check(&c.uid, check);
    }
    index.save()?;
    report(&checked);
    sheets(&checked, &dir, &assets, &out)?;
    converted_size(&checked, &dir, &assets, &out)?;
    Ok(())
}

fn rest(model: &Model, cache: &Path, uid: &str) -> Option<usize> {
    let mut scene = Scene::new();
    let id = scene.add_model(model).ok()?;
    let mut rng = Rng::new(uid.bytes().fold(7u64, |h, b| h.wrapping_mul(31).wrapping_add(u64::from(b))));
    let mut physics = Physics::new(Some(cache.to_path_buf()));
    let parts = scene.instantiate(id, Affine3A::IDENTITY, 1, "object");
    let meshes: Vec<_> = parts.iter().map(|&p| scene.instance(p).mesh).collect();
    if physics.prepare(&scene, &meshes).is_err() {
        return None;
    }
    let size = model.bounds().max - model.bounds().min;
    let half = Vec2::splat(1.5 * size.max_element() + 0.1);
    let site = Support::flat((-half, half), 0.0);
    Some(
        (0..DROPS)
            .filter(|_| physics.drop_objects(&mut scene, std::slice::from_ref(&parts), &site, &mut rng).is_ok_and(|n| n == 1))
            .count(),
    )
}

fn judge(checked: &mut [Checked]) {
    let mut by_category: BTreeMap<String, Vec<(f32, f32, f32)>> = BTreeMap::new();
    for c in checked.iter() {
        if let Ok((_, s, _)) = &c.result {
            let (mid, min) = proportions(s);
            by_category.entry(c.category.clone()).or_default().push((mid.ln(), min.ln(), (s.triangles as f32).ln()));
        }
    }
    let median = |v: &mut Vec<f32>| {
        v.sort_by(f32::total_cmp);
        v[v.len() / 2]
    };
    let medians: BTreeMap<String, (f32, f32, f32, usize)> = by_category
        .into_iter()
        .map(|(c, v)| {
            let n = v.len();
            let column = |k: usize| median(&mut v.iter().map(|x| [x.0, x.1, x.2][k]).collect());
            (c, (column(0), column(1), column(2), n))
        })
        .collect();
    for c in checked.iter_mut() {
        let r = &mut c.reasons;
        let (info, s, rests) = match &c.result {
            Ok(x) => x,
            Err(_) => {
                r.push("load failed".into());
                continue;
            }
        };
        let mut add = |yes: bool, reason: &str| {
            if yes {
                r.push(reason.into());
            }
        };
        add(info.skins > 0, "skinned");
        add(info.animations > 0, "animated");
        add(s.islands.get(1).is_some_and(|&a| a >= SECOND_ISLAND), "several objects");
        add(s.plane, "ground plane");
        add(s.flatness < FLATNESS, "flat");
        add(s.open_edges > OPEN_EDGES, "open surface");
        add(s.degenerate > DEGENERATE, "degenerate");
        add(s.texture_size > 0 && s.texture_size < TEXTURE_SIZE, "small textures");
        add(s.surface.transparent > TRANSPARENT, "transparent");
        add(s.surface.emissive > EMISSIVE, "emissive");
        let (mid, min, tris, n) = medians[&c.category];
        let (m, l) = proportions(s);
        let far = |x: f32, median: f32| (x.ln() - median).abs() > PROPORTIONS.ln();
        add(n >= OUTLIER_SAMPLE && far(m, mid) && far(l, min), "proportions");
        add(n >= OUTLIER_SAMPLE && s.triangles < MIN_TRIANGLES && (s.triangles as f32).ln() < tris - DETAIL.ln(), "low detail");
        add(rests.is_none(), "no decomposition");
        add(rests.is_some_and(|n| n < DROPS), "no rest");
    }
}

fn proportions(s: &Shape) -> (f32, f32) {
    let mut d = s.size.to_array();
    d.sort_by(f32::total_cmp);
    ((d[1] / d[2]).max(1e-4), (d[0] / d[2]).max(1e-4))
}

fn report(checked: &[Checked]) {
    let mut any: BTreeMap<&str, usize> = BTreeMap::new();
    let mut only: BTreeMap<&str, usize> = BTreeMap::new();
    for c in checked {
        for r in &c.reasons {
            *any.entry(r).or_default() += 1;
        }
        if let [r] = &c.reasons[..] {
            *only.entry(r).or_default() += 1;
        }
    }
    let accepted: Vec<&Checked> = checked.iter().filter(|c| c.reasons.is_empty()).collect();
    println!("\nreason              objects  (the only reason)");
    let mut reasons: Vec<_> = any.into_iter().collect();
    reasons.sort_by_key(|&(_, n)| std::cmp::Reverse(n));
    for (r, n) in reasons {
        println!("{r:18} {n:8}  ({})", only.get(r).copied().unwrap_or(0));
    }
    let n = checked.len().max(1) as f64;
    println!("accepted: {} of {} ({:.0}%)", accepted.len(), checked.len(), 100.0 * accepted.len() as f64 / n);
    let mut by_appearance: BTreeMap<Appearance, (usize, usize)> = BTreeMap::new();
    for c in checked {
        if let Ok((_, s, _)) = &c.result {
            let e = by_appearance.entry(Appearance::of(&s.surface)).or_default();
            (e.0, e.1) = (e.0 + 1, e.1 + usize::from(c.reasons.is_empty()));
        }
    }
    for (a, (all, ok)) in by_appearance {
        println!("  {:15} {ok:5} of {all:5} accepted", a.name());
    }
    let upright = accepted.iter().filter(|c| c.result.as_ref().is_ok_and(|(_, s, _)| s.upright)).count();
    println!("accepted standing as modeled (+Y up): {upright} of {}", accepted.len());
    let (load, physics): (f64, f64) = checked.iter().fold((0.0, 0.0), |(l, p), c| (l + c.load, p + c.decompose));
    println!("per object: {:.2} s to load, {:.2} s for decomposition and drops (one core each)", load / n, physics / n);
}

fn sheets(checked: &[Checked], dir: &Path, assets: &Path, out: &Path) -> Result<(), Box<dyn std::error::Error>> {
    std::fs::create_dir_all(out)?;
    let ctx = Context::headless()?;
    let mut renderer = Renderer::new(&ctx);
    let settings = denoised_settings(32);
    let mut by_category: BTreeMap<&str, Vec<&Checked>> = BTreeMap::new();
    for c in checked {
        by_category.entry(&c.category).or_default().push(c);
    }
    let strip = 10;
    let width = strip + VIEWS as u32 * TILE;
    for (category, objects) in by_category {
        let mut grid = Canvas::new(width, TILE * objects.len() as u32, 255);
        let mut listing = String::new();
        for (row, c) in objects.iter().enumerate() {
            let appearance = c.result.as_ref().map_or("-", |(_, s, _)| Appearance::of(&s.surface).name());
            listing += &format!("row {row}: {} id {} {:.0} mm {appearance} {}\n", c.uid, c.obj_id, c.size * 1000.0, verdict(c));
            let color = if c.reasons.is_empty() { [40, 170, 60, 255] } else { [200, 40, 40, 255] };
            grid.paste(0, row as u32 * TILE, strip, &color.repeat((strip * TILE) as usize));
            let Ok((model, _)) = objaverse::load(&dir.join("glbs").join(format!("{}.glb", c.uid)), c.size, assets) else { continue };
            for (v, rgba) in views(&mut renderer, &settings, &model)?.into_iter().enumerate() {
                grid.paste(strip + v as u32 * TILE, row as u32 * TILE, TILE, &rgba);
            }
        }
        grid.save(out.join(format!("{category}.png")))?;
        std::fs::write(out.join(format!("{category}.txt")), listing)?;
    }
    println!("contact sheets -> {}", out.display());
    Ok(())
}

fn verdict(c: &Checked) -> String {
    if c.reasons.is_empty() { "accepted".into() } else { format!("rejected: {}", c.reasons.join(", ")) }
}

fn views(renderer: &mut Renderer, settings: &RenderSettings, model: &Model) -> rrender::Result<Vec<Vec<u8>>> {
    let mut scene = Scene::new();
    let id = scene.add_model(model)?;
    let b = model.bounds();
    scene.instantiate(id, Affine3A::from_translation(Vec3::new(0.0, -b.min.y, 0.0)), 1, "object");
    let floor = scene.add_mesh(Mesh::plane(100.0, 1.0))?;
    let gray = scene.add_material(Material::plastic(Vec3::splat(0.4), 0.7));
    scene.add_instance(floor, gray, Affine3A::IDENTITY);
    scene.set_environment(Environment::Color(Vec3::new(0.8, 0.82, 0.85)));
    let radius = 0.5 * (b.max - b.min).length();
    let center = Vec3::new(0.0, 0.5 * (b.max.y - b.min.y), 0.0);
    scene.add_light(Light::Point {
        position: center + Vec3::new(1.0, 1.6, 0.7) * radius * 5.0,
        color: Vec3::ONE,
        intensity: 3.0 * (radius * 5.0).powi(2),
        radius: radius * 1.5,
    });
    let vfov: f32 = 0.5;
    let distance = radius / (0.5 * vfov).sin() * 1.05;
    (0..VIEWS)
        .map(|v| {
            let (azimuth, elevation): (f32, f32) =
                if v + 1 == VIEWS { (0.3, 1.25) } else { (v as f32 / (VIEWS - 1) as f32 * TAU, if v % 2 == 0 { 0.26 } else { 0.7 }) };
            let dir = Vec3::new(azimuth.cos() * elevation.cos(), elevation.sin(), azimuth.sin() * elevation.cos());
            let camera = Camera::look_at(center + dir * distance, center, Vec3::Y, vfov, TILE, TILE);
            let exposure = metered_exposure(renderer, &scene, &camera)?;
            Ok(renderer.render(&scene, &camera, settings)?.color_rgba8(exposure))
        })
        .collect()
}

fn converted_size(checked: &[Checked], dir: &Path, assets: &Path, out: &Path) -> Result<(), Box<dyn std::error::Error>> {
    let scratch = ScratchDir::inside(out, "models")?;
    let scratch = scratch.path();
    let accepted: Vec<&Checked> = checked.iter().filter(|c| c.reasons.is_empty()).collect();
    let mut textured = 0;
    let mut by_file = [(0u64, 0usize); 2];
    for c in &accepted {
        let path = dir.join("glbs").join(format!("{}.glb", c.uid));
        let (model, _) = objaverse::load(&path, c.size, assets)?;
        let mut scene = Scene::new();
        let id = scene.add_model(&model)?;
        rrender_scenes::bop::write_models(scratch, &scene, &[(c.obj_id, scene.model_parts(id))])?;
        let files = ["ply", "png"].map(|e| scratch.join(format!("obj_{:06}.{e}", c.obj_id)));
        textured += usize::from(files[1].exists());
        let group = &mut by_file[usize::from(std::fs::metadata(&path)?.len() > LARGE_GLB)];
        group.0 += files.iter().filter_map(|f| f.metadata().ok()).map(|m| m.len()).sum::<u64>();
        group.1 += 1;
    }
    let per_object = |(bytes, n): (u64, usize)| bytes as f64 / n.max(1) as f64 / 1e6;
    println!(
        "BOP models of the {} accepted: {:.1} MB per object ({:.1} from the {} GLBs over {} MB), {textured} with their texture (the \
         others with vertex colors)",
        accepted.len(),
        per_object((by_file[0].0 + by_file[1].0, accepted.len())),
        per_object(by_file[1]),
        by_file[1].1,
        LARGE_GLB / 1_000_000
    );
    Ok(())
}
