use std::process::ExitCode;
use std::time::Instant;

use glam::Vec3;
use rrender::{Camera, Context, RenderSettings, Renderer, Scene};
use rrender_model::Rng;
use rrender_scenes::assets::{ObjectLibrary, assets_dir};
use rrender_scenes::random_scene::RandomScene;
use rrender_scenes::stage::{denoised_settings, metered_exposure};
use rrender_scenes::stages::industrial::{self, SetSize};
use rrender_scenes::stages::{Objects, STAGES, StageKind, find};
use rrender_scenes::tools::{Args, TileGrid, UsageError};

const USAGE: &str = "cargo gallery <stage> [tiles] [out] [spp] [seed]
       cargo gallery all [out] [spp] [width]
       cargo gallery list";
const PREVIEW: [(&str, u64); 12] = [
    ("table", 1),
    ("room_table", 8),
    ("shelf", 8),
    ("bin", 3),
    ("cell", 4),
    ("counter", 5),
    ("line", 3),
    ("stores", 5),
    ("machine", 5),
    ("workbench", 10),
    ("datacenter", 6),
    ("table", 5),
];

struct Gallery {
    renderer: Renderer,
    settings: RenderSettings,
    intrinsics: Camera,
    grid: TileGrid,
}

impl Gallery {
    fn new(tiles: u32, width: u32, spp: u32) -> rrender::Result<Self> {
        let tile = (width, width * 3 / 4);
        Ok(Self {
            renderer: Renderer::new(&Context::headless()?),
            settings: denoised_settings(spp),
            intrinsics: Camera::look_at(Vec3::Z, Vec3::ZERO, Vec3::Y, 0.75, tile.0, tile.1),
            grid: TileGrid::square(tiles, tile),
        })
    }

    fn tile(&mut self, t: u32, kind: &StageKind, random: &mut RandomScene, scene: &mut Scene, rng: &mut Rng) -> rrender::Result<()> {
        let start = Instant::now();
        random.set_stage(scene, kind.build, rng)?;
        random.randomize(scene, rng)?;
        let Some(camera) = random.sample_camera(&self.intrinsics, rng) else {
            eprintln!("tile {t}: no view the stage allows");
            return Ok(());
        };
        random.randomize_view(scene, &camera, rng);
        let exposure = match random.exposure {
            Some(e) => e,
            None => metered_exposure(&mut self.renderer, scene, &camera)?,
        };
        let frame = self.renderer.render(scene, &camera, &self.settings)?;
        self.grid.paste(t, &frame.color_rgba8(exposure));
        println!(
            "tile {t} {}: {} objects visible, exposure {exposure:.3}, {:.1} s, cables {}k triangles",
            kind.name,
            random.bop_objects(scene).len(),
            start.elapsed().as_secs_f64(),
            random.cable_triangles() / 1000,
        );
        Ok(())
    }
}

fn main() -> ExitCode {
    rrender_scenes::tools::run(USAGE, run)
}

fn run() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = Args::from_env(&[], &[])?;
    let name = args.next_text().unwrap_or_else(|| "list".into());
    if name == "all" {
        return preview(args);
    }
    if name == "list" {
        args.finish()?;
        for s in STAGES {
            println!("  {:12} {}", s.name, s.description);
        }
        println!("  {:12} One view of every stage", "all");
        return Ok(());
    }
    let kind = find(&name).ok_or_else(|| UsageError(format!("unknown stage {name:?}; `cargo gallery list` lists them")))?;
    let tiles: u32 = args.next("tiles", 16)?;
    let out = args.next_text().unwrap_or_else(|| format!("out/gallery/{name}.png"));
    let spp: u32 = args.next("spp", 64)?;
    let seed: u64 = args.next("seed", 1)?;
    args.finish()?;

    let mut rng = Rng::new(seed);
    let mut scene = Scene::new();
    let mut random = object_set(kind, &ObjectLibrary::discover(assets_dir()), &mut scene, &mut rng)?;
    let mut gallery = Gallery::new(tiles, 320, spp)?;
    for t in 0..tiles {
        gallery.tile(t, kind, &mut random, &mut scene, &mut rng)?;
    }
    gallery.grid.canvas.save(&out)?;
    println!("wrote {out}");
    Ok(())
}

fn preview(mut args: Args) -> Result<(), Box<dyn std::error::Error>> {
    let out = args.next_text().unwrap_or_else(|| "out/gallery/all.png".into());
    let spp: u32 = args.next("spp", 256)?;
    let width: u32 = args.next("width", 480)?;
    args.finish()?;
    let library = ObjectLibrary::ycbv_and_gso(assets_dir());
    let mut gallery = Gallery::new(PREVIEW.len() as u32, width, spp)?;
    for (t, (name, seed)) in PREVIEW.into_iter().enumerate() {
        let kind = find(name).ok_or(name)?;
        let mut rng = Rng::new(seed);
        let mut scene = Scene::new();
        let mut random = object_set(kind, &library, &mut scene, &mut rng)?;
        gallery.tile(t as u32, kind, &mut random, &mut scene, &mut rng)?;
    }
    gallery.grid.canvas.save(&out)?;
    println!("wrote {out}");
    Ok(())
}

fn object_set(kind: &StageKind, library: &ObjectLibrary, scene: &mut Scene, rng: &mut Rng) -> rrender::Result<RandomScene> {
    let assets = assets_dir();
    let objects = if kind.holds(Objects::Datacenter) {
        Objects::Datacenter
    } else if kind.holds(Objects::Scanned) {
        Objects::Scanned
    } else {
        Objects::Parts
    };
    industrial::object_set(objects, SetSize { scans: 40, ..SetSize::default() }, scene, library, &assets, rng)
}
