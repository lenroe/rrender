use std::f32::consts::{FRAC_PI_2, TAU};
use std::process::ExitCode;

use glam::{Affine3A, Quat, Vec2, Vec3};
use rrender::scene::{Environment, HdrImage, Light};
use rrender::{Camera, Context, RenderSettings, Renderer, Scene};
use rrender_industrial::{FAMILIES, HOUSEHOLD, Part, assemblies};
use rrender_model::{Material, Mesh, Rng};
use rrender_scenes::assets::assets_dir;
use rrender_scenes::stage::metered_exposure;
use rrender_scenes::tools::{Args, Canvas, Source, UsageError, part_poses, posed_bounds};

const USAGE: &str = "cargo hero <demos|parts> [out] [spp] [width]";

const ASPECT: f32 = 16.0 / 9.0;
const GAP: u32 = 6;
const EYE_HEIGHT: f32 = 0.75;
const ELEVATION: f32 = 0.36;
const VFOV: f32 = 0.42;
const SPACING: f32 = 0.012;
const COLUMN: f32 = 0.01;

struct Shot {
    scene: &'static str,
    focus: (f32, f32),
    blur: f32,
}

const ROWS: [&[Shot]; 3] = [
    &[Shot { scene: "workshop", focus: (0.5, 0.86), blur: 0.024 }, Shot { scene: "ruins", focus: (0.42, 0.42), blur: 0.0035 }],
    &[
        Shot { scene: "kitchen", focus: (0.82, 0.58), blur: 0.016 },
        Shot { scene: "alley", focus: (0.74, 0.62), blur: 0.012 },
        Shot { scene: "living_room", focus: (0.44, 0.72), blur: 0.016 },
    ],
    &[Shot { scene: "lab", focus: (0.5, 0.66), blur: 0.02 }, Shot { scene: "warehouse", focus: (0.54, 0.6), blur: 0.006 }],
];

fn main() -> ExitCode {
    rrender_scenes::tools::run(USAGE, run)
}

fn run() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = Args::from_env(&[], &[])?;
    let target = args.required("demos or parts")?;
    if !["demos", "parts"].contains(&target.as_str()) {
        return Err(UsageError(format!("{target:?} is neither demos nor parts")).into());
    }
    let out = args.next_text().unwrap_or_else(|| format!("out/hero/{target}.png"));
    let spp: u32 = args.next("spp", 1024)?;
    let width: u32 = args.next("width", 2400)?;
    args.finish()?;
    let ctx = Context::headless()?;
    let mut renderer = Renderer::new(&ctx);
    let settings = RenderSettings { denoise: cfg!(feature = "oidn"), ..RenderSettings::final_quality().spp(spp).bounces(8) };
    let canvas = if target == "demos" { demos(&mut renderer, &settings, width)? } else { parts(&mut renderer, &settings, width)? };
    canvas.save(&out)?;
    println!("-> {out}");
    Ok(())
}

fn demos(renderer: &mut Renderer, settings: &RenderSettings, width: u32) -> Result<Canvas, Box<dyn std::error::Error>> {
    let tile_height = |columns: u32| ((width - (columns - 1) * GAP) as f32 / columns as f32 / ASPECT) as u32;
    let height = ROWS.iter().map(|row| tile_height(row.len() as u32) + GAP).sum::<u32>() - GAP;
    let mut canvas = Canvas::new(width, height, 16);
    let mut y = 0;
    for row in ROWS {
        let columns = row.len() as u32;
        let tile = (width - (columns - 1) * GAP) / columns;
        for (k, shot) in row.iter().enumerate() {
            let demo = rrender_scenes::find(shot.scene).ok_or(shot.scene)?;
            let (scene, camera) = (demo.build)(&assets_dir(), tile, tile_height(columns))?;
            let camera = focused(renderer, &scene, camera, shot.focus, shot.blur)?;
            let rgba = renderer.render(&scene, &camera, settings)?.color_rgba8(1.0);
            canvas.paste(k as u32 * (tile + GAP), y, tile, &rgba);
            println!("{} focused at {:.2} m", shot.scene, camera.focus_distance);
        }
        y += tile_height(columns) + GAP;
    }
    Ok(canvas)
}

fn focused(renderer: &mut Renderer, scene: &Scene, camera: Camera, at: (f32, f32), blur: f32) -> rrender::Result<Camera> {
    let frame = renderer.render(scene, &camera, &RenderSettings::ground_truth())?;
    let (x, y) = ((at.0 * frame.width as f32) as i32, (at.1 * frame.height as f32) as i32);
    let mut near: Vec<f32> = (-2..=2)
        .flat_map(|dy| (-2..=2).map(move |dx| (x + dx, y + dy)))
        .map(|(px, py)| frame.depth[(py * frame.width as i32 + px) as usize])
        .filter(|d| d.is_finite() && *d > 0.0)
        .collect();
    near.sort_by(f32::total_cmp);
    let focus = near.get(near.len() / 2).copied().unwrap_or(camera.focus_distance);
    Ok(camera.with_depth_of_field(blur * focus, focus))
}

struct View {
    near: f32,
    far: f32,
    widening: f32,
}

impl View {
    fn new(aspect: f32) -> Self {
        Self {
            near: 0.75 * EYE_HEIGHT / (ELEVATION + 0.5 * VFOV).tan(),
            far: 1.1 * EYE_HEIGHT / (ELEVATION - 0.5 * VFOV).tan(),
            widening: (0.5 * VFOV).tan() * aspect * 1.15,
        }
    }

    fn half_width(&self, distance: f32) -> f32 {
        (distance * ELEVATION.cos() + EYE_HEIGHT * ELEVATION.sin()) * self.widening
    }
}

struct Layout {
    view: View,
    front: Vec<f32>,
}

impl Layout {
    fn new(view: View) -> Self {
        let columns = (2.0 * view.half_width(view.far) / COLUMN) as usize;
        Self { front: vec![view.near; columns], view }
    }

    fn x(&self, column: usize) -> f32 {
        (column as f32 - 0.5 * self.front.len() as f32) * COLUMN
    }

    fn place(&mut self, size: Vec3) -> Option<Vec2> {
        let span = ((size.x + SPACING) / COLUMN).ceil() as usize;
        let (column, distance) = (0..self.front.len() - span)
            .map(|c| (c, self.front[c..c + span].iter().copied().fold(f32::MIN, f32::max)))
            .filter(|&(c, distance)| self.x(c).abs().max(self.x(c + span).abs()) < self.view.half_width(distance))
            .min_by(|a, b| a.1.total_cmp(&b.1))?;
        if distance > self.view.far {
            return None;
        }
        self.front[column..column + span].fill(distance + size.z + SPACING);
        Some(Vec2::new(self.x(column), -distance))
    }
}

fn parts(renderer: &mut Renderer, settings: &RenderSettings, width: u32) -> Result<Canvas, Box<dyn std::error::Error>> {
    let height = width * 9 / 20;
    let mut rng = Rng::new(7);
    let mut sources: Vec<Source> = FAMILIES
        .iter()
        .filter(|(family, _)| !HOUSEHOLD.contains(family))
        .flat_map(|(_, kinds)| kinds.iter().map(Source::Part))
        .chain(assemblies::kinds().map(Source::Assembly))
        .collect();
    rng.shuffle(&mut sources);

    let mut scene = Scene::new();
    let mut layout = Layout::new(View::new(width as f32 / height as f32));
    let mut count = 0;
    for source in sources.iter().cycle() {
        if !add_part(&mut scene, &mut layout, &source.generate(&mut rng), count + 1, &mut rng)? {
            break;
        }
        count += 1;
    }
    println!("{count} parts");
    light_table(&mut scene)?;

    let eye = Vec3::new(0.0, EYE_HEIGHT, 0.0);
    let target = Vec3::new(0.0, 0.0, -EYE_HEIGHT / ELEVATION.tan());
    let camera = Camera::look_at(eye, target, Vec3::Y, VFOV, width, height);
    let camera = focused(renderer, &scene, camera, (0.5, 0.56), 0.004)?;
    let exposure = metered_exposure(renderer, &scene, &camera)?;
    let mut canvas = Canvas::new(width, height, 0);
    canvas.paste(0, 0, width, &renderer.render(&scene, &camera, settings)?.color_rgba8(exposure));
    Ok(canvas)
}

fn add_part(scene: &mut Scene, layout: &mut Layout, part: &Part, id: u32, rng: &mut Rng) -> rrender::Result<bool> {
    let built = part.to_model();
    let links = built.links();
    let q = links.as_ref().map_or_else(Vec::new, |l| l.articulation.sample(rng));
    let model = scene.add_model(&built)?;
    let instances = scene.instantiate(model, Affine3A::IDENTITY, id, part.kind);
    let posed = part_poses(links.as_ref(), &q, instances.len());
    let raw = posed_bounds(scene, &instances, &posed);
    let extent = raw.max - raw.min;
    let turn = Affine3A::from_scale_rotation_translation(Vec3::splat(display_scale(extent)), resting(extent, rng), Vec3::ZERO);
    let turned: Vec<Affine3A> = posed.iter().map(|t| turn * *t).collect();
    let b = posed_bounds(scene, &instances, &turned);
    let Some(at) = layout.place(b.max - b.min) else {
        for &p in &instances {
            scene.instance_mut(p).visible = false;
        }
        return Ok(false);
    };
    let place = Affine3A::from_translation(Vec3::new(at.x - b.min.x, -b.min.y, at.y - b.max.z));
    for (&p, &t) in instances.iter().zip(&turned) {
        scene.instance_mut(p).transform = place * t;
    }
    Ok(true)
}

fn display_scale(extent: Vec3) -> f32 {
    let size = extent.max_element();
    let flat = if extent.y < 0.15 * size { 0.7 } else { 1.0 };
    (size * 0.13).sqrt().clamp(0.05, 0.26) * flat / size
}

fn resting(extent: Vec3, rng: &mut Rng) -> Quat {
    let slender = extent.y > 3.0 * extent.x.max(extent.z);
    let tip = if slender { Quat::from_rotation_x(FRAC_PI_2) } else { Quat::IDENTITY };
    Quat::from_rotation_y(rng.f32() * TAU) * tip
}

fn light_table(scene: &mut Scene) -> rrender::Result<()> {
    let floor = scene.add_mesh(Mesh::plane(60.0, 60.0))?;
    let material = scene.add_material(Material::plastic(Vec3::splat(0.04), 0.62));
    scene.add_instance(floor, material, Affine3A::IDENTITY);
    let image = HdrImage::load(assets_dir().join("polyhaven/hdris/photo_studio_loft_hall.hdr"))?;
    scene.set_environment(Environment::Hdri { image: image.into(), intensity: 0.7, rotation: 1.2 });
    scene.add_light(Light::Directional {
        direction: Vec3::new(0.55, -0.7, -0.45).normalize(),
        color: Vec3::new(1.0, 0.93, 0.84),
        irradiance: 3.0,
        angular_radius: 0.08,
    });
    Ok(())
}
