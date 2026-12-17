use std::collections::HashMap;
use std::f32::consts::{PI, TAU};
use std::path::Path;
use std::sync::Arc;

use glam::{Affine3A, Mat3, Quat, Vec2, Vec3};

use crate::parts::images::{self, bilinear, height_normals, sample_grid};
use crate::parts::materials::srgb;
use crate::parts::mesh::{self, MeshBuilder};
use crate::parts::noise::{fbm2, hash, pfbm, pfbm_cells, pnoise, smooth};
use crate::parts::pbr::polyhaven_map;
use crate::parts::shapes::{put, tapered_tube};
use rrender::scene::{Camera, Environment, HdrImage, Light, MaterialId, MeshId, Scene};
use rrender_model::color::srgb_to_linear;
use rrender_model::{FinishLayer, Mask, Material, Mesh, Texture};

const SPACING: f32 = 3.4;
const NX: usize = 13;
const NZ: usize = 6;
const STEP_H: f32 = 0.5;
const STEP_D: f32 = 0.7;
const STEPS: usize = 3;
const BLOCK_D: f32 = 1.0;
const TOP: f32 = STEP_H * STEPS as f32;
const STYLO: Vec2 = Vec2::new(21.6, 9.7);
const BASE_HALF: Vec2 = Vec2::new(21.6 + 2.0 * STEP_D, 9.7 + 2.0 * STEP_D);
const SHAFT_H: f32 = 8.6;
const R0: f32 = 0.78;
const R1: f32 = 0.6;
const FLUTES: usize = 20;
const PER_FLUTE: usize = 6;
const FLUTE_D: f32 = 0.06;
const CAPITAL_H: f32 = 0.84;
const ARCH_H: f32 = 1.35;
const ARCH_D: f32 = 1.55;
const FRIEZE_H: f32 = 1.3;
const INTACT: f32 = 99.0;

const SUN_ELEVATION: f32 = 6.0 * PI / 180.0;
const SUN_RADIUS: f32 = 0.0085;

const SEM_TEMPLE: u32 = 1;
const SEM_DEBRIS: u32 = 2;
const SEM_ROCK: u32 = 3;
const SEM_PLANT: u32 = 4;
const SEM_GROUND: u32 = 5;

pub fn build(assets: &Path, width: u32, height: u32) -> rrender::Result<(Scene, Camera)> {
    let mut scene = Scene::new();
    let sun = sun_direction();
    let mats = Mats::new(&mut scene, assets, sun)?;
    let mut rng = Rng::new(0x07e3_b1e5);

    terrain(&mut scene, &mats)?;
    let mut site = Site::default();
    platform(&mut scene, &mats, &mut rng, &mut site)?;
    colonnade(&mut scene, &mats, &mut rng, &mut site)?;
    cella(&mut scene, &mats, &mut rng, &mut site)?;
    hero(&mut scene, &mats, &mut rng, &mut site)?;
    debris(&mut scene, &mats, &mut rng, &mut site)?;
    vegetation(&mut scene, &mats, &mut rng, &site)?;

    scene.add_light(Light::Directional {
        direction: -sun,
        color: Vec3::new(1.0, 0.62, 0.32),
        irradiance: 13.0,
        angular_radius: SUN_RADIUS,
    });
    scene.set_environment(Environment::Hdri { image: Arc::new(sunset_sky(2048, sun)), intensity: 0.62, rotation: 0.0 });

    let eye = Vec3::new(EYE.x, ground(EYE) + 1.85, EYE.y);
    let camera = Camera::look_at(eye, Vec3::new(TARGET.x, 4.5, TARGET.y), Vec3::Y, 0.62, width, height);
    Ok((scene, camera))
}

const EYE: Vec2 = Vec2::new(34.0, 26.0);
const TARGET: Vec2 = Vec2::new(-4.0, 0.0);

fn sun_direction() -> Vec3 {
    const SUN_LEFT: f32 = 1.0;
    let h = Vec2::from_angle(-SUN_LEFT).rotate((TARGET - EYE).normalize());
    Vec3::new(h.x * SUN_ELEVATION.cos(), SUN_ELEVATION.sin(), h.y * SUN_ELEVATION.cos())
}

struct Rng(u64);

impl Rng {
    fn new(seed: u64) -> Self {
        Self(seed ^ 0x2545_f491_4f6c_dd1d)
    }

    fn next(&mut self) -> f32 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        ((z ^ (z >> 31)) >> 40) as f32 / (1u64 << 24) as f32
    }

    fn range(&mut self, a: f32, b: f32) -> f32 {
        a + (b - a) * self.next()
    }

    fn sym(&mut self, a: f32) -> f32 {
        self.range(-a, a)
    }

    fn seed(&mut self) -> u32 {
        (self.next() * 16_777_216.0) as u32
    }

    fn pick(&mut self, n: usize) -> usize {
        ((self.next() * n as f32) as usize).min(n - 1)
    }

    fn unit(&mut self) -> Vec3 {
        loop {
            let v = Vec3::new(self.sym(1.0), self.sym(1.0), self.sym(1.0));
            let l = v.length_squared();
            if l > 1e-4 && l <= 1.0 {
                return v / l.sqrt();
            }
        }
    }
}

fn noise3(p: Vec3, seed: u32) -> f32 {
    let i = p.floor();
    let f = p - i;
    let u = f * f * (Vec3::splat(3.0) - 2.0 * f);
    let (x, y, z) = (i.x as i32, i.y as i32, i.z as i32);
    let h = |dx: i32, dy: i32, dz: i32| hash(x + dx, y + dy, seed.wrapping_add(((z + dz) as u32).wrapping_mul(0x9e37_79b9)));
    let lerp = |a: f32, b: f32, t: f32| a + (b - a) * t;
    let a = lerp(lerp(h(0, 0, 0), h(1, 0, 0), u.x), lerp(h(0, 1, 0), h(1, 1, 0), u.x), u.y);
    let b = lerp(lerp(h(0, 0, 1), h(1, 0, 1), u.x), lerp(h(0, 1, 1), h(1, 1, 1), u.x), u.y);
    lerp(a, b, u.z)
}

fn fbm3(p: Vec3, octaves: u32, seed: u32) -> f32 {
    let (mut sum, mut amp, mut norm, mut q) = (0.0, 0.5, 0.0, p);
    for o in 0..octaves.max(1) {
        sum += amp * noise3(q, seed.wrapping_add(o * 1013));
        norm += amp;
        amp *= 0.5;
        q = q * 2.03 + Vec3::splat(17.7);
    }
    sum / norm
}

fn platform_dist(p: Vec2) -> f32 {
    let q = p.abs() - BASE_HALF;
    q.max(Vec2::ZERO).length() + q.x.max(q.y).min(0.0)
}

fn path_center(x: f32) -> f32 {
    0.12 * (x - 23.0) + 2.5 * ((x - 23.0) / 18.0).sin()
}

fn path_mask(p: Vec2) -> f32 {
    if p.x < 21.5 {
        return 0.0;
    }
    let d = (p.y - path_center(p.x)).abs() + (fbm2(p * 0.8, 3, 51) - 0.5) * 0.9;
    let width = 0.9 + 0.5 * fbm2(p * 0.05, 2, 52);
    (1.0 - smooth(width * 0.55, width, d)) * smooth(21.5, 24.0, p.x) * (1.0 - smooth(220.0, 300.0, p.x))
}

fn ridge(p: Vec2) -> f32 {
    let r = p.length();
    let along = (p / r.max(1.0)).dot((TARGET - EYE).normalize());
    (0.4 + 0.6 * smooth(0.3, 0.85, along)) * smooth(-0.55, -0.1, along) * smooth(150.0, 240.0, r) * (1.0 - smooth(330.0, 430.0, r))
}

const TERRACES: [f32; 5] = [222.0, 246.0, 268.0, 297.0, 318.0];

fn rel_angle(p: Vec2) -> f32 {
    let a = p.to_angle() - (TARGET - EYE).to_angle();
    (a + PI).rem_euclid(TAU) - PI
}

fn terrace_radius(k: usize, a: f32) -> f32 {
    TERRACES[k] + 6.0 * (fbm2(Vec2::new(a * 12.0, k as f32 * 7.0), 3, 1960) - 0.5) * 2.0
}

fn scrub_color(p: Vec2) -> Vec3 {
    Vec3::new(0.05, 0.075, 0.04).lerp(Vec3::new(0.11, 0.115, 0.07), fbm2(p / 3.0, 3, 27))
}

fn ground(p: Vec2) -> f32 {
    let d = platform_dist(p);
    let r = p.length();
    let open = smooth(1.0, 35.0, d);
    let rolling = (fbm2(p / 80.0, 4, 11) - 0.5) * 9.0 + (fbm2(p / 17.0, 3, 12) - 0.5) * (1.6 - 0.9 * smooth(60.0, 200.0, r));
    let fall = -10.0 * smooth(90.0, 700.0, r);
    let crest = 1.0 - (2.0 * fbm2(p / 650.0, 4, 13) - 1.0).abs();
    let hills = smooth(900.0, 2100.0, r) * (25.0 + 160.0 * crest * crest) * (1.0 - 0.6 * smooth(2700.0, 3200.0, r));
    let mut heap = 0.1 + 0.35 * smooth(0.4, 0.7, fbm2(p / 5.0, 3, 16));
    if p.y > 0.0 {
        heap += 0.3 * smooth(0.45, 0.58, fbm2(Vec2::new(p.x / 9.0, 0.5), 2, 18));
    }
    let heap = heap * (-d.max(0.0) / 1.8).exp();
    let fine = (fbm2(p * 0.6, 3, 14) - 0.5) * 0.16 * (0.3 + 0.7 * smooth(0.0, 4.0, d));
    let clods = (fbm2(p * 3.0, 2, 15) - 0.5) * 0.04;
    let w = ridge(p);
    let terrace = if w > 0.0 {
        let (r, a) = (p.length(), rel_angle(p));
        let steps: f32 = (0..TERRACES.len()).map(|k| 2.2 * smooth(-1.0, 1.0, r - terrace_radius(k, a))).sum();
        w * (4.0 + 4.0 * fbm2(p / 80.0, 3, 17) + steps)
    } else {
        0.0
    };
    open * rolling + fall + hills + terrace + heap + fine + clods - 0.07 * path_mask(p)
}

fn grassiness(p: Vec2) -> f32 {
    let d = platform_dist(p);
    let n = fbm2(p / 4.0, 4, 31) * 0.7 + fbm2(p / 23.0, 3, 32) * 0.3;
    let open = smooth(0.3, 0.42, fbm2(p / 16.0, 3, 33));
    smooth(0.36, 0.5, n) * open * smooth(0.3, 2.5, d) * (1.0 - path_mask(p)).powi(2)
}

const FIELD_STUBBLE: u32 = 0;
const FIELD_PLOUGHED: u32 = 1;
const FIELD_SCRUB: u32 = 2;
const FIELD_ORCHARD: u32 = 3;

fn field(p: Vec2) -> Option<(u32, Vec2)> {
    let r = p.length();
    if !(110.0..520.0).contains(&r) {
        return None;
    }
    let local = Vec2::from_angle(0.42).rotate(p);
    let cell = (local / Vec2::new(46.0, 29.0)).floor();
    let kind = (hash(cell.x as i32, cell.y as i32, 1990) * 4.0) as u32;
    Some((kind.min(3), local))
}

fn ground_albedo(p: Vec2) -> Vec3 {
    let d = platform_dist(p);
    let r = p.length();
    let g = grassiness(p);
    let n1 = fbm2(p / 9.0, 4, 21);
    let n2 = fbm2(p / 35.0, 3, 22);
    let n3 = fbm2(p * 1.3, 3, 23);
    let n4 = fbm2(p * 6.0, 2, 24);
    let straw = Vec3::new(0.33, 0.24, 0.11).lerp(Vec3::new(0.46, 0.36, 0.20), n1);
    let grass = straw.lerp(Vec3::new(0.15, 0.15, 0.07), smooth(0.5, 0.8, n2) * 0.7);
    let earth = Vec3::new(0.21, 0.12, 0.07).lerp(Vec3::new(0.31, 0.20, 0.13), n3);
    let earth = earth.lerp(Vec3::new(0.42, 0.38, 0.32), smooth(0.6, 0.8, n4) * 0.6);
    let mut c = earth.lerp(grass, g * (0.75 + 0.25 * n4));
    let dust = smooth(2.5, 0.0, d + (n3 - 0.5) * 2.5);
    c = c.lerp(Vec3::new(0.40, 0.35, 0.29), dust * 0.6);
    c = c.lerp(Vec3::new(0.38, 0.29, 0.20).lerp(Vec3::new(0.48, 0.41, 0.32), n3), path_mask(p));
    let scrub = scrub_color(p);
    let maquis = smooth(0.5, 0.62, fbm2(p / 4.0, 3, 25)) * 0.8 + 0.25;
    if let Some((kind, _)) = field(p) {
        let w = smooth(110.0, 160.0, r) * (1.0 - smooth(440.0, 520.0, r)) * (1.0 - 0.6 * ridge(p));
        let f = match kind {
            FIELD_STUBBLE => Vec3::new(0.40, 0.32, 0.19),
            FIELD_PLOUGHED => Vec3::new(0.22, 0.11, 0.06),
            FIELD_SCRUB => scrub_color(p),
            _ => Vec3::new(0.25, 0.19, 0.12),
        } * (0.85 + 0.3 * n3);
        return c.lerp(f, w * 0.85) * (1.0 - 0.25 * smooth(70.0, 250.0, r));
    }
    let far = smooth(70.0, 250.0, r);
    c = c.lerp(scrub, (far * 0.85 * maquis + ridge(p) * 0.5 * (0.5 + n2)).min(0.92)) * (1.0 - 0.3 * far);
    c = c.lerp(scrub * 0.8, smooth(700.0, 1600.0, r) * 0.85 * (0.6 + 0.4 * n2));
    if r > 600.0 {
        let crest = 1.0 - (2.0 * fbm2(p / 650.0, 4, 13) - 1.0).abs();
        let gully = 1.0 - (2.0 * fbm2(p / 160.0, 3, 29) - 1.0).abs();
        c *= (0.55 + 0.55 * crest) * (1.0 - 0.35 * smooth(0.7, 0.95, gully)) * (0.6 + 0.8 * fbm2(p / 25.0, 3, 26));
    }
    c * (0.8 + 0.4 * n3) * (0.9 + 0.2 * n4)
}

fn ground_relief(p: Vec2) -> f32 {
    (fbm2(p * 4.0, 3, 61) - 0.5) * 0.08 + smooth(0.65, 0.9, fbm2(p * 9.0, 2, 62)) * 0.03
}

fn haze(r: f32) -> f32 {
    1.0 - (-(r - 50.0).max(0.0) / 2100.0).exp()
}

fn horizon_color(dh: Vec2, sun: Vec3) -> Vec3 {
    let sun_h = Vec2::new(sun.x, sun.z).normalize();
    let toward = (dh.normalize_or(sun_h).dot(sun_h) * 0.5 + 0.5).clamp(0.0, 1.0);
    Vec3::new(0.13, 0.17, 0.26).lerp(Vec3::new(0.95, 0.48, 0.16), toward.powf(2.2))
}

fn sky_color(d: Vec3, sun: Vec3) -> Vec3 {
    let sun_h = Vec2::new(sun.x, sun.z).normalize();
    let dh = Vec2::new(d.x, d.z).normalize_or(sun_h);
    let toward = (dh.dot(sun_h) * 0.5 + 0.5).clamp(0.0, 1.0);
    let horizon = horizon_color(dh, sun);
    if d.y < 0.0 {
        return horizon * (0.7 - 0.45 * smooth(0.0, 0.2, -d.y));
    }
    let up = d.y;
    let pale = Vec3::new(0.11, 0.19, 0.38).lerp(Vec3::new(0.75, 0.55, 0.30), toward.powi(4));
    let zenith = Vec3::new(0.025, 0.075, 0.27);
    let mut c = horizon.lerp(pale, smooth(0.0, 0.16, up)).lerp(zenith, smooth(0.1, 0.6, up));
    let g = d.dot(sun);
    c += Vec3::new(1.0, 0.55, 0.18) * ((g - 1.0) * 6.0).exp() * 0.3 * (1.0 - up);
    c += Vec3::new(2.6, 1.3, 0.45) * ((g - 1.0) * 60.0).exp() + Vec3::new(6.0, 3.2, 1.2) * ((g - 1.0) * 900.0).exp();
    let q = Vec2::new(d.x, d.z) / (up + 0.05);
    let warp = Vec2::new(fbm2(q * 0.25 + Vec2::splat(11.0), 3, 78), fbm2(q * 0.25 + Vec2::splat(23.0), 3, 79)) - Vec2::splat(0.5);
    let q = q + warp * 1.5;
    let coverage = smooth(0.44, 0.62, fbm2(q * 0.09, 3, 81));
    let n = fbm2(q * 1.3, 5, 77) * 0.6 + fbm2(q * 6.0, 4, 82) * 0.4;
    let alto = smooth(0.56, 0.59, n) * coverage;
    let thick = smooth(0.58, 0.72, n);
    let angle = 3.0 * fbm2(q * 0.05, 2, 83);
    let rq = Vec2::from_angle(angle).rotate(q);
    let wisp = smooth(0.64, 0.7, fbm2(Vec2::new(rq.x * 0.6, rq.y * 2.4), 5, 84)) * smooth(0.5, 0.6, fbm2(q * 3.0, 3, 85));
    let density = (alto + 0.35 * wisp * (1.0 - coverage)).min(1.0) * smooth(0.015, 0.08, up) * (1.0 - smooth(0.45, 0.9, up));
    let shade = Vec3::new(0.22, 0.25, 0.34) * (0.8 + 0.4 * up);
    let lit = Vec3::new(1.6, 0.9, 0.45) * (0.5 + 2.0 * ((g - 1.0) * 5.0).exp());
    let cloud = shade.lerp(lit, toward.powf(1.5) * (1.0 - 0.45 * thick));
    c = c.lerp(cloud, density * 0.9);
    if g > SUN_RADIUS.cos() {
        let limb = 1.0 - 0.4 * ((1.0 - g) / (1.0 - SUN_RADIUS.cos()));
        c = Vec3::new(1.0, 0.55, 0.25) * 90.0 * limb;
    }
    c
}

fn sunset_sky(width: u32, sun: Vec3) -> HdrImage {
    let height = width / 2;
    let rows: Vec<u32> = (0..height).collect();
    let data = rrender_model::par_map(&rows, |&y| {
        (0..width)
            .map(|x| {
                let (u, v) = ((x as f32 + 0.5) / width as f32, (y as f32 + 0.5) / height as f32);
                let (phi, theta) = ((u - 0.5) * TAU, v * PI);
                sky_color(Vec3::new(theta.sin() * phi.sin(), theta.cos(), -theta.sin() * phi.cos()), sun)
            })
            .collect::<Vec<_>>()
    })
    .concat();
    HdrImage { width, height, data }
}

struct Mats {
    stone: [MaterialId; 8],
    core: MaterialId,
    soil: MaterialId,
    zones: Option<[MaterialId; ZONES]>,
    near: MaterialId,
    mid: MaterialId,
    far: MaterialId,
    grass: MaterialId,
    olive: MaterialId,
    cypress: MaterialId,
    shrub: MaterialId,
    bark: MaterialId,
    rock: MaterialId,
    stalk: MaterialId,
    cushion: MaterialId,
    grass2: MaterialId,
    mullein: MaterialId,
    acanthus: MaterialId,
    caper: MaterialId,
    petals: [MaterialId; 4],
    dark_green: MaterialId,
}

impl Mats {
    fn pick(&self, rng: &mut Rng) -> MaterialId {
        self.stone[[0, 1, 2, 3, 6, 7][rng.pick(6)]]
    }

    fn new(scene: &mut Scene, assets: &Path, sun: Vec3) -> rrender::Result<Self> {
        const SETS: [&str; 6] =
            ["marble_cliff_01", "coral_ground_02", "rocks_ground_04", "dry_river_pebbles", "rock_face", "palm_tree_bark"];
        let sets = rrender_model::par_map(&SETS, |name| PhotoSet::load(assets, name));
        let (stone_color, stone_normal, stone_arm) = stone_textures(sets[0].as_ref());
        let stone_color = scene.add_texture(stone_color)?;
        let stone_normal = scene.add_texture(stone_normal)?;
        let stone_arm = scene.add_texture(stone_arm)?;
        let mut ids = Vec::new();
        for (set, min_roughness) in sets.iter().zip([0.5, 0.9, 0.85, 0.8, 0.7, 0.85]) {
            ids.push(match set {
                Some(set) => Some(set.add(scene, min_roughness)?),
                None => None,
            });
        }
        let blotch = scene.add_texture(blotch_texture())?;
        let weathered = |tint: Vec3, lichen: f32, crust: f32, scale: f32| {
            Material { metallic_roughness_texture: Some(stone_arm), ..Material::plastic(tint, 1.0) }
                .base_texture(stone_color)
                .normal_map(stone_normal)
                .uv_scale(Vec2::splat(1.0 / STONE_TILE))
                .with_finish(FinishLayer {
                    threshold: 0.68 - 0.02 * lichen,
                    softness: 0.04,
                    strength: 0.45,
                    color: Some(Vec3::new(0.46, 0.27, 0.07)),
                    roughness: Some(0.95),
                    ..FinishLayer::new(Mask::Texture(blotch), 0.23 * scale)
                })
                .with_finish(FinishLayer {
                    threshold: 0.58,
                    softness: 0.08,
                    strength: 0.7 * lichen,
                    color: Some(Vec3::new(0.40, 0.41, 0.35)),
                    roughness: Some(0.95),
                    ..FinishLayer::new(Mask::Texture(blotch), 0.6 / scale)
                })
                .with_finish(FinishLayer {
                    threshold: 0.5 - 0.22 * crust,
                    softness: 0.25,
                    strength: 0.3 + 0.65 * crust,
                    color: Some(Vec3::new(0.16, 0.15, 0.13) * (1.0 - 0.5 * crust)),
                    roughness: Some(0.9),
                    ..FinishLayer::new(Mask::Texture(blotch), 2.7 * scale)
                })
                .with_finish(FinishLayer {
                    threshold: 0.5,
                    softness: 0.2,
                    strength: 0.5,
                    upward: 1.0,
                    color: Some(Vec3::new(0.27, 0.22, 0.16)),
                    roughness: Some(1.0),
                    ..FinishLayer::new(Mask::Noise, 0.6)
                })
        };
        let stone = [
            scene.add_material(weathered(Vec3::new(1.0, 0.97, 0.92), 1.0, 0.0, 1.0)),
            scene.add_material(weathered(Vec3::new(0.95, 0.92, 0.87), 1.3, 0.0, 0.6)),
            scene.add_material(weathered(Vec3::new(1.04, 0.98, 0.88), 0.7, 0.0, 1.4)),
            scene.add_material(weathered(Vec3::new(0.9, 0.86, 0.8), 1.0, 0.0, 0.8)),
            scene.add_material(weathered(Vec3::new(0.8, 0.76, 0.7), 0.8, 0.45, 0.45)),
            scene.add_material(weathered(Vec3::new(1.02, 0.80, 0.58), 0.9, 0.3, 1.2)),
            scene.add_material(weathered(Vec3::new(1.1, 1.06, 0.98), 0.8, 0.0, 1.1)),
            scene.add_material(weathered(Vec3::new(0.78, 0.72, 0.64), 1.3, 0.25, 0.7)),
        ];
        let variation = |m: Material| {
            m.with_finish(FinishLayer {
                threshold: 0.45,
                softness: 0.3,
                strength: 0.4,
                color: Some(Vec3::new(0.16, 0.11, 0.07)),
                ..FinishLayer::new(Mask::Noise, 5.0)
            })
            .with_finish(FinishLayer {
                threshold: 0.55,
                softness: 0.25,
                strength: 0.3,
                color: Some(Vec3::new(0.45, 0.40, 0.33)),
                ..FinishLayer::new(Mask::Noise, 1.7)
            })
        };
        let detail = scene.add_texture(blotch_texture_fine())?;
        let straw = FinishLayer {
            threshold: 0.5,
            softness: 0.14,
            strength: 0.6,
            color: Some(Vec3::new(0.50, 0.40, 0.22)),
            roughness: Some(0.9),
            ..FinishLayer::new(Mask::Texture(detail), 0.7)
        };
        let zone_mat = |scene: &mut Scene, set: &Option<PhotoIds>, tint: Vec3| {
            set.as_ref().map(|s| scene.add_material(variation(Material { ior: 1.15, ..s.material(tint) })))
        };
        let zone = [
            zone_mat(scene, &ids[1], Vec3::new(0.95, 0.80, 0.58)).inspect(|&m| scene.material_mut(m).finish.push(straw.clone())),
            zone_mat(scene, &ids[1], Vec3::new(0.95, 0.72, 0.60)),
            zone_mat(scene, &ids[2], Vec3::new(1.08, 1.0, 0.9)),
            zone_mat(scene, &ids[3], Vec3::new(0.85, 0.82, 0.78)),
            zone_mat(scene, &ids[2], Vec3::new(1.05, 0.9, 0.75)),
        ];
        let zones = match zone {
            [Some(a), Some(b), Some(c), Some(d), Some(e)] => Some([a, b, c, d, e]),
            _ => None,
        };
        let earth = Material::diffuse(Vec3::new(0.20, 0.15, 0.11)).with_finish(FinishLayer {
            threshold: 0.55,
            softness: 0.1,
            color: Some(Vec3::new(0.40, 0.36, 0.30)),
            ..FinishLayer::new(Mask::Noise, 0.08)
        });
        let (core, soil) = match zones {
            Some(z) => (z[ZONE_APRON], z[ZONE_BARE]),
            None => {
                let m = scene.add_material(earth);
                (m, m)
            }
        };

        let ground_detail = |m: Material| {
            m.with_finish(FinishLayer {
                threshold: 0.55,
                softness: 0.12,
                strength: 0.55,
                color: Some(Vec3::new(0.50, 0.41, 0.24)),
                ..FinishLayer::new(Mask::Texture(detail), 0.7)
            })
            .with_finish(FinishLayer {
                threshold: 0.6,
                softness: 0.15,
                strength: 0.6,
                color: Some(Vec3::new(0.13, 0.09, 0.06)),
                ..FinishLayer::new(Mask::Texture(detail), 2.3)
            })
            .with_finish(FinishLayer {
                threshold: 0.74,
                softness: 0.06,
                strength: 0.7,
                color: Some(Vec3::new(0.52, 0.48, 0.42)),
                roughness: Some(0.7),
                ..FinishLayer::new(Mask::Noise, 0.035)
            })
        };
        let mut tier = |size: f32, res: u32, hazy: bool| -> rrender::Result<MaterialId> {
            let (albedo, normal, glow) = ground_textures(size, res, hazy, sun);
            let mut m = Material { ior: 1.1, ..Material::diffuse(Vec3::ONE) }
                .base_texture(scene.add_texture(albedo)?)
                .normal_map(scene.add_texture(normal)?)
                .uv_scale(Vec2::splat(1.0 / size));
            if let Some(glow) = glow {
                m.emission = Vec3::ONE;
                m.emission_strength = 1.0;
                m.emission_texture = Some(scene.add_texture(glow)?);
            }
            Ok(scene.add_material(if size < 1000.0 { ground_detail(m) } else { m }))
        };
        let near = tier(TIER_NEAR.0, 2048, false)?;
        let mid = tier(TIER_MID.0, 1024, true)?;
        let far = tier(TIER_FAR.0, 1024, true)?;

        let grass_tex = scene.add_texture(grass_texture())?;
        let grass = scene.add_material(Material::plastic(Vec3::ONE, 0.6).base_texture(grass_tex));
        let grass2 = scene.add_material(Material::plastic(Vec3::new(0.62, 0.78, 0.6), 0.6).base_texture(grass_tex));
        let mullein = scene.add_material(Material::plastic(Vec3::new(0.30, 0.32, 0.25), 0.95));
        let acanthus =
            scene.add_material(Material { ior: 1.3, ..Material::plastic(Vec3::new(0.24, 0.36, 0.3), 0.8) }.base_texture(grass_tex));
        let caper = scene.add_material(Material::plastic(Vec3::new(0.07, 0.12, 0.045), 0.5));
        let petals = [Vec3::new(0.62, 0.48, 0.05), Vec3::new(0.72, 0.70, 0.62), Vec3::new(0.30, 0.12, 0.36), Vec3::new(0.55, 0.16, 0.08)]
            .map(|c| scene.add_material(Material::plastic(c, 0.6)));
        let dark_green = scene.add_material(Material::plastic(Vec3::new(0.035, 0.07, 0.03), 0.6));
        let olive = scene.add_material(Material::plastic(Vec3::new(0.17, 0.19, 0.14), 0.55));
        let stalk = scene.add_material(Material::diffuse(Vec3::new(0.25, 0.19, 0.13)));
        let cushion = scene.add_material(Material::plastic(Vec3::new(0.11, 0.14, 0.08), 0.7));
        let cypress = scene.add_material(Material::plastic(Vec3::new(0.04, 0.075, 0.035), 0.7));
        let shrub =
            scene.add_material(Material { ior: 1.25, ..Material::plastic(Vec3::new(0.06, 0.085, 0.04), 0.95) }.with_finish(FinishLayer {
                threshold: 0.5,
                softness: 0.3,
                strength: 0.6,
                color: Some(Vec3::new(0.11, 0.12, 0.07)),
                ..FinishLayer::new(Mask::Noise, 0.8)
            }));
        let bark_base = match &ids[5] {
            Some(set) => set.material(Vec3::new(0.55, 0.52, 0.48)),
            None => Material::diffuse(Vec3::new(0.16, 0.14, 0.12)),
        };
        let bark = scene.add_material(bark_base.with_finish(FinishLayer {
            threshold: 0.5,
            softness: 0.2,
            strength: 0.6,
            color: Some(Vec3::new(0.30, 0.29, 0.26)),
            ..FinishLayer::new(Mask::Noise, 0.15)
        }));

        let rock_base = match &ids[4] {
            Some(set) => Material { uv_scale: Vec2::new(3.0, 1.5), ..set.material(Vec3::new(0.95, 0.9, 0.85)) },
            None => Material { metallic_roughness_texture: Some(stone_arm), ..Material::plastic(Vec3::new(0.8, 0.78, 0.74), 1.0) }
                .base_texture(stone_color)
                .normal_map(stone_normal)
                .uv_scale(Vec2::new(3.0, 1.5)),
        };
        let rock = scene.add_material(
            rock_base
                .with_finish(FinishLayer {
                    threshold: 0.6,
                    softness: 0.1,
                    strength: 0.8,
                    color: Some(Vec3::new(0.42, 0.42, 0.36)),
                    ..FinishLayer::new(Mask::Texture(blotch), 0.4)
                })
                .with_finish(FinishLayer {
                    threshold: 0.3,
                    softness: 0.4,
                    strength: 0.6,
                    upward: 1.0,
                    color: Some(Vec3::new(0.24, 0.18, 0.12)),
                    ..FinishLayer::new(Mask::Noise, 0.2)
                }),
        );
        Ok(Self {
            stone,
            core,
            soil,
            zones,
            near,
            mid,
            far,
            grass,
            olive,
            cypress,
            shrub,
            bark,
            rock,
            stalk,
            cushion,
            grass2,
            mullein,
            acanthus,
            caper,
            petals,
            dark_green,
        })
    }
}

struct PhotoSet {
    diff: Texture,
    arm: Texture,
    nor: Texture,
    size: f32,
}

#[derive(Clone, Copy)]
struct PhotoIds {
    diff: rrender_model::TextureId,
    arm: rrender_model::TextureId,
    nor: rrender_model::TextureId,
    size: f32,
}

impl PhotoSet {
    fn load(assets: &Path, name: &str) -> Option<Self> {
        let dir = assets.join("polyhaven/textures").join(name);
        let load = |stem: &str| polyhaven_map(assets, name, stem, 1024);
        let size = std::fs::read_to_string(dir.join("info.json"))
            .ok()
            .and_then(|s| {
                let rest = &s[s.find("dimensions_mm")?..];
                let a = rest.find('[')? + 1;
                let b = a + rest[a..].find(',')?;
                rest[a..b].trim().parse::<f32>().ok()
            })
            .map_or(2.0, |mm| mm / 1000.0);
        Some(Self { diff: load("diff")?, arm: load("arm")?, nor: load("nor_gl")?, size })
    }

    fn add(&self, scene: &mut Scene, min_roughness: f32) -> rrender::Result<PhotoIds> {
        let mut arm = self.arm.clone();
        for px in arm.data.as_chunks_mut::<4>().0 {
            let g = px[1] as f32 / 255.0;
            px[1] = ((min_roughness + (1.0 - min_roughness) * g) * 255.0 + 0.5) as u8;
        }
        Ok(PhotoIds {
            diff: scene.add_texture(self.diff.clone())?,
            arm: scene.add_texture(arm)?,
            nor: scene.add_texture(self.nor.clone())?,
            size: self.size,
        })
    }
}

impl PhotoIds {
    fn material(&self, tint: Vec3) -> Material {
        Material { metallic_roughness_texture: Some(self.arm), ..Material::plastic(tint, 1.0) }
            .base_texture(self.diff)
            .normal_map(self.nor)
            .uv_scale(Vec2::splat(1.0 / self.size))
    }
}

const STONE_TILE: f32 = 4.3;

fn stone_textures(photo: Option<&PhotoSet>) -> (Texture, Texture, Texture) {
    let relief = |p: Vec2| -> (f32, f32, f32, f32, f32) {
        let big = pfbm(p, [6, 6], 4, 1);
        let mid = pfbm(p, [34, 34], 3, 2);
        let fine = pfbm(p, [170, 170], 2, 3);
        let pits = smooth(0.64, 0.8, pnoise(p * 150.0, [150, 150], 4)) * smooth(0.35, 0.6, mid);
        let c = pfbm(p, [11, 11], 5, 5);
        let crack = (1.0 - smooth(0.0, 0.01, (c - 0.5).abs())) * smooth(0.5, 0.62, pfbm(p, [9, 9], 2, 6));
        (0.004 * big + 0.0016 * mid + 0.0006 * fine - 0.0025 * pits - 0.003 * crack, big, mid, pits, crack)
    };
    const RES: u32 = 2048;
    let grid = sample_grid(RES, RES, |u, v| relief(Vec2::new(u, v)));
    let at = |u: f32, v: f32| grid[((v * RES as f32) as usize) * RES as usize + (u * RES as f32) as usize];
    let mean = photo.map_or(1.0, |p| {
        let n = (p.diff.width * p.diff.height) as f32;
        p.diff.data.as_chunks::<4>().0.iter().map(|c| srgb_to_linear(c[1] as f32 / 255.0)).sum::<f32>() / n
    });
    let color = images::texture(RES, RES, |u, v| {
        let p = Vec2::new(u, v);
        let (_, big, _, pits, crack) = at(u, v);
        let mid = pfbm(p, [21, 21], 3, 7);
        let mut c = Vec3::new(0.66, 0.58, 0.46).lerp(Vec3::new(0.58, 0.53, 0.45), smooth(0.35, 0.7, big));
        c *= 0.86 + 0.28 * mid;
        let iron = smooth(0.62, 0.8, pfbm_cells(p * 13.0 + Vec2::splat(9.0), [13, 13], 3, 8));
        c = c.lerp(Vec3::new(0.56, 0.40, 0.24), iron * 0.5);
        let streak = smooth(0.5, 0.72, pfbm(p, [52, 4], 4, 9)) * smooth(0.4, 0.7, pfbm(p, [4, 4], 2, 10));
        c = c.lerp(Vec3::new(0.38, 0.35, 0.31), streak * 0.3);
        c *= 1.0 - 0.45 * pits - 0.55 * crack;
        if let Some(photo) = photo {
            let g = bilinear(&photo.diff, u, v);
            let lum = srgb_to_linear(g[0]) * 0.3 + srgb_to_linear(g[1]) * 0.55 + srgb_to_linear(g[2]) * 0.15;
            c *= (1.0 + 0.25 * (lum / mean - 1.0)).clamp(0.75, 1.25);
        }
        srgb(c)
    });
    let heights: Vec<f32> = grid.iter().map(|g| g.0).collect();
    let mut normal = height_normals(RES, RES, 2.0 / STONE_TILE, &heights, true);
    if let Some(photo) = photo {
        for (k, px) in normal.data.as_chunks_mut::<4>().0.iter_mut().enumerate() {
            let (x, y) = (k as u32 % RES, k as u32 / RES);
            let q = bilinear(&photo.nor, (x as f32 + 0.5) / RES as f32, (y as f32 + 0.5) / RES as f32);
            let a = Vec3::new(px[0] as f32 / 127.5 - 1.0, px[1] as f32 / 127.5 - 1.0, px[2] as f32 / 127.5 - 1.0);
            let b = Vec3::new(q[0] * 2.0 - 1.0, q[1] * 2.0 - 1.0, q[2] * 2.0 - 1.0);
            let n =
                Vec3::new(a.x / a.z.max(0.1) + 0.5 * b.x / b.z.max(0.1), a.y / a.z.max(0.1) + 0.5 * b.y / b.z.max(0.1), 1.0).normalize();
            *px = [n.x, n.y, n.z, 1.0].map(|c| ((c * 0.5 + 0.5).clamp(0.0, 1.0) * 255.0 + 0.5) as u8);
            px[3] = 255;
        }
    }
    let arm = images::texture(RES, RES, |u, v| {
        let (_, _, mid, pits, crack) = at(u, v);
        let mut r = 0.7 + 0.18 * mid + 0.12 * pits + 0.1 * crack;
        if let Some(photo) = photo {
            r = 0.5 * r + 0.5 * bilinear(&photo.arm, u, v)[1];
        }
        [1.0, r.clamp(0.4, 1.0), 0.0, 1.0]
    });
    (color, normal, arm)
}

fn blotch_texture() -> Texture {
    images::texture(512, 512, |u, v| {
        let p = Vec2::new(u, v);
        let n = pfbm(p, [6, 6], 5, 91) * 0.75 + pnoise(p * 40.0, [40, 40], 92) * 0.25;
        [n, n, n, 1.0]
    })
}

fn blotch_texture_fine() -> Texture {
    images::texture(512, 512, |u, v| {
        let p = Vec2::new(u, v);
        let n = pfbm(p, [8, 8], 3, 95) * 0.5 + pfbm(p, [64, 16], 2, 96) * 0.5;
        [n, n, n, 1.0]
    })
}

fn grass_texture() -> Texture {
    images::texture(256, 256, |u, v| {
        let hue = if u < 0.55 {
            Vec3::new(0.42, 0.30, 0.13).lerp(Vec3::new(0.62, 0.50, 0.30), u / 0.55)
        } else if u < 0.82 {
            Vec3::new(0.26, 0.26, 0.10).lerp(Vec3::new(0.40, 0.36, 0.15), (u - 0.55) / 0.27)
        } else {
            Vec3::new(0.30, 0.20, 0.11)
        };
        srgb(hue * (0.45 + 0.55 * v.powf(0.7)))
    })
}

const TIER_NEAR: (f32, u32) = (160.0, 450);
const TIER_MID: (f32, u32) = (800.0, 320);
const TIER_FAR: (f32, u32) = (6400.0, 352);

fn ground_textures(size: f32, res: u32, hazy: bool, sun: Vec3) -> (Texture, Texture, Option<Texture>) {
    let at = move |u: f32, v: f32| Vec2::new(((u + 0.5).fract() - 0.5) * size, ((v + 0.5).fract() - 0.5) * size);
    let albedo = images::texture(res, res, |u, v| {
        let p = at(u, v);
        let a = ground_albedo(p);
        srgb(if hazy { a * (1.0 - haze(p.length())) } else { a })
    });
    let nres = if hazy { res / 2 } else { res };
    let normal = height_normals(nres, nres, 1.0 / size, &sample_grid(nres, nres, |u, v| ground_relief(at(u, v))), true);
    let glow = hazy.then(|| {
        images::texture(res / 4, res / 4, |u, v| {
            let p = at(u, v);
            srgb(horizon_color(p, sun) * 0.32 * haze(p.length()))
        })
    });
    (albedo, normal, glow)
}

fn weld_normals(positions: &[Vec3], keys: &[Vec3], indices: &[u32]) -> Vec<Vec3> {
    let mut map: HashMap<[i32; 3], u32> = HashMap::with_capacity(keys.len());
    let remap: Vec<u32> = keys
        .iter()
        .enumerate()
        .map(|(i, k)| {
            let q = (*k * 2.0e4).round();
            *map.entry([q.x as i32, q.y as i32, q.z as i32]).or_insert(i as u32)
        })
        .collect();
    let mut acc = vec![Vec3::ZERO; positions.len()];
    for t in indices.as_chunks::<3>().0 {
        let [a, b, c] = [t[0], t[1], t[2]].map(|i| positions[i as usize]);
        let n = (b - a).cross(c - a);
        for &i in t {
            acc[remap[i as usize] as usize] += n;
        }
    }
    remap.iter().map(|&r| acc[r as usize].normalize_or(Vec3::Y)).collect()
}

fn orient(positions: &[Vec3], indices: &mut [u32], reference: impl Fn(Vec3) -> Vec3) {
    for t in indices.as_chunks_mut::<3>().0 {
        let [a, b, c] = [t[0], t[1], t[2]].map(|i| positions[i as usize]);
        if (b - a).cross(c - a).dot(reference((a + b + c) / 3.0)) < 0.0 {
            t.swap(1, 2);
        }
    }
}

fn block_damage(q: Vec3, h: Vec3, chip: f32, off: Vec3, seed: u32) -> f32 {
    let w = 0.14f32.min(h.min_element());
    let t = [0, 1, 2].map(|i| smooth(h[i] - w, h[i], q[i].abs()));
    let edge = (t[0] + t[1] + t[2] - t[0].max(t[1]).max(t[2])).min(1.0);
    let p = q + off;
    let small = smooth(0.6, 0.63, fbm3(p * 7.0, 3, seed)) * 0.7 + smooth(0.64, 0.67, fbm3(p * 16.0, 2, seed + 7)) * 0.5;
    let big = smooth(0.52, 0.75, noise3(p * 1.7, seed + 1));
    let edge_loss = chip * edge * (0.7 * small + 1.6 * big);
    let pits = 0.012 * smooth(0.6, 0.85, fbm3(p * 3.0, 3, seed + 2));
    let grain = 0.005 * (fbm3(p * 18.0, 2, seed + 3) - 0.5);
    grain - edge_loss - pits
}

fn stone_block(size: Vec3, round: f32, chip: f32, seed: u32) -> Mesh {
    const STEP: f32 = 0.06;
    let h = size * 0.5;
    let r = round.clamp(0.004, h.min_element() * 0.8);
    let inner = h - Vec3::splat(r);
    let axis = |i: usize| -> Vec<f32> {
        let mut v: Vec<f32> = (0..3).map(|k| -h[i] + r * k as f32 / 3.0).collect();
        let n = (2.0 * inner[i] / STEP).ceil().max(1.0) as u32;
        v.extend((0..=n).map(|k| -inner[i] + 2.0 * inner[i] * k as f32 / n as f32));
        v.extend((1..=3).map(|k| if k == 3 { h[i] } else { inner[i] + r * k as f32 / 3.0 }));
        v
    };
    let samples = [axis(0), axis(1), axis(2)];
    let off = Vec3::new(hash(seed as i32, 1, 9), hash(seed as i32, 2, 9), hash(seed as i32, 3, 9)) * 100.0;
    let (mut positions, mut keys, mut dirs, mut uvs, mut indices) = (Vec::new(), Vec::new(), Vec::new(), Vec::new(), Vec::new());
    for (face, (n, sign, a, b)) in
        [(0usize, 1.0f32, 2usize, 1usize), (0, -1.0, 2, 1), (1, 1.0, 0, 2), (1, -1.0, 0, 2), (2, 1.0, 0, 1), (2, -1.0, 0, 1)]
            .into_iter()
            .enumerate()
    {
        let base = positions.len() as u32;
        let shift = Vec2::new(face as f32 * 0.37, face as f32 * 0.61);
        for &vb in &samples[b] {
            for &va in &samples[a] {
                let mut p = Vec3::ZERO;
                p[n] = sign * h[n];
                p[a] = va;
                p[b] = vb;
                let core = p.clamp(-inner, inner);
                let mut fnrm = Vec3::ZERO;
                fnrm[n] = sign;
                let dir = (p - core).normalize_or(fnrm);
                let q = core + dir * r;
                keys.push(q);
                dirs.push(dir);
                positions.push(q + dir * block_damage(q, h, chip, off, seed));
                uvs.push(Vec2::new(va * sign, vb) + shift);
            }
        }
        let w = samples[a].len() as u32;
        for j in 0..samples[b].len() as u32 - 1 {
            for i in 0..w - 1 {
                let (p00, p10, p01, p11) = (base + j * w + i, base + j * w + i + 1, base + (j + 1) * w + i, base + (j + 1) * w + i + 1);
                indices.extend([p00, p01, p11, p00, p11, p10]);
            }
        }
    }
    for t in indices.as_chunks_mut::<3>().0 {
        let [a, b, c] = [t[0], t[1], t[2]].map(|i| positions[i as usize]);
        let avg = dirs[t[0] as usize] + dirs[t[1] as usize] + dirs[t[2] as usize];
        if (b - a).cross(c - a).dot(avg) < 0.0 {
            t.swap(1, 2);
        }
    }
    let normals = weld_normals(&positions, &keys, &indices);
    Mesh { positions, normals, uvs, indices, ..Default::default() }
}

fn weather(mut mesh: Mesh, amount: f32, freq: f32, seed: u32) -> Mesh {
    let keys = mesh.positions.clone();
    for (p, n) in mesh.positions.iter_mut().zip(&mesh.normals) {
        let k = fbm3(*p * freq, 3, seed);
        let chip = smooth(0.62, 0.66, k);
        *p -= *n * (amount * chip + (0.004 + 0.1 * amount) * (fbm3(*p * freq * 4.0, 2, seed + 1) - 0.5));
    }
    mesh.normals = weld_normals(&mesh.positions, &keys, &mesh.indices);
    mesh
}

fn shaft_radius(y: f32) -> f32 {
    let t = (y / SHAFT_H).clamp(0.0, 1.0);
    R0 + (R1 - R0) * t + 0.02 * (PI * t).sin()
}

#[derive(Clone, Copy)]
enum End {
    Flat,
    Broken { jag: f32, tilt: Vec2 },
}

impl End {
    fn extent(self) -> f32 {
        match self {
            End::Flat => 0.0,
            End::Broken { jag, tilt } => jag + tilt.length() * R0 + 0.03,
        }
    }
}

#[derive(Clone)]
struct Drum {
    y0: f32,
    y1: f32,
    bottom: End,
    top: End,
    seed: u32,
    weather: f32,
}

impl Drum {
    fn surface(&self, xz: Vec2, top: bool) -> f32 {
        let (end, y, seed, s) = if top { (self.top, self.y1, self.seed, 1.0) } else { (self.bottom, self.y0, self.seed + 7, -1.0) };
        match end {
            End::Flat => y,
            End::Broken { jag, tilt } => {
                let o = Vec2::new(hash(seed as i32, 1, 5), hash(seed as i32, 2, 5)) * 100.0;
                y + s
                    * (tilt.dot(xz)
                        + jag * ((fbm2(xz * 1.2 + o, 4, seed) - 0.5) * 4.0).clamp(-1.0, 1.0)
                        + 0.04 * (fbm2(xz * 7.0 + o, 3, seed + 1) - 0.5))
            }
        }
    }

    fn radius(&self, th: f32, y: f32) -> f32 {
        const PU: f32 = 32.0;
        const BIG: i32 = 1 << 16;
        let f = (th / TAU * FLUTES as f32).fract();
        let flute = FLUTE_D * (1.0 - (2.0 * f - 1.0).powi(2)).max(0.0).sqrt();
        let arris = 1.0 - smooth(0.0, 0.16, f.min(1.0 - f));
        let uv = Vec2::new(th / TAU * PU, y * PU / (TAU * R0));
        let seed = self.seed;
        let chips = pfbm_cells(uv * 2.0, [64, BIG], 3, seed);
        let mut loss = arris * (0.001 + 0.008 * smooth(0.55, 0.8, chips));
        let decay = pfbm_cells(uv * 0.5, [16, BIG], 4, seed + 3);
        let splash = 1.0 + 1.5 * (-y.max(0.0) / 0.8).exp();
        loss += self.weather * 0.02 * smooth(0.58, 0.85, decay) * splash;
        for (j, end) in [(self.y0, self.bottom), (self.y1, self.top)] {
            if let End::Flat = end {
                let d = y - j;
                loss += 0.005 * (-(d / 0.015).powi(2)).exp();
                loss += 0.045 * (-(d / 0.06).powi(2)).exp() * smooth(0.5, 0.8, pnoise(uv * 3.0, [96, BIG], seed + 11));
            }
        }
        loss += 0.03 * smooth(0.8, 0.83, pnoise(uv * 0.25, [8, BIG], seed + 13)) * self.weather.min(1.5);
        let grain = 0.004 * (pfbm_cells(uv * 8.0, [256, BIG], 2, seed + 5) - 0.5);
        shaft_radius(y) - flute - loss + grain
    }

    fn mesh(&self) -> Mesh {
        let n = FLUTES * PER_FLUTE;
        let (eb, et) = (self.bottom.extent(), self.top.extent());
        let (lo, hi) = (self.y0 - eb, self.y1 + et);
        let steps = ((hi - lo) / 0.14).ceil().max(1.0) as u32;
        let mut rows: Vec<f32> = (0..=steps).map(|k| lo + (hi - lo) * k as f32 / steps as f32).collect();
        for (y, e) in [(self.y0, eb), (self.y1, et)] {
            if e > 0.0 {
                let m = (2.0 * e / 0.035).ceil() as u32;
                rows.extend((0..=m).map(|k| y - e + 2.0 * e * k as f32 / m as f32));
            }
        }
        for (y, end) in [(self.y0, self.bottom), (self.y1, self.top)] {
            if let End::Flat = end {
                rows.extend([0.012, 0.03, 0.06].iter().flat_map(|d| [y + d, y - d]));
            }
        }
        rows.retain(|&y| y >= lo && y <= hi);
        rows.sort_by(f32::total_cmp);
        rows.dedup_by(|a, b| (*a - *b).abs() < 0.004);

        let w = n + 1;
        let (mut positions, mut uvs) = (Vec::new(), Vec::new());
        for &ry in &rows {
            for s in 0..=n {
                let th = TAU * s as f32 / n as f32;
                let dir = Vec2::new(th.cos(), -th.sin());
                let xz0 = dir * shaft_radius(ry);
                let y = ry.min(self.surface(xz0, true)).max(self.surface(xz0, false));
                let r = self.radius(th, y);
                positions.push(Vec3::new(dir.x * r, y, dir.y * r));
                uvs.push(Vec2::new(th / TAU * STONE_TILE, y));
            }
        }
        let mut indices = Vec::new();
        for k in 0..rows.len() - 1 {
            for s in 0..n {
                let (a, b, c, d) = ((k * w + s) as u32, (k * w + s + 1) as u32, ((k + 1) * w + s) as u32, ((k + 1) * w + s + 1) as u32);
                indices.extend([a, b, d, a, d, c]);
            }
        }
        orient(&positions, &mut indices, |c| Vec3::new(c.x, 0.0, c.z));
        let mut side = Mesh::new(positions, indices).with_uvs(uvs);
        for k in 0..rows.len() {
            let (i, j) = (k * w, k * w + n);
            let nn = (side.normals[i] + side.normals[j]).normalize_or(side.normals[i]);
            (side.normals[i], side.normals[j]) = (nn, nn);
        }
        let last = rows.len() - 1;
        let top_rim = side.positions[last * w..(last + 1) * w].to_vec();
        let bottom_rim = side.positions[..w].to_vec();
        let mut mb = MeshBuilder::new();
        mb.add(&side, Affine3A::IDENTITY);
        let rings = |end: End| if let End::Flat = end { 2 } else { 10 };
        mb.add(&end_cap(&top_rim, |xz| self.surface(xz, true), true, rings(self.top)), Affine3A::IDENTITY);
        mb.add(&end_cap(&bottom_rim, |xz| self.surface(xz, false), false, rings(self.bottom)), Affine3A::IDENTITY);
        mb.build()
    }
}

fn end_cap(rim: &[Vec3], surf: impl Fn(Vec2) -> f32, up: bool, rings: usize) -> Mesh {
    let m = rim.len();
    let mut positions = vec![Vec3::new(0.0, surf(Vec2::ZERO), 0.0)];
    for k in 1..=rings {
        let f = k as f32 / rings as f32;
        for p in rim {
            let xz = Vec2::new(p.x, p.z) * f;
            positions.push(if k == rings { *p } else { Vec3::new(xz.x, surf(xz), xz.y) });
        }
    }
    let mut indices = Vec::new();
    for s in 0..m as u32 - 1 {
        indices.extend([0, 1 + s, 2 + s]);
    }
    for k in 0..rings as u32 - 1 {
        let (a, b) = (1 + k * m as u32, 1 + (k + 1) * m as u32);
        for s in 0..m as u32 - 1 {
            indices.extend([a + s, b + s, b + s + 1, a + s, b + s + 1, a + s + 1]);
        }
    }
    let n = if up { Vec3::Y } else { Vec3::NEG_Y };
    orient(&positions, &mut indices, |_| n);
    let uvs = positions.iter().map(|p| Vec2::new(p.x, p.z)).collect();
    Mesh::new(positions, indices).with_uvs(uvs)
}

fn capital(seed: u32, wear: f32) -> Mesh {
    let v = Vec2::new;
    let mut profile = vec![v(0.0, 0.0), v(0.595, 0.0), v(0.6, 0.06)];
    for k in 0..3 {
        let (y, dr) = (0.07 + 0.035 * k as f32, 0.004 * k as f32);
        profile.extend([v(0.6 + dr, y), v(0.625 + dr, y + 0.012), v(0.62 + dr, y + 0.03)]);
    }
    let (a, c, b) = (v(0.635, 0.175), v(0.86, 0.33), v(1.0, 0.43));
    profile.extend((1..=14).map(|k| {
        let t = k as f32 / 14.0;
        a * (1.0 - t) * (1.0 - t) + c * 2.0 * t * (1.0 - t) + b * t * t
    }));
    profile.extend([v(1.005, 0.455), v(0.98, 0.475), v(0.9, 0.48), v(0.0, 0.48)]);
    let mut echinus = mesh::lathe(&profile, 96);
    for (uv, p) in echinus.uvs.iter_mut().zip(&echinus.positions) {
        *uv = if p.y < 1e-4 || p.y > 0.4799 { Vec2::new(p.x, p.z) } else { Vec2::new(uv.x * 1.3 * STONE_TILE, uv.y) };
    }
    let echinus = weather(echinus, 0.035 * wear.sqrt(), 4.0 * wear.sqrt() * 1.5, seed);
    let mut mb = MeshBuilder::new();
    mb.add(&echinus, Affine3A::IDENTITY);
    mb.add(&stone_block(Vec3::new(2.05, 0.36, 2.05), 0.015, 0.04 * wear, seed + 1), Affine3A::from_translation(Vec3::new(0.0, 0.66, 0.0)));
    mb.build()
}

fn column_drums(height: f32, rng: &mut Rng) -> Vec<Drum> {
    let weather = rng.range(0.6, 1.4);
    let mut drums = Vec::new();
    let top = height.min(SHAFT_H);
    let mut y = 0.0;
    while y < top - 1e-3 {
        let mut y1 = (y + rng.range(0.95, 1.35)).min(SHAFT_H);
        if SHAFT_H - y1 < 0.6 {
            y1 = SHAFT_H;
        }
        let broken = height < y1;
        let (y1, end) = if broken {
            let jag = rng.range(0.3, 0.7).min((height - y) * 0.6);
            (height, End::Broken { jag, tilt: Vec2::from_angle(rng.sym(PI)) * rng.range(0.1, 0.45) })
        } else {
            (y1, End::Flat)
        };
        drums.push(Drum { y0: y, y1, bottom: End::Flat, top: end, seed: rng.seed(), weather });
        if broken {
            break;
        }
        y = y1;
    }
    drums
}

fn col_xz(i: usize, j: usize) -> Vec2 {
    Vec2::new((i as f32 - (NX - 1) as f32 * 0.5) * SPACING, (j as f32 - (NZ - 1) as f32 * 0.5) * SPACING)
}

#[derive(Default)]
struct Site {
    occupied: Vec<(Vec2, f32)>,
    holes: Vec<Vec2>,
    slab_top: Vec<f32>,
    short_grass: Vec<(Vec2, f32)>,
    broken_columns: Vec<Vec2>,
    drifts: Vec<Vec3>,
}

const SLABS: (usize, usize) = (34, 14);
const HOLE_SOIL: f32 = TOP - 0.19;

impl Site {
    fn free(&self, c: Vec2, r: f32) -> bool {
        self.occupied.iter().all(|&(q, qr)| q.distance(c) >= qr + r)
    }

    fn take(&mut self, c: Vec2, r: f32) {
        self.occupied.push((c, r));
    }

    fn in_hole(&self, c: Vec2, margin: f32) -> bool {
        self.holes.iter().any(|h| (*h - c).abs().max_element() < 0.62 + margin)
    }

    fn floor(&self, c: Vec2) -> f32 {
        let inner = STYLO - Vec2::splat(BLOCK_D);
        let cell = (c + inner) / (2.0 * inner) * Vec2::new(SLABS.0 as f32, SLABS.1 as f32);
        if self.slab_top.is_empty() || cell.min_element() < 0.0 || cell.x >= SLABS.0 as f32 || cell.y >= SLABS.1 as f32 {
            return TOP - 0.012;
        }
        let top = self.slab_top[cell.x as usize * SLABS.1 + cell.y as usize];
        if top.is_nan() { HOLE_SOIL } else { top }
    }
}

fn colonnade(scene: &mut Scene, mats: &Mats, rng: &mut Rng, site: &mut Site) -> rrender::Result<()> {
    const I: f32 = INTACT;
    let south = [I, 4.0, 1.0, 6.8, I, I, I, I, 2.0, 5.2, 0.6, 3.1, 1.4];
    let north = [7.5, 4.2, 2.0, I, I, 3.0, 0.8, 5.5, I, I, 2.6, 1.2, 3.8];
    let west = [I, I, 3.3, I];
    let east = [1.8, 0.5, 2.6, 0.9];
    let mut plans: Vec<(Vec2, f32, String)> = Vec::new();
    for i in 0..NX {
        plans.push((col_xz(i, 0), north[i], format!("column_north_{i}")));
        plans.push((col_xz(i, NZ - 1), south[i], format!("column_south_{i}")));
    }
    for j in 1..NZ - 1 {
        plans.push((col_xz(0, j), west[j - 1], format!("column_west_{j}")));
        plans.push((col_xz(NX - 1, j), east[j - 1], format!("column_east_{j}")));
    }
    let drums: Vec<Vec<Drum>> = plans.iter().map(|p| column_drums(p.1, rng)).collect();
    let flat: Vec<Drum> = drums.iter().flatten().cloned().collect();
    let meshes = rrender_model::par_map(&flat, Drum::mesh);
    let mut meshes = meshes.into_iter();
    let capitals: Vec<MeshId> = rrender_model::par_map(&[11u32, 23, 37, 41, 53, 67], |&s| capital(s, 1.0))
        .into_iter()
        .map(|m| scene.add_mesh(m))
        .collect::<rrender::Result<_>>()?;

    for (c, ((pos, height, name), drums)) in plans.iter().zip(&drums).enumerate() {
        let intact = *height >= SHAFT_H;
        let mat = match c % 11 {
            3 if *height > 4.0 => mats.stone[4],
            8 if *height > 4.0 => mats.stone[5],
            _ => mats.pick(rng),
        };
        if !intact {
            site.broken_columns.push(*pos);
        }
        let lean = if intact { 0.002 } else { rng.range(0.0, 0.022) };
        let lean_axis = Vec3::new(rng.sym(1.0), 0.0, rng.sym(1.0)).normalize_or(Vec3::X);
        let base = Affine3A::from_rotation_translation(Quat::from_axis_angle(lean_axis, lean), Vec3::new(pos.x, TOP, pos.y))
            * Affine3A::from_rotation_y(rng.sym(PI));
        let slip = if !intact && rng.next() < 0.45 { rng.range(0.03, 0.06) } else { 0.012 };
        let mut shift = Vec3::ZERO;
        for (k, _) in drums.iter().enumerate() {
            let mesh = scene.add_mesh(meshes.next().expect("one mesh per drum"))?;
            let t = base * Affine3A::from_translation(shift) * Affine3A::from_rotation_y(rng.sym(0.04 + slip));
            let drum_mat = if rng.next() < 0.3 { mats.pick(rng) } else { mat };
            put(scene, mesh, drum_mat, t, format!("{name}_drum_{k}"), SEM_TEMPLE);
            let dir = Vec2::from_angle(rng.sym(PI)) * slip * rng.range(0.6, 1.0);
            shift += Vec3::new(dir.x, 0.0, dir.y);
        }
        if intact {
            let t = Affine3A::from_translation(Vec3::new(pos.x + shift.x, TOP + SHAFT_H, pos.y + shift.z))
                * Affine3A::from_rotation_y(rng.sym(0.02));
            put(scene, capitals[rng.pick(capitals.len())], mat, t, format!("{name}_capital"), SEM_TEMPLE);
        }
    }
    entablature(scene, mats, rng)?;
    fallen_columns(scene, mats, rng, &capitals, site)?;
    column_fragments(scene, mats, rng, &plans, site)?;
    Ok(())
}

fn column_fragments(scene: &mut Scene, mats: &Mats, rng: &mut Rng, plans: &[(Vec2, f32, String)], site: &mut Site) -> rrender::Result<()> {
    let columns: Vec<Vec2> = plans.iter().map(|p| p.0).collect();
    let mut pieces: Vec<(Drum, Vec2, Vec2, bool, String)> = Vec::new();
    for (pos, height, name) in plans {
        if *height >= SHAFT_H {
            continue;
        }
        for k in 0..rng.pick(4) {
            let y0 = rng.range(height.min(6.0), SHAFT_H - 1.0);
            let len = rng.range(0.35, 0.8);
            let end = |rng: &mut Rng| End::Broken { jag: rng.range(0.08, 0.2), tilt: Vec2::from_angle(rng.sym(PI)) * rng.range(0.1, 0.5) };
            let (bottom, top) = (end(rng), end(rng));
            let d = Drum { y0, y1: y0 + len, bottom, top, seed: rng.seed(), weather: 1.2 };
            let c = *pos + Vec2::from_angle(rng.sym(PI)) * rng.range(1.4, 4.5);
            let on_top = (c.abs() - (STYLO - Vec2::splat(0.9))).max_element() < 0.0;
            let reach = len * 0.5 + R0 + 0.05;
            let clear = columns.iter().all(|q| q.distance(c) > R0 + reach + 0.1)
                && cella_wall_dist(c) > WALL_D * 0.5 + reach
                && !(on_top && site.in_hole(c, reach))
                && site.free(c, reach);
            if clear && (on_top || platform_dist(c) > reach + 0.3) {
                site.take(c, reach);
                pieces.push((d, c, Vec2::from_angle(rng.sym(PI)), on_top, format!("{name}_fragment_{k}")));
            }
        }
    }
    let meshes = rrender_model::par_map(&pieces, |p| p.0.mesh());
    for ((d, c, dir, on_top, name), m) in pieces.into_iter().zip(meshes) {
        let id = scene.add_mesh(m)?;
        let t = if on_top {
            lay_drum_on(&d, c, dir, rng.sym(PI), 0.03, [0.0; 2], &|p| site.floor(p))
        } else {
            lay_drum(&d, c, dir, rng.sym(PI), rng.range(0.06, 0.2))
        };
        put(scene, id, mats.pick(rng), t, name, SEM_DEBRIS);
    }
    Ok(())
}

fn entablature(scene: &mut Scene, mats: &Mats, rng: &mut Rng) -> rrender::Result<()> {
    let len = SPACING - 0.015;
    let architraves: Vec<MeshId> =
        rrender_model::par_map(&[1u32, 2, 3, 4], |&s| stone_block(Vec3::new(len, ARCH_H, ARCH_D), 0.02, 0.05, 300 + s))
            .into_iter()
            .map(|m| scene.add_mesh(m))
            .collect::<rrender::Result<_>>()?;
    let backing = scene.add_mesh(stone_block(Vec3::new(len, FRIEZE_H, 0.95), 0.02, 0.04, 310))?;
    let cornices: Vec<MeshId> = rrender_model::par_map(&[1u32, 2], |&s| stone_block(Vec3::new(len, 0.42, 2.1), 0.02, 0.06, 320 + s))
        .into_iter()
        .map(|m| scene.add_mesh(m))
        .collect::<rrender::Result<_>>()?;
    let triglyph = scene.add_mesh(triglyph(330))?;
    let metopes: Vec<MeshId> = rrender_model::par_map(&[1u32, 2, 3], |&s| metope(340 + s))
        .into_iter()
        .map(|m| scene.add_mesh(m))
        .collect::<rrender::Result<_>>()?;
    let taenia = scene.add_mesh(taenia(len, 350))?;
    let regula = scene.add_mesh(regula(355))?;
    let half_architrave = scene.add_mesh(stone_block(Vec3::new(len * 0.5 - 0.02, ARCH_H, ARCH_D), 0.02, 0.07, 305))?;

    let y = TOP + SHAFT_H + CAPITAL_H;
    let s = NZ - 1;
    let spans: Vec<(Vec2, Vec2, Vec3, bool, bool)> = [
        (col_xz(4, s), col_xz(5, s), Vec3::Z, true, true),
        (col_xz(5, s), col_xz(6, s), Vec3::Z, true, true),
        (col_xz(6, s), col_xz(7, s), Vec3::Z, true, false),
        (col_xz(3, 0), col_xz(4, 0), Vec3::NEG_Z, false, false),
        (col_xz(8, 0), col_xz(9, 0), Vec3::NEG_Z, true, false),
        (col_xz(0, 1), col_xz(0, 2), Vec3::NEG_X, false, false),
        (col_xz(0, 4), col_xz(0, 5), Vec3::NEG_X, false, false),
    ]
    .into_iter()
    .map(|(a, b, out, frieze, cornice)| {
        let t = Vec3::Y.cross(out);
        if (b - a).dot(Vec2::new(t.x, t.z)) < 0.0 { (b, a, out, frieze, cornice) } else { (a, b, out, frieze, cornice) }
    })
    .collect();
    for (k, &(a, b, out, frieze, cornice)) in spans.iter().enumerate() {
        let inner_start = spans.iter().any(|o| o.1.distance(a) < 0.01 && o.2 == out);
        let t = Vec3::Y.cross(out);
        let origin = Vec3::new(a.x, y, a.y) + out * (ARCH_D * 0.5);
        let frame = Affine3A::from_mat3_translation(Mat3::from_cols(t, Vec3::Y, out), origin);
        let at = |x: f32, y: f32, z: f32| frame * Affine3A::from_translation(Vec3::new(x, y, z));
        let jitter = |rng: &mut Rng| Affine3A::from_rotation_y(rng.sym(0.006)) * Affine3A::from_rotation_z(rng.sym(0.004));
        let mat = mats.pick(rng);
        let name = format!("entablature_{k}");
        let l = (b - a).length();
        let glyphs: Vec<f32> = if inner_start { vec![0.0, l * 0.5] } else { vec![l * 0.5] };
        if k == 3 {
            let first = at(l * 0.25 - 0.01, ARCH_H * 0.5, -ARCH_D * 0.5) * jitter(rng);
            put(scene, half_architrave, mat, first, format!("{name}_architrave_0"), SEM_TEMPLE);
            let sag = at(l, 0.0, 0.0)
                * Affine3A::from_rotation_z(0.022)
                * Affine3A::from_translation(Vec3::new(-l * 0.25 + 0.01, ARCH_H * 0.5, -ARCH_D * 0.5 - 0.04));
            put(scene, half_architrave, mat, sag, format!("{name}_architrave_1"), SEM_TEMPLE);
            continue;
        }
        put(
            scene,
            architraves[rng.pick(4)],
            mat,
            at(l * 0.5, ARCH_H * 0.5, -ARCH_D * 0.5) * jitter(rng),
            format!("{name}_architrave"),
            SEM_TEMPLE,
        );
        put(scene, taenia, mat, at(l * 0.5, ARCH_H, 0.0), format!("{name}_taenia"), SEM_TEMPLE);
        for (i, &x) in glyphs.iter().enumerate() {
            put(scene, regula, mat, at(x, ARCH_H, 0.0), format!("{name}_regula_{i}"), SEM_TEMPLE);
        }
        if !frieze {
            continue;
        }
        let fy = ARCH_H + 0.003;
        put(scene, backing, mat, at(l * 0.5, fy + FRIEZE_H * 0.5, -0.3 - 0.475), format!("{name}_frieze"), SEM_TEMPLE);
        for (i, &x) in glyphs.iter().enumerate() {
            put(scene, triglyph, mat, at(x, fy, 0.0) * jitter(rng), format!("{name}_triglyph_{i}"), SEM_TEMPLE);
        }
        for (i, x) in [l * 0.25, l * 0.75].into_iter().enumerate() {
            put(scene, metopes[rng.pick(3)], mat, at(x, fy, 0.0) * jitter(rng), format!("{name}_metope_{i}"), SEM_TEMPLE);
        }
        if cornice {
            let cy = fy + FRIEZE_H + 0.21 + 0.003;
            put(scene, cornices[rng.pick(2)], mat, at(l * 0.5, cy, 0.5 - 1.05) * jitter(rng), format!("{name}_cornice"), SEM_TEMPLE);
        }
    }
    Ok(())
}

fn triglyph(seed: u32) -> Mesh {
    let mut mb = MeshBuilder::new();
    mb.add(&stone_block(Vec3::new(0.85, 1.18, 0.26), 0.01, 0.02, seed), Affine3A::from_translation(Vec3::new(0.0, 0.59, -0.19)));
    for (k, x) in [-0.28f32, 0.0, 0.28].into_iter().enumerate() {
        mb.add(
            &stone_block(Vec3::new(0.19, 1.18, 0.07), 0.012, 0.012, seed + 1 + k as u32),
            Affine3A::from_translation(Vec3::new(x, 0.59, -0.035)),
        );
    }
    mb.add(&stone_block(Vec3::new(0.9, 0.12, 0.36), 0.01, 0.02, seed + 5), Affine3A::from_translation(Vec3::new(0.0, 1.24, -0.16)));
    mb.build()
}

fn metope(seed: u32) -> Mesh {
    let w = SPACING * 0.5 - 0.86;
    let mut mb = MeshBuilder::new();
    mb.add(&stone_block(Vec3::new(w, 1.18, 0.24), 0.015, 0.05, seed), Affine3A::from_translation(Vec3::new(0.0, 0.59, -0.2)));
    mb.add(&stone_block(Vec3::new(w + 0.02, 0.12, 0.36), 0.01, 0.02, seed + 1), Affine3A::from_translation(Vec3::new(0.0, 1.24, -0.16)));
    mb.build()
}

fn taenia(len: f32, seed: u32) -> Mesh {
    let mut mb = MeshBuilder::new();
    mb.add(&stone_block(Vec3::new(len, 0.09, 0.08), 0.01, 0.015, seed), Affine3A::from_translation(Vec3::new(0.0, -0.045, 0.0)));
    mb.build()
}

fn regula(seed: u32) -> Mesh {
    let mut mb = MeshBuilder::new();
    mb.add(&stone_block(Vec3::new(0.85, 0.05, 0.05), 0.008, 0.01, seed), Affine3A::from_translation(Vec3::new(0.0, -0.115, 0.012)));
    let gutta = mesh::lathe(&[Vec2::new(0.0, 0.0), Vec2::new(0.03, 0.0), Vec2::new(0.036, 0.05), Vec2::new(0.0, 0.05)], 12);
    for g in 0..6 {
        mb.add(&gutta, Affine3A::from_translation(Vec3::new(-0.35 + 0.14 * g as f32, -0.19, 0.012)));
    }
    mb.build()
}

fn lay_drum(d: &Drum, c: Vec2, dir: Vec2, roll: f32, sink: f32) -> Affine3A {
    lay_drum_on(d, c, dir, roll, sink, [0.0; 2], &ground)
}

fn lay_drum_on(d: &Drum, c: Vec2, dir: Vec2, roll: f32, sink: f32, lift: [f32; 2], height: &dyn Fn(Vec2) -> f32) -> Affine3A {
    let hl = (d.y1 - d.y0) * 0.5;
    let (e1, e2) = (c - dir * hl, c + dir * hl);
    let p1 = Vec3::new(e1.x, height(e1) + shaft_radius(d.y0) - sink + lift[0], e1.y);
    let p2 = Vec3::new(e2.x, height(e2) + shaft_radius(d.y1) - sink + lift[1], e2.y);
    let axis = (p2 - p1).normalize();
    let rot = Quat::from_rotation_arc(Vec3::Y, axis) * Quat::from_rotation_y(roll);
    Affine3A::from_rotation_translation(rot, (p1 + p2) * 0.5) * Affine3A::from_translation(Vec3::new(0.0, -(d.y0 + d.y1) * 0.5, 0.0))
}

fn fallen_columns(scene: &mut Scene, mats: &Mats, rng: &mut Rng, capitals: &[MeshId], site: &mut Site) -> rrender::Result<()> {
    let wedge = scene.add_mesh(stone_block(Vec3::new(0.55, 0.32, 0.45), 0.03, 0.08, 1180))?;
    let falls = [
        (col_xz(10, NZ - 1) + Vec2::new(0.4, 4.0), Vec2::new(0.25, 1.0).normalize(), 0.6, 7, true),
        (col_xz(6, 0) + Vec2::new(-0.5, -4.1), Vec2::new(-0.3, -1.0).normalize(), 0.8, 4, false),
        (col_xz(NX - 1, 2) + Vec2::new(4.0, -0.6), Vec2::new(1.0, -0.35).normalize(), 0.5, 3, false),
    ];
    for (f, &(start, dir, from, count, with_capital)) in falls.iter().enumerate() {
        let mut drums = Vec::new();
        let mut y = from;
        for _ in 0..count {
            let y1 = (y + rng.range(1.0, 1.3)).min(SHAFT_H);
            let broken = |rng: &mut Rng| {
                if rng.next() < 0.3 {
                    End::Broken { jag: rng.range(0.1, 0.3), tilt: Vec2::from_angle(rng.sym(PI)) * rng.range(0.1, 0.4) }
                } else {
                    End::Flat
                }
            };
            let (bottom, top) = (broken(rng), broken(rng));
            drums.push(Drum { y0: y, y1, bottom, top, seed: rng.seed(), weather: rng.range(1.0, 1.6) });
            y = y1;
        }
        let meshes = rrender_model::par_map(&drums, Drum::mesh);
        let mat = mats.pick(rng);
        let mut s = 0.0;
        let side = Vec2::new(-dir.y, dir.x);
        let circles =
            |c: Vec2, d: Vec2, len: f32, r: f32| [-1.0f32, -0.33, 0.33, 1.0].map(|t| (c + d * (t * (len * 0.5 - r * 0.5).max(0.0)), r));
        let mut gaps = Vec::new();
        for (k, (d, m)) in drums.iter().zip(meshes).enumerate() {
            let len = d.y1 - d.y0;
            let r = shaft_radius(d.y0);
            s += len * 0.5;
            let lateral = rng.sym(0.7) + if rng.next() < 0.35 { rng.sym(1.8) } else { 0.0 };
            let ddir = Vec2::from_angle(rng.sym(0.8) + if rng.next() < 0.35 { rng.sym(1.4) } else { 0.0 }).rotate(dir);
            let mut c = start + dir * s + side * lateral;
            while circles(c, ddir, len, r).iter().any(|&(p, pr)| !site.free(p, pr + 0.03)) {
                s += 0.1;
                c = start + dir * s + side * lateral;
            }
            for (p, pr) in circles(c, ddir, len, r) {
                site.take(p, pr);
            }
            let sink = rng.range(0.05, 0.12) + if rng.next() < 0.4 { rng.range(0.1, 0.3) } else { 0.0 };
            let id = scene.add_mesh(m)?;
            let t = if f == 0 && k == 2 {
                let e = c + ddir * (len * 0.5 - 0.15);
                let rot = Quat::from_rotation_y(rng.sym(PI)) * Quat::from_rotation_x(rng.sym(0.15));
                let wedge_t = Affine3A::from_rotation_translation(rot, rest_on_ground(e, Vec3::new(0.275, 0.16, 0.225), rot, 0.06));
                put(scene, wedge, mats.pick(rng), wedge_t, format!("fallen_{f}_wedge"), SEM_DEBRIS);
                lay_drum_on(d, c, ddir, rng.sym(PI), 0.04, [0.0, 0.26], &ground)
            } else {
                lay_drum(d, c, ddir, rng.sym(PI), sink)
            };
            put(scene, id, mat, t, format!("fallen_{f}_drum_{k}"), SEM_DEBRIS);
            let gap = if rng.next() < 0.35 { rng.range(1.5, 3.2) } else { rng.range(0.05, 0.6) };
            gaps.push(start + dir * (s + len * 0.5 + gap * 0.5) + side * rng.sym(1.2));
            s += len * 0.5 + gap;
        }
        let pieces: Vec<Drum> = gaps
            .iter()
            .map(|_| {
                let y0 = rng.range(1.0, 7.0);
                let end =
                    |rng: &mut Rng| End::Broken { jag: rng.range(0.06, 0.15), tilt: Vec2::from_angle(rng.sym(PI)) * rng.range(0.2, 0.6) };
                let (bottom, top) = (end(rng), end(rng));
                Drum { y0, y1: y0 + rng.range(0.25, 0.45), bottom, top, seed: rng.seed(), weather: 1.4 }
            })
            .collect();
        let piece_meshes = rrender_model::par_map(&pieces, Drum::mesh);
        for (k, ((d, m), &c)) in pieces.iter().zip(piece_meshes).zip(&gaps).enumerate() {
            let reach = R0 + 0.25;
            if !site.free(c, reach) || platform_dist(c) < reach + 0.3 {
                continue;
            }
            site.take(c, reach);
            let id = scene.add_mesh(m)?;
            put(
                scene,
                id,
                mat,
                lay_drum(d, c, Vec2::from_angle(rng.sym(PI)), rng.sym(PI), rng.range(0.1, 0.3)),
                format!("fallen_{f}_piece_{k}"),
                SEM_DEBRIS,
            );
        }
        if with_capital {
            let mut c = start + dir * (s + 0.9) + side * 0.4;
            while !site.free(c, 1.5) {
                c += dir * 0.1;
            }
            let tilt = Quat::from_rotation_x(PI + rng.sym(0.08)) * Quat::from_rotation_z(rng.sym(0.06));
            let t = Affine3A::from_rotation_translation(
                Quat::from_rotation_y(rng.sym(PI)) * tilt,
                Vec3::new(c.x, ground(c) + CAPITAL_H - 0.08, c.y),
            );
            put(scene, capitals[0], mat, t, format!("fallen_{f}_capital"), SEM_DEBRIS);
            site.take(c, 1.45);
        }
    }
    let loose = [(Vec2::new(-26.5, 13.0), 0.7, false), (Vec2::new(27.5, -9.0), 2.1, false), (Vec2::new(-12.0, -14.6), 0.2, true)];
    for (k, &(c, yaw, upright)) in loose.iter().enumerate() {
        let y0 = rng.range(2.0, 6.0);
        let top = if upright { End::Broken { jag: 0.2, tilt: Vec2::new(0.1, 0.05) } } else { End::Flat };
        let d = Drum { y0, y1: y0 + rng.range(0.9, 1.2), bottom: End::Flat, top, seed: rng.seed(), weather: 1.5 };
        let id = scene.add_mesh(d.mesh())?;
        let t = if upright {
            Affine3A::from_translation(Vec3::new(c.x, ground(c) - 0.1 - d.y0, c.y)) * Affine3A::from_rotation_y(yaw)
        } else {
            lay_drum(&d, c, Vec2::from_angle(yaw), rng.sym(PI), 0.08)
        };
        put(scene, id, mats.pick(rng), t, format!("loose_drum_{k}"), SEM_DEBRIS);
        site.take(c, if upright { R0 } else { 0.9 });
    }
    Ok(())
}

fn platform(scene: &mut Scene, mats: &Mats, rng: &mut Rng, site: &mut Site) -> rrender::Result<()> {
    let step_len = 1.25;
    let blocks: Vec<MeshId> = rrender_model::par_map(&(0..14u32).collect::<Vec<_>>(), |&s| {
        stone_block(Vec3::new(step_len, STEP_H, BLOCK_D), 0.012 + 0.006 * (s % 3) as f32, 0.05 + 0.012 * (s % 4) as f32, 500 + s)
    })
    .into_iter()
    .map(|m| scene.add_mesh(m))
    .collect::<rrender::Result<_>>()?;
    let mut tumbled = Vec::new();

    for k in 0..STEPS {
        let half = STYLO + Vec2::splat((STEPS - 1 - k) as f32 * STEP_D);
        let y = k as f32 * STEP_H;
        let core_half = half - Vec2::splat(BLOCK_D);
        let top = if k == STEPS - 1 { TOP - 0.3 } else { y + STEP_H };
        let outline =
            [Vec2::new(-core_half.x, -core_half.y), Vec2::new(core_half.x, -core_half.y), core_half, Vec2::new(-core_half.x, core_half.y)];
        let core = scene.add_mesh(mesh::extrude(&outline, top + 1.0))?;
        put(scene, core, mats.core, Affine3A::from_translation(Vec3::new(0.0, -1.0, 0.0)), format!("platform_core_{k}"), SEM_TEMPLE);
        let sides = [
            (Vec2::new(-half.x, half.y - BLOCK_D * 0.5), Vec2::X, 2.0 * half.x, Vec3::Z),
            (Vec2::new(-half.x, -half.y + BLOCK_D * 0.5), Vec2::X, 2.0 * half.x, Vec3::NEG_Z),
            (Vec2::new(half.x - BLOCK_D * 0.5, -half.y + BLOCK_D), Vec2::Y, 2.0 * (half.y - BLOCK_D), Vec3::X),
            (Vec2::new(-half.x + BLOCK_D * 0.5, -half.y + BLOCK_D), Vec2::Y, 2.0 * (half.y - BLOCK_D), Vec3::NEG_X),
        ];
        for (side, &(start, along, length, out)) in sides.iter().enumerate() {
            let n = (length / step_len).round().max(1.0) as usize;
            let mut cuts: Vec<f32> = (0..=n).map(|i| i as f32 * length / n as f32).collect();
            for c in cuts.iter_mut().take(n).skip(1) {
                *c += rng.sym(0.42) + if k % 2 == 1 { 0.3 } else { 0.0 };
            }
            for i in 0..n {
                let (s0, s1) = (cuts[i], cuts[i + 1]);
                let c = start + along * (s0 + s1) * 0.5;
                let world = Vec3::new(c.x, y + STEP_H * 0.5, c.y);
                let corner = smooth(9.0, 3.0, (c - Vec2::new(half.x, -half.y)).length())
                    .max(0.85 * smooth(8.0, 2.0, (c - Vec2::new(half.x, half.y)).length()));
                let p_missing = corner * (0.35 + 0.25 * k as f32) + if k == 0 { 0.05 } else { 0.045 };
                let gap = match (k, side) {
                    (2, 0) => [(12.5, 17.0), (19.0, 23.0), (1.5, 5.5)].iter().any(|&(a, b)| c.x > a && c.x < b),
                    (1, 0) => c.x > 17.5 && c.x < 23.5,
                    (2, 2) => [(3.5, 9.0), (-3.5, 0.5)].iter().any(|&(a, b)| c.y > a && c.y < b),
                    (1, 2) => c.y > 6.0 && c.y < 10.5,
                    _ => false,
                };
                let yaw = if out.x != 0.0 { PI * 0.5 } else { 0.0 };
                let mesh = blocks[rng.pick(blocks.len())];
                let scale = Vec3::new((s1 - s0 - 0.008) / step_len, 1.0, 1.0);
                if gap || rng.next() < p_missing {
                    let reach = if gap { rng.range(2.0, 5.5) + k as f32 * STEP_D } else { rng.range(1.0, 4.0) };
                    tumbled.push((mesh, scale, c + Vec2::new(out.x, out.z) * reach + along * rng.sym(0.8)));
                    continue;
                }
                let (settle, tilt, push) = match k {
                    0 => (rng.range(0.02, 0.12), 0.03, rng.range(0.0, 0.06)),
                    1 => (rng.range(0.0, 0.03), 0.012, rng.range(0.0, 0.025)),
                    _ => (rng.range(0.0, 0.012), 0.006, 0.0),
                };
                let rot = Quat::from_rotation_y(yaw + rng.sym(0.012) + if rng.next() < 0.5 { PI } else { 0.0 })
                    * Quat::from_rotation_x(rng.sym(tilt))
                    * Quat::from_rotation_z(rng.sym(tilt));
                let t = Affine3A::from_scale_rotation_translation(scale, rot, world - Vec3::Y * settle + out * push);
                put(scene, mesh, mats.pick(rng), t, format!("step_{k}_side_{side}_block_{i}"), SEM_TEMPLE);
            }
        }
    }
    for (i, (mesh, scale, c)) in tumbled.into_iter().enumerate() {
        let reach = 0.5 * Vec2::new(step_len * scale.x, BLOCK_D).length();
        if !site.free(c, reach) || platform_dist(c) < reach + 0.2 {
            continue;
        }
        site.take(c, reach);
        let rot = Quat::from_rotation_y(rng.sym(PI)) * Quat::from_rotation_x(rng.sym(0.25)) * Quat::from_rotation_z(rng.sym(0.25));
        let t = rest_on_ground(c, Vec3::new(step_len, STEP_H, BLOCK_D) * 0.5 * scale, rot, 0.07);
        put(
            scene,
            mesh,
            mats.pick(rng),
            Affine3A::from_scale_rotation_translation(scale, rot, t),
            format!("tumbled_step_block_{i}"),
            SEM_DEBRIS,
        );
    }

    let drift = scene.add_mesh(drift_patch(Vec2::new(1.6, 0.8), 1790))?;
    for k in 0..2 {
        let half = STYLO + Vec2::splat((STEPS - 1 - k) as f32 * STEP_D);
        let mut x = -half.x + 0.8;
        while x < 2.0 {
            let w = smooth(2.0, -12.0, x) * smooth(0.35, 0.55, fbm2(Vec2::new(x / 4.0, k as f32), 2, 1791));
            if rng.next() < w {
                let c = Vec2::new(x, half.y - STEP_D * 0.5);
                let t = Affine3A::from_scale_rotation_translation(
                    Vec3::new(rng.range(0.9, 1.4), rng.range(0.8, 1.3), 1.0),
                    Quat::from_rotation_y(rng.sym(0.1)),
                    Vec3::new(c.x, (k + 1) as f32 * STEP_H, c.y),
                );
                put(
                    scene,
                    drift,
                    mats.zones.map_or(mats.soil, |z| z[ZONE_MEADOW]),
                    t,
                    format!("soil_drift_{k}_{}", site.drifts.len()),
                    SEM_GROUND,
                );
                site.drifts.push(Vec3::new(c.x, (k + 1) as f32 * STEP_H + 0.06, c.y));
            }
            x += rng.range(1.0, 1.6);
        }
    }
    let slab_meshes: Vec<MeshId> = rrender_model::par_map(&(0..10u32).collect::<Vec<_>>(), |&s| {
        stone_block(Vec3::new(1.2, 0.3, 1.2), 0.02 + 0.008 * (s % 3) as f32, 0.03 + 0.01 * (s % 3) as f32, 600 + s)
    })
    .into_iter()
    .map(|m| scene.add_mesh(m))
    .collect::<rrender::Result<_>>()?;
    let halves: Vec<MeshId> =
        rrender_model::par_map(&(0..4u32).collect::<Vec<_>>(), |&s| stone_block(Vec3::new(0.6, 0.3, 1.2), 0.02, 0.05, 650 + s))
            .into_iter()
            .map(|m| scene.add_mesh(m))
            .collect::<rrender::Result<_>>()?;
    let inner = STYLO - Vec2::splat(BLOCK_D);
    let (nx, nz) = SLABS;
    let (sx, sz) = (2.0 * inner.x / nx as f32, 2.0 * inner.y / nz as f32);
    site.slab_top = vec![f32::NAN; nx * nz];
    let soils: Vec<MeshId> =
        (0..4u32).map(|s| scene.add_mesh(soil_patch(Vec2::new(sx, sz) + 0.05, 1750 + s))).collect::<rrender::Result<_>>()?;
    for i in 0..nx {
        for j in 0..nz {
            let c = Vec2::new(-inner.x + (i as f32 + 0.5) * sx, -inner.y + (j as f32 + 0.5) * sz);
            let near_column = (0..NX).any(|ci| (0..NZ).any(|cj| (col_xz(ci, cj) - c).abs().max_element() < 1.6));
            let under_wall = cella_wall_dist(c) < 1.1;
            let patch = smooth(0.55, 0.75, fbm2(c / 6.0, 3, 701));
            if !near_column && !under_wall && rng.next() < 0.06 + 0.5 * patch {
                site.holes.push(c);
                let t = Affine3A::from_rotation_translation(Quat::from_rotation_y(rng.pick(2) as f32 * PI), Vec3::new(c.x, TOP - 0.3, c.y));
                put(scene, soils[rng.pick(soils.len())], mats.soil, t, format!("slab_bed_{i}_{j}"), SEM_GROUND);
                continue;
            }
            let mat = mats.pick(rng);
            let sink = rng.range(0.0, 0.015) + 0.03 * patch;
            let tilt = 0.012 + 0.025 * patch + if rng.next() < 0.12 { 0.03 } else { 0.0 };
            let rot = |rng: &mut Rng| {
                Quat::from_rotation_y(rng.pick(4) as f32 * PI * 0.5 + rng.sym(0.01))
                    * Quat::from_rotation_x(rng.sym(tilt))
                    * Quat::from_rotation_z(rng.sym(tilt))
            };
            let scale = Vec3::new((sx - 0.01) / 1.2, 1.0, (sz - 0.01) / 1.2);
            site.slab_top[i * nz + j] = TOP - sink - 1.2 * tilt;
            if rng.next() < 0.1 && !near_column {
                site.slab_top[i * nz + j] = TOP - sink - 0.03 - 2.4 * tilt;
                for (h, dx) in [-0.25f32, 0.25].into_iter().enumerate() {
                    let r = Quat::from_rotation_x(rng.sym(tilt * 2.0)) * Quat::from_rotation_z(rng.sym(tilt * 2.0));
                    let p = Vec3::new(c.x + dx * sx * 1.02, TOP - 0.15 - sink - h as f32 * rng.range(0.0, 0.03), c.y);
                    let t = Affine3A::from_scale_rotation_translation(Vec3::new(scale.x * 0.98, 1.0, scale.z), r, p);
                    put(scene, halves[rng.pick(4)], mat, t, format!("slab_{i}_{j}_half_{h}"), SEM_TEMPLE);
                }
                continue;
            }
            let t = Affine3A::from_scale_rotation_translation(scale, rot(rng), Vec3::new(c.x, TOP - 0.15 - sink, c.y));
            put(scene, slab_meshes[rng.pick(slab_meshes.len())], mat, t, format!("slab_{i}_{j}"), SEM_TEMPLE);
        }
    }
    Ok(())
}

fn drift_patch(size: Vec2, seed: u32) -> Mesh {
    let o = Vec2::splat(seed as f32 * 2.9);
    mesh::heightfield(size, [16, 8], |x, z| {
        let (u, v) = (2.0 * x / size.x, 2.0 * z / size.y);
        let m = ((1.0 - u * u) * (1.0 - v * v)).max(0.0).powf(0.7);
        m * (0.16 + 0.05 * (fbm2(Vec2::new(x, z) * 3.0 + o, 3, seed) - 0.5)) - 0.015
    })
}

fn soil_patch(size: Vec2, seed: u32) -> Mesh {
    let o = Vec2::splat(seed as f32 * 3.7);
    mesh::heightfield(size, [12, 12], |x, z| {
        let (u, v) = (2.0 * x / size.x, 2.0 * z / size.y);
        0.1 + 0.06 * ((1.0 - u * u) * (1.0 - v * v)).max(0.0) + 0.04 * (fbm2(Vec2::new(x, z) * 4.0 + o, 3, seed) - 0.5)
    })
}

fn rest_on_ground(c: Vec2, h: Vec3, rot: Quat, sink: f32) -> Vec3 {
    let below = rest_height(h, rot);
    let g = [Vec2::ZERO, Vec2::new(h.x, h.z), Vec2::new(-h.x, h.z), Vec2::new(h.x, -h.z), Vec2::new(-h.x, -h.z)]
        .map(|o| ground(c + o * 0.7))
        .into_iter()
        .fold(f32::INFINITY, f32::min);
    Vec3::new(c.x, g + below - sink, c.y)
}

fn rest_height(h: Vec3, rot: Quat) -> f32 {
    let m = Mat3::from_quat(rot);
    m.x_axis.y.abs() * h.x + m.y_axis.y.abs() * h.y + m.z_axis.y.abs() * h.z
}

const CELLA: Vec2 = Vec2::new(13.6, 4.6);
const WALL_D: f32 = 0.9;

fn cella_wall_dist(p: Vec2) -> f32 {
    let q = p.abs();
    let long = if q.x <= CELLA.x { (q.y - CELLA.y).abs() } else { (q - CELLA).length() };
    let short = if q.y <= CELLA.y { (q.x - CELLA.x).abs() } else { (q - CELLA).length() };
    long.min(short)
}

fn cella(scene: &mut Scene, mats: &Mats, rng: &mut Rng, site: &mut Site) -> rrender::Result<()> {
    let course: Vec<MeshId> =
        rrender_model::par_map(&(0..10u32).collect::<Vec<_>>(), |&s| stone_block(Vec3::new(1.25, 0.5, WALL_D), 0.012, 0.075, 800 + s))
            .into_iter()
            .map(|m| scene.add_mesh(m))
            .collect::<rrender::Result<_>>()?;
    let orthostats: Vec<MeshId> =
        rrender_model::par_map(&(0..4u32).collect::<Vec<_>>(), |&s| stone_block(Vec3::new(1.25, 0.9, WALL_D), 0.012, 0.08, 820 + s))
            .into_iter()
            .map(|m| scene.add_mesh(m))
            .collect::<rrender::Result<_>>()?;
    let walls = [
        (Vec2::new(-CELLA.x - WALL_D * 0.5, CELLA.y), Vec2::X, 2.0 * CELLA.x + WALL_D, 0.0, 0.0),
        (Vec2::new(-CELLA.x - WALL_D * 0.5, -CELLA.y), Vec2::X, 2.0 * CELLA.x + WALL_D, 0.0, 0.0),
        (Vec2::new(-CELLA.x, -CELLA.y + WALL_D * 0.5), Vec2::Y, 2.0 * CELLA.y - WALL_D, 0.0, 0.0),
        (
            Vec2::new(CELLA.x, -CELLA.y + WALL_D * 0.5),
            Vec2::Y,
            2.0 * CELLA.y - WALL_D,
            CELLA.y - WALL_D * 0.5 - 1.3,
            CELLA.y - WALL_D * 0.5 + 1.3,
        ),
    ];
    let mut fallen = 0;
    for (w, &(start, along, length, door0, door1)) in walls.iter().enumerate() {
        let mut level = TOP - 0.01;
        for course_k in 0..7 {
            let h = if course_k == 0 { 0.9 } else { 0.5 };
            let n = (length / 1.25).round() as usize;
            let mut cuts: Vec<f32> = (0..=n).map(|i| i as f32 * length / n as f32).collect();
            let shift = if course_k % 2 == 1 { 0.6 } else { 0.0 };
            for c in cuts.iter_mut().take(n).skip(1) {
                *c = (*c + shift + rng.sym(0.2)).clamp(0.0, length);
            }
            cuts.sort_by(f32::total_cmp);
            for i in 0..n {
                let (s0, s1) = (cuts[i], cuts[i + 1]);
                if s1 - s0 < 0.3 {
                    continue;
                }
                let mid = (s0 + s1) * 0.5;
                if door1 > door0 && mid > door0 - 0.3 && mid < door1 + 0.3 {
                    continue;
                }
                let c = start + along * mid;
                let standing = -0.6 + 4.2 * fbm2(c / 7.0 + Vec2::splat(w as f32 * 3.1), 3, 811)
                    - 1.2 * smooth(9.0, 3.0, (c - Vec2::new(13.6, -4.6)).length())
                    + 1.6 * (hash(i as i32, course_k, 812 + w as u32) - 0.5);
                if (course_k as f32) > standing {
                    if course_k as f32 <= standing + 1.0 && rng.next() < 0.3 && fallen < 18 {
                        let side = if rng.next() < 0.5 { 1.0 } else { -1.0 };
                        let normal = Vec2::new(-along.y, along.x) * side;
                        let p = c + normal * rng.range(1.0, 2.2) + along * rng.sym(0.6);
                        let scale = Vec3::new((s1 - s0) / 1.25, 1.0, 1.0);
                        let reach = 0.5 * Vec2::new(1.25 * scale.x, WALL_D).length();
                        let columns_clear = (0..NX).all(|i| (0..NZ).all(|j| col_xz(i, j).distance(p) > R0 + reach));
                        if !site.free(p, reach) || site.in_hole(p, reach) || !columns_clear || cella_wall_dist(p) < WALL_D * 0.5 + reach {
                            continue;
                        }
                        site.take(p, reach);
                        let rot = Quat::from_rotation_y(rng.sym(PI)) * Quat::from_rotation_x(rng.sym(0.06));
                        let y = site.floor(p) + rest_height(Vec3::new(0.625, 0.25, WALL_D * 0.5) * scale, rot) - 0.015;
                        let t = Affine3A::from_scale_rotation_translation(scale, rot, Vec3::new(p.x, y, p.y));
                        put(scene, course[rng.pick(course.len())], mats.pick(rng), t, format!("fallen_wall_block_{fallen}"), SEM_DEBRIS);
                        fallen += 1;
                    }
                    continue;
                }
                let top_course = course_k as f32 + 1.0 > standing;
                let loose = if top_course { 2.5 } else { 0.4 };
                let yaw = if along.x != 0.0 { 0.0 } else { PI * 0.5 };
                let rot = Quat::from_rotation_y(yaw + rng.sym(0.012 * loose) + if rng.next() < 0.5 { PI } else { 0.0 });
                let nrm = Vec2::new(-along.y, along.x) * rng.sym(0.03 * loose);
                let p = Vec3::new(c.x + nrm.x, level + h * 0.5, c.y + nrm.y);
                let scale = Vec3::new((s1 - s0 - 0.01) / 1.25, 1.0, 1.0);
                let mesh = if course_k == 0 { orthostats[rng.pick(4)] } else { course[rng.pick(course.len())] };
                put(
                    scene,
                    mesh,
                    mats.pick(rng),
                    Affine3A::from_scale_rotation_translation(scale, rot, p),
                    format!("cella_wall_{w}_course_{course_k}_block_{i}"),
                    SEM_TEMPLE,
                );
            }
            level += h;
        }
    }
    Ok(())
}

fn rock(seed: u32, segments: u32) -> Mesh {
    let mut m = Mesh::uv_sphere(1.0, segments, segments / 2);
    let keys = m.positions.clone();
    let mut rng = Rng::new(seed as u64);
    let planes: Vec<(Vec3, f32)> = (0..4).map(|_| (rng.unit(), rng.range(0.55, 0.85))).collect();
    let off = Vec3::splat(seed as f32 * 0.137);
    let stretch = Vec3::new(rng.range(0.9, 1.4), rng.range(0.5, 0.8), rng.range(0.7, 1.1));
    for p in &mut m.positions {
        let d = p.normalize();
        let s = 0.75 + 0.5 * fbm3(d * 1.6 + off, 4, seed) + 0.06 * (fbm3(d * 7.0 + off, 2, seed + 1) - 0.5);
        let mut q = d * s;
        for &(n, dist) in &planes {
            let e = q.dot(n) - dist;
            if e > 0.0 {
                q -= n * e;
            }
        }
        if q.y < -0.25 {
            q.y = -0.25 + (q.y + 0.25) * 0.35;
        }
        *p = q * stretch;
    }
    m.normals = weld_normals(&m.positions, &keys, &m.indices);
    m
}

fn fractured(mut block: Mesh, size: Vec3, seed: u32, two: bool, wedge: f32) -> Mesh {
    let h = size * 0.5;
    let keys = block.positions.clone();
    let o = Vec3::splat(seed as f32 * 1.37);
    for p in &mut block.positions {
        let jag = 0.12 * h.x.min(0.4) * (((fbm3(*p * 2.5 + o, 2, seed) - 0.5) * 6.0).round() / 3.0);
        let cut = h.x * 0.8 - wedge * (p.y + h.y) + jag;
        p.x = p.x.min(cut);
        if two {
            let jag = 0.1 * h.z.min(0.4) * (((fbm3(*p * 2.5 + o, 2, seed + 1) - 0.5) * 6.0).round() / 3.0);
            p.z = p.z.max(-h.z * 0.75 + jag);
        }
    }
    block.normals = weld_normals(&block.positions, &keys, &block.indices);
    block
}

fn cornice_fragment(seed: u32) -> Mesh {
    let size = Vec3::new(1.4, 0.42, 1.6);
    let mut mb = MeshBuilder::new();
    mb.add(&fractured(stone_block(size, 0.012, 0.1, seed), size, seed, false, 0.2), Affine3A::from_translation(Vec3::Y * 0.21));
    let gutta = mesh::lathe(&[Vec2::new(0.0, 0.0), Vec2::new(0.025, 0.0), Vec2::new(0.03, 0.04), Vec2::new(0.0, 0.04)], 10);
    for m in 0..2 {
        let x = -0.42 + 0.85 * m as f32;
        mb.add(&stone_block(Vec3::new(0.72, 0.05, 0.9), 0.006, 0.02, seed + 1 + m), Affine3A::from_translation(Vec3::new(x, -0.025, 0.2)));
        for gx in 0..6 {
            for gz in 0..3 {
                let p = Vec3::new(x - 0.3 + 0.12 * gx as f32, -0.09, 0.2 - 0.3 + 0.3 * gz as f32);
                mb.add(&gutta, Affine3A::from_translation(p));
            }
        }
    }
    mb.build()
}

fn debris(scene: &mut Scene, mats: &Mats, rng: &mut Rng, site: &mut Site) -> rrender::Result<()> {
    let fragments: Vec<(MeshId, Vec3)> = rrender_model::par_map(&(0..18u32).collect::<Vec<_>>(), |&s| {
        let mut r = Rng::new(900 + s as u64);
        let big = r.range(0.0, 1.0).powi(2);
        let size = Vec3::new(r.range(0.3, 1.0), r.range(0.2, 0.45), r.range(0.3, 0.7)) * (0.5 + 1.6 * big);
        let block = stone_block(size, 0.012, 0.08 + 0.05 * r.next(), 900 + s);
        let mesh = match s % 3 {
            0 => block,
            1 => fractured(block, size, s, r.next() < 0.5, 0.0),
            _ => fractured(block, size, s, false, r.range(0.5, 0.9)),
        };
        (mesh, size)
    })
    .into_iter()
    .map(|(m, s)| Ok((scene.add_mesh(m)?, s)))
    .collect::<rrender::Result<_>>()?;
    let rocks: Vec<MeshId> = rrender_model::par_map(&(0..8u32).collect::<Vec<_>>(), |&s| rock(1000 + s, 40))
        .into_iter()
        .map(|m| scene.add_mesh(m))
        .collect::<rrender::Result<_>>()?;
    let pebbles: Vec<MeshId> = rrender_model::par_map(&(0..6u32).collect::<Vec<_>>(), |&s| rock(1100 + s, 12))
        .into_iter()
        .map(|m| scene.add_mesh(m))
        .collect::<rrender::Result<_>>()?;

    for i in 0..90 {
        let edge = rng.next();
        let along = rng.sym(1.0);
        let c = if edge < 0.5 {
            Vec2::new(along * (BASE_HALF.x + 3.0), (if edge < 0.25 { 1.0 } else { -1.0 }) * (BASE_HALF.y + rng.range(0.4, 7.0)))
        } else {
            Vec2::new((if edge < 0.75 { 1.0 } else { -1.0 }) * (BASE_HALF.x + rng.range(0.4, 6.0)), along * (BASE_HALF.y + 2.0))
        };
        let (mesh, size) = fragments[rng.pick(fragments.len())];
        let s = rng.range(0.7, 1.2);
        let reach = Vec2::new(size.x, size.z).length() * 0.5 * s;
        if !site.free(c, reach) || platform_dist(c) < reach + 0.05 {
            continue;
        }
        site.take(c, reach);
        let rot = Quat::from_rotation_y(rng.sym(PI)) * Quat::from_rotation_x(rng.sym(0.35)) * Quat::from_rotation_z(rng.sym(0.35));
        let sink = size.y * s * if rng.next() < 0.3 { rng.range(0.3, 0.6) } else { 0.12 };
        let p = rest_on_ground(c, size * 0.5 * s, rot, sink);
        put(
            scene,
            mesh,
            mats.pick(rng),
            Affine3A::from_scale_rotation_translation(Vec3::splat(s), rot, p),
            format!("fragment_{i}"),
            SEM_DEBRIS,
        );
    }
    let cornice = scene.add_mesh(cornice_fragment(970))?;
    let triglyph_piece = scene.add_mesh(fractured(triglyph(975), Vec3::new(0.9, 1.3, 0.4), 975, false, 0.3))?;
    for (k, (mesh, c, reach)) in
        [(cornice, col_xz(8, NZ - 1) + Vec2::new(0.6, 6.2), 1.1), (triglyph_piece, col_xz(7, NZ - 1) + Vec2::new(1.9, 5.0), 0.8)]
            .into_iter()
            .enumerate()
    {
        if !site.free(c, reach) {
            continue;
        }
        site.take(c, reach);
        let rot = if k == 0 {
            Quat::from_rotation_y(rng.sym(PI)) * Quat::from_rotation_z(PI + rng.sym(0.08))
        } else {
            Quat::from_rotation_y(rng.sym(PI)) * Quat::from_rotation_x(-PI * 0.5 + rng.sym(0.08))
        };
        let lift = if k == 0 { 0.4 } else { 0.25 };
        let t = Affine3A::from_rotation_translation(rot, Vec3::new(c.x, ground(c) + lift, c.y));
        put(scene, mesh, mats.pick(rng), t, ["fallen_cornice", "fallen_triglyph"][k], SEM_DEBRIS);
    }
    for (b, &col) in site.broken_columns.clone().iter().enumerate() {
        for k in 0..28 {
            let p = col + Vec2::from_angle(rng.sym(PI)) * (R0 + 0.1 + rng.range(0.0, 1.4).powi(2));
            if (p.abs() - (STYLO - Vec2::splat(0.2))).max_element() > 0.0 || !site.free(p, 0.0) || cella_wall_dist(p) < WALL_D * 0.5 + 0.1 {
                continue;
            }
            let s = rng.range(0.02, 0.14) * if k % 7 == 0 { 2.0 } else { 1.0 };
            let rot = Quat::from_rotation_y(rng.sym(PI)) * Quat::from_rotation_x(rng.sym(0.6));
            let t = Affine3A::from_scale_rotation_translation(Vec3::splat(s), rot, Vec3::new(p.x, site.floor(p) + s * 0.1, p.y));
            put(scene, pebbles[rng.pick(pebbles.len())], mats.pick(rng), t, format!("column_chips_{b}_{k}"), SEM_DEBRIS);
        }
    }
    for i in 0..30 {
        let c = Vec2::new(rng.sym(STYLO.x - 1.5), rng.sym(STYLO.y - 1.5));
        let (mesh, size) = fragments[rng.pick(fragments.len())];
        let s = rng.range(0.4, 0.8);
        let reach = Vec2::new(size.x, size.z).length() * 0.5 * s;
        let clear = (0..NX).all(|i| (0..NZ).all(|j| col_xz(i, j).distance(c) > R0 + reach + 0.05))
            && cella_wall_dist(c) > WALL_D * 0.5 + reach
            && !site.in_hole(c, reach)
            && site.free(c, reach);
        if !clear {
            continue;
        }
        site.take(c, reach);
        let rot = Quat::from_rotation_y(rng.sym(PI)) * Quat::from_rotation_x(rng.sym(0.06));
        let below = rest_height(size * 0.5 * s, rot) - 0.01 + site.floor(c) - TOP;
        put(
            scene,
            mesh,
            mats.pick(rng),
            Affine3A::from_scale_rotation_translation(Vec3::splat(s), rot, Vec3::new(c.x, TOP + below - 0.02, c.y)),
            format!("stylobate_fragment_{i}"),
            SEM_DEBRIS,
        );
    }
    for i in 0..260 {
        let r = 12.0 + 70.0 * rng.next().powf(1.5);
        let c = Vec2::from_angle(rng.sym(PI)) * r;
        if platform_dist(c) < 1.0 {
            continue;
        }
        let s = if i < 30 { rng.range(0.5, 1.6) } else { rng.range(0.12, 0.45) };
        if !site.free(c, s * 1.3) {
            continue;
        }
        site.take(c, s * 1.3);
        let rot = Quat::from_rotation_y(rng.sym(PI)) * Quat::from_rotation_x(rng.sym(0.2));
        let p = Vec3::new(c.x, ground(c) + s * rng.range(-0.05, 0.12), c.y);
        put(
            scene,
            rocks[rng.pick(rocks.len())],
            mats.rock,
            Affine3A::from_scale_rotation_translation(Vec3::splat(s), rot, p),
            format!("rock_{i}"),
            SEM_ROCK,
        );
    }
    let spots = |rng: &mut Rng| -> Vec2 {
        match rng.pick(4) {
            0 | 1 => {
                let along = rng.sym(1.0);
                let o = rng.range(0.0, 3.5).powf(1.3);
                if rng.next() < 0.6 {
                    Vec2::new(along * (BASE_HALF.x + o), (if rng.next() < 0.5 { 1.0 } else { -1.0 }) * (BASE_HALF.y + o))
                } else {
                    Vec2::new((if rng.next() < 0.5 { 1.0 } else { -1.0 }) * (BASE_HALF.x + o), along * (BASE_HALF.y + o))
                }
            }
            2 => {
                let x = rng.range(23.0, 60.0);
                Vec2::new(x, path_center(x) + rng.sym(1.0))
            }
            _ => EYE + Vec2::from_angle(rng.sym(PI)) * rng.range(1.0, 14.0),
        }
    };
    for i in 0..9000 {
        let c = if i < 4000 {
            spots(rng)
        } else {
            EYE + (TARGET - EYE).normalize() * rng.range(1.0, 16.0) + Vec2::new(rng.sym(9.0), rng.sym(9.0))
        };
        if platform_dist(c) < 0.05 || rng.next() < grassiness(c) * 0.7 || !site.free(c, 0.0) {
            continue;
        }
        let s = if i % 5 == 0 { rng.range(0.04, 0.12) } else { rng.range(0.01, 0.03) };
        let rot = Quat::from_rotation_y(rng.sym(PI)) * Quat::from_rotation_x(rng.sym(0.6));
        let p = Vec3::new(c.x, ground(c) + s * rng.range(-0.1, 0.1), c.y);
        let (mesh, mat) = if rng.next() < 0.5 {
            (pebbles[rng.pick(pebbles.len())], mats.rock)
        } else {
            (pebbles[rng.pick(pebbles.len())], mats.pick(rng))
        };
        put(scene, mesh, mat, Affine3A::from_scale_rotation_translation(Vec3::splat(s), rot, p), format!("stone_{i}"), SEM_DEBRIS);
    }
    for i in 0..250 {
        let c = Vec2::new(rng.sym(STYLO.x - 0.3), rng.sym(STYLO.y - 0.3));
        if !site.free(c, 0.05) || cella_wall_dist(c) < WALL_D * 0.5 + 0.1 {
            continue;
        }
        let s = rng.range(0.02, 0.1);
        let rot = Quat::from_rotation_y(rng.sym(PI)) * Quat::from_rotation_x(rng.sym(0.5));
        put(
            scene,
            pebbles[rng.pick(pebbles.len())],
            mats.pick(rng),
            Affine3A::from_scale_rotation_translation(Vec3::splat(s), rot, Vec3::new(c.x, site.floor(c) + s * 0.15, c.y)),
            format!("chip_{i}"),
            SEM_DEBRIS,
        );
    }
    let view = (TARGET - EYE).normalize().to_angle();
    let mut walls: Vec<Vec<Vec2>> = Vec::new();
    for (k, &r0) in TERRACES.iter().enumerate() {
        let mut a = -1.9 + rng.sym(0.05);
        let mut wall = Vec::new();
        while a < 1.9 {
            wall.push(Vec2::from_angle(view + a) * (terrace_radius(k, a) - 0.6));
            a += rng.range(20.0, 40.0) / r0;
        }
        walls.push(wall);
    }
    for k in 0..4 {
        let a = view - 0.25 + 0.17 * k as f32 + rng.sym(0.03);
        let (r0, r1) = (rng.range(215.0, 240.0), rng.range(290.0, 330.0));
        walls.push(vec![
            Vec2::from_angle(a) * r0,
            Vec2::from_angle(a + rng.sym(0.03)) * (r0 + r1) * 0.5,
            Vec2::from_angle(a + rng.sym(0.04)) * r1,
        ]);
    }
    let mut stones = 0;
    for (w, wall) in walls.iter().enumerate() {
        for seg in wall.windows(2) {
            let len = seg[0].distance(seg[1]);
            for k in 0..(len / 0.45) as usize {
                if fbm2(seg[0] * 0.05 + Vec2::splat(k as f32 * 0.1), 2, 1950) < 0.3 {
                    continue;
                }
                let c = seg[0].lerp(seg[1], k as f32 * 0.45 / len) + Vec2::new(rng.sym(0.1), rng.sym(0.1));
                let side = rel_angle(c).abs();
                if side > 0.5 && rng.next() < 0.5 * smooth(0.5, 1.8, side) {
                    continue;
                }
                for layer in 0..if side < 0.6 { 2 } else { 1 } {
                    let s = rng.range(0.25, 0.4);
                    let rot = Quat::from_rotation_y(rng.sym(PI)) * Quat::from_rotation_x(rng.sym(0.3));
                    let p = Vec3::new(c.x, ground(c) + s * 0.3 + layer as f32 * 0.38, c.y);
                    let t = Affine3A::from_scale_rotation_translation(Vec3::splat(s), rot, p);
                    put(scene, pebbles[rng.pick(pebbles.len())], mats.rock, t, format!("field_wall_{w}_stone_{stones}"), SEM_ROCK);
                    stones += 1;
                }
            }
        }
    }
    for i in 0..7000 {
        let c = EYE + (TARGET - EYE).normalize() * rng.range(2.0, 20.0) + Vec2::new(rng.sym(10.0), rng.sym(10.0));
        if grassiness(c) > 0.25 || platform_dist(c) < 0.1 || !site.free(c, 0.02) {
            continue;
        }
        let s = rng.range(0.005, 0.05) * if i % 9 == 0 { 2.0 } else { 1.0 };
        let rot = Quat::from_rotation_y(rng.sym(PI)) * Quat::from_rotation_x(rng.sym(0.8));
        let mat = if i % 3 == 0 { mats.rock } else { mats.pick(rng) };
        let t = Affine3A::from_scale_rotation_translation(Vec3::splat(s), rot, Vec3::new(c.x, ground(c) + s * 0.1, c.y));
        put(scene, pebbles[rng.pick(pebbles.len())], mat, t, format!("pebble_{i}"), SEM_DEBRIS);
    }
    for (h, &c) in site.holes.iter().enumerate() {
        for k in 0..rng.pick(4) + 1 {
            let p = c + Vec2::new(rng.sym(0.45), rng.sym(0.45));
            let s = rng.range(0.04, 0.14);
            let rot = Quat::from_rotation_y(rng.sym(PI)) * Quat::from_rotation_x(rng.sym(0.5));
            let t = Affine3A::from_scale_rotation_translation(Vec3::splat(s), rot, Vec3::new(p.x, HOLE_SOIL + s * 0.1, p.y));
            put(scene, pebbles[rng.pick(pebbles.len())], mats.pick(rng), t, format!("slab_bed_{h}_rubble_{k}"), SEM_DEBRIS);
        }
    }
    Ok(())
}

fn hero(scene: &mut Scene, mats: &Mats, rng: &mut Rng, site: &mut Site) -> rrender::Result<()> {
    let fwd = (TARGET - EYE).normalize();
    let right = Vec2::new(-fwd.y, fwd.x);
    let c = EYE + fwd * 9.2 + right * 1.8;
    let cap = scene.add_mesh(capital(97, 1.6))?;
    let sun = sun_direction();
    let n = (Vec2::new(sun.x, sun.z).normalize() - fwd).normalize();
    let yaw = -n.y.atan2(n.x);
    let rot = Quat::from_rotation_y(yaw) * Quat::from_rotation_z(0.28) * Quat::from_rotation_x(PI + 0.06);
    let t = Affine3A::from_rotation_translation(rot, Vec3::new(c.x, ground(c) + CAPITAL_H - 0.3, c.y));
    put(scene, cap, mats.stone[1], t, "hero_capital", SEM_DEBRIS);
    site.take(c, 1.45);
    let b = c + right * 1.9 - fwd * 0.4;
    let size = Vec3::new(1.0, 0.55, 0.7);
    let block = scene.add_mesh(fractured(stone_block(size, 0.008, 0.06, 98), size, 98, true, 0.25))?;
    let rot = Quat::from_rotation_y(rng.sym(PI)) * Quat::from_rotation_z(0.22);
    put(
        scene,
        block,
        mats.stone[0],
        Affine3A::from_rotation_translation(rot, rest_on_ground(b, size * 0.5, rot, 0.12)),
        "hero_block",
        SEM_DEBRIS,
    );
    site.take(b, 0.6);
    site.short_grass.push((c, 1.6));
    Ok(())
}

fn terrain_tier(size: f32, cells: u32, inner: f32) -> Mesh {
    let cell = size / cells as f32;
    let lim = inner * 0.5 - cell * 0.5;
    mesh::heightfield(Vec2::splat(size), [cells, cells], |x, z| {
        let g = ground(Vec2::new(x, z));
        if inner > 0.0 && x.abs() < lim && z.abs() < lim { g - 2.0 } else { g }
    })
}

const ZONES: usize = 5;
const ZONE_MEADOW: usize = 0;
const ZONE_BARE: usize = 1;
const ZONE_APRON: usize = 2;
const ZONE_GRAVEL: usize = 3;
const ZONE_PATH: usize = 4;

fn ground_zone(p: Vec2) -> usize {
    let j = fbm2(p * 1.7, 2, 2010) - 0.5;
    if platform_dist(p) + j * 1.5 < 1.8 + 1.5 * fbm2(p / 6.0, 2, 2011) {
        return ZONE_APRON;
    }
    if path_mask(p) + j * 0.4 > 0.45 {
        return ZONE_PATH;
    }
    let g = grassiness(p) + j * 0.3;
    if g < 0.35 && fbm2(p / 7.0, 3, 2012) + j * 0.2 > 0.62 {
        return ZONE_GRAVEL;
    }
    if g > 0.3 { ZONE_MEADOW } else { ZONE_BARE }
}

fn sub_mesh(mesh: &Mesh, keep: impl Fn(Vec2) -> bool) -> Mesh {
    let mut remap = vec![u32::MAX; mesh.positions.len()];
    let mut out = Mesh::default();
    for t in mesh.indices.as_chunks::<3>().0 {
        let c = (mesh.positions[t[0] as usize] + mesh.positions[t[1] as usize] + mesh.positions[t[2] as usize]) / 3.0;
        if !keep(Vec2::new(c.x, c.z)) {
            continue;
        }
        for &i in t {
            if remap[i as usize] == u32::MAX {
                remap[i as usize] = out.positions.len() as u32;
                out.positions.push(mesh.positions[i as usize]);
                out.normals.push(mesh.normals[i as usize]);
                out.uvs.push(mesh.uvs[i as usize]);
            }
            out.indices.push(remap[i as usize]);
        }
    }
    out
}

fn terrain(scene: &mut Scene, mats: &Mats) -> rrender::Result<()> {
    let tiers = [(TIER_NEAR, 0.0, mats.near), (TIER_MID, TIER_NEAR.0, mats.mid), (TIER_FAR, TIER_MID.0, mats.far)];
    let meshes = rrender_model::par_map(&tiers, |&((size, cells), inner, _)| terrain_tier(size, cells, inner));
    for (k, (mesh, &(_, _, mat))) in meshes.into_iter().zip(&tiers).enumerate() {
        match (k, mats.zones) {
            (0, Some(zones)) => {
                let parts = rrender_model::par_map(&(0..ZONES).collect::<Vec<_>>(), |&z| sub_mesh(&mesh, |p| ground_zone(p) == z));
                for (z, part) in parts.into_iter().enumerate() {
                    if !part.indices.is_empty() {
                        let id = scene.add_mesh(part)?;
                        let name = ["meadow", "bare", "apron", "gravel", "path"][z];
                        put(scene, id, zones[z], Affine3A::IDENTITY, format!("terrain_near_{name}"), SEM_GROUND);
                    }
                }
            }
            _ => {
                let id = scene.add_mesh(mesh)?;
                put(scene, id, mat, Affine3A::IDENTITY, ["terrain_near", "terrain_mid", "terrain_far"][k], SEM_GROUND);
            }
        }
    }
    Ok(())
}

fn grass_tuft(seed: u32, blades: u32, height: f32, spread: f32, green: f32) -> Mesh {
    let mut rng = Rng::new(seed as u64);
    let (mut positions, mut uvs, mut indices) = (Vec::new(), Vec::new(), Vec::new());
    for _ in 0..blades {
        let a = rng.sym(PI);
        let base = Vec3::new(a.cos(), 0.0, a.sin()) * spread * rng.next().sqrt() - Vec3::Y * 0.03;
        let lean_dir = Vec2::from_angle(a + rng.sym(0.8));
        let lean_dir = Vec3::new(lean_dir.x, 0.0, lean_dir.y);
        let lean = rng.range(0.1, 0.65);
        let h = height * rng.range(0.45, 1.1);
        let w0 = rng.range(0.005, 0.011);
        let side = lean_dir.cross(Vec3::Y).normalize();
        let side = (side + lean_dir * rng.sym(0.6)).normalize();
        let hue = if rng.next() < green {
            rng.range(0.56, 0.8)
        } else if rng.next() < 0.1 {
            0.9
        } else {
            rng.range(0.0, 0.54)
        };
        let first = positions.len() as u32;
        const SEG: u32 = 4;
        for k in 0..=SEG {
            let t = k as f32 / SEG as f32;
            let p = base + Vec3::Y * h * (t - 0.4 * lean * t * t) + lean_dir * h * lean * t * t;
            let w = w0 * (1.0 - t * 0.85);
            positions.extend([p - side * w, p + side * w]);
            uvs.extend([Vec2::new(hue, t), Vec2::new(hue, t)]);
        }
        for k in 0..SEG {
            let b = first + 2 * k;
            indices.extend([b, b + 1, b + 3, b, b + 3, b + 2]);
        }
    }
    Mesh::new(positions, indices).with_uvs(uvs)
}

#[derive(Default)]
struct Leaves {
    positions: Vec<Vec3>,
    normals: Vec<Vec3>,
    uvs: Vec<Vec2>,
    indices: Vec<u32>,
    uv: Vec2,
}

impl Leaves {
    fn leaf(&mut self, c: Vec3, n: Vec3, t: Vec3, len: f32, width: f32) {
        let b = n.cross(t).normalize_or(Vec3::X);
        let t = b.cross(n);
        let base = self.positions.len() as u32;
        self.positions.extend([c - t * len * 0.5, c + b * width * 0.5, c + t * len * 0.5, c - b * width * 0.5]);
        self.normals.extend([n; 4]);
        self.uvs.extend([self.uv; 4]);
        self.indices.extend([base, base + 1, base + 2, base, base + 2, base + 3]);
    }

    fn clump(&mut self, rng: &mut Rng, c: Vec3, radius: Vec3, count: u32, len: f32, width: f32) {
        for _ in 0..count {
            let d = rng.unit();
            let p = c + d * radius * rng.next().powf(0.35);
            let n = (d + rng.unit() * 0.8 + Vec3::Y * 0.3).normalize_or(Vec3::Y);
            self.leaf(p, n, rng.unit(), len * rng.range(0.7, 1.2), width);
        }
    }

    fn add(&mut self, m: &Mesh) {
        let base = self.positions.len() as u32;
        self.positions.extend_from_slice(&m.positions);
        self.normals.extend_from_slice(&m.normals);
        self.uvs.extend(std::iter::repeat_n(self.uv, m.positions.len()));
        self.indices.extend(m.indices.iter().map(|i| i + base));
    }

    fn blob(&mut self, rng: &mut Rng, c: Vec3, s: Vec3) {
        let mut b = Mesh::uv_sphere(1.0, 10, 6);
        let o = rng.unit() * 10.0;
        for p in &mut b.positions {
            *p = c + *p * s * (0.7 + 0.6 * fbm3(*p * 2.5 + o, 2, 7));
        }
        b.compute_normals();
        self.add(&b);
    }

    fn mesh(self) -> Mesh {
        Mesh { positions: self.positions, normals: self.normals, uvs: self.uvs, indices: self.indices, ..Default::default() }
    }
}

fn olive_tree(seed: u32) -> (Mesh, Mesh) {
    fn branch(rng: &mut Rng, bark: &mut MeshBuilder, leaves: &mut Leaves, start: Vec3, dir: Vec3, (len, radius): (f32, f32), depth: u32) {
        let mut pts = vec![start];
        let mut d = dir;
        for _ in 0..5 {
            d = (d + rng.unit() * 0.35 + Vec3::Y * 0.03).normalize();
            pts.push(*pts.last().unwrap() + d * len / 5.0);
        }
        bark.add(&tapered_tube(&pts, radius, radius * 0.65, 8), Affine3A::IDENTITY);
        let end = *pts.last().unwrap();
        if depth == 0 {
            leaves.clump(rng, end + Vec3::Y * 0.2, Vec3::new(0.95, 0.75, 0.95), 800, 0.1, 0.026);
            leaves.blob(rng, end + Vec3::Y * 0.08, Vec3::new(0.22, 0.15, 0.22));
            return;
        }
        if depth <= 2 {
            leaves.clump(rng, pts[3], Vec3::new(0.6, 0.35, 0.6), 200, 0.1, 0.026);
        }
        let children = 2 + (rng.next() < 0.6) as u32;
        for _ in 0..children {
            let axis = d.cross(rng.unit()).normalize_or(Vec3::X);
            let mut nd = Quat::from_axis_angle(axis, rng.range(0.5, 1.0)) * d;
            if depth <= 2 {
                nd.y = nd.y.abs() * 0.85 + 0.1;
            }
            let nd = (nd.normalize() + Vec3::Y * 0.3).normalize();
            let l = len * rng.range(0.65, 0.85);
            branch(rng, bark, leaves, end, nd, (l, radius * 0.62), depth - 1);
        }
    }
    let mut rng = Rng::new(seed as u64);
    let (mut bark, mut leaves) = (MeshBuilder::new(), Leaves::default());
    let stems = 2 + rng.pick(2);
    for k in 0..stems {
        let a = TAU * k as f32 / stems as f32 + rng.sym(0.6);
        let out = Vec3::new(a.cos(), 0.0, a.sin());
        let dir = (out * rng.range(0.2, 0.4) + Vec3::Y).normalize();
        branch(&mut rng, &mut bark, &mut leaves, out * 0.12 - Vec3::Y * 0.3, dir, (2.1, 0.2), 3);
    }
    (bark.build(), leaves.mesh())
}

fn oat_stalks(seed: u32) -> Mesh {
    let mut rng = Rng::new(seed as u64);
    let mut leaves = Leaves::default();
    let mut mb = MeshBuilder::new();
    for _ in 0..6 + rng.pick(7) {
        let base = Vec3::new(rng.sym(0.07), -0.03, rng.sym(0.07));
        let h = rng.range(0.45, 0.95);
        let lean = Vec3::new(rng.sym(0.25), 1.0, rng.sym(0.25)).normalize();
        let bend = Vec3::new(rng.sym(1.0), 0.0, rng.sym(1.0)).normalize_or(Vec3::X) * rng.range(0.05, 0.18);
        let path: Vec<Vec3> = (0..=5)
            .map(|k| {
                let t = k as f32 / 5.0;
                base + lean * h * t + bend * t * t
            })
            .collect();
        let mut stalk = tapered_tube(&path, 0.0028, 0.0014, 4);
        stalk.uvs = vec![Vec2::new(rng.range(0.1, 0.5), 0.8); stalk.positions.len()];
        mb.add(&stalk, Affine3A::IDENTITY);
        leaves.uv = Vec2::new(rng.range(0.3, 0.55), 1.0);
        let top = *path.last().unwrap();
        for _ in 0..8 + rng.pick(8) {
            let p = top - lean * rng.range(0.0, 0.16) + rng.unit() * 0.03 - Vec3::Y * 0.02;
            leaves.leaf(p, rng.unit(), Vec3::NEG_Y + rng.unit() * 0.4, 0.028, 0.008);
        }
    }
    mb.add(&leaves.mesh(), Affine3A::IDENTITY);
    mb.build()
}

fn dry_stalk(seed: u32, thistle: bool) -> Mesh {
    let mut rng = Rng::new(seed as u64);
    let (mut mb, mut leaves) = (MeshBuilder::new(), Leaves::default());
    let h = if thistle { rng.range(0.4, 0.7) } else { rng.range(0.6, 1.0) };
    let lean = Vec3::new(rng.sym(0.15), 1.0, rng.sym(0.15)).normalize();
    let bend = Vec3::new(rng.sym(1.0), 0.0, rng.sym(1.0)).normalize_or(Vec3::X) * h * rng.range(0.08, 0.2);
    let path: Vec<Vec3> = (0..=5)
        .map(|k| {
            let t = k as f32 / 5.0;
            lean * h * t + bend * t * t + rng.unit() * 0.01 - Vec3::Y * 0.05
        })
        .collect();
    mb.add(&tapered_tube(&path, if thistle { 0.006 } else { 0.01 }, 0.004, 5), Affine3A::IDENTITY);
    let top = *path.last().unwrap();
    let heads = if thistle { 1 + rng.pick(3) } else { 4 + rng.pick(4) };
    for _ in 0..heads {
        let d = (Vec3::new(rng.sym(1.0), rng.range(0.4, 1.0), rng.sym(1.0))).normalize();
        let tip = top - lean * rng.range(0.0, 0.08) + d * rng.range(0.08, if thistle { 0.15 } else { 0.3 });
        mb.add(&tapered_tube(&[top, (top + tip) * 0.5 + rng.unit() * 0.01, tip], 0.004, 0.002, 4), Affine3A::IDENTITY);
        if thistle {
            leaves.blob(&mut rng, tip, Vec3::splat(0.03));
            for _ in 0..24 {
                let s = rng.unit();
                leaves.leaf(tip + s * 0.04, s.cross(Vec3::Y).normalize_or(Vec3::X), s, 0.04, 0.006);
            }
        } else {
            for _ in 0..14 {
                let a = rng.sym(PI);
                let p = tip + Vec3::new(a.cos(), 0.0, a.sin()) * rng.range(0.01, 0.06) + Vec3::Y * rng.range(0.0, 0.02);
                leaves.leaf(p, Vec3::Y, Vec3::new(a.cos(), 0.0, a.sin()), 0.012, 0.01);
            }
        }
    }
    mb.add(&leaves.mesh(), Affine3A::IDENTITY);
    mb.build()
}

fn rosette(seed: u32, leaves: u32, len: f32, width: f32, stalk: f32) -> Mesh {
    let mut rng = Rng::new(seed as u64);
    let mut l = Leaves::default();
    for k in 0..leaves {
        let a = TAU * k as f32 / leaves as f32 + rng.sym(0.3);
        let out = Vec3::new(a.cos(), 0.0, a.sin());
        let lift = rng.range(0.15, 0.7);
        let s = rng.range(0.7, 1.15);
        let lobes = 5;
        let mut p = Vec3::ZERO;
        for j in 0..lobes {
            let t = j as f32 / (lobes - 1) as f32;
            let pitch = lift * (1.0 - 1.8 * t);
            let seg = (out * pitch.cos() + Vec3::Y * pitch.sin()).normalize();
            let step = len * s / lobes as f32;
            let c = p + seg * step * 0.5;
            let side = out.cross(Vec3::Y).normalize_or(Vec3::X);
            let nrm = side.cross(seg).normalize_or(Vec3::Y);
            let nrm = if nrm.y < 0.0 { -nrm } else { nrm };
            l.uv = if j == lobes - 1 && rng.next() < 0.7 { Vec2::new(0.92, 0.7) } else { Vec2::new(rng.range(0.6, 0.75), 0.55) };
            let w = width * s * if j % 2 == 0 { 1.0 } else { 0.62 } * (1.0 - 0.5 * t);
            l.leaf(c, nrm, seg, step * 1.4, w);
            p += seg * step;
        }
        l.uv = Vec2::ZERO;
    }
    let mut mb = MeshBuilder::new();
    if stalk > 0.0 {
        let bend = Vec3::new(rng.sym(1.0), 0.0, rng.sym(1.0)).normalize_or(Vec3::X) * stalk * 0.12;
        let path: Vec<Vec3> = (0..=6)
            .map(|k| {
                let t = k as f32 / 6.0;
                Vec3::Y * stalk * t + bend * t * t + rng.unit() * 0.01
            })
            .collect();
        mb.add(&tapered_tube(&path, 0.012, 0.006, 5), Affine3A::IDENTITY);
        for k in 0..40 {
            let y = stalk * (0.35 + 0.65 * k as f32 / 40.0);
            let d = rng.unit();
            l.leaf(Vec3::Y * y + d * 0.03, d, Vec3::Y, 0.03, 0.02);
        }
    }
    mb.add(&l.mesh(), Affine3A::IDENTITY);
    mb.build()
}

fn flowers(seed: u32) -> Mesh {
    let mut rng = Rng::new(seed as u64);
    let (mut mb, mut l) = (MeshBuilder::new(), Leaves::default());
    for _ in 0..5 + rng.pick(8) {
        let base = Vec3::new(rng.sym(0.08), -0.02, rng.sym(0.08));
        let top = base + Vec3::new(rng.sym(0.05), rng.range(0.1, 0.32), rng.sym(0.05));
        mb.add(&tapered_tube(&[base, (base + top) * 0.5 + rng.unit() * 0.01, top], 0.002, 0.0015, 3), Affine3A::IDENTITY);
        for _ in 0..6 {
            let d = rng.unit();
            l.leaf(top + d * 0.008, (d + Vec3::Y).normalize(), d, 0.018, 0.012);
        }
    }
    mb.add(&l.mesh(), Affine3A::IDENTITY);
    mb.build()
}

fn cushion(seed: u32) -> Mesh {
    let mut rng = Rng::new(seed as u64);
    let mut leaves = Leaves::default();
    let r = Vec3::new(rng.range(0.3, 0.45), rng.range(0.18, 0.28), rng.range(0.3, 0.45));
    leaves.blob(&mut rng, Vec3::new(0.0, -0.02, 0.0), r * 0.85);
    for _ in 0..1800 {
        let mut d = rng.unit();
        d.y = d.y.abs();
        let p = d * r * rng.range(0.85, 1.05) - Vec3::Y * 0.03;
        leaves.leaf(p, (d + rng.unit() * 0.5).normalize(), rng.unit(), 0.03, 0.012);
    }
    leaves.mesh()
}

fn cypress(seed: u32, height: f32) -> (Mesh, Mesh) {
    let mut rng = Rng::new(seed as u64);
    let trunk =
        tapered_tube(&[Vec3::new(0.0, -0.3, 0.0), Vec3::new(0.0, height * 0.5, 0.0), Vec3::new(0.0, height * 0.92, 0.0)], 0.2, 0.04, 8);
    let profile = |y: f32| {
        let t = (y / height).clamp(0.0, 1.0);
        1.15 * smooth(0.0, 0.12, t) * (1.0 - t).powf(0.8) * (0.8 + 0.4 * fbm2(Vec2::new(t * 9.0, seed as f32), 2, 1510)) + 0.04
    };
    let mut foliage = MeshBuilder::new();
    let blob = Mesh::uv_sphere(1.0, 12, 7);
    for k in 0..110 {
        let y = rng.range(0.7, height - 0.3);
        let r = profile(y);
        let a = rng.sym(PI);
        let c = Vec3::new(a.cos() * r * 0.45, y, a.sin() * r * 0.45);
        let mut b = blob.clone();
        for p in &mut b.positions {
            *p *= 0.8 + 0.4 * fbm3(*p * 2.0 + Vec3::splat(k as f32), 2, seed);
        }
        b.compute_normals();
        let s = (r * 0.55).max(0.1);
        foliage.add(&b, Affine3A::from_scale_rotation_translation(Vec3::new(s, s * 1.3, s), Quat::IDENTITY, c));
    }
    let mut leaves = Leaves::default();
    for _ in 0..10000 {
        let y = rng.range(0.6, height);
        let a = rng.sym(PI);
        let d = Vec3::new(a.cos(), 0.0, a.sin());
        let p = d * profile(y) * rng.range(0.7, 1.05) + Vec3::Y * y;
        leaves.leaf(p, (d + rng.unit() * 0.7 + Vec3::Y * 0.4).normalize(), Vec3::Y + rng.unit() * 0.5, 0.14, 0.05);
    }
    foliage.add(&leaves.mesh(), Affine3A::IDENTITY);
    (trunk, foliage.build())
}

fn shrub(seed: u32) -> (Mesh, Mesh) {
    bush(seed, 6, 380, 0.05, 0.022, 1.0)
}

fn bush(seed: u32, tips: u32, per_tip: u32, leaf: f32, width: f32, spread: f32) -> (Mesh, Mesh) {
    let mut rng = Rng::new(seed as u64);
    let (mut twigs, mut leaves) = (MeshBuilder::new(), Leaves::default());
    for _ in 0..tips {
        let a = rng.sym(PI);
        let r = rng.range(0.2, 0.6) * spread;
        let tip = Vec3::new(a.cos() * r, rng.range(0.35, 0.8) / spread.sqrt(), a.sin() * r);
        twigs.add(&tapered_tube(&[Vec3::new(0.0, -0.1, 0.0), tip * 0.5 + rng.unit() * 0.05, tip], 0.03, 0.01, 6), Affine3A::IDENTITY);
        leaves.clump(&mut rng, tip, Vec3::new(0.45, 0.35, 0.45) * spread.sqrt(), per_tip, leaf, width);
        if spread <= 1.0 {
            leaves.blob(&mut rng, tip - Vec3::Y * 0.08, Vec3::new(0.2, 0.15, 0.2));
        }
    }
    (twigs.build(), leaves.mesh())
}

fn vegetation(scene: &mut Scene, mats: &Mats, rng: &mut Rng, site: &Site) -> rrender::Result<()> {
    let meadow: Vec<MeshId> = (0..7u32)
        .map(|s| {
            let mut r = Rng::new(1200 + s as u64);
            scene.add_mesh(grass_tuft(1200 + s, 40 + r.pick(40) as u32, r.range(0.35, 0.65), r.range(0.06, 0.16), 0.15))
        })
        .collect::<rrender::Result<_>>()?;
    let crevice: Vec<MeshId> = (0..4u32)
        .map(|s| scene.add_mesh(grass_tuft(1300 + s, 18 + 6 * s, 0.14 + 0.05 * s as f32, 0.05, 0.55)))
        .collect::<rrender::Result<_>>()?;
    let carpet: Vec<MeshId> = (0..6u32)
        .map(|s| scene.add_mesh(grass_tuft(1350 + s, 26 + 5 * s, 0.08 + 0.045 * s as f32, 0.14, 0.3)))
        .collect::<rrender::Result<_>>()?;
    let oats: Vec<MeshId> = (0..4u32).map(|s| scene.add_mesh(oat_stalks(1380 + s))).collect::<rrender::Result<_>>()?;
    let fennel: Vec<MeshId> = (0..3u32).map(|s| scene.add_mesh(dry_stalk(1390 + s, false))).collect::<rrender::Result<_>>()?;
    let thistles: Vec<MeshId> = (0..3u32).map(|s| scene.add_mesh(dry_stalk(1395 + s, true))).collect::<rrender::Result<_>>()?;
    let cushions: Vec<MeshId> = (0..3u32).map(|s| scene.add_mesh(cushion(1398 + s))).collect::<rrender::Result<_>>()?;
    let mulleins: Vec<MeshId> = (0..3u32)
        .map(|s| scene.add_mesh(rosette(1410 + s, 12, 0.3, 0.1, if s == 0 { 0.0 } else { 0.9 + 0.3 * s as f32 })))
        .collect::<rrender::Result<_>>()?;
    let acanthi: Vec<MeshId> = (0..2u32).map(|s| scene.add_mesh(rosette(1420 + s, 11, 0.6, 0.22, 0.0))).collect::<rrender::Result<_>>()?;
    let capers: Vec<(MeshId, MeshId)> = [(1430u32, 0.07f32, 0.05f32, 1.6f32), (1431, 0.1, 0.075, 1.3)]
        .iter()
        .map(|&(s, len, w, spread)| {
            let (b, l) = bush(s, 7, if len > 0.08 { 320 } else { 160 }, len, w, spread);
            Ok((scene.add_mesh(b)?, scene.add_mesh(l)?))
        })
        .collect::<rrender::Result<_>>()?;
    let columns: Vec<Vec2> = (0..NX).flat_map(|i| (0..NZ).map(move |j| col_xz(i, j))).collect();
    let blocked = |c: Vec2| site.occupied.iter().any(|&(q, r)| q.distance(c) < r * 0.92) || columns.iter().any(|q| q.distance(c) < R0);
    let short = |c: Vec2| site.short_grass.iter().any(|&(q, r)| q.distance(c) < r);

    let mut n = 0;
    let mut plant = |scene: &mut Scene, rng: &mut Rng, meshes: &[MeshId], mat: MaterialId, p: Vec3, (lo, hi): (f32, f32)| {
        let mesh = meshes[rng.pick(meshes.len())];
        let s = rng.range(lo, hi);
        let t = Affine3A::from_scale_rotation_translation(
            Vec3::splat(s),
            Quat::from_rotation_y(rng.sym(PI)) * Quat::from_rotation_x(rng.sym(0.08)),
            p,
        );
        put(scene, mesh, mat, t, format!("plant_{n}"), SEM_PLANT);
        n += 1;
    };
    let on_ground = |c: Vec2| Vec3::new(c.x, ground(c), c.y);
    let mut placed = 0;
    let grass_mat = |c: Vec2| if fbm2(c / 9.0, 2, 1810) > 0.56 { mats.grass2 } else { mats.grass };
    let falloff = |c: Vec2| smooth(122.0, 60.0, c.length() + 40.0 * (fbm2(c / 25.0, 2, 1811) - 0.5));
    while placed < 24000 {
        let c = Vec2::new(rng.sym(122.0), rng.sym(122.0));
        let g = grassiness(c);
        let near = falloff(c) * (0.55 + 0.45 * smooth(60.0, 20.0, c.length()));
        if rng.next() > g * near || blocked(c) || short(c) {
            continue;
        }
        placed += 1;
        let k = 0.6 + 0.6 * g;
        plant(scene, rng, &meadow, grass_mat(c), on_ground(c), (0.5 * k, 1.4 * k));
    }
    let mut placed = 0;
    while placed < 20000 {
        let c = Vec2::new(rng.sym(110.0), rng.sym(110.0));
        let g = grassiness(c).max(0.12 * (1.0 - path_mask(c)));
        let near = (falloff(c) * smooth(110.0, 15.0, c.length())).max(smooth(30.0, 5.0, (c - EYE).length()));
        if platform_dist(c) < 0.2 || rng.next() > g * near || blocked(c) {
            continue;
        }
        placed += 1;
        plant(scene, rng, &carpet, grass_mat(c), on_ground(c), (0.6, 1.6));
    }
    let blooms: Vec<MeshId> = (0..4u32).map(|s| scene.add_mesh(flowers(1440 + s))).collect::<rrender::Result<_>>()?;
    let mut placed = 0;
    while placed < 600 {
        let c = if rng.next() < 0.7 { EYE + Vec2::new(rng.sym(16.0), rng.sym(16.0)) } else { Vec2::new(rng.sym(50.0), rng.sym(50.0)) };
        if platform_dist(c) < 0.3 || path_mask(c) > 0.4 || blocked(c) || fbm2(c / 3.0, 2, 1830) < 0.45 {
            continue;
        }
        placed += 1;
        match placed % 5 {
            0 => plant(scene, rng, &cushions, mats.dark_green, on_ground(c) - Vec3::Y * 0.04, (0.5, 1.0)),
            1 => plant(scene, rng, &thistles, mats.stalk, on_ground(c), (0.6, 1.0)),
            k => {
                let color = mats.petals[(k as usize + rng.pick(2)) % 4];
                plant(scene, rng, &blooms, color, on_ground(c), (0.8, 1.4));
            }
        }
    }
    let fwd = (TARGET - EYE).normalize();
    for k in 0..28 {
        let center = EYE + Vec2::from_angle(rng.sym(0.45)).rotate(fwd) * rng.range(4.0, 13.0);
        for j in 0..6 + rng.pick(8) {
            let c = center + Vec2::new(rng.sym(0.9), rng.sym(0.9));
            if blocked(c) || platform_dist(c) < 0.3 {
                continue;
            }
            if j % 4 == 3 {
                plant(
                    scene,
                    rng,
                    &cushions,
                    if k % 2 == 0 { mats.dark_green } else { mats.cushion },
                    on_ground(c) - Vec3::Y * 0.04,
                    (1.0, 1.8),
                );
            } else {
                let color = mats.petals[(k + j % 2) % 4];
                plant(scene, rng, &blooms, color, on_ground(c), (1.5, 2.3));
            }
        }
    }
    for &d in &site.drifts {
        for _ in 0..7 + rng.pick(5) {
            let p = d + Vec3::new(rng.sym(0.65), 0.0, rng.sym(0.25));
            let meshes = if rng.next() < 0.5 { &carpet } else { &crevice };
            plant(scene, rng, meshes, grass_mat(Vec2::new(p.x, p.z)), p, (0.7, 1.3));
        }
    }
    let mut placed = 0;
    while placed < 120 {
        let c = if rng.next() < 0.5 { EYE + Vec2::new(rng.sym(18.0), rng.sym(18.0)) } else { Vec2::new(rng.sym(60.0), rng.sym(60.0)) };
        if platform_dist(c) < 0.5 || path_mask(c) > 0.2 || blocked(c) || grassiness(c) > 0.7 {
            continue;
        }
        placed += 1;
        let mulleins = if c.distance(EYE) < 22.0 { &mulleins[..1] } else { &mulleins[..] };
        plant(scene, rng, mulleins, mats.mullein, on_ground(c) - Vec3::Y * 0.02, (0.7, 1.3));
    }
    let mut placed = 0;
    while placed < 36 {
        let along = rng.sym(1.0);
        let o = rng.range(0.2, 1.4);
        let c = if rng.next() < 0.65 {
            Vec2::new(along * (BASE_HALF.x + o), BASE_HALF.y + o)
        } else {
            Vec2::new(BASE_HALF.x + o, along * (BASE_HALF.y + o))
        };
        if blocked(c) || fbm2(c / 6.0, 2, 1820) < 0.45 {
            continue;
        }
        placed += 1;
        plant(scene, rng, &acanthi, mats.acanthus, on_ground(c), (0.8, 1.3));
    }
    for k in 0..14 {
        let (mesh, c, y) = if k < 8 {
            let along = rng.sym(1.0);
            let c = match k % 3 {
                0 => Vec2::new(along * (STYLO.x - 0.5), STYLO.y - 0.4),
                1 => Vec2::new(STYLO.x - 0.4, along * (STYLO.y - 0.5)),
                _ => Vec2::new(rng.sym(STYLO.x - 1.0), rng.sym(STYLO.y - 1.0)),
            };
            (capers[0], c, site.floor(c) - 0.02)
        } else {
            let side = if rng.next() < 0.5 { 1.0 } else { -1.0 };
            let c = Vec2::new(rng.sym(CELLA.x), side * (CELLA.y + WALL_D * 0.5 + 0.4));
            (capers[1], c, site.floor(c) - 0.02)
        };
        if blocked(c) {
            continue;
        }
        let s = if k < 8 { rng.range(0.6, 1.1) } else { rng.range(1.4, 2.2) };
        let t = Affine3A::from_scale_rotation_translation(Vec3::splat(s), Quat::from_rotation_y(rng.sym(PI)), Vec3::new(c.x, y, c.y));
        put(scene, mesh.0, mats.bark, t, format!("caper_{k}_wood"), SEM_PLANT);
        put(scene, mesh.1, mats.caper, t, format!("caper_{k}_leaves"), SEM_PLANT);
    }
    for &(c, r) in &site.occupied {
        if platform_dist(c) < 0.3 || c.length() > 76.0 {
            continue;
        }
        for _ in 0..(TAU * r / 0.3) as usize {
            let p = c + Vec2::from_angle(rng.sym(PI)) * r * rng.range(0.85, 1.15);
            if blocked(p) {
                continue;
            }
            let meshes = if rng.next() < 0.6 { &carpet } else { &crevice };
            plant(scene, rng, meshes, mats.grass, on_ground(p), (0.8, 1.5));
        }
    }
    let mut placed = 0;
    while placed < 1800 {
        let c = if rng.next() < 0.5 { EYE + Vec2::new(rng.sym(25.0), rng.sym(25.0)) } else { Vec2::new(rng.sym(60.0), rng.sym(60.0)) };
        if fbm2(c / 7.0, 3, 1801) < 0.55 || grassiness(c) < 0.2 || platform_dist(c) < 0.5 || blocked(c) {
            continue;
        }
        placed += 1;
        plant(scene, rng, &oats, mats.grass, on_ground(c), (0.7, 1.2));
    }
    let mut placed = 0;
    while placed < 450 {
        let c = if rng.next() < 0.4 { EYE + Vec2::new(rng.sym(20.0), rng.sym(20.0)) } else { Vec2::new(rng.sym(55.0), rng.sym(55.0)) };
        if fbm2(c / 9.0, 2, 1802) < 0.5 || platform_dist(c) < 0.4 || path_mask(c) > 0.2 || blocked(c) || c.distance(EYE) < 9.0 {
            continue;
        }
        placed += 1;
        let meshes = if placed % 2 == 0 && c.distance(EYE) > 20.0 { &fennel } else { &thistles };
        plant(scene, rng, meshes, mats.stalk, on_ground(c), (0.8, 1.2));
    }
    let mut placed = 0;
    while placed < 260 {
        let c = if rng.next() < 0.4 { EYE + Vec2::new(rng.sym(20.0), rng.sym(20.0)) } else { Vec2::new(rng.sym(65.0), rng.sym(65.0)) };
        if grassiness(c) > 0.6 || platform_dist(c) < 0.8 || path_mask(c) > 0.1 || blocked(c) || fbm2(c / 11.0, 2, 1803) < 0.5 {
            continue;
        }
        placed += 1;
        plant(scene, rng, &cushions, mats.cushion, on_ground(c) - Vec3::Y * 0.03, (0.7, 1.5));
    }
    for _ in 0..2500 {
        let c = Vec2::new(rng.sym(60.0), rng.sym(60.0));
        if platform_dist(c) < 0.15 || path_mask(c) > 0.6 || blocked(c) {
            continue;
        }
        plant(scene, rng, &crevice, mats.grass, on_ground(c), (0.7, 1.4));
    }
    for h in &site.holes {
        for _ in 0..rng.pick(5) + 2 {
            let c = *h + Vec2::new(rng.sym(0.5), rng.sym(0.5));
            plant(scene, rng, &crevice, mats.grass, Vec3::new(c.x, HOLE_SOIL, c.y), (1.0, 2.0));
        }
    }
    for _ in 0..260 {
        let c = Vec2::new(rng.sym(STYLO.x - 0.2), rng.sym(STYLO.y - 0.2));
        if cella_wall_dist(c) < 0.5 || blocked(c) {
            continue;
        }
        plant(scene, rng, &crevice, mats.grass, Vec3::new(c.x, site.floor(c), c.y), (0.5, 1.1));
    }
    for _ in 0..240 {
        let k = rng.pick(STEPS - 1);
        let half = STYLO + Vec2::splat((STEPS - 2 - k) as f32 * STEP_D) + Vec2::splat(0.06);
        let along = rng.sym(1.0);
        let c = match rng.pick(4) {
            0 => Vec2::new(along * half.x, half.y),
            1 => Vec2::new(along * half.x, -half.y),
            2 => Vec2::new(half.x, along * half.y),
            _ => Vec2::new(-half.x, along * half.y),
        };
        plant(scene, rng, &crevice, mats.grass, Vec3::new(c.x, (k + 1) as f32 * STEP_H - 0.01, c.y), (0.6, 1.3));
    }
    let mut placed = 0;
    while placed < 700 {
        let along = rng.sym(1.0);
        let h = BASE_HALF + Vec2::splat(rng.range(-0.1, 0.35));
        let c = if rng.next() < 0.6 {
            Vec2::new(along * h.x, if rng.next() < 0.5 { h.y } else { -h.y })
        } else {
            Vec2::new(if rng.next() < 0.5 { h.x } else { -h.x }, along * h.y)
        };
        if fbm2(c / 5.0, 3, 16) < rng.range(0.35, 0.65) || blocked(c) {
            continue;
        }
        placed += 1;
        let y = if platform_dist(c) < 0.0 { STEP_H - 0.01 } else { ground(c) };
        let meshes = if rng.next() < 0.5 { &meadow } else { &carpet };
        plant(scene, rng, meshes, mats.grass, Vec3::new(c.x, y, c.y), (0.6, 1.2));
    }

    let olives: Vec<(MeshId, MeshId)> = rrender_model::par_map(&[1401u32, 1402, 1403], |&s| olive_tree(s))
        .into_iter()
        .map(|(b, l)| Ok((scene.add_mesh(b)?, scene.add_mesh(l)?)))
        .collect::<rrender::Result<_>>()?;
    let cypresses: Vec<(MeshId, MeshId)> =
        rrender_model::par_map(&[(1501u32, 14.0f32), (1502, 11.0), (1503, 16.5)], |&(s, h)| cypress(s, h))
            .into_iter()
            .map(|(b, l)| Ok((scene.add_mesh(b)?, scene.add_mesh(l)?)))
            .collect::<rrender::Result<_>>()?;
    let shrubs: Vec<(MeshId, MeshId)> = rrender_model::par_map(&[1601u32, 1602, 1603], |&s| shrub(s))
        .into_iter()
        .map(|(b, l)| Ok((scene.add_mesh(b)?, scene.add_mesh(l)?)))
        .collect::<rrender::Result<_>>()?;
    let tree = |scene: &mut Scene, (bark, foliage): (MeshId, MeshId), leaf: MaterialId, c: Vec2, s: f32, yaw: f32, name: String| {
        let t = Affine3A::from_scale_rotation_translation(Vec3::splat(s), Quat::from_rotation_y(yaw), Vec3::new(c.x, ground(c), c.y));
        put(scene, bark, mats.bark, t, format!("{name}_wood"), SEM_PLANT);
        put(scene, foliage, leaf, t, format!("{name}_foliage"), SEM_PLANT);
    };
    for (k, &(x, z, s)) in
        [(-41.0f32, 37.0f32, 1.1f32), (40.0, -19.0, 1.0), (11.0, 35.0, 0.9), (-44.0, -6.0, 1.2), (55.0, 30.0, 1.0)].iter().enumerate()
    {
        tree(scene, olives[k % olives.len()], mats.olive, Vec2::new(x, z), s, rng.sym(PI), format!("olive_{k}"));
    }
    for (k, &(x, z)) in
        [(-35.0f32, -19.0f32), (-38.5, -15.0), (-33.0, -23.5), (47.0, 24.0), (62.0, -31.0), (-55.0, 35.0)].iter().enumerate()
    {
        tree(
            scene,
            cypresses[k % cypresses.len()],
            mats.cypress,
            Vec2::new(x, z),
            rng.range(0.85, 1.1),
            rng.sym(PI),
            format!("cypress_{k}"),
        );
    }
    for k in 0..140 {
        let grove = Vec2::from_angle(rng.pick(7) as f32 * 0.9 + 0.3) * rng.range(110.0, 420.0);
        let c = grove + Vec2::new(rng.sym(40.0), rng.sym(40.0));
        if (k % 5) == 0 {
            tree(scene, cypresses[rng.pick(3)], mats.cypress, c, rng.range(0.8, 1.2), rng.sym(PI), format!("far_cypress_{k}"));
        } else {
            tree(scene, olives[rng.pick(3)], mats.olive, c, rng.range(0.8, 1.2), rng.sym(PI), format!("far_olive_{k}"));
        }
    }
    let mut k = 0;
    for _ in 0..9000 {
        let c = Vec2::from_angle(rng.sym(PI)) * rng.range(110.0, 500.0);
        let Some((FIELD_ORCHARD, local)) = field(c) else { continue };
        let row = (local / 8.0).round() * 8.0 + Vec2::new(rng.sym(1.2), rng.sym(1.2));
        let c = Vec2::from_angle(-0.42).rotate(row);
        if rng.next() < 0.75 || ridge(c) > 0.3 {
            continue;
        }
        tree(scene, olives[rng.pick(3)], mats.olive, c, rng.range(0.6, 1.3), rng.sym(PI), format!("grove_{k}"));
        k += 1;
    }
    let view = (TARGET - EYE).normalize().to_angle();
    for row in 0..10 {
        let r = 226.0 + row as f32 * 9.5 + rng.sym(2.0);
        let n = (3.8 * r / 9.0) as usize;
        for k in 0..n {
            let a = -1.9 + 3.8 * k as f32 / n as f32 + rng.sym(0.004);
            let keep = 1.0 - 0.7 * smooth(0.5, 1.9, a.abs());
            let near_riser = (0..TERRACES.len()).any(|t| (r - terrace_radius(t, a)).abs() < 3.0);
            if rng.next() > keep * 0.85 || near_riser || fbm2(Vec2::new(a * 40.0, row as f32), 2, 1901) < 0.35 {
                continue;
            }
            let a = view + a;
            let c = Vec2::from_angle(a) * r + Vec2::new(rng.sym(1.2), rng.sym(1.2));
            tree(scene, olives[rng.pick(3)], mats.olive, c, rng.range(0.65, 1.3), rng.sym(PI), format!("orchard_{row}_{k}"));
        }
    }
    for k in 0..40 {
        let c = Vec2::from_angle(view + rng.sym(1.9)) * rng.range(200.0, 330.0);
        tree(scene, cypresses[rng.pick(3)], mats.cypress, c, rng.range(0.9, 1.2), rng.sym(PI), format!("ridge_cypress_{k}"));
    }
    for k in 0..9000 {
        let c = Vec2::from_angle(view + rng.sym(2.0)) * rng.range(170.0, 400.0);
        if ridge(c) < 0.25 || fbm2(c / 25.0, 2, 1904) < 0.3 {
            continue;
        }
        tree(scene, shrubs[rng.pick(3)], mats.shrub, c, rng.range(1.5, 2.6), rng.sym(PI), format!("ridge_scrub_{k}"));
    }
    for k in 0..20000 {
        let c = Vec2::from_angle(rng.sym(PI)) * rng.range(55.0, 450.0);
        let in_field = matches!(field(c), Some((kind, _)) if kind != FIELD_SCRUB);
        if fbm2(c / 4.0, 3, 25) < 0.42 + 0.12 * fbm2(c / 1.3, 2, 28) || path_mask(c) > 0.1 || (in_field && rng.next() < 0.85) {
            continue;
        }
        let s = rng.range(1.2, 4.2);
        let t = Affine3A::from_scale_rotation_translation(
            Vec3::new(s * rng.range(0.8, 1.4), s * rng.range(0.45, 1.5), s * rng.range(0.8, 1.4)),
            Quat::from_rotation_y(rng.sym(PI)),
            Vec3::new(c.x, ground(c) - 0.1 * s, c.y),
        );
        let (bark, foliage) = shrubs[rng.pick(3)];
        put(scene, bark, mats.bark, t, format!("maquis_{k}_wood"), SEM_PLANT);
        put(scene, foliage, mats.shrub, t, format!("maquis_{k}_foliage"), SEM_PLANT);
    }
    let mut placed = 0;
    while placed < 70 {
        let c = Vec2::new(rng.sym(75.0), rng.sym(75.0));
        if platform_dist(c) < 3.0 || path_mask(c) > 0.1 || fbm2(c / 12.0, 3, 1700) < 0.55 || blocked(c) {
            continue;
        }
        tree(scene, shrubs[rng.pick(3)], mats.shrub, c, rng.range(0.7, 1.6), rng.sym(PI), format!("shrub_{placed}"));
        placed += 1;
    }
    Ok(())
}
