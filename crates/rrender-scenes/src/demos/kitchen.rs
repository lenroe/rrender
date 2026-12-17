use std::f32::consts::{FRAC_PI_2, PI, TAU};
use std::path::Path;
use std::sync::Arc;

use glam::{Affine3A, Quat, Vec2, Vec3};

use crate::parts::furniture::leaf_mesh;
use crate::parts::images::{Tiles, molded_plastic, normal_map, speckled, texture, weave};
use crate::parts::materials::{Grain, brushed, fiber_sheen, fruit, mottled, soap, srgb};
use crate::parts::mesh::wind_to_normals;
use crate::parts::mesh::{MeshBuilder, circle, extrude, lathe, rounded_box, rounded_rect, tube, world_box};
use crate::parts::noise::{fbm2, hash, pfbm, pnoise, smooth};
use crate::parts::pbr::{Texel, add_maps, ambientcg_mask, pbr_maps, texture_set, textured};
use crate::parts::place::{at, at_ypr};
use crate::parts::print::product_label;
use crate::parts::props::bowl_profile;
use crate::parts::shapes::{
    Kit, band, disc, edge_profile, grid_surface, lathe_meters, shell, soft_box, spline, sweep, sweep_x, weld_normals,
};
use crate::parts::street::world_uvs;
use rrender::scene::{Camera, Environment, HdrImage, MaterialId, Scene};
use rrender_model::{FinishLayer, Mask, Material, Mesh, Rng, Texture, TextureId};

type R<T> = rrender::Result<T>;

const TOP: f32 = 0.91;
const SLAB: f32 = 0.03;
const FRONT: f32 = 0.63;
const FACE: f32 = 0.605;
const FRONT_T: f32 = 0.019;
const GAP: f32 = 0.003;
const KICK: f32 = 0.105;
const RECESS: f32 = 0.065;
const WALL_X: f32 = -1.25;
const RUN_X1: f32 = 2.6;
const ROOM_X1: f32 = 3.2;
const ROOM_Z1: f32 = 3.6;
const CEIL: f32 = 2.5;
const WALL_T: f32 = 0.34;
const REVEAL: f32 = 0.15;
const WIN_Z: [f32; 2] = [0.14, 0.94];
const WIN_Y: [f32; 2] = [1.06, 2.08];
const SINK: [f32; 4] = [-1.08, -0.54, 0.13, 0.53];
const SINK_R: f32 = 0.035;
const UPPER_X: f32 = 0.24;
const UPPER_Y: f32 = 1.47;
const UPPER_H: f32 = 0.72;
const UPPER_D: f32 = 0.34;
const TILE_T: f32 = 0.009;
const SOCKET: Vec3 = Vec3::new(0.56, TOP + 0.21, TILE_T);
const SUN: Vec3 = Vec3::new(0.85, -0.42, -0.22);
const BULB: Vec3 = Vec3::new(-0.12, 1.52, 0.62);
const WARM: Vec3 = Vec3::new(1.0, 0.56, 0.27);
const MODULES: [(f32, f32, Module); 7] = [
    (WALL_X, -1.21, Module::Filler),
    (-1.21, -0.41, Module::Sink),
    (-0.41, 0.19, Module::Dishwasher),
    (0.19, 0.79, Module::Drawers),
    (0.79, 1.39, Module::DrawerDoor),
    (1.39, 1.99, Module::Door),
    (1.99, RUN_X1, Module::Door),
];

#[derive(Clone, Copy, Debug, PartialEq)]
enum Module {
    Filler,
    Sink,
    Drawers,
    DrawerDoor,
    Dishwasher,
    Door,
}

const OBJECTS: [(&str, f32, f32, f32); 11] = [
    ("019_pitcher_base", -0.33, 0.15, 2.5),
    ("006_mustard_bottle", -0.12, 0.11, 0.35),
    ("004_sugar_box", 0.05, 0.075, -0.12),
    ("003_cracker_box", 0.24, 0.095, 0.2),
    ("002_master_chef_can", 0.44, 0.13, 0.5),
    ("005_tomato_soup_can", 0.13, 0.31, -0.7),
    ("007_tuna_fish_can", -0.07, 0.34, 0.4),
    ("025_mug", -0.31, 0.43, -0.9),
    ("024_bowl", 0.31, 0.41, 0.0),
    ("011_banana", 0.31, 0.41, 0.6),
    ("021_bleach_cleanser", -1.165, 0.2, 1.75),
];

pub fn build(assets: &Path, width: u32, height: u32) -> R<(Scene, Camera)> {
    let missing: Vec<&str> = OBJECTS.iter().map(|o| o.0).filter(|name| !object_path(assets, name).exists()).collect();
    if !missing.is_empty() {
        return Err(rrender::Error::InvalidInput(format!(
            "the kitchen needs the YCB objects ({} missing under {}): scripts/fetch-ycb.sh",
            missing.join(", "),
            assets.join("ycb").display()
        )));
    }
    let mut k = kitchen(assets)?;
    objects(&mut k)?;
    let eye = Vec3::new(0.86, 1.38, 1.72);
    let target = Vec3::new(-0.24, 1.01, 0.2);
    let focus = eye.distance(Vec3::new(-0.12, TOP + 0.1, 0.15));
    let camera = Camera::look_at(eye, target, Vec3::Y, 0.78, width, height).with_depth_of_field(0.003, focus);
    Ok((k.s, camera))
}

fn object_path(assets: &Path, name: &str) -> std::path::PathBuf {
    assets.join("ycb").join(name).join("google_16k/textured.obj")
}

fn kitchen(assets: &Path) -> R<K<'_>> {
    let mut k = K::new(assets);
    let m = M::new(&mut k)?;
    room(&mut k, &m)?;
    window(&mut k, &m)?;
    blind(&mut k, &m)?;
    base_cabinets(&mut k, &m)?;
    countertop(&mut k, &m)?;
    sink(&mut k, &m)?;
    faucet(&mut k, &m)?;
    backsplash(&mut k, &m)?;
    wall_cabinet(&mut k, &m)?;
    pendant(&mut k, &m)?;
    kettle(&mut k, &m)?;
    crock(&mut k, &m)?;
    board_and_bottles(&mut k, &m)?;
    by_the_sink(&mut k, &m)?;
    towel(&mut k, &m)?;
    glass_of_water(&mut k, &m)?;
    basil(&mut k, &m)?;
    oven_mitt(&mut k, &m)?;
    crumbs(&mut k)?;
    lights(&mut k);
    Ok(k)
}

struct K<'a> {
    s: Scene,
    rng: Rng,
    assets: &'a Path,
    prints: Vec<TextureId>,
    grime: Vec<TextureId>,
    triangles: usize,
}

const PRINT_MASKS: [&str; 4] = ["Fingerprints002", "Fingerprints005", "Smear001", "Smear003"];
const GRIME_MASKS: [&str; 3] = ["SurfaceImperfections003", "SurfaceImperfections008", "SurfaceImperfections013"];

impl<'a> K<'a> {
    fn new(assets: &'a Path) -> Self {
        let mut s = Scene::new();
        let names: Vec<&str> = PRINT_MASKS.iter().chain(&GRIME_MASKS).copied().collect();
        let loaded = rrender_model::par_map(&names, |name| ambientcg_mask(assets, name));
        let mut ids: Vec<Option<TextureId>> = loaded.into_iter().map(|t| t.and_then(|t| s.add_texture(t).ok())).collect();
        let grime = ids.split_off(PRINT_MASKS.len()).into_iter().flatten().collect();
        Self { s, rng: Rng::new(0x6b17_c4e2), assets, prints: ids.into_iter().flatten().collect(), grime, triangles: 0 }
    }

    fn mat(&mut self, m: Material) -> MaterialId {
        self.s.add_material(m)
    }

    fn tex(&mut self, t: Texture) -> R<TextureId> {
        self.s.add_texture(t)
    }

    fn add(&mut self, kit: Kit, name: &str) -> R<()> {
        self.triangles += kit.build(&mut self.s, name)?;
        Ok(())
    }

    fn r(&mut self, a: f32, b: f32) -> f32 {
        self.rng.range(&(a..b))
    }

    fn j(&mut self, amp: f32) -> f32 {
        (self.rng.f32() * 2.0 - 1.0) * amp
    }

    fn prints(&self, k: usize, amount: f32) -> FinishLayer {
        match self.prints.get(k % self.prints.len().max(1)) {
            Some(&t) => FinishLayer::prints(t, amount).scale(0.09),
            None => FinishLayer::smudges(amount),
        }
    }

    fn grime(&self, k: usize, amount: f32, scale: f32, color: Vec3) -> FinishLayer {
        match self.grime.get(k % self.grime.len().max(1)) {
            Some(&t) => FinishLayer { color: Some(color), ..FinishLayer::grime(t, amount).scale(scale) },
            None => FinishLayer {
                threshold: 0.55,
                softness: 0.25,
                strength: amount,
                color: Some(color),
                roughness: Some(0.8),
                ..FinishLayer::new(Mask::Noise, scale * 0.3)
            },
        }
    }
}

fn enc(c: Vec3) -> Vec3 {
    let [r, g, b, _] = srgb(c);
    Vec3::new(r, g, b)
}

fn quartz_maps() -> [Texture; 3] {
    pbr_maps(1024, 0.6, |u, v| {
        let uv = Vec2::new(u, v);
        let cloud = pfbm(uv, [5, 5], 4, 11);
        let mut color = Vec3::new(0.3, 0.29, 0.27) * (0.85 + 0.3 * cloud);
        let (mut metal, mut height) = (0.0, 0.0);
        for (k, (n, density)) in [(60i32, 0.22), (140, 0.32), (300, 0.45), (620, 0.4)].into_iter().enumerate() {
            let q = uv * n as f32;
            let cell = q.floor();
            let (i, j) = ((cell.x as i32).rem_euclid(n), (cell.y as i32).rem_euclid(n));
            let h = |s: u32| hash(i, j, 50 + 9 * k as u32 + s);
            if h(0) >= density {
                continue;
            }
            let d = q - (cell + Vec2::new(h(1), h(2)) * 0.5 + Vec2::splat(0.25));
            let a = d.y.atan2(d.x);
            let r = (0.14 + 0.26 * h(3)) * (1.0 + 0.3 * (3.0 * a + 6.0 * h(4)).sin() + 0.15 * (5.0 * a + 4.0 * h(7)).cos());
            if d.length() < r {
                let t = h(5);
                color = if t < 0.4 {
                    Vec3::new(0.7, 0.69, 0.66) * (0.85 + 0.2 * h(6))
                } else if t < 0.75 {
                    Vec3::new(0.12, 0.115, 0.11) * (0.7 + 0.6 * h(6))
                } else if t < 0.92 || k < 2 {
                    Vec3::new(0.03, 0.028, 0.026)
                } else {
                    metal = 1.0;
                    Vec3::new(0.55, 0.54, 0.5)
                };
                height = 0.000012;
            }
        }
        let wipe = pfbm(uv, [3, 3], 3, 17);
        let arcs = (0.5 + 0.5 * (pfbm(uv, [2, 2], 3, 18) * 70.0).sin()).powi(6);
        let rough = 0.06 + 0.07 * smooth(0.45, 0.75, wipe) + 0.06 * arcs * smooth(0.35, 0.6, wipe);
        Texel { height: height + 0.000006 * pnoise(uv * 300.0, [300, 300], 19), color: enc(color), rough, metal }
    })
}

fn paint_maps() -> [Texture; 3] {
    pbr_maps(512, 0.4, |u, v| {
        let uv = Vec2::new(u, v);
        let peel = pfbm(uv, [110, 110], 2, 21);
        let marks = pnoise(Vec2::new(u * 5.0, v * 160.0), [5, 160], 22);
        let shade = pfbm(uv, [4, 4], 3, 23);
        Texel {
            height: 0.000035 * peel + 0.000008 * marks,
            color: Vec3::splat(0.93 + 0.06 * shade),
            rough: 0.78 + 0.18 * pfbm(uv, [8, 8], 3, 24),
            metal: 0.0,
        }
    })
}

fn steel_maps() -> [Texture; 3] {
    pbr_maps(512, 0.25, |u, v| {
        let streak = pnoise(Vec2::new(u * 3.0, v * 600.0), [3, 600], 31);
        let fine = pnoise(Vec2::new(u * 9.0, v * 1700.0), [9, 1700], 32);
        let patch = pfbm(Vec2::new(u, v), [4, 4], 3, 33);
        Texel {
            height: 0.0000025 * (streak + 0.6 * fine),
            color: Vec3::splat(0.92 + 0.07 * streak),
            rough: 0.55 + 0.25 * streak + 0.2 * patch,
            metal: 1.0,
        }
    })
}

fn plaster_maps() -> [Texture; 3] {
    pbr_maps(512, 1.0, |u, v| {
        let uv = Vec2::new(u, v);
        let trowel = pfbm(uv, [6, 4], 4, 41);
        let grain = pnoise(uv * 220.0, [220, 220], 42);
        Texel { height: 0.0004 * trowel + 0.00004 * grain, color: Vec3::splat(0.9 + 0.06 * trowel), rough: 0.85, metal: 0.0 }
    })
}

fn oak_maps() -> [Texture; 3] {
    pbr_maps(512, 0.5, |u, v| {
        let warp = pfbm(Vec2::new(u, v), [3, 2], 3, 51);
        let ring = (0.5 + 0.5 * ((u * 30.0 + 4.0 * warp) * TAU).sin()).powi(3);
        let pores = pnoise(Vec2::new(u * 200.0, v * 14.0), [200, 14], 52);
        let c = Vec3::new(0.62, 0.48, 0.32).lerp(Vec3::new(0.48, 0.34, 0.2), ring * 0.6 + 0.2 * pores);
        Texel { height: 0.0001 * ring - 0.00005 * pores, color: c, rough: 0.6 + 0.15 * pores, metal: 0.0 }
    })
}

fn sponge_maps() -> [Texture; 3] {
    pbr_maps(256, 0.05, |u, v| {
        let uv = Vec2::new(u, v);
        let pores = pfbm(uv, [24, 24], 3, 61);
        let deep = smooth(0.45, 0.3, pores);
        Texel { height: -0.0012 * deep, color: Vec3::splat(1.0 - 0.45 * deep), rough: 0.95, metal: 0.0 }
    })
}

fn scourer_maps() -> [Texture; 3] {
    pbr_maps(256, 0.03, |u, v| {
        let uv = Vec2::new(u, v);
        let a = pnoise(Vec2::new(u * 60.0, v * 8.0), [60, 8], 71);
        let b = pnoise(Vec2::new(u * 10.0, v * 55.0), [10, 55], 72);
        let strand = smooth(0.55, 0.75, a.max(b));
        Texel {
            height: 0.0008 * strand,
            color: Vec3::splat(0.55 + 0.45 * strand) * (0.9 + 0.1 * pfbm(uv, [6, 6], 2, 73)),
            rough: 0.9,
            metal: 0.0,
        }
    })
}

fn braid_maps() -> [Texture; 3] {
    pbr_maps(128, 0.008, |u, v| {
        let a = ((u * 2.0 + v * 2.0) * TAU).sin();
        let b = ((u * 2.0 - v * 2.0) * TAU).sin();
        let over = if ((u * 4.0).floor() + (v * 4.0).floor()) as i32 % 2 == 0 { a } else { b };
        Texel { height: 0.00015 * over.abs(), color: Vec3::splat(0.85 + 0.15 * over.abs()), rough: 0.85, metal: 0.0 }
    })
}

fn towel_texture() -> Texture {
    texture(256, 512, |u, v| {
        let e = v.min(1.0 - v);
        let stripe = (0.06..0.075).contains(&e) || (0.1..0.16).contains(&e) || !(0.02..=0.98).contains(&u);
        let cloud = 0.92 + 0.08 * fbm2(Vec2::new(u * 9.0, v * 18.0), 3, 81);
        let c = if stripe { Vec3::new(0.42, 0.045, 0.04) } else { Vec3::new(0.78, 0.76, 0.7) };
        srgb(c * cloud)
    })
}

fn mitt_maps() -> [Texture; 3] {
    pbr_maps(512, 0.12, |u, v| {
        let (cu, cv) = ((u * 16.0).floor() as i32, (v * 16.0).floor() as i32);
        let check = (cu % 2 == 0) as usize + (cv % 2 == 0) as usize;
        let c = [Vec3::new(0.85, 0.82, 0.76), Vec3::new(0.62, 0.3, 0.27), Vec3::new(0.5, 0.06, 0.05)][check];
        let (a, b) = ((u + v) * 4.0, (u - v) * 4.0);
        let seam = (a - a.round()).abs().min((b - b.round()).abs());
        let thread = 0.5 + 0.5 * (u * 160.0 * TAU).sin() * (v * 160.0 * TAU).sin();
        Texel {
            height: 0.003 * smooth(0.0, 0.12, seam) + 0.00005 * thread,
            color: enc(c * (0.92 + 0.08 * thread)),
            rough: 0.95,
            metal: 0.0,
        }
    })
}

fn terracotta_maps() -> [Texture; 3] {
    pbr_maps(256, 0.2, |u, v| {
        let uv = Vec2::new(u, v);
        let bloom = smooth(0.6, 0.8, pfbm(uv, [5, 5], 4, 91));
        let pits = smooth(0.78, 0.86, pnoise(uv * 120.0, [120, 120], 92));
        let c = Vec3::new(0.62, 0.3, 0.18).lerp(Vec3::new(0.76, 0.7, 0.62), bloom * 0.45) * (1.0 - 0.3 * pits);
        Texel { height: 0.0003 * pfbm(uv, [30, 30], 3, 93) - 0.0002 * pits, color: c, rough: 0.9, metal: 0.0 }
    })
}

fn evening_sky(width: u32) -> HdrImage {
    let height = width / 2;
    let sun = -SUN.normalize();
    let rows: Vec<u32> = (0..height).collect();
    let data = rrender_model::par_map(&rows, |&y| {
        (0..width)
            .map(|x| {
                let (u, v) = ((x as f32 + 0.5) / width as f32, (y as f32 + 0.5) / height as f32);
                let (phi, theta) = ((u - 0.5) * TAU, v * PI);
                let d = Vec3::new(theta.sin() * phi.sin(), theta.cos(), -theta.sin() * phi.cos());
                let near = d.dot(sun).max(0.0);
                if d.y > 0.0 {
                    let t = d.y.powf(0.45);
                    let base = Vec3::new(1.0, 0.8, 0.62).lerp(Vec3::new(0.3, 0.45, 0.85), t);
                    base * 0.9 + Vec3::new(1.0, 0.62, 0.3) * (2.5 * near.powi(24) + 0.6 * near.powi(4))
                } else {
                    Vec3::new(0.3, 0.27, 0.23) * (0.6 + 0.4 * (-d.y * 8.0).exp()) + Vec3::new(0.5, 0.3, 0.15) * 0.3 * near.powi(4)
                }
            })
            .collect::<Vec<Vec3>>()
    })
    .concat();
    HdrImage { width, height, data }
}

struct M {
    quartz: MaterialId,
    paint: MaterialId,
    plinth: MaterialId,
    carcass: MaterialId,
    brass: MaterialId,
    tiles: MaterialId,
    alu: MaterialId,
    floor: MaterialId,
    wall: MaterialId,
    ceiling: MaterialId,
    frame: MaterialId,
    pane: MaterialId,
    blind: MaterialId,
    cord: MaterialId,
    chrome: MaterialId,
    sink: MaterialId,
    steel: MaterialId,
    black: MaterialId,
    cable: MaterialId,
    white: MaterialId,
    dark: MaterialId,
    silicone: MaterialId,
    led: MaterialId,
    bulb: MaterialId,
    braid: MaterialId,
    oak: MaterialId,
    stoneware: MaterialId,
    ceramic: MaterialId,
    glass: MaterialId,
    water: MaterialId,
    towel: MaterialId,
    sponge: MaterialId,
    scourer: MaterialId,
    terracotta: MaterialId,
    soil: MaterialId,
    leaf: MaterialId,
    rubber: MaterialId,
    bottle: MaterialId,
}

fn grooved(m: Material, grain: Grain) -> Material {
    let b = brushed(Vec3::ONE, 0.0, grain);
    Material { anisotropy: b.anisotropy, anisotropic_rotation: b.anisotropic_rotation, ..m }
}

fn surface(t: [TextureId; 3], span: f32, tint: Vec3, roughness: f32) -> Material {
    Material { roughness, ..textured(t, tint, span) }
}

impl M {
    fn new(k: &mut K) -> R<Self> {
        let quartz_t = add_maps(&mut k.s, quartz_maps())?;
        let paint_t = add_maps(&mut k.s, paint_maps())?;
        let steel_t = add_maps(&mut k.s, steel_maps())?;
        let (plaster_t, plaster_span) = texture_set(&mut k.s, k.assets, "white_plaster_02", 1.0, plaster_maps, 1.0)?;
        let (oak_t, oak_span) = texture_set(&mut k.s, k.assets, "white_oak_veneer", 0.5, oak_maps, 0.5)?;

        let quartz = surface(quartz_t, 0.6, Vec3::ONE, 1.0)
            .with_finish(k.prints(2, 0.55))
            .with_finish(FinishLayer::scratches(0.25).scale(0.012))
            .with_finish(k.grime(0, 0.12, 0.4, Vec3::new(0.09, 0.085, 0.08)));
        let quartz = k.mat(quartz);
        let sage = Vec3::new(0.27, 0.33, 0.28);
        let paint = surface(paint_t, 0.4, sage, 0.5)
            .with_finish(k.prints(0, 0.45))
            .with_finish(k.grime(1, 0.2, 0.3, sage * 0.45))
            .with_finish(FinishLayer::dust(0.25));
        let paint = k.mat(paint);
        let plinth = surface(paint_t, 0.4, sage * 0.9, 0.55)
            .with_finish(k.grime(2, 0.55, 0.15, Vec3::new(0.05, 0.05, 0.045)))
            .with_finish(FinishLayer::scratches(0.4).scale(0.03));
        let plinth = k.mat(plinth);
        let carcass = k.mat(Material::plastic(Vec3::new(0.72, 0.71, 0.68), 0.45));
        let brass = grooved(Material::metal(Vec3::new(0.78, 0.58, 0.33), 0.3), Grain::U).with_finish(k.prints(1, 0.8));
        let brass = k.mat(brass);

        let splash = Tiles {
            tile: Vec2::new(0.15, 0.075),
            grout: 0.0025,
            bond: 0.5,
            cols: 6,
            rows: 8,
            color: Vec3::new(0.82, 0.81, 0.77),
            grout_color: Vec3::new(0.6, 0.58, 0.54),
            variation: 0.035,
            gloss: 0.07,
            tilt: 0.008,
        };
        let tiles = tiled(k, &splash, 7)?.with_finish(k.grime(0, 0.15, 0.25, Vec3::new(0.35, 0.3, 0.22)));
        let tiles = k.mat(tiles);
        let porcelain = Tiles {
            tile: Vec2::splat(0.45),
            grout: 0.004,
            bond: 0.0,
            cols: 4,
            rows: 4,
            color: Vec3::new(0.3, 0.28, 0.25),
            grout_color: Vec3::new(0.16, 0.15, 0.14),
            variation: 0.05,
            gloss: 0.3,
            tilt: 0.004,
        };
        let floor = tiled(k, &porcelain, 8)?.with_finish(k.prints(3, 0.5)).with_finish(FinishLayer::dust(0.5));
        let floor = k.mat(floor);
        let alu = k.mat(grooved(Material::metal(Vec3::splat(0.85), 0.3), Grain::U));

        let painted = |tint: Vec3| Material { base_color_texture: None, ..surface(plaster_t, plaster_span, tint, 1.0) };
        let wall = painted(Vec3::new(0.74, 0.71, 0.64)).with_finish(k.grime(2, 0.1, 0.6, Vec3::new(0.45, 0.41, 0.35)));
        let wall = k.mat(wall);
        let ceiling = k.mat(painted(Vec3::new(0.8, 0.79, 0.76)));
        let frame = surface(paint_t, 0.4, Vec3::new(0.82, 0.81, 0.77), 0.45).with_finish(k.grime(1, 0.25, 0.2, Vec3::new(0.3, 0.28, 0.25)));
        let frame = k.mat(frame);
        let pane = k.mat(Material::thin_glass(Vec3::splat(0.9)));
        let blind = k.mat(surface(paint_t, 0.4, Vec3::new(0.8, 0.79, 0.75), 0.42).with_finish(FinishLayer::dust(0.6)));
        let cord = k.mat(Material::plastic(Vec3::new(0.75, 0.74, 0.7), 0.8).sheen(Vec3::splat(0.3), 0.4));

        let chrome = Material::metal(Vec3::splat(0.92), 0.04).with_finish(k.prints(0, 0.7)).with_finish(k.grime(
            1,
            0.1,
            0.05,
            Vec3::new(0.6, 0.6, 0.57),
        ));
        let chrome = k.mat(chrome);
        let sink = grooved(surface(steel_t, 0.25, Vec3::splat(0.55), 0.3), Grain::U).with_finish(k.prints(3, 0.8)).with_finish(k.grime(
            0,
            0.15,
            0.2,
            Vec3::new(0.35, 0.34, 0.31),
        ));
        let sink = k.mat(sink);
        let steel = k.mat(grooved(surface(steel_t, 0.25, Vec3::splat(0.7), 0.34), Grain::U).with_finish(k.prints(1, 0.7)));
        let (molded, molded_n) = molded_plastic(5);
        let (molded, molded_n) = (k.tex(molded)?, k.tex(molded_n)?);
        let plastic = |c: Vec3, r: f32| Material::plastic(c, r).base_texture(molded).normal_map(molded_n).uv_scale(Vec2::splat(2.0));
        let black = plastic(Vec3::splat(0.03), 0.38).with_finish(k.prints(2, 0.5));
        let black = k.mat(black);
        let white = plastic(Vec3::new(0.8, 0.79, 0.75), 0.35).with_finish(k.grime(2, 0.15, 0.1, Vec3::new(0.45, 0.42, 0.37)));
        let white = k.mat(white);
        let cable = k.mat(Material::plastic(Vec3::splat(0.025), 0.45));
        let dark = k.mat(Material::plastic(Vec3::splat(0.02), 0.6));
        let silicone = Material::plastic(Vec3::new(0.78, 0.78, 0.75), 0.35).with_finish(k.grime(1, 0.35, 0.05, Vec3::new(0.2, 0.18, 0.14)));
        let silicone = k.mat(silicone);
        let led = k.mat(Material::emissive(Vec3::new(0.78, 0.88, 1.0), 100.0));
        let bulb = k.mat(Material::emissive(WARM, 160.0));
        let braid_t = add_maps(&mut k.s, braid_maps())?;
        let braid = k.mat(surface(braid_t, 0.008, Vec3::splat(0.06), 1.0).sheen(Vec3::splat(0.12), 0.4));

        let oak = surface(oak_t, oak_span, Vec3::new(0.95, 0.9, 0.85), 1.0).with_finish(k.grime(0, 0.3, 0.12, Vec3::new(0.18, 0.12, 0.07)));
        let oak = k.mat(oak);
        let flecks = [Vec3::new(0.12, 0.08, 0.05), Vec3::new(0.3, 0.22, 0.14), Vec3::new(0.08, 0.06, 0.05)];
        let speck = k.tex(speckled(Vec3::new(0.62, 0.56, 0.46), &flecks, 0.35, 9))?;
        let stoneware = k.mat(Material::plastic(Vec3::ONE, 0.3).base_texture(speck).uv_scale(Vec2::splat(4.0)).clearcoat(0.7, 0.08));
        let ceramic = k.mat(Material::plastic(Vec3::new(0.84, 0.83, 0.79), 0.2).clearcoat(0.9, 0.03).with_finish(k.prints(3, 0.3)));
        let glass = k.mat(Material::glass(1.5).with_finish(k.prints(1, 0.4)));
        let water = k.mat(Material::glass(1.333));
        let towel_t = k.tex(towel_texture())?;
        let weave_t = k.tex(weave())?;
        let towel =
            Material { normal_texture: Some(weave_t), normal_scale: 0.5, ..Material::plastic(Vec3::ONE, 0.95).base_texture(towel_t) }
                .sheen(fiber_sheen(Vec3::new(0.7, 0.6, 0.55), 0.5), 0.4);
        let towel = k.mat(mottled(towel, Vec3::ONE));
        let sponge_t = add_maps(&mut k.s, sponge_maps())?;
        let sponge = k.mat(surface(sponge_t, 0.05, Vec3::new(0.85, 0.6, 0.1), 1.0));
        let scourer_t = add_maps(&mut k.s, scourer_maps())?;
        let scourer = k.mat(surface(scourer_t, 0.03, Vec3::new(0.08, 0.3, 0.1), 1.0));
        let terra_t = add_maps(&mut k.s, terracotta_maps())?;
        let terracotta = k.mat(surface(terra_t, 0.2, Vec3::ONE, 1.0).with_finish(FinishLayer::dust(0.4)));
        let soil = k.mat(Material::plastic(Vec3::new(0.05, 0.035, 0.025), 1.0));
        let leaf = k.mat(Material { transmission: 0.25, thin_walled: true, ..Material::plastic(Vec3::new(0.05, 0.17, 0.03), 0.4) });
        let rubber = k.mat(Material::plastic(Vec3::splat(0.03), 0.6));
        let bottle = Material::plastic(Vec3::new(0.025, 0.06, 0.02), 0.04).clearcoat(1.0, 0.02).with_finish(k.prints(2, 0.6));
        let bottle = k.mat(bottle);
        Ok(Self {
            quartz,
            paint,
            plinth,
            carcass,
            brass,
            tiles,
            alu,
            floor,
            wall,
            ceiling,
            frame,
            pane,
            blind,
            cord,
            chrome,
            sink,
            steel,
            black,
            cable,
            white,
            dark,
            silicone,
            led,
            bulb,
            braid,
            oak,
            stoneware,
            ceramic,
            glass,
            water,
            towel,
            sponge,
            scourer,
            terracotta,
            soil,
            leaf,
            rubber,
            bottle,
        })
    }
}

fn tiled(k: &mut K, t: &Tiles, seed: u32) -> R<Material> {
    let (c, rough, n) = t.textures(seed);
    let (c, rough, n) = (k.tex(c)?, k.tex(rough)?, k.tex(n)?);
    let mut m = Material::plastic(Vec3::ONE, 1.0).base_texture(c).normal_map(n).uv_scale(Vec2::ONE / t.repeat());
    m.metallic_roughness_texture = Some(rough);
    Ok(m)
}

fn inner_wall(outline: &[Vec2], center: Vec2, y0: f32, y1: f32) -> Mesh {
    let n = outline.len();
    let mut mesh = Mesh::default();
    let mut s = 0.0;
    for i in 0..=n {
        let (p, prev, next) = (outline[i % n], outline[(i + n - 1) % n], outline[(i + 1) % n]);
        let d = next - prev;
        let mut normal = Vec2::new(-d.y, d.x).normalize_or(Vec2::X);
        if normal.dot(center - p) < 0.0 {
            normal = -normal;
        }
        if i > 0 {
            s += p.distance(outline[i - 1]);
        }
        for y in [y0, y1] {
            mesh.positions.push(Vec3::new(p.x, y, p.y));
            mesh.normals.push(Vec3::new(normal.x, 0.0, normal.y));
            mesh.uvs.push(Vec2::new(s, y));
        }
    }
    for i in 0..n as u32 {
        let a = 2 * i;
        mesh.indices.extend([a, a + 2, a + 3, a, a + 3, a + 1]);
    }
    wind_to_normals(&mut mesh);
    mesh
}

fn basin(half: Vec2, rc: f32, depth: f32, draft: f32, drain: f32, drain_at: Vec2) -> Mesh {
    let ring = |inset: f32| rounded_rect(half * 2.0 - Vec2::splat(2.0 * inset), (rc - inset).max(0.006), 6);
    let rb = 0.03;
    let mut profile = vec![(0.0, 0.0), (draft * 0.5, -(depth - rb) * 0.5), (draft, rb - depth)];
    for k in 1..=5 {
        let a = k as f32 / 5.0 * FRAC_PI_2;
        profile.push((draft + rb * (1.0 - a.cos()), rb - depth - rb * a.sin()));
    }
    let mut rings: Vec<Vec<Vec3>> = profile.iter().map(|&(i, y)| ring(i).iter().map(|p| Vec3::new(p.x, y, p.y)).collect()).collect();
    let edge = rings.last().unwrap().clone();
    for k in 1..=6 {
        let t = k as f32 / 6.0;
        let floor = edge.iter().map(|p| {
            let q = Vec2::new(p.x, p.z);
            let r = q.lerp(drain_at + (q - drain_at).normalize_or(Vec2::X) * drain, t);
            Vec3::new(r.x, -depth - 0.006 * smooth(0.0, 1.0, t), r.y)
        });
        rings.push(floor.collect());
    }
    let n = rings[0].len();
    let mut mesh = Mesh::default();
    let mut v = 0.0;
    for (j, ring) in rings.iter().enumerate() {
        if j > 0 {
            v += ring[0].distance(rings[j - 1][0]);
        }
        let mut u = 0.0;
        for i in 0..=n {
            if i > 0 {
                u += ring[i % n].distance(ring[i - 1]);
            }
            mesh.positions.push(ring[i % n]);
            mesh.uvs.push(Vec2::new(u, v));
        }
    }
    let w = n as u32 + 1;
    for j in 0..rings.len() as u32 - 1 {
        for i in 0..n as u32 {
            let (a, b, c, d) = (j * w + i, j * w + i + 1, (j + 1) * w + i, (j + 1) * w + i + 1);
            mesh.indices.extend([a, c, d, a, d, b]);
        }
    }
    weld_normals(&mut mesh);
    if mesh.normals[mesh.positions.len() - 1].y < 0.0 {
        for t in mesh.indices.as_chunks_mut::<3>().0 {
            t.swap(1, 2);
        }
        weld_normals(&mut mesh);
    }
    mesh
}

fn front(kit: &mut Kit, mat: MaterialId, lo: Vec2, hi: Vec2, z: f32, frame: f32) {
    let mut part = |a: Vec2, b: Vec2, z0: f32, z1: f32, r: f32| {
        let c = Vec3::new((a.x + b.x) * 0.5, (a.y + b.y) * 0.5, (z0 + z1) * 0.5);
        kit.add(mat, &rounded_box(Vec3::new(b.x - a.x, b.y - a.y, z1 - z0), r, 2), at(c));
    };
    let z0 = z - FRONT_T;
    if frame <= 0.0 {
        part(lo, hi, z0, z, 0.0018);
        return;
    }
    let f = frame;
    part(lo, Vec2::new(lo.x + f, hi.y), z0, z, 0.0018);
    part(Vec2::new(hi.x - f, lo.y), hi, z0, z, 0.0018);
    part(Vec2::new(lo.x + f - 0.002, hi.y - f), Vec2::new(hi.x - f + 0.002, hi.y), z0, z, 0.0018);
    part(Vec2::new(lo.x + f - 0.002, lo.y), Vec2::new(hi.x - f + 0.002, lo.y + f), z0, z, 0.0018);
    part(Vec2::new(lo.x + f - 0.003, lo.y + f - 0.003), Vec2::new(hi.x - f + 0.003, hi.y - f + 0.003), z0, z - 0.0035, 0.0015);
    part(Vec2::new(lo.x + f + 0.001, lo.y + f + 0.001), Vec2::new(hi.x - f - 0.001, hi.y - f - 0.001), z0, z - 0.006, 0.0015);
}

fn bar_pull(kit: &mut Kit, mat: MaterialId, a: Vec3, b: Vec3) {
    let along = (b - a).normalize_or(Vec3::X);
    let out = Vec3::Z * 0.034;
    let pts = [
        a,
        a + out * 0.55,
        a + out * 0.9 + along * 0.005,
        a + out + along * 0.02,
        b + out - along * 0.02,
        b + out * 0.9 - along * 0.005,
        b + out * 0.55,
        b,
    ];
    kit.add(mat, &sweep(&spline(&pts, 4), &circle(1.0, 16), |_| Vec2::splat(0.006), along, true), Affine3A::IDENTITY);
    let rose = [Vec2::new(0.0, 0.0), Vec2::new(0.0095, 0.0), Vec2::new(0.0095, 0.0015), Vec2::new(0.008, 0.003), Vec2::new(0.0, 0.003)];
    for p in [a, b] {
        kit.add(mat, &lathe(&rose, 20), at(p) * Affine3A::from_rotation_x(FRAC_PI_2));
    }
}

fn cylinder(r: f32, h: f32, segments: u32) -> Mesh {
    lathe_meters(&[Vec2::new(0.0, 0.0), Vec2::new(r, 0.0), Vec2::new(r, h), Vec2::new(0.0, h)], segments)
}

fn crumb(s: Vec3, seed: u32) -> Mesh {
    let mut m = Mesh::uv_sphere(1.0, 8, 5);
    for p in &mut m.positions {
        let n = fbm2(Vec2::new(p.x * 2.0 + p.y, p.z * 2.0 - p.y) + Vec2::splat(seed as f32 * 1.7), 2, seed);
        *p *= s * (0.75 + 0.5 * n);
    }
    weld_normals(&mut m);
    m
}

fn room(k: &mut K, m: &M) -> R<()> {
    let mut kit = Kit::new();
    let corner = Vec3::new(WALL_X, 0.0, 0.0);
    kit.add(m.floor, &world_box(Vec3::new(-0.4, -0.03, -0.1), Vec3::new(ROOM_X1 - WALL_X, 0.0, ROOM_Z1)), at(corner));
    k.add(kit, "floor")?;
    let (x0, x1) = (WALL_X - WALL_T, WALL_X);
    let sill = WIN_Y[0] - 0.02;
    let mut kit = Kit::new();
    for (a, b) in [
        (Vec3::new(x0, 0.0, -0.25), Vec3::new(ROOM_X1 + 0.25, CEIL, 0.0)),
        (Vec3::new(x0, 0.0, 0.0), Vec3::new(x1, sill, ROOM_Z1)),
        (Vec3::new(x0, WIN_Y[1], 0.0), Vec3::new(x1, CEIL, ROOM_Z1)),
        (Vec3::new(x0, sill, 0.0), Vec3::new(x1, WIN_Y[1], WIN_Z[0])),
        (Vec3::new(x0, sill, WIN_Z[1]), Vec3::new(x1, WIN_Y[1], ROOM_Z1)),
        (Vec3::new(ROOM_X1, 0.0, 0.0), Vec3::new(ROOM_X1 + 0.25, CEIL, ROOM_Z1)),
        (Vec3::new(x0, 0.0, ROOM_Z1), Vec3::new(ROOM_X1 + 0.25, CEIL, ROOM_Z1 + 0.25)),
    ] {
        kit.add(m.wall, &world_box(a, b), Affine3A::IDENTITY);
    }
    kit.add(m.ceiling, &world_box(Vec3::new(x0, CEIL, -0.25), Vec3::new(ROOM_X1 + 0.25, CEIL + 0.2, ROOM_Z1 + 0.25)), Affine3A::IDENTITY);
    let switch = Vec3::new(WALL_X, 1.12, 1.08);
    kit.add(m.white, &rounded_box(Vec3::new(0.01, 0.084, 0.084), 0.004, 3), at(switch + Vec3::X * 0.005));
    kit.add(m.white, &rounded_box(Vec3::new(0.008, 0.052, 0.05), 0.004, 3), at_ypr(switch + Vec3::X * 0.012, 0.0, 0.0, 0.06));
    k.add(kit, "walls")
}

fn window(k: &mut K, m: &M) -> R<()> {
    let mut kit = Kit::new();
    let [z0, z1] = WIN_Z;
    let [y0, y1] = WIN_Y;
    let zc = (z0 + z1) * 0.5;
    let (fx0, fx1) = (WALL_X - REVEAL - 0.068, WALL_X - REVEAL);
    let fw = 0.055;
    let bar = |kit: &mut Kit, a: Vec3, b: Vec3| kit.add(m.frame, &rounded_box(b - a, 0.003, 2), at((a + b) * 0.5));
    bar(&mut kit, Vec3::new(fx0, y1 - fw, z0), Vec3::new(fx1, y1, z1));
    bar(&mut kit, Vec3::new(fx0, y0, z0), Vec3::new(fx1, y0 + fw + 0.012, z1));
    bar(&mut kit, Vec3::new(fx0, y0, z0), Vec3::new(fx1, y1, z0 + fw));
    bar(&mut kit, Vec3::new(fx0, y0, z1 - fw), Vec3::new(fx1, y1, z1));
    bar(&mut kit, Vec3::new(fx0, y0, zc - 0.035), Vec3::new(fx1, y1, zc + 0.035));
    let (sx0, sx1) = (fx1 - 0.05, fx1 + 0.012);
    let sw = 0.05;
    for (a, b) in [(z0 + fw, zc - 0.035), (zc + 0.035, z1 - fw)] {
        let (ya, yb) = (y0 + fw + 0.012, y1 - fw);
        bar(&mut kit, Vec3::new(sx0, ya, a), Vec3::new(sx1, ya + sw + 0.01, b));
        bar(&mut kit, Vec3::new(sx0, yb - sw, a), Vec3::new(sx1, yb, b));
        bar(&mut kit, Vec3::new(sx0, ya, a), Vec3::new(sx1, yb, a + sw));
        bar(&mut kit, Vec3::new(sx0, ya, b - sw), Vec3::new(sx1, yb, b));
        bar(&mut kit, Vec3::new(sx1 - 0.012, ya + sw + 0.01, a + sw), Vec3::new(sx1 - 0.002, ya + sw + 0.022, b - sw));
        let (pa, pb) = (Vec3::new(sx0 + 0.018, ya + sw, a + sw - 0.006), Vec3::new(sx0 + 0.04, yb - sw + 0.006, b - sw + 0.006));
        for x in [pa.x, pb.x - 0.004] {
            kit.add(m.pane, &world_box(Vec3::new(x, pa.y, pa.z), Vec3::new(x + 0.004, pb.y, pb.z)), Affine3A::IDENTITY);
        }
    }
    let hp = Vec3::new(sx1, (y0 + y1) * 0.5, zc + 0.035 + 0.028);
    kit.add(m.white, &rounded_box(Vec3::new(0.012, 0.075, 0.03), 0.005, 2), at(hp + Vec3::X * 0.006));
    let lever = [
        hp + Vec3::new(0.012, 0.012, 0.0),
        hp + Vec3::new(0.03, 0.012, 0.0),
        hp + Vec3::new(0.036, -0.005, 0.0),
        hp + Vec3::new(0.038, -0.1, 0.002),
    ];
    kit.add(
        m.white,
        &sweep(&spline(&lever, 4), &rounded_rect(Vec2::new(1.0, 1.0), 0.4, 3), |t| Vec2::new(0.009, 0.016 - 0.004 * t), Vec3::Z, true),
        Affine3A::IDENTITY,
    );
    let board = Vec3::new(WALL_X + 0.025 - fx0, 0.02, z1 - z0 + 0.08);
    kit.add(m.quartz, &rounded_box(board, 0.004, 2), at(Vec3::new((fx0 + WALL_X + 0.025) * 0.5, y0 - 0.01, zc)));
    k.add(kit, "window")
}

fn blind(k: &mut K, m: &M) -> R<()> {
    let mut kit = Kit::new();
    let cx = WALL_X - 0.055;
    let (za, zb) = (WIN_Z[0] + 0.006, WIN_Z[1] - 0.006);
    let zm = (za + zb) * 0.5;
    let (width, crown, pitch, tilt) = (0.025, 0.0016, 0.0215, -0.12);
    let head = WIN_Y[1] - 0.032;
    kit.add(m.blind, &rounded_box(Vec3::new(0.028, 0.032, zb - za), 0.004, 2), at(Vec3::new(cx, head + 0.016, zm)));
    let mut y = head - 0.016;
    let mut i = 0;
    while y > WIN_Y[0] + 0.035 {
        let dent = match i {
            21 => 0.014,
            22 => 0.008,
            23 => 0.003,
            _ => 0.0,
        };
        let (z0, z1) = (za + 0.003, zb - 0.003);
        let slat = grid_surface(4, 24, |u, v| {
            let x = (u - 0.5) * width;
            let z = z0 + v * (z1 - z0);
            let bend = dent * (-((z - zm - 0.03) / 0.07).powi(2)).exp();
            Vec3::new(x, crown * (1.0 - (2.0 * u - 1.0).powi(2)) - bend * (0.4 + 1.2 * u), z)
        });
        kit.add(
            m.blind,
            &slat,
            Affine3A::from_rotation_translation(Quat::from_rotation_z(tilt + k.j(0.02)), Vec3::new(cx, y + k.j(0.0006), 0.0)),
        );
        y -= pitch;
        i += 1;
    }
    let bottom = y + pitch - 0.014;
    kit.add(m.blind, &rounded_box(Vec3::new(0.027, 0.011, zb - za), 0.004, 2), at(Vec3::new(cx, bottom, zm)));
    let half = width * 0.5 * tilt.cos();
    for z in [za + 0.11, zb - 0.11] {
        for x in [cx - half, cx + half] {
            kit.add(m.cord, &tube(&[Vec3::new(x, head, z), Vec3::new(x, bottom, z)], 0.0005, 5, false), Affine3A::IDENTITY);
        }
        kit.add(m.cord, &tube(&[Vec3::new(cx, head, z + 0.004), Vec3::new(cx, bottom, z + 0.004)], 0.0008, 5, false), Affine3A::IDENTITY);
    }
    let acorn = [Vec2::new(0.0, 0.0), Vec2::new(0.006, 0.004), Vec2::new(0.0075, 0.016), Vec2::new(0.004, 0.03), Vec2::new(0.0, 0.032)];
    for (dz, low) in [(0.0, 1.38), (0.006, 1.42)] {
        let top = Vec3::new(cx + 0.016, head, zb - 0.03 + dz);
        let foot = Vec3::new(cx + 0.02, low, zb - 0.03 + dz * 2.0);
        kit.add(m.cord, &tube(&[top, top.lerp(foot, 0.5) + Vec3::X * 0.002, foot], 0.0009, 5, false), Affine3A::IDENTITY);
        kit.add(m.white, &lathe(&acorn, 14), at(foot - Vec3::Y * 0.03));
    }
    let wand = Vec3::new(cx + 0.022, head - 0.01, za + 0.03);
    kit.add(m.white, &tube(&[wand, wand - Vec3::new(-0.004, 0.62, 0.0)], 0.004, 6, false), Affine3A::IDENTITY);
    k.add(kit, "venetian blind")
}

fn base_cabinets(k: &mut K, m: &M) -> R<()> {
    let mut kit = Kit::new();
    let back = FACE - FRONT_T - 0.0015;
    let (sx0, sx1, _) = MODULES[1];
    for (x0, x1, y1) in [(WALL_X, sx0, TOP - SLAB), (sx0, sx1, TOP - SLAB - 0.23), (sx1, RUN_X1, TOP - SLAB)] {
        kit.add(m.carcass, &world_box(Vec3::new(x0, KICK, 0.0), Vec3::new(x1, y1, back)), Affine3A::IDENTITY);
    }
    kit.add(m.plinth, &world_box(Vec3::new(WALL_X, 0.0, 0.0), Vec3::new(RUN_X1, KICK, FACE - RECESS)), Affine3A::IDENTITY);
    let (y0, y1) = (KICK + GAP, TOP - SLAB - GAP);
    let pull = |kit: &mut Kit, c: Vec3, len: f32, upright: bool| {
        let d = if upright { Vec3::Y } else { Vec3::X } * len * 0.5;
        bar_pull(kit, m.brass, c - d, c + d);
    };
    for &(x0, x1, module) in &MODULES {
        let (a, b) = (x0 + GAP * 0.5, x1 - GAP * 0.5);
        let cx = (a + b) * 0.5;
        let mut j = || Vec2::new(k.j(0.0006), k.j(0.0006));
        let drawer = |kit: &mut Kit, lo: f32, hi: f32, out: f32, j: Vec2| {
            let frame = if hi - lo > 0.15 { 0.05 } else { 0.0 };
            front(kit, m.paint, Vec2::new(a, lo) + j, Vec2::new(b, hi) + j, FACE + out, frame);
            pull(kit, Vec3::new(cx + j.x, if hi - lo > 0.25 { hi - 0.065 } else { (lo + hi) * 0.5 } + j.y, FACE + out), 0.16, false);
        };
        match module {
            Module::Filler => front(&mut kit, m.paint, Vec2::new(x0, y0), Vec2::new(x1 - GAP * 0.5, y1), FACE, 0.0),
            Module::Sink => {
                let split = y1 - 0.15;
                drawer(&mut kit, split, y1, 0.0, j());
                for (lo, hi, right) in [(a, cx - GAP * 0.5, true), (cx + GAP * 0.5, b, false)] {
                    let jj = j();
                    front(&mut kit, m.paint, Vec2::new(lo, y0) + jj, Vec2::new(hi, split - GAP) + jj, FACE, 0.065);
                    let x = if right { hi - 0.035 } else { lo + 0.035 };
                    pull(&mut kit, Vec3::new(x, split - GAP - 0.13, FACE), 0.128, true);
                }
            }
            Module::Drawers => {
                let (h0, h1) = (0.165, 0.265);
                drawer(&mut kit, y1 - h0, y1, 0.022, j());
                drawer(&mut kit, y1 - h0 - GAP - h1, y1 - h0 - GAP, 0.0, j());
                drawer(&mut kit, y0, y1 - h0 - h1 - 2.0 * GAP, 0.0, j());
                let (top, z) = (y1 - 0.03, FACE + 0.022 - FRONT_T);
                for x in [a + 0.03, b - 0.042] {
                    kit.add(m.carcass, &world_box(Vec3::new(x, top - 0.1, z - 0.47), Vec3::new(x + 0.012, top, z)), Affine3A::IDENTITY);
                }
            }
            Module::DrawerDoor => {
                drawer(&mut kit, y1 - 0.165, y1, 0.0, j());
                let jj = j();
                front(&mut kit, m.paint, Vec2::new(a, y0) + jj, Vec2::new(b, y1 - 0.165 - GAP) + jj, FACE, 0.065);
                pull(&mut kit, Vec3::new(a + 0.035, y1 - 0.165 - GAP - 0.13, FACE), 0.128, true);
            }
            Module::Dishwasher => {
                let jj = j();
                front(&mut kit, m.paint, Vec2::new(a, y0) + jj, Vec2::new(b, y1) + jj, FACE, 0.065);
                pull(&mut kit, Vec3::new(cx, y1 - 0.05, FACE), 0.42, false);
            }
            Module::Door => {
                let jj = j();
                front(&mut kit, m.paint, Vec2::new(a, y0) + jj, Vec2::new(b, y1) + jj, FACE, 0.065);
                pull(&mut kit, Vec3::new(a + 0.035, y1 - 0.13, FACE), 0.128, true);
            }
        }
    }
    k.add(kit, "base cabinets")
}

fn towel_bar() -> Vec3 {
    let (x0, x1, _) = MODULES[2];
    Vec3::new((x0 + x1) * 0.5, TOP - SLAB - GAP - 0.05, FACE + 0.034)
}

fn wall_cabinet(k: &mut K, m: &M) -> R<()> {
    let mut kit = Kit::new();
    let (x0, x1, y0, y1) = (UPPER_X, RUN_X1, UPPER_Y, UPPER_Y + UPPER_H);
    kit.add(m.paint, &world_box(Vec3::new(x0, y0, 0.0), Vec3::new(x1, y1, UPPER_D - FRONT_T - 0.0015)), Affine3A::IDENTITY);
    let mut x = x0;
    let mut door = 0;
    while x < x1 - 0.1 {
        let w = (x1 - x).min(0.6);
        let (a, b) = (x + GAP * 0.5, x + w - GAP * 0.5);
        let jj = Vec2::new(k.j(0.0006), k.j(0.0006));
        front(&mut kit, m.paint, Vec2::new(a, y0 + GAP) + jj, Vec2::new(b, y1 - GAP) + jj, UPPER_D, 0.065);
        let px = if door % 2 == 0 { b - 0.035 } else { a + 0.035 };
        bar_pull(&mut kit, m.brass, Vec3::new(px, y0 + 0.05, UPPER_D), Vec3::new(px, y0 + 0.178, UPPER_D));
        x += w;
        door += 1;
    }
    let (za, zb) = (UPPER_D - 0.075, UPPER_D - 0.055);
    kit.add(m.alu, &world_box(Vec3::new(x0 + 0.03, y0 - 0.009, za), Vec3::new(x1 - 0.03, y0, zb)), Affine3A::IDENTITY);
    kit.add(
        m.led,
        &world_box(Vec3::new(x0 + 0.032, y0 - 0.0095, za + 0.002), Vec3::new(x1 - 0.032, y0 - 0.0085, zb - 0.002)),
        Affine3A::IDENTITY,
    );
    k.add(kit, "wall cabinet")
}

fn countertop(k: &mut K, m: &M) -> R<()> {
    let [hx0, hx1, hz0, hz1] = SINK;
    let zb = FRONT - 0.04;
    let (y0, y1) = (TOP - SLAB, TOP);
    let mut b = MeshBuilder::new();
    for (lo, hi) in [
        (Vec2::new(WALL_X, 0.0), Vec2::new(hx0, zb)),
        (Vec2::new(hx1, 0.0), Vec2::new(RUN_X1, zb)),
        (Vec2::new(hx0, 0.0), Vec2::new(hx1, hz0)),
        (Vec2::new(hx0, hz1), Vec2::new(hx1, zb)),
    ] {
        b.add(&world_box(Vec3::new(lo.x, y0, lo.y), Vec3::new(hi.x, y1, hi.y)), Affine3A::IDENTITY);
    }
    for (x, z, sx, sz) in [(hx0, hz0, 1.0, 1.0), (hx1, hz0, -1.0, 1.0), (hx1, hz1, -1.0, -1.0), (hx0, hz1, 1.0, -1.0)] {
        let c = Vec2::new(x + sx * SINK_R, z + sz * SINK_R);
        let mut outline = vec![Vec2::new(x, z)];
        outline.extend((0..=8).map(|i| {
            let t = i as f32 / 8.0 * FRAC_PI_2;
            c - SINK_R * Vec2::new(sx * t.sin(), sz * t.cos())
        }));
        b.add(&extrude(&outline, SLAB), at(Vec3::Y * y0));
    }
    let center = Vec2::new((hx0 + hx1) * 0.5, (hz0 + hz1) * 0.5);
    let hole: Vec<Vec2> = rounded_rect(Vec2::new(hx1 - hx0, hz1 - hz0), SINK_R, 8).iter().map(|&p| p + center).collect();
    b.add(&inner_wall(&hole, center, y0, y1), Affine3A::IDENTITY);
    b.add(&sweep_x(&edge_profile(zb, FRONT, y0, y1, 0.005, 0.002), WALL_X, RUN_X1), Affine3A::IDENTITY);
    let mut top = b.build();
    world_uvs(&mut top);
    let mut kit = Kit::new();
    kit.add(m.quartz, &top, Affine3A::IDENTITY);
    let r = 0.0028;
    let bead = |a: Vec3, b: Vec3| tube(&[a, b], r, 8, false);
    kit.add(m.silicone, &bead(Vec3::new(WALL_X + TILE_T, TOP + 0.001, TILE_T), Vec3::new(RUN_X1, TOP + 0.001, TILE_T)), Affine3A::IDENTITY);
    kit.add(
        m.silicone,
        &bead(Vec3::new(WALL_X + TILE_T, TOP + 0.001, TILE_T), Vec3::new(WALL_X + TILE_T, TOP + 0.001, FRONT - 0.003)),
        Affine3A::IDENTITY,
    );
    k.add(kit, "countertop")
}

fn sink(k: &mut K, m: &M) -> R<()> {
    let [hx0, hx1, hz0, hz1] = SINK;
    let c = Vec3::new((hx0 + hx1) * 0.5, TOP - SLAB, (hz0 + hz1) * 0.5);
    let (depth, drain_at) = (0.2, Vec2::new(0.0, -0.04));
    let mut kit = Kit::new();
    let half = Vec2::new(hx1 - hx0, hz1 - hz0) * 0.5 + Vec2::splat(0.003);
    kit.add(m.sink, &basin(half, SINK_R + 0.003, depth, 0.014, 0.046, drain_at), at(c));
    let d = c + Vec3::new(drain_at.x, -depth - 0.006, drain_at.y);
    let flange =
        [Vec2::new(0.032, -0.006), Vec2::new(0.034, 0.0), Vec2::new(0.044, 0.0015), Vec2::new(0.05, 0.0005), Vec2::new(0.05, -0.002)];
    kit.add(m.chrome, &lathe(&flange, 40), at(d));
    let holes = k.tex(texture(128, 128, |u, v| {
        let q = Vec2::new(u - 0.5, v - 0.5) * 2.0;
        let cell = (q * 9.0).round() / 9.0;
        let hole = q.length() > 0.25 && q.length() < 0.9 && (q - cell).length() < 0.035;
        srgb(Vec3::splat(if hole { 0.0 } else { 0.5 }))
    }))?;
    let basket = k.mat(Material::metal(Vec3::ONE, 0.3).base_texture(holes));
    kit.add(basket, &disc(0.033, 32), at(d - Vec3::Y * 0.008) * Affine3A::from_rotation_x(-FRAC_PI_2));
    kit.add(m.dark, &cylinder(0.034, 0.06, 20), at(d - Vec3::Y * 0.07));
    kit.add(
        m.chrome,
        &lathe(&[Vec2::new(0.0, 0.0), Vec2::new(0.007, 0.0), Vec2::new(0.006, 0.012), Vec2::new(0.0, 0.014)], 16),
        at(d - Vec3::Y * 0.008),
    );
    k.add(kit, "sink")
}

fn faucet(k: &mut K, m: &M) -> R<()> {
    let mut kit = Kit::new();
    let base = Vec3::new((SINK[0] + SINK[1]) * 0.5, TOP, 0.068);
    let mut a = kit.at(at_ypr(base, -0.05, 0.0, 0.0));
    let body = [
        Vec2::new(0.0, 0.0),
        Vec2::new(0.03, 0.0),
        Vec2::new(0.03, 0.004),
        Vec2::new(0.026, 0.011),
        Vec2::new(0.0205, 0.02),
        Vec2::new(0.0195, 0.2),
        Vec2::new(0.0, 0.2),
    ];
    a.lathe(m.chrome, &body, 32, Vec3::ZERO);
    let (r, c) = (0.095, Vec3::new(0.0, 0.3, 0.095));
    let mut path = vec![Vec3::new(0.0, 0.19, 0.0)];
    path.extend((0..=16).map(|i| {
        let t = PI * (1.0 - i as f32 / 16.0);
        c + Vec3::new(0.0, r * t.sin(), r * t.cos())
    }));
    let end = Vec3::new(0.0, 0.255, 2.0 * r);
    path.push(end);
    let path = spline(&path, 3);
    a.mesh(m.chrome, &sweep(&path, &circle(1.0, 20), |_| Vec2::splat(0.0115), Vec3::X, false), Affine3A::IDENTITY);
    let head = [
        Vec2::new(0.0, 0.0),
        Vec2::new(0.0125, 0.0),
        Vec2::new(0.0145, 0.006),
        Vec2::new(0.0152, 0.05),
        Vec2::new(0.0125, 0.062),
        Vec2::new(0.0, 0.064),
    ];
    a.lathe(m.chrome, &head, 28, end - Vec3::Y * 0.058);
    a.lathe(
        m.dark,
        &[Vec2::new(0.0, 0.0), Vec2::new(0.0105, 0.0), Vec2::new(0.0105, 0.0006), Vec2::new(0.0, 0.0006)],
        20,
        end - Vec3::Y * 0.0586,
    );
    a.mesh(m.chrome, &cylinder(0.014, 0.032, 24), at(Vec3::new(0.012, 0.135, 0.0)) * Affine3A::from_rotation_z(-FRAC_PI_2));
    let lever = [Vec3::new(0.04, 0.135, 0.0), Vec3::new(0.046, 0.15, -0.02), Vec3::new(0.05, 0.17, -0.075)];
    a.mesh(
        m.chrome,
        &sweep(&spline(&lever, 4), &rounded_rect(Vec2::ONE, 0.45, 3), |t| Vec2::new(0.012 - 0.003 * t, 0.007), Vec3::Y, true),
        Affine3A::IDENTITY,
    );
    k.add(kit, "faucet")
}

fn backsplash(k: &mut K, m: &M) -> R<()> {
    let mut kit = Kit::new();
    let o = Vec3::new(WALL_X, TOP, 0.0);
    let h = UPPER_Y - TOP;
    kit.add(m.tiles, &world_box(Vec3::ZERO, Vec3::new(RUN_X1 - WALL_X, h, TILE_T)), at(o));
    let under = WIN_Y[0] - 0.02 - TOP;
    kit.add(m.tiles, &world_box(Vec3::new(0.0, 0.0, TILE_T), Vec3::new(TILE_T, under, FRONT + 0.012)), at(o));
    kit.add(m.tiles, &world_box(Vec3::new(0.0, under, TILE_T), Vec3::new(TILE_T, h, WIN_Z[0])), at(o));
    let trim = |kit: &mut Kit, a: Vec3, b: Vec3| kit.add(m.alu, &world_box(a, b), Affine3A::IDENTITY);
    trim(&mut kit, Vec3::new(WALL_X, UPPER_Y, 0.0), Vec3::new(UPPER_X, UPPER_Y + 0.0025, TILE_T + 0.0015));
    trim(&mut kit, Vec3::new(WALL_X, UPPER_Y, 0.0), Vec3::new(WALL_X + TILE_T + 0.0015, UPPER_Y + 0.0025, WIN_Z[0]));
    trim(&mut kit, Vec3::new(WALL_X, TOP, FRONT + 0.012), Vec3::new(WALL_X + TILE_T + 0.0015, WIN_Y[0] - 0.02, FRONT + 0.0145));

    let s = SOCKET;
    kit.add(m.white, &rounded_box(Vec3::new(0.152, 0.082, 0.009), 0.004, 3), at(s + Vec3::Z * 0.0045));
    for dx in [-0.038, 0.038] {
        let c = s + Vec3::new(dx, 0.0, 0.009);
        let cup =
            [Vec2::new(0.0, -0.012), Vec2::new(0.019, -0.012), Vec2::new(0.0195, -0.001), Vec2::new(0.024, 0.0), Vec2::new(0.0245, 0.0015)];
        kit.add(m.white, &lathe(&cup, 32), at(c) * Affine3A::from_rotation_x(FRAC_PI_2));
        for hx in [-0.0095, 0.0095] {
            kit.add(m.dark, &cylinder(0.0024, 0.001, 10), at(c + Vec3::new(hx, 0.0, -0.0115)) * Affine3A::from_rotation_x(FRAC_PI_2));
        }
        for hy in [-0.017, 0.017] {
            kit.add(
                m.alu,
                &world_box(c + Vec3::new(-0.003, hy - 0.0015, -0.012), c + Vec3::new(0.003, hy + 0.0015, -0.006)),
                Affine3A::IDENTITY,
            );
        }
    }
    let plug = s + Vec3::new(-0.038, 0.0, 0.009);
    let body = [
        Vec2::new(0.0, -0.01),
        Vec2::new(0.0185, -0.01),
        Vec2::new(0.019, 0.0),
        Vec2::new(0.0185, 0.02),
        Vec2::new(0.015, 0.03),
        Vec2::new(0.0, 0.031),
    ];
    kit.add(m.black, &lathe_meters(&body, 28), at(plug) * Affine3A::from_rotation_x(FRAC_PI_2));
    for dy in [-0.012, 0.0, 0.012] {
        kit.add(m.black, &rounded_box(Vec3::new(0.039, 0.003, 0.012), 0.001, 1), at(plug + Vec3::new(0.0, dy, 0.012)));
    }
    k.add(kit, "backsplash")
}

fn pendant(k: &mut K, m: &M) -> R<()> {
    let mut kit = Kit::new();
    let rose = [
        Vec2::new(0.0, 0.0),
        Vec2::new(0.05, 0.0),
        Vec2::new(0.05, 0.008),
        Vec2::new(0.045, 0.02),
        Vec2::new(0.012, 0.026),
        Vec2::new(0.0, 0.026),
    ];
    kit.add(m.white, &lathe(&rose, 40), at(Vec3::new(BULB.x, CEIL, BULB.z)) * Affine3A::from_rotation_x(PI));
    let top = BULB + Vec3::Y * 0.145;
    let cord: Vec<Vec3> = (0..=12)
        .map(|i| {
            let t = i as f32 / 12.0;
            let p = top.lerp(Vec3::new(BULB.x, CEIL - 0.02, BULB.z), t);
            p + Vec3::new(0.006 * (t * PI * 3.0).sin() * t, 0.0, 0.004 * (t * PI * 2.0).sin())
        })
        .collect();
    kit.add(m.braid, &sweep(&spline(&cord, 3), &circle(1.0, 10), |_| Vec2::splat(0.0035), Vec3::X, true), Affine3A::IDENTITY);
    let holder = [
        Vec2::new(0.0, 0.07),
        Vec2::new(0.0205, 0.07),
        Vec2::new(0.021, 0.076),
        Vec2::new(0.021, 0.12),
        Vec2::new(0.017, 0.132),
        Vec2::new(0.008, 0.14),
        Vec2::new(0.0045, 0.146),
        Vec2::new(0.0, 0.146),
    ];
    kit.add(m.black, &lathe_meters(&holder, 32), at(BULB));
    let cap: Vec<Vec2> = (0..=12).map(|i| Vec2::new(if i % 2 == 0 { 0.0136 } else { 0.0127 }, 0.054 + 0.0016 * i as f32)).collect();
    kit.add(m.alu, &lathe(&[&[Vec2::new(0.0, 0.054)], &cap[..], &[Vec2::new(0.0, 0.074)]].concat(), 24), at(BULB));
    let glass = [
        Vec2::new(0.0, -0.034),
        Vec2::new(0.012, -0.032),
        Vec2::new(0.023, -0.024),
        Vec2::new(0.0298, -0.009),
        Vec2::new(0.0302, 0.005),
        Vec2::new(0.026, 0.022),
        Vec2::new(0.0185, 0.036),
        Vec2::new(0.0138, 0.047),
        Vec2::new(0.0136, 0.056),
        Vec2::new(0.0, 0.056),
    ];
    let mut bulb = lathe(&spline(&glass.map(|p| p.extend(0.0)), 3).iter().map(|p| p.truncate()).collect::<Vec<_>>(), 32);
    weld_normals(&mut bulb);
    kit.add(m.bulb, &bulb, at(BULB));
    k.add(kit, "pendant")
}

fn kettle(k: &mut K, m: &M) -> R<()> {
    let mut kit = Kit::new();
    let p = Vec3::new(0.66, TOP, 0.2);
    let mut a = kit.at(at_ypr(p, -0.55, 0.0, 0.0));
    let base = [
        Vec2::new(0.0, 0.0),
        Vec2::new(0.097, 0.0),
        Vec2::new(0.1, 0.004),
        Vec2::new(0.098, 0.016),
        Vec2::new(0.09, 0.02),
        Vec2::new(0.0, 0.02),
    ];
    a.mesh(m.black, &lathe_meters(&base, 48), Affine3A::IDENTITY);
    let foot = [Vec2::new(0.0, 0.02), Vec2::new(0.085, 0.02), Vec2::new(0.0885, 0.026), Vec2::new(0.089, 0.046), Vec2::new(0.0, 0.046)];
    a.mesh(m.black, &lathe_meters(&foot, 48), Affine3A::IDENTITY);
    let body = [
        Vec2::new(0.0882, 0.045),
        Vec2::new(0.0872, 0.1),
        Vec2::new(0.084, 0.16),
        Vec2::new(0.0795, 0.198),
        Vec2::new(0.0745, 0.212),
        Vec2::new(0.0715, 0.216),
        Vec2::new(0.0, 0.216),
    ];
    a.mesh(m.steel, &lathe_meters(&body, 64), Affine3A::IDENTITY);
    a.lathe(m.black, &[Vec2::new(0.0, 0.2155), Vec2::new(0.0655, 0.2155), Vec2::new(0.0655, 0.219), Vec2::new(0.0, 0.219)], 48, Vec3::ZERO);
    a.lathe(m.steel, &[Vec2::new(0.0, 0.218), Vec2::new(0.063, 0.218), Vec2::new(0.05, 0.226), Vec2::new(0.0, 0.229)], 48, Vec3::ZERO);
    a.lathe(
        m.black,
        &[Vec2::new(0.0, 0.228), Vec2::new(0.014, 0.228), Vec2::new(0.013, 0.24), Vec2::new(0.009, 0.246), Vec2::new(0.0, 0.247)],
        24,
        Vec3::ZERO,
    );
    let spout = [Vec3::new(0.0, 0.15, 0.07), Vec3::new(0.0, 0.175, 0.095), Vec3::new(0.0, 0.198, 0.118), Vec3::new(0.0, 0.207, 0.127)];
    a.mesh(
        m.steel,
        &sweep(&spline(&spout, 4), &circle(1.0, 16), |t| Vec2::new(0.022 - 0.01 * t, 0.017 - 0.008 * t), Vec3::X, true),
        Affine3A::IDENTITY,
    );
    let handle = [
        Vec3::new(0.0, 0.205, -0.065),
        Vec3::new(0.0, 0.215, -0.115),
        Vec3::new(0.0, 0.18, -0.14),
        Vec3::new(0.0, 0.1, -0.135),
        Vec3::new(0.0, 0.06, -0.1),
        Vec3::new(0.0, 0.055, -0.085),
    ];
    a.mesh(
        m.black,
        &sweep(&spline(&handle, 5), &rounded_rect(Vec2::ONE, 0.4, 3), |_| Vec2::new(0.017, 0.026), Vec3::X, true),
        Affine3A::IDENTITY,
    );
    a.mesh(
        m.black,
        &rounded_box(Vec3::new(0.014, 0.012, 0.03), 0.004, 2),
        Affine3A::from_rotation_translation(Quat::from_rotation_x(0.4), Vec3::new(0.0, 0.05, -0.1)),
    );
    let gauge = Quat::from_rotation_y(-1.15);
    a.mesh(
        m.dark,
        &rounded_box(Vec3::new(0.016, 0.1, 0.006), 0.003, 2),
        Affine3A::from_rotation_translation(gauge, gauge * Vec3::new(0.0, 0.11, -0.085)),
    );
    let back = p + Vec3::new(0.0, 0.006, -0.1);
    let cable = [
        back,
        Vec3::new(back.x - 0.02, TOP + 0.003, 0.05),
        Vec3::new(back.x - 0.06, TOP + 0.0028, TILE_T + 0.008),
        Vec3::new(SOCKET.x - 0.03, TOP + 0.0028, TILE_T + 0.006),
        Vec3::new(SOCKET.x - 0.038, TOP + 0.05, TILE_T + 0.01),
        Vec3::new(SOCKET.x - 0.038, SOCKET.y - 0.06, TILE_T + 0.02),
        Vec3::new(SOCKET.x - 0.038, SOCKET.y - 0.015, TILE_T + 0.03),
    ];
    kit.add(m.cable, &tube(&spline(&cable, 6), 0.0028, 8, false), Affine3A::IDENTITY);
    k.add(kit, "kettle")
}

fn crock(k: &mut K, m: &M) -> R<()> {
    let mut kit = Kit::new();
    let p = Vec3::new(0.9, TOP, 0.12);
    let outline = [Vec2::new(0.0, 0.0), Vec2::new(0.056, 0.0), Vec2::new(0.061, 0.008), Vec2::new(0.063, 0.14), Vec2::new(0.066, 0.155)];
    kit.add(m.stoneware, &lathe_meters(&shell(&outline, 0.007), 40), at(p));
    let floor = p + Vec3::Y * 0.01;
    for (dir, lean, len, kind) in
        [(0.4f32, 0.22f32, 0.31f32, 0u8), (2.2, 0.18, 0.29, 0), (3.6, 0.2, 0.3, 1), (5.0, 0.15, 0.28, 2), (1.3, 0.12, 0.34, 3)]
    {
        let d = Vec3::new(dir.cos() * lean.sin(), lean.cos(), dir.sin() * lean.sin());
        let foot = floor + Vec3::new(dir.cos(), 0.0, dir.sin()) * 0.02;
        let tip = foot + d * len;
        let q = Quat::from_rotation_arc(Vec3::Y, d) * Quat::from_rotation_y(-dir + k.j(0.3));
        match kind {
            0 => {
                let handle = [foot, foot.lerp(tip, 0.75)];
                kit.add(
                    m.oak,
                    &sweep(&handle, &rounded_rect(Vec2::ONE, 0.45, 3), |t| Vec2::new(0.012 + 0.004 * t, 0.007), q * Vec3::X, true),
                    Affine3A::IDENTITY,
                );
                let bowl = Affine3A::from_scale_rotation_translation(Vec3::new(0.026, 0.04, 0.008), q, foot.lerp(tip, 0.85) + d * 0.01);
                kit.add(m.oak, &Mesh::uv_sphere(1.0, 20, 12), bowl);
            }
            1 => {
                let handle = [foot, foot.lerp(tip, 0.7)];
                kit.add(
                    m.rubber,
                    &sweep(&handle, &rounded_rect(Vec2::ONE, 0.45, 3), |_| Vec2::new(0.014, 0.008), q * Vec3::X, true),
                    Affine3A::IDENTITY,
                );
                kit.add(
                    m.rubber,
                    &rounded_box(Vec3::new(0.055, 0.075, 0.004), 0.0018, 2),
                    Affine3A::from_rotation_translation(q, foot.lerp(tip, 0.85)),
                );
            }
            2 => {
                kit.add(
                    m.steel,
                    &sweep(&[foot, foot.lerp(tip, 0.55)], &circle(1.0, 14), |t| Vec2::splat(0.011 - 0.003 * t), q * Vec3::X, true),
                    Affine3A::IDENTITY,
                );
                let base = foot.lerp(tip, 0.55);
                for w in 0..5 {
                    let turn = q * Quat::from_rotation_y(w as f32 * PI / 5.0);
                    let wire: Vec<Vec3> = (0..=20)
                        .map(|s| {
                            let t = s as f32 / 20.0 * PI;
                            base + turn * Vec3::new(0.028 * t.sin() * (1.0 + 0.4 * t.sin()), 0.13 * (1.0 - t.cos()) * 0.5, 0.0)
                        })
                        .collect();
                    kit.add(m.chrome, &tube(&wire, 0.0008, 5, false), Affine3A::IDENTITY);
                }
            }
            _ => {
                kit.add(
                    m.steel,
                    &sweep(&[foot, tip], &rounded_rect(Vec2::ONE, 0.4, 3), |_| Vec2::new(0.014, 0.004), q * Vec3::X, true),
                    Affine3A::IDENTITY,
                );
                let cup = shell(&[Vec2::new(0.0, 0.0), Vec2::new(0.03, 0.006), Vec2::new(0.042, 0.025), Vec2::new(0.044, 0.04)], 0.0015);
                let cup_q = q * Quat::from_rotation_x(-1.9);
                kit.add(
                    m.steel,
                    &lathe_meters(&cup, 32),
                    Affine3A::from_rotation_translation(cup_q, tip + cup_q * Vec3::new(0.0, -0.04, 0.0)),
                );
            }
        }
    }
    k.add(kit, "utensil crock")
}

fn board_and_bottles(k: &mut K, m: &M) -> R<()> {
    let mut kit = Kit::new();
    let (w, d, t) = (0.36, 0.25, 0.022);
    let board = extrude(&rounded_rect(Vec2::new(w, d), 0.02, 5), t);
    let bp = at_ypr(Vec3::new(0.68, TOP, 0.43), 0.1, 0.0, 0.0);
    kit.add(m.oak, &board, bp);
    let on = |p: Vec3| bp * at(p + Vec3::Y * t);
    let pits = k.tex(normal_map(128, 128, 0.02, |u, v| pnoise(Vec2::new(u, v) * 24.0, [24, 24], 101)))?;
    let peel = Material { normal_texture: Some(pits), uv_scale: Vec2::new(12.0, 6.0), ..fruit(Vec3::new(0.78, 0.6, 0.04), 0.45) };
    let lemon = k.mat(peel);
    let mut skin = Mesh::uv_sphere(1.0, 28, 16);
    for p in &mut skin.positions {
        let tip = smooth(0.7, 1.0, p.z.abs());
        *p = Vec3::new(p.x * (1.0 - 0.25 * tip), p.y * (1.0 - 0.25 * tip), p.z * (1.0 + 0.2 * tip)) * Vec3::new(0.031, 0.029, 0.037);
    }
    weld_normals(&mut skin);
    kit.add(lemon, &skin, on(Vec3::new(0.1, 0.029, -0.05)) * Affine3A::from_rotation_y(0.7));
    let blade: Vec<Vec2> = (0..=16)
        .map(|i| {
            let s = i as f32 / 16.0;
            Vec2::new(0.2 * s, 0.045 * (1.0 - s.powf(2.2)))
        })
        .chain([Vec2::ZERO])
        .collect();
    let knife = on(Vec3::new(-0.13, 0.0, 0.04)) * Affine3A::from_rotation_y(-0.35);
    kit.add(m.steel, &extrude(&blade, 0.0018), knife);
    kit.add(m.black, &rounded_box(Vec3::new(0.12, 0.016, 0.024), 0.007, 3), knife * at(Vec3::new(-0.06, 0.008, 0.016)));
    for x in [-0.03, -0.085] {
        kit.add(m.chrome, &cylinder(0.003, 0.0166, 10), knife * at(Vec3::new(x, 0.0, 0.016)));
    }
    let mill = [
        Vec2::new(0.0, 0.0),
        Vec2::new(0.026, 0.0),
        Vec2::new(0.028, 0.006),
        Vec2::new(0.026, 0.03),
        Vec2::new(0.02, 0.07),
        Vec2::new(0.019, 0.1),
        Vec2::new(0.022, 0.13),
        Vec2::new(0.025, 0.15),
        Vec2::new(0.022, 0.165),
        Vec2::new(0.0, 0.168),
    ];
    let mp = Vec3::new(0.93, TOP, 0.33);
    kit.add(m.oak, &lathe_meters(&spline(&mill.map(|p| p.extend(0.0)), 3).iter().map(|p| p.truncate()).collect::<Vec<_>>(), 32), at(mp));
    kit.add(
        m.chrome,
        &lathe(
            &[Vec2::new(0.0, 0.168), Vec2::new(0.007, 0.168), Vec2::new(0.0075, 0.176), Vec2::new(0.005, 0.18), Vec2::new(0.0, 0.181)],
            16,
        ),
        at(mp),
    );
    let label = k.tex(product_label(Vec3::new(0.85, 0.8, 0.66), Vec3::new(0.1, 0.06, 0.03), Vec3::new(0.25, 0.35, 0.1), 4, 33))?;
    let label = k.mat(Material::plastic(Vec3::ONE, 0.6).base_texture(label));
    let op = Vec3::new(0.82, TOP, 0.3);
    let (r, hh) = (0.032, 0.25);
    let mut a = kit.at(at_ypr(op, -0.9, 0.0, 0.0));
    let profile = [
        Vec2::new(0.0, 0.0),
        Vec2::new(r * 0.95, 0.0),
        Vec2::new(r, 0.006),
        Vec2::new(r, hh * 0.62),
        Vec2::new(r * 0.75, hh * 0.72),
        Vec2::new(0.012, hh * 0.85),
        Vec2::new(0.012, hh),
        Vec2::new(0.0, hh),
    ];
    a.lathe(m.bottle, &spline(&profile.map(|p| p.extend(0.0)), 3).iter().map(|p| p.truncate()).collect::<Vec<_>>(), 32, Vec3::ZERO);
    a.mesh(label, &band(&|_| r + 0.0004, 0.04, 0.13, -1.2, 1.2, 1, 16, false), Affine3A::IDENTITY);
    a.lathe(
        m.steel,
        &[Vec2::new(0.0, hh - 0.005), Vec2::new(0.0135, hh - 0.005), Vec2::new(0.0135, hh + 0.012), Vec2::new(0.0, hh + 0.012)],
        20,
        Vec3::ZERO,
    );
    a.mesh(
        m.steel,
        &tube(&[Vec3::new(0.0, hh + 0.01, 0.0), Vec3::new(0.0, hh + 0.04, 0.012), Vec3::new(0.0, hh + 0.05, 0.03)], 0.0035, 8, false),
        Affine3A::IDENTITY,
    );
    k.add(kit, "board and bottles")
}

fn by_the_sink(k: &mut K, m: &M) -> R<()> {
    let mut kit = Kit::new();
    let soap_m = k.mat(soap(Vec3::new(0.12, 0.42, 0.1)).clearcoat(0.8, 0.05));
    let label = k.tex(product_label(Vec3::new(0.92, 0.92, 0.88), Vec3::new(0.05, 0.25, 0.08), Vec3::new(0.1, 0.45, 0.15), 3, 41))?;
    let label = k.mat(Material::plastic(Vec3::ONE, 0.35).base_texture(label));
    let sp = Vec3::new(-0.6, TOP, 0.07);
    let mut a = kit.at(at_ypr(sp, 0.6, 0.0, 0.0));
    let r = 0.032;
    let body = [
        Vec2::new(0.0, 0.0),
        Vec2::new(r * 0.95, 0.0),
        Vec2::new(r, 0.008),
        Vec2::new(r, 0.13),
        Vec2::new(r * 0.8, 0.148),
        Vec2::new(0.013, 0.155),
        Vec2::new(0.0, 0.155),
    ];
    a.lathe(soap_m, &body, 32, Vec3::ZERO);
    a.mesh(label, &band(&|_| r + 0.0004, 0.025, 0.1, -1.0, 1.0, 1, 16, false), Affine3A::IDENTITY);
    a.lathe(
        m.white,
        &[Vec2::new(0.0, 0.15), Vec2::new(0.0145, 0.15), Vec2::new(0.0145, 0.168), Vec2::new(0.006, 0.17), Vec2::new(0.0, 0.17)],
        24,
        Vec3::ZERO,
    );
    a.mesh(m.white, &cylinder(0.0045, 0.03, 12), at(Vec3::Y * 0.168));
    let nozzle = [Vec3::new(0.0, 0.196, 0.0), Vec3::new(0.0, 0.2, 0.012), Vec3::new(0.0, 0.198, 0.036), Vec3::new(0.0, 0.192, 0.042)];
    a.mesh(
        m.white,
        &sweep(&spline(&nozzle, 4), &rounded_rect(Vec2::ONE, 0.45, 3), |t| Vec2::new(0.016 - 0.006 * t, 0.012 - 0.004 * t), Vec3::X, true),
        Affine3A::IDENTITY,
    );
    let q = Quat::from_rotation_y(0.25);
    let c = Vec3::new(-0.98, TOP, 0.07);
    kit.add(m.sponge, &rounded_box(Vec3::new(0.095, 0.024, 0.063), 0.006, 3), Affine3A::from_rotation_translation(q, c + Vec3::Y * 0.012));
    kit.add(
        m.scourer,
        &rounded_box(Vec3::new(0.095, 0.007, 0.063), 0.002, 2),
        Affine3A::from_rotation_translation(q, c + Vec3::Y * 0.0275),
    );
    let [hx0, hx1, hz0, hz1] = SINK;
    let floor = TOP - SLAB - 0.2;
    let bowl = at(Vec3::new(hx0 + 0.39, floor + 0.004, (hz0 + hz1) * 0.5 - 0.02))
        * Affine3A::from_rotation_z(0.06)
        * Affine3A::from_rotation_x(-0.05);
    kit.add(m.ceramic, &lathe(&bowl_profile(0.075), 40), bowl);
    let spoon = [Vec3::new(-0.012, 0.011, 0.0), Vec3::new(0.04, 0.03, 0.004), Vec3::new(0.075, 0.056, 0.008), Vec3::new(0.12, 0.07, 0.014)];
    let handle = sweep(&spline(&spoon, 4), &rounded_rect(Vec2::ONE, 0.4, 3), |t| Vec2::new(0.008 + 0.004 * t, 0.0025), Vec3::Y, true);
    kit.add(m.steel, &handle, bowl);
    kit.add(
        m.steel,
        &Mesh::uv_sphere(1.0, 16, 8),
        bowl * Affine3A::from_scale_rotation_translation(
            Vec3::new(0.032, 0.005, 0.02),
            Quat::from_rotation_z(0.25),
            Vec3::new(-0.04, 0.012, -0.002),
        ),
    );
    for (i, (x, z)) in [
        (hx0 - 0.04, 0.45),
        (hx0 - 0.07, 0.5),
        (hx1 + 0.03, 0.56),
        (hx1 + 0.05, 0.5),
        (hx0 + 0.1, hz1 + 0.04),
        (hx0 + 0.3, hz1 + 0.05),
        (hx1 + 0.02, 0.36),
    ]
    .iter()
    .enumerate()
    {
        let rr = 0.003 + 0.004 * hash(i as i32, 0, 5);
        let drop = [
            Vec2::new(0.0, 0.0),
            Vec2::new(rr, 0.0),
            Vec2::new(rr * 0.85, rr * 0.35),
            Vec2::new(rr * 0.45, rr * 0.55),
            Vec2::new(0.0, rr * 0.6),
        ];
        kit.add(m.water, &lathe(&drop, 16), at(Vec3::new(*x, TOP + 0.0001, *z)));
    }
    k.add(kit, "by the sink")
}

fn towel(k: &mut K, m: &M) -> R<()> {
    let bar = towel_bar();
    let (width, back, front) = (0.36, 0.25, 0.33);
    let r = 0.0085;
    let len = back + PI * r + front;
    let mesh = grid_surface(24, 60, |u, v| {
        let s = v * len;
        let x = bar.x + (u - 0.5) * width;
        let (y, z) = if s < back {
            (bar.y - back + s, bar.z - r)
        } else if s < back + PI * r {
            let a = (s - back) / r;
            (bar.y + r * a.sin(), bar.z - r * a.cos())
        } else {
            let d = s - back - PI * r;
            (bar.y - d, bar.z + r + 0.012 * smooth(0.0, 0.3, d))
        };
        let below = (bar.y - y).max(0.0);
        let fold = 0.008 * (u * 13.0 + 1.3).sin() * smooth(0.0, 0.15, below) + 0.004 * (fbm2(Vec2::new(u * 5.0, v * 3.0), 3, 7) - 0.5);
        let side = if s < back { -1.0 } else { 1.0 };
        Vec3::new(x + 0.03 * below * (u - 0.3), y, z + side * fold.abs() + 0.003 * side)
    });
    let mut kit = Kit::new();
    kit.add(m.towel, &mesh, Affine3A::IDENTITY);
    k.add(kit, "tea towel")
}

fn glass_of_water(k: &mut K, m: &M) -> R<()> {
    let mut kit = Kit::new();
    let p = Vec3::new(-0.16, TOP, 0.52);
    let glass = [
        Vec2::new(0.0, 0.0),
        Vec2::new(0.031, 0.0),
        Vec2::new(0.0335, 0.003),
        Vec2::new(0.0375, 0.1),
        Vec2::new(0.0372, 0.1015),
        Vec2::new(0.0352, 0.1015),
        Vec2::new(0.0348, 0.099),
        Vec2::new(0.0302, 0.016),
        Vec2::new(0.025, 0.0125),
        Vec2::new(0.0, 0.012),
    ];
    kit.add(m.glass, &lathe(&glass, 64), at(p));
    let gap = 0.0003;
    let wall = |y: f32| 0.0302 + (0.0348 - 0.0302) * (y - 0.016) / (0.099 - 0.016) - gap;
    let level = 0.068;
    let water = [
        Vec2::new(0.0, 0.012 + gap),
        Vec2::new(0.024, 0.0125 + gap),
        Vec2::new(wall(0.017), 0.017),
        Vec2::new(wall(level + 0.0015), level + 0.0015),
        Vec2::new(wall(level) - 0.0015, level + 0.0002),
        Vec2::new(wall(level) - 0.004, level),
        Vec2::new(0.0, level),
    ];
    kit.add(m.water, &lathe(&water, 64), at(p));
    k.add(kit, "glass of water")
}

fn basil(k: &mut K, m: &M) -> R<()> {
    let mut kit = Kit::new();
    let p = Vec3::new(-1.165, TOP, 0.5);
    kit.add(
        m.terracotta,
        &lathe_meters(
            &[Vec2::new(0.0, 0.0), Vec2::new(0.06, 0.0), Vec2::new(0.064, 0.006), Vec2::new(0.06, 0.012), Vec2::new(0.0, 0.012)],
            36,
        ),
        at(p),
    );
    let pot = shell(
        &[Vec2::new(0.0, 0.012), Vec2::new(0.042, 0.012), Vec2::new(0.056, 0.1), Vec2::new(0.06, 0.102), Vec2::new(0.061, 0.114)],
        0.007,
    );
    kit.add(m.terracotta, &lathe_meters(&pot, 36), at(p));
    kit.add(m.soil, &lathe(&[Vec2::new(0.0, 0.1), Vec2::new(0.052, 0.098)], 24), at(p));
    for s in 0..7 {
        let a = s as f32 * 2.4 + k.j(0.3);
        let off = Vec2::from_angle(a) * k.r(0.0, 0.03);
        let foot = p + Vec3::new(off.x, 0.1, off.y);
        let lean = Vec3::new(off.x * 2.0 + k.j(0.03), 1.0, off.y * 2.0 + k.j(0.03)).normalize();
        let len = k.r(0.12, 0.2);
        let tip = foot + lean * len;
        kit.add(m.leaf, &tube(&[foot, foot.lerp(tip, 0.5) + Vec3::X * k.j(0.006), tip], 0.0018, 5, false), Affine3A::IDENTITY);
        let nodes = 4;
        for n in 0..nodes {
            let t = 0.3 + 0.7 * n as f32 / (nodes - 1) as f32;
            let q = foot.lerp(tip, t);
            let size = 0.055 * (1.15 - 0.6 * t);
            for side in [0.0, PI] {
                let yaw = a + side + n as f32 * FRAC_PI_2 + k.j(0.3);
                let leaf = leaf_mesh(size, size * 0.62, 0.35, 0.3, false, 0.002);
                kit.add(m.leaf, &leaf, at_ypr(q, yaw, -0.25 - 0.3 * (1.0 - t), 0.0));
            }
        }
    }
    k.add(kit, "basil")
}

fn oven_mitt(k: &mut K, m: &M) -> R<()> {
    let mut kit = Kit::new();
    let hook = Vec3::new(WALL_X, 1.0, 0.83);
    kit.add(
        m.brass,
        &lathe(&[Vec2::new(0.0, 0.0), Vec2::new(0.009, 0.0), Vec2::new(0.008, 0.004), Vec2::new(0.0, 0.005)], 16),
        at(hook) * Affine3A::from_rotation_z(-FRAC_PI_2),
    );
    let arm = [hook, hook + Vec3::new(0.03, 0.0, 0.0), hook + Vec3::new(0.04, 0.012, 0.0), hook + Vec3::new(0.038, 0.022, 0.0)];
    kit.add(m.brass, &sweep(&spline(&arm, 4), &circle(1.0, 10), |_| Vec2::splat(0.0028), Vec3::Y, true), Affine3A::IDENTITY);
    let mitt_t = add_maps(&mut k.s, mitt_maps())?;
    let cloth = surface(mitt_t, 0.12, Vec3::ONE, 1.0).sheen(fiber_sheen(Vec3::new(0.6, 0.3, 0.25), 0.6), 0.35);
    let cloth = k.mat(cloth.with_finish(k.grime(2, 0.45, 0.06, Vec3::new(0.06, 0.04, 0.025))));
    let binding = k.mat(Material::plastic(Vec3::new(0.38, 0.04, 0.035), 0.9).sheen(Vec3::splat(0.15), 0.4));
    let (w, h, t) = (0.16, 0.27, 0.03);
    let puff = |half: Vec3| {
        move |p: Vec3, _: Vec3| -> Vec3 {
            let (fy, fz) = (p.y / half.y, p.z / half.z);
            let tip = smooth(-0.2, -1.0, fy);
            let bulge = (1.0 - fz * fz).max(0.0) * (1.0 - fy * fy).max(0.0);
            Vec3::new(p.x + p.x.signum() * half.x * 0.5 * bulge, p.y, p.z * (1.0 - 0.45 * tip * tip * fz.abs()))
        }
    };
    let body = soft_box(Vec3::new(t, h, w), 0.013, 3, 14, &puff(Vec3::new(t, h, w) * 0.5));
    let thumb_size = Vec3::new(t * 0.85, 0.12, 0.06);
    let thumb = soft_box(thumb_size, 0.011, 3, 8, &puff(thumb_size * 0.5));
    let pose = at(hook + Vec3::new(0.024, -0.024 - h * 0.5, 0.0)) * Affine3A::from_rotation_x(0.05) * Affine3A::from_rotation_z(0.04);
    kit.add(cloth, &body, pose);
    kit.add(cloth, &thumb, pose * at(Vec3::new(0.0, -0.03, -w * 0.5 - 0.012)) * Affine3A::from_rotation_x(0.5));
    let cuff: Vec<Vec3> = (0..24)
        .map(|i| {
            let a = TAU * i as f32 / 24.0;
            Vec3::new(a.cos() * (t * 0.5 + 0.002), h * 0.5 - 0.004, a.sin() * (w * 0.5 + 0.001))
        })
        .collect();
    kit.add(binding, &tube(&cuff, 0.004, 6, true), pose);
    let ring = [
        hook + Vec3::new(0.03, 0.006, -0.008),
        hook + Vec3::new(0.026, -0.028, -0.012),
        hook + Vec3::new(0.022, -0.03, 0.012),
        hook + Vec3::new(0.03, 0.006, 0.008),
    ];
    kit.add(binding, &tube(&ring, 0.0025, 6, true), Affine3A::IDENTITY);
    k.add(kit, "oven mitt")
}

fn crumbs(k: &mut K) -> R<()> {
    let mut kit = Kit::new();
    let cracker = k.mat(Material::plastic(Vec3::new(0.55, 0.25, 0.06), 0.8));
    let grounds = k.mat(Material::plastic(Vec3::new(0.045, 0.025, 0.015), 0.7));
    for i in 0..45 {
        let c = Vec2::new(0.25, 0.2) + Vec2::new(k.rng.normal() * 0.05, k.rng.normal() * 0.035);
        let s = k.r(0.0008, 0.0035);
        let size = Vec3::new(s * k.r(0.8, 1.5), s * 0.45, s * k.r(0.8, 1.3));
        kit.add(cracker, &crumb(size, i), at_ypr(Vec3::new(c.x, TOP + size.y * 0.6, c.y), k.r(0.0, TAU), 0.0, 0.0));
    }
    for i in 0..70 {
        let c = Vec2::new(0.42, 0.26) + Vec2::new(k.rng.normal() * 0.04, k.rng.normal() * 0.03);
        let s = k.r(0.0005, 0.0012);
        kit.add(grounds, &crumb(Vec3::new(s, s * 0.6, s), 100 + i), at(Vec3::new(c.x, TOP + s * 0.4, c.y)));
    }
    k.add(kit, "crumbs")
}

fn lights(k: &mut K) {
    k.s.add_light(rrender::scene::Light::Directional {
        direction: SUN.normalize(),
        color: Vec3::new(1.0, 0.7, 0.44),
        irradiance: 55.0,
        angular_radius: 0.0047,
    });
    k.s.set_environment(Environment::Hdri { image: Arc::new(evening_sky(1024)), intensity: 1.0, rotation: 0.0 });
}

fn objects(k: &mut K) -> R<()> {
    let z_up = Affine3A::from_rotation_x(-FRAC_PI_2);
    let paths: Vec<_> = OBJECTS.iter().map(|o| object_path(k.assets, o.0)).collect();
    let cache = k.assets.join("texture_cache");
    let models = rrender_model::obj::load_many_with(&paths, z_up, Some(1024), Some(&cache))?;
    let models = models.iter().map(|m| k.s.add_model(m)).collect::<R<Vec<_>>>()?;
    for (i, (&model, &(name, x, z, yaw))) in models.iter().zip(&OBJECTS).enumerate() {
        let bounds = k.s.model_bounds(model);
        let c = bounds.center();
        let lift = if name == "011_banana" { 0.012 } else { 0.0 };
        let pose = at_ypr(Vec3::new(x, TOP + lift - bounds.min.y, z), yaw, 0.0, 0.0) * at(Vec3::new(-c.x, 0.0, -c.z));
        k.s.instantiate(model, pose, i as u32 + 1, name);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn says_what_is_missing_without_the_objects() {
        let Err(e) = build(Path::new("/nonexistent"), 64, 36) else { panic!("built without the YCB objects") };
        assert!(e.to_string().contains("fetch-ycb"), "{e}");
    }

    #[test]
    fn builds_within_budget_without_assets() {
        let k = kitchen(Path::new("/nonexistent")).unwrap();
        let triangles: usize = k.s.meshes().map(|m| m.triangle_count()).sum();
        assert_eq!(triangles, k.triangles);
        assert!(triangles < 1_000_000, "{triangles} triangles");
        assert!(k.s.instances().len() > 40);
    }
}
