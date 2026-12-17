use std::f32::consts::{FRAC_PI_2, PI, TAU};
use std::path::Path;
use std::sync::Arc;

use glam::{Affine3A, Mat3, Quat, Vec2, Vec3};

use crate::parts::images;
use crate::parts::lettering::{self, Line, stroke_distance};
use crate::parts::mesh::{self, MeshBuilder};
use crate::parts::noise::{fbm2, hash, noise2, pfbm, pnoise, smooth};
use crate::parts::pbr::{Texel, add_maps, asphalt_maps, pbr_maps, polyhaven, texture_set, textured};
use crate::parts::place::{HashRng, at, at_yaw};
use crate::parts::street::{Batch, NightSky, cube, cut_rects, grime, world_uvs};
use rrender::scene::{Camera, Environment, Light, MaterialId, MeshId, Scene};
use rrender_model::{AlphaMode, FinishLayer, Mask, Material, Mesh, Texture, TextureId};

const WALL_X: f32 = 2.0;
const Z_BACK: f32 = 12.0;
const Z_MOUTH: f32 = -25.0;
const Z_ROAD: f32 = -26.8;
const Z_ROAD_FAR: f32 = -31.7;
const Z_FAR_FACADE: f32 = -33.5;
const CURB_X: f32 = 1.25;
const WALK_X: f32 = 1.40;
const CURB_H: f32 = 0.13;
const DRAIN_X: f32 = -0.35;
const GRATE: Vec2 = Vec2::new(DRAIN_X, -7.0);
const GRATE_HALF: Vec2 = Vec2::new(0.225, 0.425);
const WATER_Y: f32 = 0.004;
const MANHOLE: Vec2 = Vec2::new(-0.8, -2.5);
const MANHOLE_Y: f32 = 0.016;
const POTHOLE: Vec2 = Vec2::new(0.72, -3.9);
const ROAD_Y: f32 = 0.006;
const STORY: f32 = 3.3;
const REVEAL: f32 = 0.25;
const ROOM_D: f32 = 2.4;
const BRICK_SPAN: f32 = 4.05;
const I: Affine3A = Affine3A::IDENTITY;

pub fn build(assets: &Path, width: u32, height: u32) -> rrender::Result<(Scene, Camera)> {
    let mut scene = Scene::new();
    let m = materials(&mut scene, assets)?;
    let mut b = Batch::default();

    ground(&mut scene, &mut b, &m)?;
    sidewalks(&mut b, &m);
    drain_grate(&mut b, &m);
    for f in facades(&m) {
        facade(&mut scene, &mut b, &m, &f);
    }
    signs(&mut b, &m);
    fire_escape(&mut scene, &mut b, &m)?;
    facade_props(&mut b, &m);
    ac_units(&mut scene, &m)?;
    pipes(&mut b, &m);
    wall_fixtures(&mut b, &m);
    cables(&mut b, &m);
    street_lamp(&mut scene, &mut b, &m);
    door_lamps(&mut scene, &mut b, &m);
    wall_pack(&mut scene, &mut b, &m);
    dumpster(&mut b, &m);
    trash_bags(&mut scene, &mut b, &m)?;
    crates(&mut scene, &mut b, &m)?;
    bicycle(&mut b, &m);
    litter(&mut scene, &mut b, &m)?;
    clutter(&mut scene, &mut b, &m)?;
    drum(&mut b, &m);
    decals(&mut b, &m);
    ground_marks(&mut b, &m);
    b.flush(&mut scene)?;

    let sky = NightSky {
        size: [512, 256],
        horizon: Vec3::new(0.065, 0.045, 0.036),
        zenith: Vec3::new(0.02, 0.016, 0.018),
        falloff: 0.45,
        cloud_lift: 0.12,
        cloud_scale: Vec2::splat(1.2),
        cloud_edges: [0.3, 0.75],
        cloud_seed: 77,
        brighten: [0.7, 0.55],
        glow: Vec3::new(0.016, 0.009, 0.004),
        glow_fade: 0.4,
        ground: Vec3::new(0.01, 0.009, 0.008),
    };
    scene.set_environment(Environment::Hdri { image: Arc::new(sky.image()), intensity: 1.0, rotation: 0.0 });

    let eye = Vec3::new(0.25, 0.6, 2.6);
    let target = Vec3::new(-0.15, 2.8, -16.0);
    let camera = Camera::look_at(eye, target, Vec3::Y, 0.85, width, height).with_depth_of_field(0.0035, 9.0);
    Ok((scene, camera))
}

fn rng(start: u32) -> HashRng {
    HashRng::new(start, 0x5bd1, 0x9e37)
}

fn quad(m: &mut Mesh, c: [Vec3; 4], n: Vec3, uv: [Vec2; 4]) {
    let base = m.positions.len() as u32;
    m.positions.extend(c);
    m.normals.extend([n; 4]);
    m.uvs.extend(uv);
    let flip = (c[1] - c[0]).cross(c[2] - c[0]).dot(n) < 0.0;
    m.indices.extend(if flip { [0, 2, 1, 0, 3, 2] } else { [0, 1, 2, 0, 2, 3] }.map(|i| base + i));
}

fn fillet3(p: &[Vec3], closed: bool, r: f32) -> Vec<Vec3> {
    let n = p.len();
    if n < 3 {
        return p.to_vec();
    }
    let mut out = Vec::new();
    for i in 0..n {
        if !closed && (i == 0 || i == n - 1) {
            out.push(p[i]);
            continue;
        }
        let (a, c, b) = (p[(i + n - 1) % n], p[i], p[(i + 1) % n]);
        let (la, lb) = (c.distance(a), c.distance(b));
        if la < 1e-6 || lb < 1e-6 {
            continue;
        }
        let (da, db) = ((a - c) / la, (b - c) / lb);
        let t = r.min(0.45 * la).min(0.45 * lb);
        if da.dot(db) < -0.999 || t < 1e-4 {
            out.push(c);
            continue;
        }
        let (s, e) = (c + da * t, c + db * t);
        for k in 0..=5 {
            let u = k as f32 / 5.0;
            out.push(s.lerp(c, u).lerp(c.lerp(e, u), u));
        }
    }
    out
}

fn fillet(p: &[Vec2], closed: bool, r: f32) -> Vec<Vec2> {
    fillet3(&p.iter().map(|q| q.extend(0.0)).collect::<Vec<_>>(), closed, r).iter().map(|q| q.truncate()).collect()
}

fn put(scene: &mut Scene, mesh: Mesh, mat: MaterialId, name: &str) -> rrender::Result<MeshId> {
    let id = scene.add_mesh(mesh)?;
    place(scene, id, mat, I, name);
    Ok(id)
}

fn place(scene: &mut Scene, mesh: MeshId, mat: MaterialId, xf: Affine3A, name: &str) {
    let i = scene.add_instance(mesh, mat, xf);
    scene.instance_mut(i).name = name.to_string();
}

fn brick_maps(size: u32, palette: &[Vec3], mortar: Vec3, seed: u32) -> [Texture; 3] {
    let (cols, rows) = (18i32, 54i32);
    pbr_maps(size, BRICK_SPAN, |u, v| {
        let y = v * rows as f32;
        let row = y.floor() as i32;
        let x = u * cols as f32 + if row % 2 == 1 { 0.5 } else { 0.0 };
        let col = (x.floor() as i32).rem_euclid(cols);
        let (fx, fy) = (x.fract(), y.fract());
        let jitter = (pnoise(Vec2::new(u * 300.0, v * 300.0), [300, 300], seed + 1) - 0.5) * 0.004;
        let d = ((fx.min(1.0 - fx)) * 0.225 - 0.005).min((fy.min(1.0 - fy)) * 0.075 - 0.005) + jitter;
        let (h1, h2, h3) = (hash(col, row, seed), hash(col, row, seed + 7), hash(col, row, seed + 13));
        let fine = pfbm(Vec2::new(u, v), [256, 256], 2, seed + 2);
        let chip = smooth(0.7, 0.85, pnoise(Vec2::new(u * 160.0, v * 160.0), [160, 160], seed + 3)) * smooth(0.014, 0.0, d);
        let brick_h = 0.0012 * (fine - 0.5) + 0.0008 * (h2 - 0.5) * (fx - 0.5) - 0.003 * chip;
        let mortar_h = -0.0045 + 0.001 * fine;
        let t = smooth(-0.0005, 0.0025, d);
        let height = mortar_h + (brick_h - mortar_h) * t;

        let mut brick = palette[(h1 * palette.len() as f32) as usize % palette.len()] * (0.85 + 0.3 * h2);
        if h3 > 0.93 {
            brick *= 0.55;
        }
        brick *= 0.82 + 0.3 * fine;
        brick = brick.lerp(Vec3::splat(0.32), 0.4 * chip);
        let m = mortar * (0.8 + 0.35 * pfbm(Vec2::new(u, v), [128, 128], 2, seed + 4));
        let mut c = m.lerp(brick, t);
        c *= 0.72 + 0.4 * pfbm(Vec2::new(u, v), [5, 5], 4, seed + 5);
        let salt = smooth(0.66, 0.82, pfbm(Vec2::new(u, v), [7, 7], 4, seed + 6));
        c = c.lerp(Vec3::new(0.72, 0.70, 0.66), 0.35 * salt * (1.0 - 0.5 * t));
        let streak = smooth(0.6, 0.85, pnoise(Vec2::new(u * 80.0, v * 2.0), [80, 2], seed + 8))
            * pnoise(Vec2::new(u * 20.0, v * 5.0), [20, 5], seed + 9);
        c *= 1.0 - 0.5 * streak;
        let rough = (0.95 - 0.12 * t) - 0.2 * streak;
        Texel { height, color: c, rough, metal: 0.0 }
    })
}

fn stucco_maps(size: u32, span: f32, seed: u32) -> [Texture; 3] {
    pbr_maps(size, span, |u, v| {
        let grain = pfbm(Vec2::new(u, v), [300, 300], 2, seed);
        let waves = pfbm(Vec2::new(u, v), [6, 6], 3, seed + 1);
        let crack = 0.3 * smooth(0.985, 0.995, 1.0 - (2.0 * pfbm(Vec2::new(u, v), [9, 9], 4, seed + 2) - 1.0).abs());
        let flake = smooth(0.64, 0.67, pfbm(Vec2::new(u, v), [5, 5], 5, seed + 3));
        let height = 0.0006 * grain + 0.002 * waves - 0.0015 * crack - 0.0008 * flake;
        let paint = Vec3::splat(0.86) * (0.9 + 0.12 * grain);
        let under = Vec3::new(0.50, 0.48, 0.45) * (0.8 + 0.3 * grain);
        let mut c = paint.lerp(under, flake);
        c *= 0.8 + 0.3 * pfbm(Vec2::new(u, v), [4, 4], 4, seed + 4);
        c *= 1.0 - 0.6 * crack;
        let streak = smooth(0.58, 0.85, pnoise(Vec2::new(u * 60.0, v * 1.5), [60, 1], seed + 5))
            * pnoise(Vec2::new(u * 15.0, v * 4.0), [15, 4], seed + 6);
        c *= 1.0 - 0.35 * streak;
        Texel { height, color: c, rough: 0.9 - 0.25 * streak - 0.1 * (1.0 - flake), metal: 0.0 }
    })
}

fn wood_maps(size: u32) -> [Texture; 3] {
    pbr_maps(size, 1.0, |u, v| {
        let warp = pfbm(Vec2::new(u, v), [3, 12], 3, 41);
        let g = (((v * 40.0 + warp * 5.0) * TAU).sin() * 0.5 + 0.5).powf(3.0);
        let grey = pfbm(Vec2::new(u, v), [4, 16], 4, 42);
        let c = Vec3::new(0.66, 0.53, 0.38).lerp(Vec3::new(0.48, 0.38, 0.27), g).lerp(Vec3::new(0.5, 0.48, 0.45), 0.55 * grey);
        Texel {
            height: -0.0004 * g + 0.0003 * pfbm(Vec2::new(u, v), [30, 120], 2, 43),
            color: c * (0.85 + 0.2 * warp),
            rough: 0.85,
            metal: 0.0,
        }
    })
}

fn concrete_maps(size: u32) -> [Texture; 3] {
    pbr_maps(size, 1.5, |u, v| {
        let n = pfbm(Vec2::new(u, v), [12, 12], 5, 51);
        let pores = smooth(0.78, 0.86, pnoise(Vec2::new(u * 400.0, v * 400.0), [400, 400], 52));
        let c = Vec3::new(0.56, 0.55, 0.53) * (0.75 + 0.4 * n) * (1.0 - 0.5 * pores);
        Texel { height: 0.0008 * n - 0.001 * pores, color: c, rough: 0.9, metal: 0.0 }
    })
}

fn dumpster_maps(size: u32) -> [Texture; 3] {
    pbr_maps(size, 1.0, |u, v| {
        let n = pfbm(Vec2::new(u, v), [8, 8], 4, 61);
        let rust = smooth(0.7, 0.8, pfbm(Vec2::new(u, v), [10, 10], 4, 62))
            + 0.6 * smooth(0.6, 0.9, pnoise(Vec2::new(u * 30.0, v * 3.0), [30, 3], 63));
        let c = Vec3::new(0.18, 0.31, 0.21).lerp(Vec3::new(0.42, 0.22, 0.1), rust.min(1.0)) * (0.8 + 0.3 * n);
        Texel { height: 0.0005 * rust, color: c, rough: 0.55 + 0.35 * rust.min(1.0), metal: 0.0 }
    })
}

fn painted_metal_maps(paint: Vec3, rust: f32, seed: u32) -> [Texture; 3] {
    pbr_maps(512, 1.0, |u, v| {
        let n = pfbm(Vec2::new(u, v), [6, 6], 5, seed);
        let fine = pfbm(Vec2::new(u, v), [96, 96], 2, seed + 1);
        let chip_mask = pfbm(Vec2::new(u, v), [10, 10], 5, seed + 2);
        let chip = smooth(0.7 - 0.12 * rust, 0.72 - 0.12 * rust, chip_mask);
        let runs = smooth(0.62, 0.9, pnoise(Vec2::new(u * 50.0, v * 2.0), [50, 2], seed + 3))
            * pnoise(Vec2::new(u * 12.0, v * 6.0), [12, 6], seed + 4)
            * rust;
        let bare = smooth(0.75, 0.8, pnoise(Vec2::new(u * 200.0, v * 200.0), [200, 200], seed + 5)) * chip;
        let rust_c = Vec3::new(0.36, 0.17, 0.07) * (0.6 + 0.6 * fine);
        let mut c = paint * (0.85 + 0.25 * n) * (1.0 - 0.15 * smooth(0.55, 0.8, pfbm(Vec2::new(u, v), [3, 3], 3, seed + 6)));
        c = c.lerp(rust_c, (0.8 * runs).min(1.0));
        c = c.lerp(rust_c, chip).lerp(Vec3::splat(0.55), bare);
        let height = 0.00025 * (1.0 - chip) + 0.00004 * fine + 0.00015 * chip * n;
        let rough = (0.42 + 0.25 * n) * (1.0 - chip) + 0.9 * chip - 0.5 * bare + 0.2 * runs;
        Texel { height, color: c, rough, metal: bare }
    })
}

fn galvanized_maps(seed: u32) -> [Texture; 3] {
    pbr_maps(512, 1.0, |u, v| {
        let spangle = pnoise(Vec2::new(u * 60.0, v * 60.0), [60, 60], seed).powf(0.5);
        let n = pfbm(Vec2::new(u, v), [5, 5], 4, seed + 1);
        let white = smooth(0.66, 0.74, pfbm(Vec2::new(u, v), [14, 14], 4, seed + 2));
        let runs = smooth(0.6, 0.85, pnoise(Vec2::new(u * 40.0, v * 1.5), [40, 1], seed + 3));
        let c = Vec3::splat(0.62 + 0.12 * spangle) * (0.8 + 0.25 * n) * (1.0 - 0.45 * runs);
        let c = c.lerp(Vec3::new(0.7, 0.7, 0.66), white);
        Texel {
            height: 0.00005 * spangle + 0.0002 * white,
            color: c,
            rough: 0.35 + 0.2 * n + 0.4 * white + 0.15 * runs,
            metal: 1.0 - white,
        }
    })
}

fn bag_film_maps() -> [Texture; 3] {
    pbr_maps(512, 0.5, |u, v| {
        let ridge = |fx: i32, s: u32| (1.0 - (2.0 * pfbm(Vec2::new(u, v), [fx, fx], 3, s) - 1.0).abs()).powi(6);
        let crinkle = ridge(4, 700) * 0.6 + ridge(11, 701) * 0.3 + ridge(29, 702) * 0.15;
        let n = pfbm(Vec2::new(u, v), [8, 8], 3, 703);
        Texel { height: 0.0012 * crinkle + 0.0002 * n, color: Vec3::splat(0.9 + 0.1 * n), rough: 0.5 - 0.3 * crinkle.min(1.0), metal: 0.0 }
    })
}

fn cardboard_maps() -> [Texture; 3] {
    pbr_maps(512, 0.6, |u, v| {
        let flute = (u * 75.0 * TAU).sin() * 0.5 + 0.5;
        let n = pfbm(Vec2::new(u, v), [6, 6], 4, 710);
        let stain = pfbm(Vec2::new(u, v), [3, 3], 4, 711);
        let wet = smooth(0.45, 0.6, stain);
        let tide = smooth(0.02, 0.0, (stain - 0.45).abs());
        let print = if (0.3..0.36).contains(&v) && pnoise(Vec2::new(u * 20.0, 0.0), [20, 1], 712) > 0.45 { 1.0 } else { 0.0 };
        let mut c = Vec3::new(0.6, 0.45, 0.3) * (0.85 + 0.2 * n) * (1.0 - 0.03 * flute);
        c = c.lerp(Vec3::new(0.35, 0.24, 0.15), 0.7 * wet).lerp(Vec3::new(0.28, 0.2, 0.13), tide * 0.6);
        c = c.lerp(Vec3::new(0.12, 0.1, 0.12), print * 0.8);
        Texel { height: 0.0003 * flute + 0.0004 * n, color: c, rough: 0.9 - 0.4 * wet, metal: 0.0 }
    })
}

fn rough_plastic_maps(seed: u32) -> [Texture; 3] {
    pbr_maps(512, 0.5, |u, v| {
        let n = pfbm(Vec2::new(u, v), [8, 8], 4, seed);
        let fine = pfbm(Vec2::new(u, v), [128, 128], 2, seed + 1);
        let scratch = smooth(0.985, 0.995, 1.0 - (2.0 * pfbm(Vec2::new(u, v), [3, 40], 2, seed + 2) - 1.0).abs());
        let dirt = smooth(0.55, 0.8, pfbm(Vec2::new(u, v), [4, 4], 4, seed + 3));
        let c = Vec3::splat(0.9 + 0.1 * n) * (1.0 - 0.45 * dirt) * (1.0 + 0.15 * scratch);
        Texel { height: 0.0001 * fine - 0.0002 * scratch, color: c, rough: 0.45 + 0.2 * n + 0.25 * dirt + 0.2 * scratch, metal: 0.0 }
    })
}

fn rubber_maps() -> [Texture; 3] {
    pbr_maps(256, 0.3, |u, v| {
        let n = pfbm(Vec2::new(u, v), [40, 40], 3, 720);
        let scuff = smooth(0.6, 0.8, pfbm(Vec2::new(u, v), [5, 5], 3, 721));
        Texel { height: 0.0002 * n, color: Vec3::splat(0.1 + 0.05 * n + 0.08 * scuff), rough: 0.75 + 0.15 * n, metal: 0.0 }
    })
}

fn streak_atlas() -> Texture {
    images::texture(512, 512, |u, v| {
        let k = (u * 4.0).floor();
        let x = (u * 4.0).fract();
        let seed = 70 + k as u32;
        let width = 0.25 + 0.2 * hash(k as i32, 0, seed);
        let center = 0.5 + 0.15 * (noise2(Vec2::new(v * 3.0, k * 7.0), seed) - 0.5);
        let across = (1.0 - ((x - center) / width).abs()).max(0.0);
        let fingers = noise2(Vec2::new(x * 14.0, v * 1.5), seed + 1);
        let len = 0.55 + 0.4 * noise2(Vec2::new(x * 9.0, k), seed + 2);
        let down = smooth(len, len * 0.2, v) * smooth(0.0, 0.04, v);
        let a = (across.powf(0.7) * down * (0.45 + 0.75 * fingers)).clamp(0.0, 1.0);
        let c = Vec3::new(0.08, 0.07, 0.05) * (0.8 + 0.5 * fingers);
        [c.x, c.y, c.z, a * 0.85]
    })
}

fn poster_atlas() -> Texture {
    let schemes = [
        (Vec3::new(0.85, 0.75, 0.2), Vec3::new(0.1, 0.1, 0.12), Vec3::new(0.8, 0.15, 0.12)),
        (Vec3::new(0.9, 0.88, 0.82), Vec3::new(0.15, 0.25, 0.55), Vec3::new(0.95, 0.4, 0.6)),
        (Vec3::new(0.2, 0.55, 0.6), Vec3::new(0.95, 0.92, 0.85), Vec3::new(0.95, 0.6, 0.1)),
        (Vec3::new(0.12, 0.1, 0.1), Vec3::new(0.9, 0.2, 0.3), Vec3::new(0.85, 0.85, 0.8)),
    ];
    images::texture(1024, 1024, move |u, v| {
        let (i, j) = ((u * 2.0).floor(), (v * 2.0).floor());
        let k = (i + 2.0 * j) as usize;
        let (x, y) = ((u * 2.0).fract(), (v * 2.0).fract());
        let (bg, ink, accent) = schemes[k];
        let seed = 80 + k as u32;
        let mut c = bg;
        let circle = Vec2::new(x - 0.5 - 0.15 * (hash(k as i32, 1, seed) - 0.5), y - 0.4).length();
        if circle < 0.25 + 0.05 * hash(k as i32, 2, seed) {
            c = accent;
        }
        if (0.08..0.2).contains(&y) && (0.1..0.9).contains(&x) {
            c = ink;
        }
        for line in 0..4 {
            let y0 = 0.7 + line as f32 * 0.055;
            let x1 = 0.85 - 0.25 * hash(k as i32, line, seed + 3);
            if (y0..y0 + 0.025).contains(&y) && (0.12..x1).contains(&x) {
                c = ink;
            }
        }
        let wr = noise2(Vec2::new(x * 30.0, y * 6.0), seed + 4);
        c = c.lerp(Vec3::new(0.75, 0.72, 0.65), 0.25 + 0.2 * noise2(Vec2::new(x * 4.0, y * 4.0), seed + 5));
        c *= 0.75 + 0.35 * wr;
        let edge = x.min(1.0 - x).min(y).min(1.0 - y);
        let rag = 0.02 + 0.05 * noise2(Vec2::new(x * 20.0 + y * 20.0, k as f32), seed + 6);
        let torn = smooth(0.55, 0.62, noise2(Vec2::new(x * 3.0, y * 3.0), seed + 7)) * smooth(0.45, 0.2, edge.min(0.45));
        let a = if edge < rag || torn > 0.5 { 0.0 } else { 1.0 };
        [c.x, c.y, c.z, a]
    })
}

fn graffiti_atlas() -> Texture {
    let mut tags: Vec<Vec<Vec<Vec2>>> = Vec::new();
    for t in 0..7u32 {
        let mut rng = rng(900 + t * 77);
        let mut strokes = Vec::new();
        let n = 3 + (t % 4) as usize;
        let w = 0.84 / n as f32;
        let slant = rng.range(-0.15, 0.25);
        for i in 0..n {
            let x0 = 0.08 + i as f32 * w;
            let lift = rng.range(-0.08, 0.08);
            for _ in 0..2 + (rng.f() * 2.0) as usize {
                let pts: Vec<Vec2> = (0..3 + (rng.f() * 3.0) as usize)
                    .map(|_| {
                        let y = rng.range(0.22, 0.78) + lift;
                        Vec2::new(x0 + rng.range(0.05, 0.95) * w + slant * (y - 0.5), y)
                    })
                    .collect();
                strokes.push(fillet(&pts, false, 0.03));
            }
        }
        if t % 2 == 0 {
            let y = rng.range(0.82, 0.88);
            strokes.push(fillet(&[Vec2::new(0.06, y - 0.05), Vec2::new(0.5, y + 0.03), Vec2::new(0.9, y - 0.04)], false, 0.1));
            strokes.push(vec![Vec2::new(0.84, y - 0.1), Vec2::new(0.92, y - 0.04), Vec2::new(0.85, y + 0.02)]);
        }
        tags.push(strokes);
    }
    let palette = [
        (Vec3::new(0.9, 0.25, 0.55), Vec3::new(0.05, 0.05, 0.08), 0.03),
        (Vec3::new(0.95, 0.9, 0.85), Vec3::new(0.1, 0.3, 0.9), 0.022),
        (Vec3::new(0.95, 0.75, 0.1), Vec3::new(0.6, 0.1, 0.05), 0.045),
        (Vec3::new(0.1, 0.1, 0.1), Vec3::new(0.1, 0.1, 0.1), 0.01),
        (Vec3::new(0.3, 0.8, 0.5), Vec3::new(0.95, 0.95, 0.95), 0.035),
        (Vec3::new(0.85, 0.85, 0.9), Vec3::new(0.85, 0.85, 0.9), 0.008),
        (Vec3::new(0.2, 0.45, 0.95), Vec3::new(0.02, 0.02, 0.03), 0.04),
    ];
    images::texture(1024, 1024, move |u, v| {
        let (ci, cj) = ((u * 2.0).floor() as usize, (v * 4.0).floor() as usize);
        let k = (cj * 2 + ci).min(7);
        let p = Vec2::new((u * 2.0).fract(), (v * 4.0).fract());
        if k == 7 {
            let edge = p.x.min(1.0 - p.x).min(p.y * 0.5).min((1.0 - p.y) * 0.5);
            let streaks = noise2(Vec2::new(p.x * 3.0, p.y * 40.0), 98);
            let c = Vec3::new(0.4, 0.4, 0.38) * (0.9 + 0.15 * streaks);
            return [c.x, c.y, c.z, smooth(0.0, 0.025, edge) * (0.85 + 0.15 * streaks)];
        }
        let d = stroke_distance(&tags[k], p);
        let (fill, outline, width) = palette[k];
        let spray = noise2(p * 300.0, 90 + k as u32);
        let column = (p.x * 60.0).floor();
        let run_end = 0.62 + 0.3 * hash(column as i32, k as i32, 92);
        let drip =
            if (p.x * 60.0).fract() < 0.14 && hash(column as i32, k as i32, 91) > 0.75 && p.y > 0.55 && p.y < run_end { 1.0 } else { 0.0 };
        let grey = |c: Vec3| c.lerp(Vec3::splat((c.x + c.y + c.z) / 3.0), 0.25);
        let (fill, outline) = (grey(fill), grey(outline) * 0.6);
        let fade = 0.62 + 0.25 * noise2(p * 4.0, 93 + k as u32);
        let (c, a) = if d < width {
            (fill, fade * smooth(width, width * 0.7, d).max(0.85))
        } else if d < width + 0.007 {
            (outline, fade)
        } else if d < width + 0.07 {
            (fill, 0.3 * smooth(width + 0.07, width + 0.007, d).powi(2) * spray * fade)
        } else {
            (fill, 0.0)
        };
        let a = a.max(drip * 0.6 * fade);
        [c.x, c.y, c.z, a * (0.85 + 0.15 * spray)]
    })
}

fn sticker_atlas() -> Texture {
    images::texture(512, 512, |u, v| {
        if v >= 0.5 {
            let p = Vec2::new(u, (v - 0.5) * 2.0);
            let n = fbm2(p * Vec2::new(10.0, 4.0), 5, 180);
            let a = smooth(0.42, 0.62, n) * smooth(0.05, 0.9, p.y) * (0.5 + 0.5 * noise2(p * 60.0, 181));
            return [0.85, 0.84, 0.8, a * 0.8];
        }
        let (k, p) = (((u * 4.0).floor() + 4.0 * (v * 4.0).floor()) as u32, Vec2::new((u * 4.0).fract(), (v * 4.0).fract()));
        let c = p - Vec2::splat(0.5);
        let r = c.length();
        let rect = |m: f32| p.x > m && p.x < 1.0 - m && p.y > 0.18 + m && p.y < 0.82 - m;
        let bars =
            |y0: f32| (y0..y0 + 0.06).contains(&p.y) && p.x > 0.2 && p.x < 0.2 + 0.6 * hash((p.y * 30.0) as i32, k as i32, 182).max(0.4);
        let (col, a) = match k {
            0 => {
                let blob = (c - Vec2::new(-0.18, 0.05)).length() < 0.12 + 0.03 * (c.y * 20.0).sin();
                let col = if !rect(0.05) {
                    Vec3::splat(0.9)
                } else if blob {
                    Vec3::new(0.8, 0.1, 0.1)
                } else if bars(0.55) || bars(0.4) {
                    Vec3::splat(0.05)
                } else {
                    Vec3::splat(0.92)
                };
                (col, if rect(0.0) { 1.0 } else { 0.0 })
            }
            1 => {
                let sym = (c.x.abs() < 0.04 && c.y.abs() < 0.22) || (r - 0.25).abs() < 0.03;
                (if sym { Vec3::splat(0.04) } else { Vec3::new(0.95, 0.78, 0.05) }, if r < 0.42 { 1.0 } else { 0.0 })
            }
            2 => (if bars(0.45) && rect(0.08) { Vec3::splat(0.92) } else { Vec3::splat(0.04) }, if rect(0.0) { 1.0 } else { 0.0 }),
            3 => {
                let star = r < 0.3 + 0.12 * (c.y.atan2(c.x) * 5.0).cos();
                (Vec3::splat(0.65 + 0.2 * noise2(p * 30.0, 183)), if star { 1.0 } else { 0.0 })
            }
            4 => (if (r - 0.3).abs() < 0.06 { Vec3::new(0.1, 0.3, 0.8) } else { Vec3::splat(0.9) }, if r < 0.42 { 1.0 } else { 0.0 }),
            5 => (if bars(0.5) || bars(0.35) { Vec3::splat(0.95) } else { Vec3::new(0.75, 0.08, 0.1) }, if rect(0.0) { 1.0 } else { 0.0 }),
            6 => {
                let blob = r < 0.32 + 0.08 * noise2(c * 6.0, 184);
                let inner = r < 0.26 + 0.08 * noise2(c * 6.0, 184);
                (if inner { Vec3::splat(0.05) } else { Vec3::splat(0.9) }, if blob { 1.0 } else { 0.0 })
            }
            _ => {
                let scribble = ((p.x * 18.0 + (p.y * 9.0).sin() * 2.0).sin() * 0.5 + 0.5) > 0.85 && (0.35..0.65).contains(&p.y);
                (
                    if scribble { Vec3::new(0.1, 0.1, 0.3) } else { Vec3::splat(0.85) },
                    if rect(0.02) && noise2(p * 8.0, 185) > 0.2 { 1.0 } else { 0.0 },
                )
            }
        };
        let n = noise2(p * 12.0, 186 + k);
        let col = col.lerp(Vec3::new(0.6, 0.58, 0.52), 0.25) * (0.75 + 0.3 * n);
        [col.x, col.y, col.z, if a > 0.0 && noise2(p * 25.0, 187) > 0.12 { 1.0 } else { 0.0 }]
    })
}

fn can_atlas() -> Texture {
    let designs = [
        (Vec3::new(0.7, 0.08, 0.06), Vec3::new(0.95, 0.95, 0.9)),
        (Vec3::new(0.75, 0.76, 0.78), Vec3::new(0.1, 0.25, 0.7)),
        (Vec3::new(0.08, 0.4, 0.15), Vec3::new(0.95, 0.85, 0.2)),
        (Vec3::new(0.06, 0.06, 0.07), Vec3::new(0.85, 0.2, 0.5)),
    ];
    images::texture(256, 512, move |u, v| {
        let k = ((v * 4.0).floor() as usize).min(3);
        let y = (v * 4.0).fract();
        let (base, accent) = designs[k];
        let silver = Vec3::splat(0.72 + 0.1 * noise2(Vec2::new(u * 40.0, y * 40.0), 190));
        let c = if !(0.1..0.88).contains(&y) {
            silver
        } else if (y - 0.45 - 0.08 * (u * TAU * 2.0).sin()).abs() < 0.05 {
            accent
        } else if Vec2::new((u * 3.0).fract() - 0.5, (y - 0.62) * 2.0).length() < 0.18 {
            accent.lerp(Vec3::ONE, 0.4)
        } else if (0.2..0.24).contains(&y) && (u * 12.0).fract() < 0.7 {
            Vec3::splat(0.9)
        } else {
            base
        };
        let scuff = smooth(0.7, 0.85, noise2(Vec2::new(u * 30.0, y * 20.0), 191 + k as u32));
        let c = c.lerp(silver, scuff);
        [c.x, c.y, c.z, 1.0]
    })
}

fn label_atlas() -> Texture {
    let mut strokes = Vec::new();
    for (i, c) in "BIN".chars().enumerate() {
        for Line { pts, .. } in lettering::glyph(c) {
            strokes.push(pts.iter().map(|q| Vec2::new(0.12 + i as f32 * 0.28 + q.x * 0.2, 0.15 + q.y * 0.7)).collect::<Vec<_>>());
        }
    }
    images::texture(512, 512, move |u, v| {
        if v < 0.5 {
            let p = Vec2::new(u, 1.0 - v * 2.0);
            let d = stroke_distance(&strokes, p);
            let worn = noise2(p * 40.0, 170);
            let a = if d < 0.045 && (p.y - 0.5).abs() > 0.03 && worn > 0.25 { 0.9 } else { 0.0 };
            [0.85, 0.85, 0.8, a]
        } else if u < 0.5 {
            let p = Vec2::new(u * 2.0, (v - 0.5) * 2.0);
            let stripe = ((p.x + p.y) * 5.0).fract() < 0.5;
            let c = if stripe { Vec3::new(0.95, 0.75, 0.05) } else { Vec3::splat(0.03) };
            let edge = p.x.min(1.0 - p.x).min(p.y).min(1.0 - p.y);
            let c = c * (0.7 + 0.4 * noise2(p * 10.0, 171));
            [c.x, c.y, c.z, if edge > 0.04 + 0.03 * noise2(p * 30.0, 172) { 1.0 } else { 0.0 }]
        } else {
            let p = Vec2::new((u - 0.5) * 2.0, (v - 0.5) * 2.0) - Vec2::splat(0.5);
            let r = p.length();
            let ring = (0.34..0.44).contains(&r) || (p.x - p.y).abs() < 0.06 && r < 0.4;
            let c = if ring { Vec3::new(0.8, 0.1, 0.1) } else { Vec3::splat(0.9) };
            [c.x, c.y, c.z, if r < 0.46 { 1.0 } else { 0.0 }]
        }
    })
}

fn curled_quad(mb: &mut MeshBuilder, facing: Vec3, uv: [Vec2; 2], peel: f32, at: impl Fn(f32, f32, f32) -> Vec3) {
    let (nx, ny) = (6, 6);
    let mut pos = Vec::new();
    let mut uvs = Vec::new();
    for j in 0..=ny {
        for i in 0..=nx {
            let (fu, fv) = (i as f32 / nx as f32, j as f32 / ny as f32);
            let curl = peel * (fu - 0.6).max(0.0).powi(2) * (fv - 0.6).max(0.0).powi(2) * 6.0;
            pos.push(at(fu - 0.5, 0.5 - fv, curl));
            uvs.push(uv[0] + (uv[1] - uv[0]) * Vec2::new(fu, fv));
        }
    }
    let k = nx + 1;
    let mut idx = Vec::new();
    for j in 0..ny {
        for i in 0..nx {
            let a = j * k + i;
            idx.extend([a, a + 1, a + k + 1, a, a + k + 1, a + k]);
        }
    }
    let mut mesh = Mesh::new(pos, idx).with_uvs(uvs);
    if mesh.normals.first().is_some_and(|n| n.dot(facing) < 0.0) {
        for t in mesh.indices.as_chunks_mut::<3>().0 {
            t.swap(1, 2);
        }
        mesh.compute_normals();
    }
    mb.add(&mesh, I);
}

#[allow(clippy::too_many_arguments)]
fn decal_basis(mb: &mut MeshBuilder, center: Vec3, right: Vec3, up: Vec3, normal: Vec3, size: Vec2, uv: [Vec2; 2], peel: f32) {
    curled_quad(mb, normal, uv, peel, |x, y, curl| center + right * (x * size.x) + up * (y * size.y) + normal * curl);
}

fn tag(k: u32) -> [Vec2; 2] {
    let (i, j) = ((k % 2) as f32 * 0.5, (k / 2 % 4) as f32 * 0.25);
    [Vec2::new(i, j), Vec2::new(i + 0.5, j + 0.25)]
}

fn wallbase_atlas() -> Texture {
    images::texture(1024, 512, |u, v| {
        if v < 0.5 {
            let y = v * 2.0;
            let top = 0.15 + 0.35 * noise2(Vec2::new(u * 30.0, 0.0), 140) + 0.15 * noise2(Vec2::new(u * 120.0, 1.0), 141);
            let speck = smooth(0.7, 0.8, noise2(Vec2::new(u * 400.0, y * 100.0), 142)) * smooth(top - 0.3, top, y);
            let a = (smooth(top, 1.0, y) * 0.9 + 0.6 * speck).min(0.95);
            let c = Vec3::new(0.06, 0.05, 0.04) * (0.8 + 0.4 * noise2(Vec2::new(u * 50.0, y * 10.0), 143));
            [c.x, c.y, c.z, a]
        } else {
            let p = Vec2::new(u * 4.0, (v - 0.5) * 2.0);
            let n = fbm2(p * 3.0, 5, 144);
            let a = smooth(0.48, 0.62, n) * smooth(0.0, 0.35, p.y) * (0.7 + 0.3 * noise2(p * 40.0, 145));
            let c = Vec3::new(0.13, 0.2, 0.06).lerp(Vec3::new(0.2, 0.22, 0.1), noise2(p * 8.0, 146));
            [c.x, c.y, c.z, a]
        }
    })
}

fn ripple_normals() -> Texture {
    let rings: Vec<(Vec2, f32)> = (0..9).map(|k| (Vec2::new(hash(k, 0, 150), hash(k, 1, 150)), 0.02 + 0.08 * hash(k, 2, 150))).collect();
    let [_, _, normal] = pbr_maps(512, 1.3, move |u, v| {
        let p = Vec2::new(u, v);
        let mut h = 0.00004 * (pfbm(Vec2::new(u, v), [24, 24], 3, 151) - 0.5);
        for &(c, r) in &rings {
            let d = (p - c + Vec2::splat(0.5)).rem_euclid(Vec2::ONE) - Vec2::splat(0.5);
            let dist = d.length();
            for k in 0..3 {
                let rr = r * (1.0 + 0.6 * k as f32);
                h += 0.00012 / (1.0 + 2.0 * k as f32) * (-((dist - rr) / 0.004).powi(2)).exp() * ((dist - rr) * 900.0).cos();
            }
        }
        Texel { height: h, color: Vec3::ONE, rough: 0.0, metal: 0.0 }
    });
    normal
}

struct Mats {
    brick_red: MaterialId,
    brick_brown: MaterialId,
    brick_far: MaterialId,
    plaster: MaterialId,
    stucco: MaterialId,
    plinth: MaterialId,
    concrete: MaterialId,
    curb: MaterialId,
    paver: MaterialId,
    asphalt: MaterialId,
    patch: MaterialId,
    road: MaterialId,
    water: MaterialId,
    paint_line: MaterialId,
    steel: MaterialId,
    galvanized: MaterialId,
    aluminum: MaterialId,
    glass: MaterialId,
    frames: [MaterialId; 4],
    curtains: [MaterialId; 3],
    blinds: MaterialId,
    plywood: MaterialId,
    bars: MaterialId,
    sign_paint: [MaterialId; 3],
    neon_pink: MaterialId,
    neon_cyan: MaterialId,
    neon_amber: MaterialId,
    electrode: MaterialId,
    standoff: MaterialId,
    lightbox: MaterialId,
    lightbox_dim: MaterialId,
    lightbox_ink: MaterialId,
    cable: MaterialId,
    porcelain: MaterialId,
    doors: [MaterialId; 3],
    dumpster: MaterialId,
    lid: MaterialId,
    rubber: MaterialId,
    bag_black: MaterialId,
    bag_gray: MaterialId,
    bag_blue: MaterialId,
    wood: MaterialId,
    ac: MaterialId,
    vent: MaterialId,
    iron: MaterialId,
    lamp_housing: MaterialId,
    shutter: MaterialId,
    bike_paint: MaterialId,
    chrome: MaterialId,
    leather: MaterialId,
    chain: MaterialId,
    cardboard: MaterialId,
    wrappers: [MaterialId; 3],
    paper: MaterialId,
    butt_filter: MaterialId,
    bottle: MaterialId,
    streaks: MaterialId,
    posters: MaterialId,
    graffiti: MaterialId,
    marks: MaterialId,
    rut: MaterialId,
    curb_paint: MaterialId,
    stickers: MaterialId,
    bloom: MaterialId,
    can: MaterialId,
    product: [MaterialId; 4],
    shop_light: MaterialId,
    shop_glass: MaterialId,
    drum: MaterialId,
    cable_lock: MaterialId,
    terracotta: MaterialId,
    plant: MaterialId,
    dead_plant: MaterialId,
    bucket: MaterialId,
    chair_seat: MaterialId,
    laundry: [MaterialId; 3],
    rust_streaks: MaterialId,
    labels: MaterialId,
    bag_white: MaterialId,
    carton: MaterialId,
    wood_wet: MaterialId,
    cup: MaterialId,
    leaves: MaterialId,
    room_walls: [MaterialId; 3],
    room_floor: MaterialId,
    room_furniture: MaterialId,
    wallpack: MaterialId,
    dry: [MaterialId; 3],
    gutter_grime: MaterialId,
    paver_dark: MaterialId,
    joint_dirt: MaterialId,
    wallbase: MaterialId,
    gum: MaterialId,
    pebbles: MaterialId,
    glass_shards: [MaterialId; 2],
    crate_plastic: [MaterialId; 2],
    cone: MaterialId,
}

fn damp(scale: f32, amount: f32) -> FinishLayer {
    FinishLayer {
        threshold: 0.45,
        softness: 0.25,
        strength: amount,
        roughness: Some(0.18),
        clearcoat: Some(0.6),
        ..FinishLayer::new(Mask::Noise, scale)
    }
}

fn rust(scale: f32, amount: f32) -> FinishLayer {
    FinishLayer {
        threshold: 0.6,
        softness: 0.15,
        strength: amount,
        color: Some(Vec3::new(0.13, 0.05, 0.02)),
        roughness: Some(0.9),
        metallic: Some(0.0),
        ..FinishLayer::new(Mask::Noise, scale)
    }
}

fn base_texture_alpha(t: TextureId) -> Material {
    Material { alpha_mode: AlphaMode::Blend, ..Material::plastic(Vec3::ONE, 0.75).base_texture(t) }
}

fn materials(scene: &mut Scene, assets: &Path) -> rrender::Result<Mats> {
    let brick_a = add_maps(
        scene,
        brick_maps(
            2048,
            &[
                Vec3::new(0.55, 0.24, 0.16),
                Vec3::new(0.48, 0.2, 0.14),
                Vec3::new(0.62, 0.3, 0.2),
                Vec3::new(0.42, 0.18, 0.13),
                Vec3::new(0.58, 0.36, 0.26),
            ],
            Vec3::new(0.52, 0.5, 0.46),
            1,
        ),
    )?;
    let brick_b = add_maps(
        scene,
        brick_maps(
            2048,
            &[
                Vec3::new(0.36, 0.25, 0.2),
                Vec3::new(0.3, 0.2, 0.17),
                Vec3::new(0.42, 0.3, 0.24),
                Vec3::new(0.26, 0.19, 0.16),
                Vec3::new(0.45, 0.36, 0.3),
            ],
            Vec3::new(0.42, 0.41, 0.4),
            2,
        ),
    )?;
    let stucco = add_maps(scene, stucco_maps(1024, 3.0, 3))?;
    let plaster = polyhaven(scene, assets, "rough_plaster_brick")?;
    let asphalt = texture_set(scene, assets, "asphalt_07", 1.3, || asphalt_maps(1024), 1.3)?;
    let aggregate = add_maps(scene, asphalt_maps(1024))?;
    let slabs = match polyhaven(scene, assets, "scuffed_cement")? {
        Some(t) => (t, Vec3::new(0.78, 0.8, 0.88), 1.62),
        None => (add_maps(scene, concrete_maps(512))?, Vec3::splat(0.62), 1.5),
    };
    let painted = polyhaven(scene, assets, "painted_concrete_02")?;
    let (dumpster, _) = texture_set(scene, assets, "green_metal_rust", 1.0, || dumpster_maps(512), 1.0)?;
    let concrete = add_maps(scene, concrete_maps(512))?;
    let wood = add_maps(scene, wood_maps(512))?;
    let streaks = scene.add_texture(streak_atlas())?;
    let posters = scene.add_texture(poster_atlas())?;
    let graffiti = scene.add_texture(graffiti_atlas())?;
    let marks = scene.add_texture(ground_mark_atlas())?;
    let wallbase = scene.add_texture(wallbase_atlas())?;
    let leaves = scene.add_texture(leaf_atlas())?;
    let labels = scene.add_texture(label_atlas())?;
    let stickers = scene.add_texture(sticker_atlas())?;
    let can_t = scene.add_texture(can_atlas())?;
    let ripples = scene.add_texture(ripple_normals())?;

    let paint = |scene: &mut Scene, c: Vec3, rust: f32, seed: u32| add_maps(scene, painted_metal_maps(c, rust, seed));
    let steel_t = paint(scene, Vec3::new(0.07, 0.07, 0.075), 0.85, 800)?;
    let ac_t = paint(scene, Vec3::new(0.7, 0.67, 0.6), 0.45, 801)?;
    let door_t = [
        paint(scene, Vec3::new(0.22, 0.36, 0.3), 0.6, 802)?,
        paint(scene, Vec3::new(0.5, 0.14, 0.11), 0.5, 803)?,
        paint(scene, Vec3::new(0.48, 0.48, 0.5), 0.7, 804)?,
    ];
    let housing_t = paint(scene, Vec3::new(0.4, 0.41, 0.42), 0.25, 805)?;
    let sign_t = [
        paint(scene, Vec3::new(0.32, 0.06, 0.07), 0.15, 806)?,
        paint(scene, Vec3::splat(0.1), 0.15, 807)?,
        paint(scene, Vec3::new(0.07, 0.09, 0.2), 0.15, 808)?,
    ];
    let frame_t = [
        paint(scene, Vec3::new(0.75, 0.72, 0.66), 0.2, 809)?,
        paint(scene, Vec3::new(0.08, 0.18, 0.12), 0.2, 810)?,
        paint(scene, Vec3::new(0.32, 0.18, 0.1), 0.25, 811)?,
        paint(scene, Vec3::new(0.5, 0.52, 0.54), 0.3, 812)?,
    ];
    let iron_t = paint(scene, Vec3::new(0.2, 0.19, 0.18), 0.95, 813)?;
    let galv_t = add_maps(scene, galvanized_maps(820))?;
    let film_t = add_maps(scene, bag_film_maps())?;
    let card_t = add_maps(scene, cardboard_maps())?;
    let plastic_t = add_maps(scene, rough_plastic_maps(830))?;
    let rubber_t = add_maps(scene, rubber_maps())?;
    let wall =
        |t, tint, span| textured(t, tint, span).with_finish(FinishLayer { roughness: Some(0.45), clearcoat: Some(0.2), ..damp(1.5, 0.5) });
    let mut add = |m: Material| scene.add_material(m);
    let neon = |c: Vec3| Material::emissive(c, 45.0);
    let wet = |m: Material, r: f32| m.clearcoat(0.7, r);
    let asphalt_mat = |tint: Vec3| {
        Material { normal_scale: 2.5, ..textured(asphalt.0, tint, asphalt.1) }
            .clearcoat(0.35, 0.25)
            .with_finish(FinishLayer {
                threshold: 0.48,
                softness: 0.2,
                roughness: Some(0.04),
                clearcoat: Some(1.0),
                ..FinishLayer::new(Mask::Noise, 1.3)
            })
            .with_finish(FinishLayer {
                threshold: 0.55,
                softness: 0.25,
                strength: 0.8,
                roughness: Some(0.06),
                clearcoat: Some(0.9),
                ..FinishLayer::new(Mask::Noise, 0.25)
            })
            .with_finish(FinishLayer {
                threshold: 0.66,
                softness: 0.05,
                color: Some(Vec3::new(0.03, 0.028, 0.026)),
                roughness: Some(0.3),
                clearcoat: Some(1.0),
                ..FinishLayer::new(Mask::Noise, 2.5)
            })
    };
    Ok(Mats {
        brick_red: add(wall(brick_a, Vec3::ONE, BRICK_SPAN)),
        brick_brown: add(wall(brick_b, Vec3::ONE, BRICK_SPAN)),
        brick_far: add(wall(brick_a, Vec3::new(0.7, 0.62, 0.6), BRICK_SPAN)),
        plaster: add(match plaster {
            Some(t) => wall(t, Vec3::new(0.95, 0.88, 0.8), 1.5),
            None => wall(stucco, Vec3::new(0.85, 0.75, 0.62), 3.0),
        }),
        stucco: add(wall(stucco, Vec3::new(0.5, 0.64, 0.62), 3.0)),
        plinth: add(match painted {
            Some(t) => textured(t, Vec3::new(0.42, 0.46, 0.44), 2.0),
            None => textured(stucco, Vec3::new(0.3, 0.34, 0.32), 3.0),
        }
        .clearcoat(0.4, 0.3)
        .with_finish(grime(0.25, 0.9, Vec3::new(0.05, 0.05, 0.045), 0.85))
        .with_finish(FinishLayer {
            threshold: 0.72,
            softness: 0.04,
            color: Some(Vec3::new(0.24, 0.23, 0.21)),
            roughness: Some(0.9),
            ..FinishLayer::new(Mask::Noise, 0.05)
        })),
        concrete: add(textured(concrete, Vec3::splat(0.85), 1.5)
            .with_finish(grime(0.3, 0.6, Vec3::new(0.12, 0.11, 0.1), 0.85))
            .with_finish(damp(0.8, 0.6))),
        curb: add(textured(concrete, Vec3::new(0.55, 0.55, 0.57), 1.5).clearcoat(0.25, 0.35).with_finish(grime(
            0.15,
            0.8,
            Vec3::new(0.06, 0.055, 0.05),
            0.85,
        ))),
        curb_paint: add(textured(concrete, Vec3::new(0.55, 0.55, 0.57), 1.5)
            .clearcoat(0.25, 0.35)
            .with_finish(FinishLayer {
                threshold: 0.45,
                softness: 0.03,
                color: Some(Vec3::new(0.55, 0.4, 0.06)),
                roughness: Some(0.55),
                ..FinishLayer::new(Mask::Noise, 0.05)
            })
            .with_finish(grime(0.12, 0.85, Vec3::new(0.06, 0.055, 0.05), 0.85))),
        paver: add(textured(slabs.0, slabs.1, slabs.2).clearcoat(0.3, 0.35).with_finish(grime(
            0.25,
            0.8,
            Vec3::new(0.07, 0.065, 0.06),
            0.85,
        ))),
        paver_dark: add(textured(slabs.0, slabs.1 * 0.6, slabs.2).clearcoat(0.3, 0.3).with_finish(grime(
            0.2,
            0.7,
            Vec3::new(0.05, 0.05, 0.05),
            0.85,
        ))),
        joint_dirt: add(Material::plastic(Vec3::new(0.05, 0.04, 0.03), 0.9).with_finish(damp(0.1, 0.8))),
        asphalt: add(asphalt_mat(Vec3::new(0.55, 0.57, 0.6))),
        patch: add(asphalt_mat(Vec3::new(0.45, 0.45, 0.47))),
        road: add(asphalt_mat(Vec3::new(0.58, 0.6, 0.63))),
        dry: [0.35f32, 0.6, 0.85].map(|a| {
            add(Material {
                alpha: a,
                alpha_mode: AlphaMode::Blend,
                normal_scale: 1.5,
                ..textured(aggregate, Vec3::new(1.15, 1.12, 1.1), 0.9)
            })
        }),
        rut: add(Material { alpha: 0.55, alpha_mode: AlphaMode::Blend, ..Material::plastic(Vec3::splat(0.02), 0.12).clearcoat(0.8, 0.05) }),
        gutter_grime: add(Material { alpha: 0.75, alpha_mode: AlphaMode::Blend, ..Material::plastic(Vec3::new(0.025, 0.02, 0.015), 0.3) }),
        water: add(Material {
            ior: 1.333,
            normal_texture: Some(ripples),
            ..Material::plastic(Vec3::splat(0.42), 0.012).base_texture(asphalt.0[0]).uv_scale(Vec2::splat(1.0 / asphalt.1))
        }),
        paint_line: add(wet(Material::plastic(Vec3::new(0.7, 0.68, 0.62), 0.6), 0.1).with_finish(grime(
            0.3,
            0.8,
            Vec3::new(0.1, 0.1, 0.1),
            0.85,
        ))),
        steel: add(textured(steel_t, Vec3::ONE, 1.0).clearcoat(0.5, 0.2)),
        galvanized: add(textured(galv_t, Vec3::ONE, 1.0).with_finish(grime(0.2, 0.6, Vec3::new(0.1, 0.1, 0.09), 0.85))),
        aluminum: add(Material::metal(Vec3::new(0.75, 0.77, 0.8), 0.32)),
        glass: add(Material { ior: 1.52, ..Material::plastic(Vec3::splat(0.006), 0.02) }.worn(0.0, 0.2, 0.0)),
        frames: frame_t.map(|t| add(textured(t, Vec3::ONE, 1.0).with_finish(grime(0.1, 0.5, Vec3::new(0.15, 0.13, 0.1), 0.85)))),
        curtains: [
            add(Material::diffuse(Vec3::new(0.12, 0.03, 0.03))),
            add(Material::diffuse(Vec3::new(0.25, 0.22, 0.18))),
            add(Material::diffuse(Vec3::new(0.04, 0.06, 0.1))),
        ],
        blinds: add(Material::plastic(Vec3::new(0.7, 0.66, 0.58), 0.6)),
        plywood: add(textured(wood, Vec3::new(0.8, 0.7, 0.6), 1.2)),
        bars: add(Material::plastic(Vec3::splat(0.02), 0.45).with_finish(rust(0.08, 0.9))),
        sign_paint: sign_t.map(|t| add(textured(t, Vec3::ONE, 1.0).clearcoat(0.6, 0.1))),
        neon_pink: add(neon(Vec3::new(1.0, 0.1, 0.42))),
        neon_cyan: add(neon(Vec3::new(0.08, 0.75, 1.0))),
        neon_amber: add(neon(Vec3::new(1.0, 0.42, 0.05))),
        electrode: add(Material::plastic(Vec3::splat(0.01), 0.4)),
        standoff: add(Material::plastic(Vec3::splat(0.5), 0.25)),
        lightbox: add(Material::emissive(Vec3::new(0.85, 0.95, 1.0), 5.0)),
        lightbox_dim: add(Material::emissive(Vec3::new(0.7, 0.9, 0.72), 1.4)),
        lightbox_ink: add(Material::plastic(Vec3::new(0.25, 0.02, 0.02), 0.3)),
        cable: add(Material::plastic(Vec3::splat(0.012), 0.35)),
        porcelain: add(Material::plastic(Vec3::new(0.7, 0.68, 0.6), 0.15)),
        doors: door_t.map(|t| add(textured(t, Vec3::ONE, 1.0).worn(0.4, 0.0, 0.0).with_finish(grime(0.15, 0.6, Vec3::splat(0.05), 0.85)))),
        dumpster: add(textured(dumpster, Vec3::ONE, 1.0).clearcoat(0.4, 0.25)),
        lid: add(textured(plastic_t, Vec3::new(0.017, 0.019, 0.02), 0.5).clearcoat(0.3, 0.1)),
        rubber: add(textured(rubber_t, Vec3::ONE, 0.3)),
        bag_black: add(textured(film_t, Vec3::splat(0.012), 1.2).clearcoat(0.5, 0.08)),
        bag_gray: add(textured(film_t, Vec3::new(0.05, 0.055, 0.06), 1.2).clearcoat(0.4, 0.08)),
        bag_blue: add(textured(film_t, Vec3::new(0.015, 0.025, 0.05), 1.2).clearcoat(0.3, 0.1)),
        wood: add(textured(wood, Vec3::new(0.5, 0.49, 0.47), 1.0)
            .with_finish(grime(0.12, 0.8, Vec3::new(0.1, 0.085, 0.07), 0.85))
            .with_finish(damp(0.3, 0.5))),
        ac: add(textured(ac_t, Vec3::ONE, 1.0).with_finish(grime(0.12, 0.8, Vec3::new(0.2, 0.17, 0.12), 0.85))),
        vent: add(Material::plastic(Vec3::splat(0.03), 0.8)),
        iron: add(textured(iron_t, Vec3::ONE, 0.6).clearcoat(0.6, 0.15)),
        lamp_housing: add(textured(housing_t, Vec3::ONE, 1.0)),
        shutter: add(textured(galv_t, Vec3::splat(0.85), 1.0)
            .with_finish(grime(0.3, 0.8, Vec3::new(0.1, 0.09, 0.08), 0.85))
            .with_finish(rust(0.15, 0.5))),
        bike_paint: add(Material::plastic(Vec3::new(0.02, 0.16, 0.18), 0.3).clearcoat(1.0, 0.05).worn(0.5, 0.0, 0.0)),
        chrome: add(Material::metal(Vec3::splat(0.85), 0.1)),
        leather: add(Material::plastic(Vec3::new(0.12, 0.05, 0.02), 0.45).clearcoat(0.4, 0.1)),
        chain: add(Material::metal(Vec3::new(0.3, 0.2, 0.15), 0.6).with_finish(rust(0.02, 0.9))),
        cardboard: add(textured(card_t, Vec3::ONE, 0.6).with_finish(damp(0.2, 0.6))),
        wrappers: [
            add(Material::plastic(Vec3::new(0.8, 0.6, 0.05), 0.2).clearcoat(1.0, 0.05)),
            add(Material::metal(Vec3::new(0.8, 0.8, 0.85), 0.15)),
            add(Material::plastic(Vec3::new(0.6, 0.05, 0.1), 0.25).clearcoat(1.0, 0.05)),
        ],
        paper: add(Material::plastic(Vec3::new(0.36, 0.34, 0.3), 0.85).with_finish(damp(0.1, 0.8)).with_finish(grime(
            0.05,
            0.9,
            Vec3::new(0.12, 0.1, 0.08),
            0.85,
        ))),
        butt_filter: add(Material::diffuse(Vec3::new(0.7, 0.4, 0.15))),
        bottle: add(Material::plastic(Vec3::new(0.02, 0.08, 0.03), 0.05).clearcoat(1.0, 0.02)),
        streaks: add(base_texture_alpha(streaks)),
        posters: add(Material {
            alpha_mode: AlphaMode::Mask(0.5),
            ..Material::plastic(Vec3::ONE, 0.6).base_texture(posters).with_finish(damp(0.3, 0.6))
        }),
        graffiti: add(Material { alpha_mode: AlphaMode::Blend, ..Material::plastic(Vec3::splat(0.6), 0.55).base_texture(graffiti) }),
        crate_plastic: [
            add(textured(plastic_t, Vec3::new(0.025, 0.12, 0.42), 0.5)),
            add(textured(plastic_t, Vec3::new(0.6, 0.06, 0.04), 0.5)),
        ],
        cone: add(textured(plastic_t, Vec3::new(1.0, 0.25, 0.02), 0.5).with_finish(grime(0.06, 0.8, Vec3::new(0.1, 0.08, 0.06), 0.85))),
        marks: add(Material {
            alpha_mode: AlphaMode::Blend,
            ..Material::plastic(Vec3::ONE, 0.12).base_texture(marks).clearcoat(0.8, 0.05)
        }),
        wallbase: add(Material {
            alpha_mode: AlphaMode::Blend,
            ..Material::plastic(Vec3::ONE, 0.8).base_texture(wallbase).with_finish(damp(0.3, 0.7))
        }),
        gum: add(Material::plastic(Vec3::new(0.2, 0.19, 0.18), 0.6)),
        terracotta: add(Material::plastic(Vec3::new(0.38, 0.15, 0.08), 0.8).with_finish(grime(
            0.05,
            0.8,
            Vec3::new(0.15, 0.13, 0.1),
            0.85,
        ))),
        plant: add(Material::plastic(Vec3::new(0.05, 0.14, 0.04), 0.5)),
        dead_plant: add(Material::plastic(Vec3::new(0.18, 0.12, 0.06), 0.8)),
        bucket: add(textured(plastic_t, Vec3::splat(0.5), 0.5)),
        chair_seat: add(Material::plastic(Vec3::new(0.1, 0.18, 0.12), 0.5)),
        laundry: [Vec3::new(0.6, 0.6, 0.62), Vec3::new(0.5, 0.1, 0.08), Vec3::new(0.12, 0.2, 0.4)].map(|c| add(Material::diffuse(c))),
        rust_streaks: add(Material { base_color: Vec3::new(14.0, 5.0, 1.5), ..base_texture_alpha(streaks) }),
        stickers: add(Material { alpha_mode: AlphaMode::Mask(0.5), ..Material::plastic(Vec3::ONE, 0.35).base_texture(stickers) }),
        bloom: add(Material { alpha_mode: AlphaMode::Blend, ..Material::plastic(Vec3::ONE, 0.9).base_texture(stickers) }),
        can: add(Material::metal(Vec3::ONE, 0.28).base_texture(can_t).worn(0.5, 0.0, 0.0)),
        product: [Vec3::new(0.5, 0.15, 0.1), Vec3::new(0.15, 0.3, 0.55), Vec3::new(0.6, 0.55, 0.2), Vec3::new(0.25, 0.45, 0.2)]
            .map(|c| add(Material::plastic(c, 0.5))),
        shop_light: add(Material::emissive(Vec3::new(1.0, 0.92, 0.8), 7.0)),
        shop_glass: add(Material { roughness: 0.02, ..Material::glass(1.5).thin() }),
        drum: add(textured(steel_t, Vec3::new(3.0, 1.0, 0.8), 1.0).with_finish(rust(0.1, 0.9))),
        cable_lock: add(Material::plastic(Vec3::new(0.25, 0.02, 0.02), 0.4)),
        labels: add(Material { alpha_mode: AlphaMode::Blend, ..Material::plastic(Vec3::ONE, 0.6).base_texture(labels) }),
        bag_white: add(textured(film_t, Vec3::new(0.6, 0.6, 0.56), 1.2).clearcoat(0.4, 0.1).with_finish(grime(
            0.08,
            0.7,
            Vec3::new(0.2, 0.18, 0.14),
            0.85,
        ))),
        carton: add(Material::plastic(Vec3::new(0.55, 0.52, 0.45), 0.7).with_finish(grime(0.04, 0.8, Vec3::new(0.3, 0.12, 0.05), 0.85))),
        wood_wet: add(textured(wood, Vec3::new(0.26, 0.24, 0.22), 1.0).clearcoat(0.5, 0.2)),
        cup: add(Material::plastic(Vec3::new(0.45, 0.43, 0.38), 0.7)
            .with_finish(grime(0.03, 0.9, Vec3::new(0.15, 0.12, 0.08), 0.85))
            .with_finish(damp(0.05, 0.8))),
        leaves: add(Material {
            alpha_mode: AlphaMode::Mask(0.5),
            ..Material::plastic(Vec3::ONE, 0.5).base_texture(leaves).clearcoat(0.7, 0.1)
        }),
        room_walls: [Vec3::new(0.36, 0.32, 0.26), Vec3::new(0.26, 0.3, 0.26), Vec3::new(0.32, 0.26, 0.28)]
            .map(|c| add(Material::diffuse(c))),
        room_floor: add(Material::plastic(Vec3::new(0.15, 0.09, 0.05), 0.4)),
        room_furniture: add(Material::plastic(Vec3::new(0.05, 0.045, 0.04), 0.6)),
        wallpack: add(Material::emissive(Vec3::new(1.0, 0.55, 0.22), 18.0)),
        pebbles: add(Material::plastic(Vec3::new(0.3, 0.29, 0.27), 0.5).clearcoat(0.6, 0.1).with_finish(grime(
            0.01,
            0.8,
            Vec3::new(0.12, 0.1, 0.08),
            0.85,
        ))),
        glass_shards: [
            add(Material { ior: 1.5, ..Material::plastic(Vec3::new(0.01, 0.05, 0.015), 0.03) }),
            add(Material { ior: 1.5, ..Material::plastic(Vec3::new(0.06, 0.025, 0.005), 0.03) }),
        ],
    })
}

const PUDDLES: [(f32, f32, f32, f32, f32); 11] = [
    (0.2, -0.7, 1.05, 2.6, 0.034),
    (0.6, -9.8, 0.55, 1.3, 0.026),
    (-1.05, -12.6, 0.5, 0.9, 0.03),
    (-0.3, -17.5, 0.8, 2.2, 0.027),
    (0.35, -22.4, 0.65, 1.1, 0.025),
    (-1.5, -4.6, 0.32, 0.55, 0.03),
    (-0.6, 5.0, 0.9, 1.5, 0.03),
    (-1.0, 0.9, 0.35, 0.5, 0.026),
    (-0.9, -14.8, 0.25, 0.4, 0.024),
    (0.95, -15.6, 0.3, 0.7, 0.024),
    (-0.2, -24.3, 1.2, 0.6, 0.026),
];

const PATCHES: [(f32, f32, f32, f32); 3] = [(-1.4, -11.2, -0.1, -9.6), (0.1, -20.6, 1.2, -18.4), (-2.0, 0.6, -0.8, 2.4)];

fn ground_height(x: f32, z: f32) -> f32 {
    let p = Vec2::new(x, z);
    let mut h = 0.012 + 0.013 * (x - DRAIN_X).abs();
    h += 0.008 * (fbm2(p * 0.6, 3, 11) - 0.5) + 0.0025 * (fbm2(p * 5.0, 2, 12) - 0.5);
    for &(cx, cz, rx, rz, depth) in &PUDDLES {
        let q = (p - Vec2::new(cx, cz)) / Vec2::new(rx, rz);
        let r2 = q.length_squared() + 0.7 * (fbm2(p * 1.8 + Vec2::splat(cx * 3.1), 3, 13) - 0.5);
        let f = (1.0 - r2).clamp(0.0, 1.0);
        h -= depth * f * f * (3.0 - 2.0 * f);
    }
    h -= 0.02 * smooth(0.6, 0.78, fbm2(p * 0.5, 4, 14));
    for rx in [-0.95, 0.45] {
        h -= 0.004 * (-((x - rx) / 0.18).powi(2)).exp() * fbm2(Vec2::new(z * 0.3, rx), 2, 15);
    }
    let g = Vec2::new((x - GRATE.x).abs() - GRATE_HALF.x, (z - GRATE.y).abs() - GRATE_HALF.y);
    if g.x < 0.0 && g.y < 0.0 {
        return -0.25;
    }
    let dist = g.max(Vec2::ZERO).length();
    h -= 0.03 * (1.0 - dist / 0.7).max(0.0).powi(2);
    for &(x0, z0, x1, z1) in &PATCHES {
        if x > x0 && x < x1 && z > z0 && z < z1 {
            h += 0.004;
        }
    }
    let dp = p.distance(POTHOLE) * (1.0 + 0.35 * (fbm2(p * 9.0, 3, 16) - 0.5));
    h -= 0.04 * smooth(0.32, 0.24, dp);
    let dm = p.distance(MANHOLE);
    h += (MANHOLE_Y - 0.004 - h) * smooth(0.5, 0.41, dm);
    let t = ((Z_MOUTH - z) / (Z_MOUTH - Z_ROAD)).clamp(0.0, 1.0);
    h + (ROAD_Y - h) * t * t
}

fn ground(scene: &mut Scene, b: &mut Batch, m: &Mats) -> rrender::Result<()> {
    let (o, d, cells) = ground_grid();
    let size = d * Vec2::new(cells[0] as f32, cells[1] as f32);
    let (x0, z0) = (o.x, o.y);
    let center = Vec3::new(o.x + size.x * 0.5, 0.0, o.y + size.y * 0.5);
    let field = mesh::heightfield(size, cells, |x, z| ground_height(x + center.x, z + center.z));
    let id = scene.add_mesh(field)?;
    place(scene, id, m.asphalt, at(center), "alley asphalt");

    for (k, &(px0, pz0, px1, pz1)) in PATCHES.iter().enumerate() {
        let c = Vec3::new((px0 + px1) * 0.5, 0.0, (pz0 + pz1) * 0.5);
        let s = Vec2::new(px1 - px0, pz1 - pz0);
        let f = mesh::heightfield(s, [(s.x / 0.03) as u32, (s.y / 0.03) as u32], |x, z| ground_height(x + c.x, z + c.z) + 0.0015);
        let id = scene.add_mesh(f)?;
        place(scene, id, m.patch, at(c), &format!("asphalt patch {k}"));
    }

    let mut water = Mesh::default();
    let step = 0.05;
    let (nx, nz) = ((size.x / step) as i32, (size.y / step) as i32);
    for j in 0..nz {
        for i in 0..nx {
            let (ax, az) = (x0 + i as f32 * step, z0 + j as f32 * step);
            let mid = Vec2::new(ax + step * 0.5, az + step * 0.5);
            let inner = (mid - GRATE).abs() - GRATE_HALF - Vec2::splat(0.03);
            if (inner.x < 0.0 && inner.y < 0.0) || mid.distance(MANHOLE) < 0.42 {
                continue;
            }
            let lowest = [(0.0, 0.0), (step, 0.0), (0.0, step), (step, step), (step * 0.5, step * 0.5)]
                .iter()
                .map(|&(dx, dz)| ground_height(ax + dx, az + dz))
                .fold(f32::INFINITY, f32::min);
            if lowest >= WATER_Y {
                continue;
            }
            let c = [
                Vec3::new(ax, WATER_Y, az),
                Vec3::new(ax + step, WATER_Y, az),
                Vec3::new(ax + step, WATER_Y, az + step),
                Vec3::new(ax, WATER_Y, az + step),
            ];
            let uv = c.map(|p| Vec2::new(p.x - center.x, p.z - center.z));
            quad(&mut water, c, Vec3::Y, uv);
        }
    }
    put(scene, water, m.water, "puddles")?;
    asphalt_overlays(b, m);
    manhole(b, m);

    let mut road = Mesh::default();
    let c = [
        Vec3::new(-16.0, ROAD_Y, Z_ROAD_FAR),
        Vec3::new(16.0, ROAD_Y, Z_ROAD_FAR),
        Vec3::new(16.0, ROAD_Y, Z_ROAD),
        Vec3::new(-16.0, ROAD_Y, Z_ROAD),
    ];
    quad(&mut road, c, Vec3::Y, c.map(|p| Vec2::new(p.x, p.z)));
    put(scene, road, m.road, "cross street asphalt")?;
    let lines = b.get("road markings", m.paint_line);
    let mut z = Z_ROAD - 0.35;
    while z > Z_ROAD_FAR + 0.3 {
        lines.add(&cube(Vec3::new(-1.6, ROAD_Y, z - 0.45), Vec3::new(1.4, ROAD_Y + 0.0015, z)), I);
        z -= 0.9;
    }
    let mid = (Z_ROAD + Z_ROAD_FAR) * 0.5;
    let mut x = -15.0;
    while x < 15.0 {
        if !(-2.5..2.5).contains(&x) {
            lines.add(&cube(Vec3::new(x, ROAD_Y, mid - 0.06), Vec3::new(x + 1.5, ROAD_Y + 0.0015, mid + 0.06)), I);
        }
        x += 3.0;
    }
    Ok(())
}

fn ground_grid() -> (Vec2, Vec2, [u32; 2]) {
    let (x0, x1, z0, z1) = (-WALL_X - 0.02, CURB_X + 0.02, Z_ROAD, Z_BACK);
    let size = Vec2::new(x1 - x0, z1 - z0);
    let cells = [(size.x / 0.03) as u32, (size.y / 0.03) as u32];
    (Vec2::new(x0, z0), size / Vec2::new(cells[0] as f32, cells[1] as f32), cells)
}

fn drape(inside: impl Fn(f32, f32) -> bool, lift: f32) -> Mesh {
    let (o, d, cells) = ground_grid();
    let center = o + d * Vec2::new(cells[0] as f32, cells[1] as f32) * 0.5;
    let mut m = Mesh::default();
    for j in 0..cells[1] {
        for i in 0..cells[0] {
            let (xa, za) = (o.x + i as f32 * d.x, o.y + j as f32 * d.y);
            if !inside(xa + 0.5 * d.x, za + 0.5 * d.y) {
                continue;
            }
            let p = |x: f32, z: f32| Vec3::new(x, ground_height(x, z) + lift, z);
            let c = [p(xa, za), p(xa, za + d.y), p(xa + d.x, za + d.y), p(xa + d.x, za)];
            let n = (c[1] - c[0]).cross(c[3] - c[0]).normalize_or(Vec3::Y);
            let n = if n.y < 0.0 { -n } else { n };
            quad(&mut m, c, n, c.map(|q| Vec2::new(q.x - center.x, q.z - center.y)));
        }
    }
    m
}

fn asphalt_overlays(b: &mut Batch, m: &Mats) {
    let edge = |z: f32, seed: u32, amp: f32| amp * (fbm2(Vec2::new(z * 0.35, seed as f32), 3, seed) - 0.5);
    for (k, &mat) in m.dry.iter().enumerate() {
        let (a, bb) = (0.75 - 0.22 * k as f32, 0.75 - 0.22 * (k + 1) as f32);
        let left = drape(
            |x, z| {
                let w = x + WALL_X;
                let e = edge(z, 300 + k as u32, 0.5);
                w < a + e && w >= bb + e
            },
            0.0015 + 0.0003 * k as f32,
        );
        b.raw(&format!("dry asphalt left {k}"), mat).add(&left, I);
        let right = drape(
            |x, z| {
                let w = CURB_X - x;
                let e = edge(z, 310 + k as u32, 0.35);
                w < 0.45 * a + e && w >= 0.45 * bb + e && w > 0.14
            },
            0.0015 + 0.0003 * k as f32,
        );
        b.raw(&format!("dry asphalt right {k}"), mat).add(&right, I);
    }
    for (k, rx) in [-0.95f32, 0.45].into_iter().enumerate() {
        let rut = drape(move |x, z| (x - rx).abs() < 0.13 + 0.03 * fbm2(Vec2::new(z * 0.5, rx), 2, 330) && z > Z_MOUTH, 0.0025);
        b.raw(&format!("polished wheel rut {k}"), m.rut).add(&rut, I);
    }
    let gutter = drape(|x, z| CURB_X - x < 0.11 + 0.05 * fbm2(Vec2::new(z * 0.8, 3.0), 2, 320) && z > Z_MOUTH, 0.0022);
    b.raw("curb gutter grime", m.gutter_grime).add(&gutter, I);
}

fn manhole(b: &mut Batch, m: &Mats) {
    let c = Vec3::new(MANHOLE.x, MANHOLE_Y, MANHOLE.y);
    let iron = b.get("utility cover", m.iron);
    iron.lathe(
        &[
            Vec2::new(0.3, 0.004),
            Vec2::new(0.4, 0.004),
            Vec2::new(0.4, 0.008),
            Vec2::new(0.4, -0.03),
            Vec2::new(0.3, -0.03),
            Vec2::new(0.3, 0.004),
        ],
        48,
        at(c),
    );
    iron.add(&Mesh::cylinder(0.295, 0.03, 48), at(c + Vec3::Y * (0.006 - 0.015)));
    for r in [0.12f32, 0.22] {
        let ring: Vec<Vec3> = mesh::circle(r, 40).iter().map(|q| c + Vec3::new(q.x, 0.0065, q.y)).collect();
        iron.tube(&ring, 0.005, 6, true);
    }
    for k in 0..12 {
        let a = Vec2::from_angle(TAU * k as f32 / 12.0);
        iron.tube(&[c + Vec3::new(a.x * 0.03, 0.0065, a.y * 0.03), c + Vec3::new(a.x * 0.27, 0.0065, a.y * 0.27)], 0.0045, 4, false);
    }
    for dx in [-0.05f32, 0.05] {
        iron.add(&cube(c + Vec3::new(dx - 0.015, -0.01, -0.01), c + Vec3::new(dx + 0.015, 0.005, 0.01)), I);
    }
}

fn pebble(seed: u32, size: f32) -> Mesh {
    let mut m = Mesh::uv_sphere(1.0, 8, 5);
    for p in &mut m.positions {
        let n = noise2(Vec2::new(p.x * 2.0 + p.z, p.y * 2.0), seed);
        *p *= size * (0.75 + 0.5 * n);
        p.y *= 0.6;
    }
    weld(&mut m);
    m.compute_normals();
    m
}

fn shard(seed: u32, size: f32) -> Mesh {
    let mut rng = rng(seed);
    let n = 3 + (rng.f() * 2.0) as usize;
    let outline: Vec<Vec2> =
        (0..n).map(|k| Vec2::from_angle(TAU * k as f32 / n as f32 + rng.range(-0.4, 0.4)) * size * rng.range(0.5, 1.0)).collect();
    mesh::extrude(&outline, 0.0025)
}

fn paving(b: &mut Batch, m: &Mats, name: &str, x: [f32; 2], z: [f32; 2], slab: f32, seed: u32) {
    b.get(&format!("{name} joints"), m.joint_dirt).add(&cube(Vec3::new(x[0], -0.2, z[0]), Vec3::new(x[1], CURB_H - 0.014, z[1])), I);
    let (nx, nz) = (((x[1] - x[0]) / slab).round().max(1.0) as i32, ((z[1] - z[0]) / slab).round().max(1.0) as i32);
    let (sx, sz) = ((x[1] - x[0]) / nx as f32, (z[1] - z[0]) / nz as f32);
    for i in 0..nx {
        for j in 0..nz {
            let h = |k: u32| hash(i, j, seed + k);
            let gap = 0.015 + 0.005 * h(3);
            let kind = h(4);
            let mut y = CURB_H - 0.03 + 0.012 * (h(0) - 0.5);
            let mut tilt = Vec2::new(0.012 * (h(1) - 0.5), 0.012 * (h(2) - 0.5));
            if kind > 0.965 {
                y -= 0.017;
                tilt *= 4.0;
            }
            let rot = Quat::from_rotation_x(tilt.x) * Quat::from_rotation_z(tilt.y);
            let c = Vec3::new(x[0] + (i as f32 + 0.5) * sx, y, z[0] + (j as f32 + 0.5) * sz);
            let mat = if kind < 0.1 { m.paver_dark } else { m.paver };
            let (hx, hz) = ((sx - gap) * 0.5, (sz - gap) * 0.5);
            let pb = b.get(name, mat);
            let slab_xf = |dy: f32| Affine3A::from_rotation_translation(rot, c + Vec3::Y * (dy - 0.03));
            let v = Vec2::new;
            if (0.9..0.965).contains(&kind) {
                let (t1, t2) = (hz * (h(5) - 0.5), hz * (h(6) - 0.5));
                let (m1, m2) = (v(-hx * 0.3, t1 * 0.6 + 0.02), v(hx * 0.35, t2 * 0.5 - 0.015));
                let g = 0.003;
                let a = [v(-hx, -hz), v(hx, -hz), v(hx, t2 - g), m2 - v(0.0, g), m1 - v(0.0, g), v(-hx, t1 - g)];
                let bb = [v(-hx, t1 + g), m1 + v(0.0, g), m2 + v(0.0, g), v(hx, t2 + g), v(hx, hz), v(-hx, hz)];
                pb.add(&mesh::extrude(&a, 0.06), slab_xf(0.0));
                pb.add(&mesh::extrude(&bb, 0.06), slab_xf(-0.006) * Affine3A::from_rotation_x(0.012));
            } else if (0.86..0.9).contains(&kind) {
                let o = [
                    v(-hx, -hz),
                    v(hx - 0.13, -hz),
                    v(hx - 0.06, -hz + 0.04),
                    v(hx - 0.03, -hz + 0.1),
                    v(hx, -hz + 0.14),
                    v(hx, hz),
                    v(-hx, hz),
                ];
                pb.add(&mesh::extrude(&o, 0.06), slab_xf(0.0));
            } else {
                pb.rounded_box(Vec3::new(2.0 * hx, 0.06, 2.0 * hz), 0.006, 2, slab_xf(0.03));
            }
        }
    }
}

fn curb(b: &mut Batch, m: &Mats, name: &str, from: Vec3, to: Vec3, width: f32, seed: u32) {
    let len = from.distance(to);
    let n = (len / 1.0).round().max(1.0) as i32;
    let dir = (to - from) / len;
    let across = dir.cross(Vec3::Y);
    let piece = len / n as f32;
    let cb = b.get(name, if name.ends_with("painted") { m.curb_paint } else { m.curb });
    for i in 0..n {
        let h = |k: u32| hash(i, k as i32, seed);
        let c = from + dir * piece * (i as f32 + 0.5);
        let center = Vec3::new(c.x, CURB_H + 0.005 - 0.13 + 0.016 * (h(0) - 0.5), c.z);
        let rot = Quat::from_rotation_y(0.024 * (h(1) - 0.5)) * Quat::from_axis_angle(dir, 0.02 * (h(2) - 0.5));
        let frame = Affine3A::from_mat3_translation(Mat3::from_quat(rot) * Mat3::from_cols(dir, Vec3::Y, across), center);
        let l = piece - 0.006 - 0.004 * h(3);
        if h(9) > 0.93 {
            for (a, bb, dy, tilt) in [(-l * 0.5, -0.03, 0.0, 0.0), (0.0, l * 0.5, 0.012, 0.03)] {
                let xf = frame * at(Vec3::new((a + bb) * 0.5, -dy, 0.0)) * Affine3A::from_rotation_x(tilt);
                cb.rounded_box(Vec3::new(bb - a, 0.26, width), 0.012, 2, xf);
            }
        } else if h(4) < 0.35 {
            let c0 = -l * 0.5 + l * (0.2 + 0.4 * h(5));
            let c1 = c0 + 0.07 + 0.12 * h(6);
            for (a, bb, dy, dw) in [(-l * 0.5, c0, 0.0, 0.0), (c0, c1, 0.018 + 0.015 * h(7), 0.03), (c1, l * 0.5, 0.0, 0.0)] {
                if bb - a < 0.01 {
                    continue;
                }
                let size = Vec3::new(bb - a, 0.26 - dy, width - dw);
                cb.rounded_box(size, 0.012, 2, frame * at(Vec3::new((a + bb) * 0.5, -dy * 0.5, dw * 0.5 * (h(8) - 0.5).signum())));
            }
        } else {
            cb.rounded_box(Vec3::new(l, 0.26, width), 0.015, 2, frame);
        }
    }
}

fn sidewalks(b: &mut Batch, m: &Mats) {
    paving(b, m, "alley sidewalk", [WALK_X, WALL_X], [Z_MOUTH, Z_BACK], 0.6, 101);
    let cx = (CURB_X + WALK_X) * 0.5;
    curb(b, m, "alley curb", Vec3::new(cx, 0.0, Z_ROAD), Vec3::new(cx, 0.0, -12.0), WALK_X - CURB_X, 102);
    curb(b, m, "alley curb painted", Vec3::new(cx, 0.0, -12.0), Vec3::new(cx, 0.0, 0.0), WALK_X - CURB_X, 112);
    curb(b, m, "alley curb near end", Vec3::new(cx, 0.0, 0.0), Vec3::new(cx, 0.0, Z_BACK), WALK_X - CURB_X, 122);
    paving(b, m, "corner sidewalk right", [WALK_X, 16.0], [Z_ROAD + 0.15, Z_MOUTH], 0.9, 103);
    paving(b, m, "corner sidewalk left", [-16.0, -WALL_X - 0.15], [Z_ROAD + 0.15, Z_MOUTH + 0.3], 0.9, 104);
    curb(b, m, "corner curb right", Vec3::new(WALK_X, 0.0, Z_ROAD + 0.075), Vec3::new(16.0, 0.0, Z_ROAD + 0.075), 0.15, 105);
    curb(b, m, "corner curb left", Vec3::new(-16.0, 0.0, Z_ROAD + 0.075), Vec3::new(-WALL_X - 0.15, 0.0, Z_ROAD + 0.075), 0.15, 106);
    curb(
        b,
        m,
        "corner curb left return",
        Vec3::new(-WALL_X - 0.075, 0.0, Z_ROAD + 0.15),
        Vec3::new(-WALL_X - 0.075, 0.0, Z_MOUTH + 0.3),
        0.15,
        107,
    );
    paving(b, m, "far sidewalk", [-16.0, 16.0], [Z_FAR_FACADE, Z_ROAD_FAR - 0.15], 0.9, 108);
    curb(b, m, "far curb", Vec3::new(-16.0, 0.0, Z_ROAD_FAR - 0.075), Vec3::new(16.0, 0.0, Z_ROAD_FAR - 0.075), 0.15, 109);
}

fn drain_grate(b: &mut Batch, m: &Mats) {
    let iron = b.get("drain grate", m.iron);
    let (c, hi) = (GRATE, GRATE_HALF);
    let (y0, y1) = (WATER_Y - 0.05, WATER_Y + 0.009);
    let frame = 0.05;
    iron.add(&cube(Vec3::new(c.x - hi.x - frame, y0, c.y - hi.y - frame), Vec3::new(c.x + hi.x + frame, y1, c.y - hi.y)), I);
    iron.add(&cube(Vec3::new(c.x - hi.x - frame, y0, c.y + hi.y), Vec3::new(c.x + hi.x + frame, y1, c.y + hi.y + frame)), I);
    iron.add(&cube(Vec3::new(c.x - hi.x - frame, y0, c.y - hi.y), Vec3::new(c.x - hi.x, y1, c.y + hi.y)), I);
    iron.add(&cube(Vec3::new(c.x + hi.x, y0, c.y - hi.y), Vec3::new(c.x + hi.x + frame, y1, c.y + hi.y)), I);
    let mut z = c.y - hi.y + 0.035;
    while z < c.y + hi.y - 0.02 {
        iron.add(&cube(Vec3::new(c.x - hi.x, y0 + 0.01, z - 0.009), Vec3::new(c.x + hi.x, y1 - 0.003, z + 0.009)), I);
        z += 0.045;
    }
    for dx in [-0.08, 0.08] {
        iron.add(&cube(Vec3::new(c.x + dx - 0.01, y0 + 0.01, c.y - hi.y), Vec3::new(c.x + dx + 0.01, y1 - 0.004, c.y + hi.y)), I);
    }
}

#[derive(Clone, Copy)]
struct Wall {
    origin: Vec3,
    along: Vec3,
    out: Vec3,
}

impl Wall {
    fn p(&self, s: f32, y: f32, d: f32) -> Vec3 {
        self.origin + self.along * s + Vec3::Y * y + self.out * d
    }

    fn cube(&self, s: [f32; 2], y: [f32; 2], d: [f32; 2]) -> Mesh {
        cube(self.p(s[0], y[0], d[0]), self.p(s[1], y[1], d[1]))
    }

    fn tilted(&self, size: Vec3, at: Vec3, rot: Quat) -> (Mesh, Affine3A) {
        let world_size = (self.along * size.x + Vec3::Y * size.y + self.out * size.z).abs();
        (Mesh::cuboid(world_size), Affine3A::from_rotation_translation(rot, self.p(at.x, at.y, at.z)))
    }
}

#[derive(Clone, Copy)]
enum Kind {
    Dark { curtain: Option<usize>, frame: usize },
    Blinds { color: Vec3, strength: f32, raised: f32, frame: usize },
    Curtains { color: Vec3, strength: f32, cloth: Vec3, frame: usize },
    Boarded,
    Barred,
    Door { paint: usize, ajar: f32 },
    Shutter,
    Shop { color: Vec3, strength: f32 },
}

#[derive(Clone, Copy)]
struct Opening {
    s: [f32; 2],
    y: [f32; 2],
    kind: Kind,
}

struct Facade {
    name: &'static str,
    wall: Wall,
    s: [f32; 2],
    height: f32,
    ground: f32,
    material: MaterialId,
    brick: bool,
    openings: Vec<Opening>,
}

const WARM: Vec3 = Vec3::new(1.0, 0.62, 0.32);
const WARM2: Vec3 = Vec3::new(1.0, 0.78, 0.52);
const COOL: Vec3 = Vec3::new(0.55, 0.72, 1.0);

fn windows(cols: &[f32], floors: std::ops::RangeInclusive<u32>, seed: u32, special: &[(u32, f32, Kind)]) -> Vec<Opening> {
    let mut out = Vec::new();
    for f in floors {
        for (ci, &s) in cols.iter().enumerate() {
            let h = |k: u32| hash(ci as i32, f as i32, seed + k);
            let w = 0.95 + 0.12 * h(1);
            let tall = 1.45 + 0.15 * h(2);
            let sc = s + 0.06 * (h(3) - 0.5);
            let y0 = STORY * f as f32 + 0.88 + 0.05 * (h(4) - 0.5);
            let kind = special.iter().find(|(sf, ss, _)| *sf == f && (*ss - s).abs() < 0.01).map(|t| t.2).unwrap_or_else(|| {
                let r = h(5);
                Kind::Dark { curtain: if r < 0.5 { Some((h(6) * 3.0) as usize % 3) } else { None }, frame: (h(7) * 4.0) as usize % 4 }
            });
            out.push(Opening { s: [sc - w * 0.5, sc + w * 0.5], y: [y0, y0 + tall], kind });
        }
    }
    out
}

fn facades(m: &Mats) -> Vec<Facade> {
    let left = Wall { origin: Vec3::new(-WALL_X, 0.0, 0.0), along: Vec3::Z, out: Vec3::X };
    let right = Wall { origin: Vec3::new(WALL_X, 0.0, 0.0), along: Vec3::Z, out: Vec3::NEG_X };
    let far = Wall { origin: Vec3::new(0.0, 0.0, Z_FAR_FACADE), along: Vec3::X, out: Vec3::Z };
    let back = Wall { origin: Vec3::new(0.0, 0.0, Z_BACK), along: Vec3::X, out: Vec3::NEG_Z };
    let dark = |frame| Kind::Dark { curtain: None, frame };
    let door = |s: f32, ground: f32, paint| Opening {
        s: [s - 0.47, s + 0.47],
        y: [ground + 0.15, ground + 2.3],
        kind: Kind::Door { paint, ajar: 0.0 },
    };

    let mut l1 = windows(
        &[9.6, 7.2, 4.8, 2.4, 0.0, -2.4, -4.8, -7.2],
        1..=3,
        11,
        &[
            (1, -7.2, Kind::Blinds { color: WARM, strength: 2.6, raised: 0.25, frame: 1 }),
            (2, -2.4, Kind::Curtains { color: WARM2, strength: 2.2, cloth: Vec3::new(1.0, 0.35, 0.25), frame: 1 }),
            (3, 0.0, Kind::Blinds { color: COOL, strength: 1.4, raised: 0.0, frame: 1 }),
            (2, -7.2, Kind::Boarded),
            (3, -4.8, dark(3)),
        ],
    );
    l1.push(door(1.7, 0.03, 0));
    l1.push(Opening { s: [-1.2, -0.4], y: [1.4, 2.2], kind: Kind::Barred });
    l1.push(Opening { s: [-5.4, -4.6], y: [1.4, 2.2], kind: Kind::Barred });

    let mut l2 = windows(
        &[-10.8, -13.4, -16.0, -18.6, -22.2, -24.2],
        1..=2,
        12,
        &[
            (2, -16.0, Kind::Blinds { color: COOL, strength: 1.6, raised: 0.0, frame: 2 }),
            (1, -22.2, Kind::Curtains { color: WARM, strength: 2.4, cloth: Vec3::new(1.0, 0.75, 0.4), frame: 2 }),
            (1, -13.4, Kind::Blinds { color: WARM2, strength: 2.0, raised: 0.4, frame: 2 }),
            (2, -10.8, Kind::Boarded),
        ],
    );
    l2.push(door(-11.7, 0.03, 1));
    l2.push(Opening { s: [-19.5, -18.0], y: [1.3, 2.3], kind: Kind::Barred });

    let mut r1 = windows(
        &[9.0, 6.4, 3.8, 1.2, -1.4, -4.6, -7.4, -10.2],
        1..=4,
        13,
        &[
            (2, -7.4, Kind::Curtains { color: WARM, strength: 2.6, cloth: Vec3::new(1.0, 0.55, 0.3), frame: 0 }),
            (4, 1.2, Kind::Blinds { color: WARM2, strength: 2.2, raised: 0.0, frame: 0 }),
            (1, -10.2, Kind::Blinds { color: COOL, strength: 1.5, raised: 0.3, frame: 0 }),
            (3, -4.6, Kind::Curtains { color: WARM2, strength: 1.8, cloth: Vec3::new(0.5, 0.8, 1.0), frame: 0 }),
            (1, -1.4, Kind::Boarded),
        ],
    );
    r1.push(door(4.5, CURB_H, 2));
    r1.push(Opening { s: [-6.5, -5.6], y: [CURB_H + 1.35, CURB_H + 2.15], kind: Kind::Barred });

    let mut r2 = windows(
        &[-13.4, -16.4, -19.0, -21.6, -24.0],
        1..=2,
        14,
        &[
            (1, -19.0, Kind::Curtains { color: WARM, strength: 2.4, cloth: Vec3::new(1.0, 0.3, 0.3), frame: 0 }),
            (2, -13.4, Kind::Blinds { color: WARM2, strength: 2.0, raised: 0.2, frame: 0 }),
        ],
    );
    r2.push(Opening { kind: Kind::Door { paint: 0, ajar: 0.55 }, ..door(-15.15, CURB_H, 0) });
    r2.push(Opening { s: [-22.6, -20.2], y: [CURB_H + 0.02, CURB_H + 2.5], kind: Kind::Shutter });

    let mut x = windows(
        &[-6.0, -3.6, -1.2, 1.2, 3.6, 6.0],
        1..=3,
        15,
        &[
            (1, 1.2, Kind::Curtains { color: WARM, strength: 2.6, cloth: Vec3::new(1.0, 0.6, 0.35), frame: 0 }),
            (2, -3.6, Kind::Blinds { color: WARM2, strength: 2.0, raised: 0.0, frame: 0 }),
            (3, 3.6, Kind::Curtains { color: WARM2, strength: 2.0, cloth: Vec3::new(0.9, 0.9, 1.0), frame: 0 }),
            (1, -6.0, Kind::Blinds { color: COOL, strength: 1.4, raised: 0.0, frame: 0 }),
            (2, 1.2, Kind::Blinds { color: WARM2, strength: 1.8, raised: 0.6, frame: 3 }),
            (3, -1.2, Kind::Blinds { color: COOL, strength: 1.6, raised: 0.15, frame: 0 }),
            (2, 6.0, Kind::Curtains { color: WARM, strength: 2.2, cloth: Vec3::new(0.6, 1.0, 0.5), frame: 2 }),
            (3, -6.0, Kind::Blinds { color: Vec3::new(1.0, 0.9, 0.75), strength: 1.6, raised: 0.45, frame: 1 }),
        ],
    );
    for o in x.iter_mut().filter(|o| (o.s[0] + o.s[1] + 12.0).abs() < 0.2 && o.y[0] > 2.0 * STORY && o.y[0] < 3.0 * STORY) {
        *o = Opening { s: [-6.0 - 0.85, -6.0 + 0.85], y: [o.y[0] + 0.15, o.y[1] - 0.1], kind: Kind::Dark { curtain: Some(1), frame: 2 } };
    }
    x.push(Opening { s: [-1.0, 2.8], y: [CURB_H + 0.5, CURB_H + 2.7], kind: Kind::Shop { color: WARM2, strength: 0.25 } });
    x.push(door(-1.75, CURB_H, 1));
    x.push(Opening { s: [4.0, 6.6], y: [CURB_H + 0.02, CURB_H + 2.6], kind: Kind::Shutter });

    let back_open = vec![
        Opening { s: [-1.3, 1.3], y: [0.03, 2.8], kind: Kind::Shutter },
        Opening { s: [-0.5, 0.5], y: [4.2, 5.6], kind: dark(0) },
        Opening { s: [-0.5, 0.5], y: [7.5, 8.9], kind: dark(0) },
    ];

    vec![
        Facade {
            name: "building L1",
            wall: left,
            s: [-9.0, Z_BACK],
            height: 14.3,
            ground: 0.03,
            material: m.brick_red,
            brick: true,
            openings: l1,
        },
        Facade {
            name: "building L2",
            wall: left,
            s: [Z_MOUTH, -9.0],
            height: 11.0,
            ground: 0.03,
            material: m.plaster,
            brick: false,
            openings: l2,
        },
        Facade {
            name: "building R1",
            wall: right,
            s: [-12.0, Z_BACK],
            height: 17.4,
            ground: CURB_H,
            material: m.brick_brown,
            brick: true,
            openings: r1,
        },
        Facade {
            name: "building R2",
            wall: right,
            s: [Z_MOUTH, -12.0],
            height: 10.6,
            ground: CURB_H,
            material: m.stucco,
            brick: false,
            openings: r2,
        },
        Facade {
            name: "building across the street",
            wall: far,
            s: [-16.0, 16.0],
            height: 13.5,
            ground: CURB_H,
            material: m.brick_far,
            brick: true,
            openings: x,
        },
        Facade {
            name: "building closing the alley",
            wall: back,
            s: [-WALL_X, WALL_X],
            height: 10.0,
            ground: 0.03,
            material: m.brick_brown,
            brick: true,
            openings: back_open,
        },
    ]
}

fn facade(scene: &mut Scene, b: &mut Batch, m: &Mats, f: &Facade) {
    let (w, n) = (f.wall, f.name);
    let y_lo = -0.3;
    let holes: Vec<[f32; 4]> = f.openings.iter().map(|o| [o.s[0], o.y[0], o.s[1], o.y[1]]).collect();
    let mut face = Mesh::default();
    let z4 = [Vec2::ZERO; 4];
    for r in cut_rects([f.s[0], y_lo, f.s[1], f.height], &holes) {
        quad(&mut face, [w.p(r[0], r[1], 0.0), w.p(r[2], r[1], 0.0), w.p(r[2], r[3], 0.0), w.p(r[0], r[3], 0.0)], w.out, z4);
    }
    for o in &f.openings {
        let ([s0, s1], [y0, y1]) = (o.s, o.y);
        quad(&mut face, [w.p(s0, y0, 0.0), w.p(s0, y1, 0.0), w.p(s0, y1, -REVEAL), w.p(s0, y0, -REVEAL)], w.along, z4);
        quad(&mut face, [w.p(s1, y0, 0.0), w.p(s1, y1, 0.0), w.p(s1, y1, -REVEAL), w.p(s1, y0, -REVEAL)], -w.along, z4);
        quad(&mut face, [w.p(s0, y1, 0.0), w.p(s1, y1, 0.0), w.p(s1, y1, -REVEAL), w.p(s0, y1, -REVEAL)], Vec3::NEG_Y, z4);
        quad(&mut face, [w.p(s0, y0, 0.0), w.p(s1, y0, 0.0), w.p(s1, y0, -REVEAL), w.p(s0, y0, -REVEAL)], Vec3::Y, z4);
    }
    for (s, nrm) in [(f.s[0], -w.along), (f.s[1], w.along)] {
        quad(&mut face, [w.p(s, y_lo, 0.0), w.p(s, f.height, 0.0), w.p(s, f.height, -REVEAL), w.p(s, y_lo, -REVEAL)], nrm, z4);
    }
    let lit = |k: &Kind| {
        matches!(k, Kind::Blinds { .. } | Kind::Curtains { .. } | Kind::Shop { .. }) || matches!(k, Kind::Door { ajar, .. } if *ajar > 0.0)
    };
    let lit_holes: Vec<[f32; 4]> = f.openings.iter().filter(|o| lit(&o.kind)).map(|o| [o.s[0], o.y[0], o.s[1], o.y[1]]).collect();
    for r in cut_rects([f.s[0], y_lo, f.s[1], f.height], &lit_holes) {
        quad(
            &mut face,
            [w.p(r[0], r[1], -REVEAL), w.p(r[2], r[1], -REVEAL), w.p(r[2], r[3], -REVEAL), w.p(r[0], r[3], -REVEAL)],
            w.out,
            z4,
        );
    }
    for (s, nrm) in [(f.s[0], -w.along), (f.s[1], w.along)] {
        quad(&mut face, [w.p(s, y_lo, -REVEAL), w.p(s, f.height, -REVEAL), w.p(s, f.height, -ROOM_D), w.p(s, y_lo, -ROOM_D)], nrm, z4);
    }
    quad(
        &mut face,
        [w.p(f.s[0], f.height, -0.4), w.p(f.s[1], f.height, -0.4), w.p(f.s[1], f.height, -ROOM_D), w.p(f.s[0], f.height, -ROOM_D)],
        Vec3::Y,
        z4,
    );
    let walls = b.get(&format!("{n} facade"), f.material);
    walls.add(&face, I);
    walls.add(&w.cube(f.s, [y_lo, f.height], [-ROOM_D, -9.0]), I);

    let stone = b.get(&format!("{n} stone trim"), m.concrete);
    stone.add(&w.cube(f.s, [f.height, f.height + 0.1], [-0.5, 0.05]), I);
    if f.brick {
        stone.add(&w.cube(f.s, [f.height - 0.5, f.height - 0.32], [0.0, 0.09]), I);
        let mut k = 1;
        while STORY * k as f32 + 0.1 < f.height - 0.6 {
            let y = STORY * k as f32;
            stone.add(&w.cube(f.s, [y - 0.07, y + 0.07], [0.0, 0.035]), I);
            k += 1;
        }
    }
    let mut doors: Vec<[f32; 2]> = f.openings.iter().filter(|o| matches!(o.kind, Kind::Door { .. } | Kind::Shutter)).map(|o| o.s).collect();
    doors.sort_by(|a, b| a[0].total_cmp(&b[0]));
    let mut s = f.s[0];
    let plinth = b.get(&format!("{n} plinth"), m.plinth);
    for d in doors.iter().chain([&[f.s[1], f.s[1]]]) {
        if d[0] > s + 0.01 {
            plinth.add(&w.cube([s, d[0]], [y_lo, f.ground + 0.45], [0.0, 0.025]), I);
        }
        s = s.max(d[1]);
    }
    for (i, o) in f.openings.iter().enumerate() {
        opening(scene, b, m, f, o, i);
    }
}

fn opening(scene: &mut Scene, b: &mut Batch, m: &Mats, f: &Facade, o: &Opening, i: usize) {
    let (w, n) = (f.wall, f.name);
    let ([s0, s1], [y0, y1]) = (o.s, o.y);
    let (sm, ym) = (0.5 * (s0 + s1), 0.5 * (y0 + y1));
    let width = s1 - s0;
    let stone = b.get(&format!("{n} stone trim"), m.concrete);
    stone.add(&w.cube([s0 - 0.08, s1 + 0.08], [y1, y1 + 0.18], [0.0, 0.018]), I);
    let is_window = !matches!(o.kind, Kind::Door { .. } | Kind::Shutter | Kind::Shop { .. });
    if is_window {
        stone.add(&w.cube([s0 - 0.06, s1 + 0.06], [y0 - 0.07, y0 + 0.005], [-0.15, 0.06]), I);
    }
    let frame_mat = match o.kind {
        Kind::Dark { frame, .. } | Kind::Blinds { frame, .. } | Kind::Curtains { frame, .. } => m.frames[frame],
        _ => m.frames[3],
    };
    let sash = |b: &mut Batch| {
        let fr = b.get(&format!("{n} window frames"), frame_mat);
        let dd = [-0.17, -0.11];
        fr.add(&w.cube([s0, s0 + 0.06], [y0, y1], dd), I);
        fr.add(&w.cube([s1 - 0.06, s1], [y0, y1], dd), I);
        fr.add(&w.cube([s0 + 0.06, s1 - 0.06], [y1 - 0.06, y1], dd), I);
        fr.add(&w.cube([s0 + 0.06, s1 - 0.06], [y0, y0 + 0.07], dd), I);
        fr.add(&w.cube([s0 + 0.06, s1 - 0.06], [ym - 0.03, ym + 0.03], [-0.16, -0.1]), I);
    };
    let glass = |b: &mut Batch, d: f32| {
        let mut g = Mesh::default();
        quad(&mut g, [w.p(s0, y0, d), w.p(s1, y0, d), w.p(s1, y1, d), w.p(s0, y1, d)], w.out, [Vec2::ZERO; 4]);
        b.get(&format!("{n} glass"), m.glass).add(&g, I);
    };
    let backdrop = |scene: &mut Scene, b: &mut Batch, color: Vec3, strength: f32| {
        room(scene, b, m, f, o, i, color, strength * 0.5, color == COOL, false);
    };
    let slats = |b: &mut Batch, from: f32, to: f32, angle: f32, d: f32| {
        let bl = b.get(&format!("{n} blinds"), m.blinds);
        let mut y = from;
        let mut k = 0;
        while y < to {
            let wob = 0.25 * (hash(i as i32, k, 5) - 0.5);
            let (mesh, xf) =
                w.tilted(Vec3::new(width - 0.13, 0.0025, 0.036), Vec3::new(sm, y, d), Quat::from_axis_angle(w.along, angle + wob));
            bl.add(&mesh, xf);
            y += 0.042;
            k += 1;
        }
        bl.add(&w.cube([s0 + 0.07, s1 - 0.07], [from - 0.03, from - 0.01], [d - 0.02, d + 0.02]), I);
    };
    match o.kind {
        Kind::Dark { curtain, .. } => {
            sash(b);
            glass(b, -0.14);
            if let Some(c) = curtain {
                let mut g = Mesh::default();
                let cut = s0 + width * (0.3 + 0.5 * hash(i as i32, 3, 9));
                quad(&mut g, [w.p(s0, y0, -0.22), w.p(cut, y0, -0.22), w.p(cut, y1, -0.22), w.p(s0, y1, -0.22)], w.out, [Vec2::ZERO; 4]);
                b.get(&format!("{n} curtains"), m.curtains[c]).add(&g, I);
            }
        }
        Kind::Blinds { color, strength, raised, .. } => {
            sash(b);
            backdrop(scene, b, color, strength);
            let top = y1 - 0.08 - (y1 - y0 - 0.15) * raised;
            slats(b, y0 + 0.09, top, 0.55, -0.2);
        }
        Kind::Curtains { color, strength, cloth, .. } => {
            sash(b);
            backdrop(scene, b, color, strength);
            let e = scene.add_material(Material::emissive(cloth * color, strength * 0.22));
            let cb = b.get(&format!("{n} curtain {i}"), e);
            for (a, bb) in [(s0 + 0.04, s0 + 0.04 + width * 0.36), (s1 - 0.04 - width * 0.28, s1 - 0.04)] {
                let cols = ((bb - a) / 0.015) as u32;
                let mut pos = Vec::new();
                for row in 0..2 {
                    for c in 0..=cols {
                        let s = a + (bb - a) * c as f32 / cols as f32;
                        let fold = 0.022 * (s * TAU / 0.11).sin() * (1.0 + 0.4 * row as f32);
                        pos.push(w.p(s, if row == 0 { y0 + 0.08 } else { y1 - 0.07 }, -0.19 + fold));
                    }
                }
                let k = cols + 1;
                let idx = (0..cols).flat_map(|c| [c, c + 1, k + c + 1, c, k + c + 1, k + c]).collect();
                cb.add(&Mesh::new(pos, idx), I);
            }
            b.get(&format!("{n} window frames"), frame_mat).tube(
                &[w.p(s0 + 0.03, y1 - 0.07, -0.19), w.p(s1 - 0.03, y1 - 0.07, -0.19)],
                0.008,
                8,
                false,
            );
        }
        Kind::Boarded => {
            sash(b);
            glass(b, -0.14);
            let pw = b.get(&format!("{n} plywood"), m.plywood);
            let rot = Quat::from_axis_angle(w.out, 0.02 * (hash(i as i32, 1, 3) - 0.5));
            let (mesh, xf) = w.tilted(Vec3::new(width + 0.1, y1 - y0 + 0.08, 0.018), Vec3::new(sm, ym, 0.012), rot);
            pw.add(&mesh, xf);
        }
        Kind::Barred => {
            sash(b);
            glass(b, -0.14);
            let bars = b.get(&format!("{n} window bars"), m.bars);
            let mut s = s0 + 0.08;
            while s < s1 - 0.05 {
                bars.tube(&[w.p(s, y0 - 0.02, 0.05), w.p(s, y1 + 0.03, 0.05)], 0.008, 6, false);
                s += 0.12;
            }
            for y in [y0 + 0.1, y1 - 0.1] {
                bars.add(&w.cube([s0 - 0.06, s1 + 0.06], [y - 0.015, y + 0.015], [0.03, 0.065]), I);
            }
        }
        Kind::Door { paint, ajar } => {
            let mat = m.doors[paint];
            let hinge = w.p(s0 + 0.04, 0.0, -0.1);
            let swing = at(hinge) * Affine3A::from_quat(Quat::from_axis_angle(w.along.cross(w.out).normalize(), ajar)) * at(-hinge);
            let leaf = b.get(&format!("{n} door {i}"), mat);
            leaf.add(&w.cube([s0 + 0.04, s1 - 0.04], [y0, y1 - 0.04], [-0.15, -0.1]), swing);
            if ajar > 0.0 {
                room(scene, b, m, f, o, i, WARM, 1.1, false, true);
                scene.add_light(Light::Point { position: w.p(0.5 * (s0 + s1), y1 + 0.1, -1.0), color: WARM, intensity: 1.2, radius: 0.04 });
            }
            let fr = b.get(&format!("{n} door frames"), m.frames[3]);
            fr.add(&w.cube([s0, s0 + 0.04], [y0, y1], [-0.17, -0.07]), I);
            fr.add(&w.cube([s1 - 0.04, s1], [y0, y1], [-0.17, -0.07]), I);
            fr.add(&w.cube([s0, s1], [y1 - 0.04, y1], [-0.17, -0.07]), I);
            let al = b.get(&format!("{n} door hardware"), m.aluminum);
            let handle =
                fillet3(&[w.p(s1 - 0.12, y0 + 1.0, -0.1), w.p(s1 - 0.12, y0 + 1.0, -0.045), w.p(s1 - 0.26, y0 + 1.0, -0.045)], false, 0.02);
            al.add(&mesh::tube(&handle, 0.01, 8, false), swing);
            al.add(&w.cube([s0 + 0.07, s1 - 0.07], [y0 + 0.02, y0 + 0.28], [-0.1, -0.095]), swing);
            let step = b.get(&format!("{n} stone trim"), m.concrete);
            step.add(&w.cube([s0 - 0.15, s1 + 0.15], [f.ground - 0.1, y0], [0.0, 0.32]), I);
        }
        Kind::Shutter => {
            let sh = b.get(&format!("{n} roller shutter {i}"), m.shutter);
            let mut y = y0;
            let mut k = 0;
            while y < y1 - 0.01 {
                let dent = 0.006 * (hash(i as i32, k, 21) - 0.5);
                sh.add(&w.cube([s0 + 0.02, s1 - 0.02], [y, y + 0.07], [-0.13 + dent, -0.11 + dent]), I);
                sh.add(&w.cube([s0 + 0.02, s1 - 0.02], [y + 0.07, y + 0.08], [-0.14, -0.13]), I);
                y += 0.08;
                k += 1;
            }
            sh.add(&w.cube([s0 - 0.1, s1 + 0.1], [y1, y1 + 0.35], [0.0, 0.3]), I);
            for s in [s0, s1 - 0.06] {
                sh.add(&w.cube([s, s + 0.06], [y0, y1], [-0.15, -0.05]), I);
            }
            sh.add(&w.cube([sm - 0.12, sm + 0.12], [y0 + 0.02, y0 + 0.06], [-0.11, -0.08]), I);
        }
        Kind::Shop { color, strength } => {
            let fr = b.get(&format!("{n} shop front"), m.frames[1]);
            let dd = [-0.14, -0.06];
            fr.add(&w.cube([s0, s0 + 0.08], [y0, y1], dd), I);
            fr.add(&w.cube([s1 - 0.08, s1], [y0, y1], dd), I);
            fr.add(&w.cube([s0, s1], [y1 - 0.08, y1], dd), I);
            fr.add(&w.cube([s0, s1], [y0, y0 + 0.1], dd), I);
            fr.add(&w.cube([sm - 0.03, sm + 0.03], [y0, y1], dd), I);
            room(scene, b, m, f, o, i, color, strength, false, false);
            slats(b, y1 - 0.45, y1 - 0.1, 0.4, -0.18);
            let mut g = Mesh::default();
            quad(&mut g, [w.p(s0, y0, -0.115), w.p(s1, y0, -0.115), w.p(s1, y1, -0.115), w.p(s0, y1, -0.115)], w.out, [Vec2::ZERO; 4]);
            b.get(&format!("{n} shop window"), m.shop_glass).add(&g, I);
            let (fy, cy) = (y0 - 0.48, y1 + 0.4);
            for d in [-0.65f32, -1.45] {
                b.get(&format!("{n} shop lights"), m.shop_light)
                    .add(&w.cube([s0 + 0.3, s1 - 0.3], [cy - 0.04, cy - 0.01], [d - 0.04, d + 0.04]), I);
            }
            for (u, d0) in [(0u32, -1.62f32), (1, -0.95)] {
                let (sa, sb) = (s0 + 0.12, s1 - 0.12);
                let shelf = b.get(&format!("{n} shop shelving"), m.room_furniture);
                for s in [sa, 0.5 * (sa + sb), sb] {
                    shelf.add(&w.cube([s - 0.02, s + 0.02], [fy, fy + 1.75], [d0 - 0.32, d0]), I);
                }
                for lv in 0..4 {
                    let y = fy + 0.12 + lv as f32 * 0.42;
                    b.get(&format!("{n} shop shelving"), m.room_furniture).add(&w.cube([sa, sb], [y, y + 0.025], [d0 - 0.32, d0]), I);
                    let mut s = sa + 0.03;
                    let mut j = 0;
                    while s < sb - 0.08 {
                        let h = |q: u32| hash((s * 97.0) as i32, (lv * 7 + u) as i32 + j, 300 + q);
                        let (wd, ht, dp) = (0.05 + 0.12 * h(0), 0.08 + 0.24 * h(1), 0.12 + 0.15 * h(2));
                        let mat = m.product[(h(3) * 4.0) as usize % 4];
                        b.get(&format!("{n} shop goods"), mat)
                            .add(&w.cube([s, (s + wd).min(sb - 0.02)], [y + 0.025, y + 0.025 + ht], [d0 - 0.03 - dp, d0 - 0.03]), I);
                        s += wd + 0.01 + 0.04 * h(4);
                        j += 1;
                    }
                }
            }
            let strokes = text("OPEN", Vec2::new(sm + 0.25, y0 + 0.9), Vec2::new(0.16, 0.22), Vec2::new(0.22, 0.0), m.neon_pink);
            let face = Face { center: w.p(0.0, 0.0, -0.1), right: w.along, normal: w.out };
            neon_face(b, m, &format!("{n} shop sign"), &face, &strokes, 0.004);
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn room(scene: &mut Scene, b: &mut Batch, m: &Mats, f: &Facade, o: &Opening, i: usize, color: Vec3, strength: f32, tv: bool, door: bool) {
    let (w, n) = (f.wall, f.name);
    let ([s0, s1], [y0, y1]) = (o.s, o.y);
    let h = |k: u32| hash(i as i32, k as i32, 61 + n.len() as u32);
    let depth = if door { 1.8 } else { 1.5 + 0.5 * h(0) };
    let (ra, rb) = ((s0 - 0.45).max(f.s[0] + 0.05), (s1 + 0.45).min(f.s[1] - 0.05));
    let shop = matches!(o.kind, Kind::Shop { .. });
    let (fy, cy) = (
        if door {
            y0
        } else if shop {
            y0 - 0.48
        } else {
            y0 - 0.9
        },
        y1 + 0.4,
    );
    let (d0, d1) = (-REVEAL, -REVEAL - depth);
    let z4 = [Vec2::ZERO; 4];
    let mut walls = Mesh::default();
    quad(&mut walls, [w.p(ra, fy, d1), w.p(rb, fy, d1), w.p(rb, cy, d1), w.p(ra, cy, d1)], w.out, z4);
    quad(&mut walls, [w.p(ra, cy, d0), w.p(rb, cy, d0), w.p(rb, cy, d1), w.p(ra, cy, d1)], Vec3::NEG_Y, z4);
    quad(&mut walls, [w.p(ra, fy, d0), w.p(ra, cy, d0), w.p(ra, cy, d1), w.p(ra, fy, d1)], w.along, z4);
    quad(&mut walls, [w.p(rb, fy, d0), w.p(rb, cy, d0), w.p(rb, cy, d1), w.p(rb, fy, d1)], -w.along, z4);
    for r in cut_rects([ra, fy, rb, cy], &[[s0, y0, s1, y1]]) {
        quad(&mut walls, [w.p(r[0], r[1], d0), w.p(r[2], r[1], d0), w.p(r[2], r[3], d0), w.p(r[0], r[3], d0)], -w.out, z4);
    }
    let mut floor = Mesh::default();
    quad(&mut floor, [w.p(ra, fy, d0), w.p(rb, fy, d0), w.p(rb, fy, d1), w.p(ra, fy, d1)], Vec3::Y, z4);
    b.get(&format!("{n} room walls"), m.room_walls[(h(1) * 3.0) as usize % 3]).add(&walls, I);
    b.get(&format!("{n} room floors"), m.room_floor).add(&floor, I);

    let back = scene.add_material(Material::emissive(color, if tv { strength * 0.35 } else { strength }));
    let mut g = Mesh::default();
    let inset = 0.002;
    quad(
        &mut g,
        [w.p(ra + 0.01, fy, d1 + inset), w.p(rb - 0.01, fy, d1 + inset), w.p(rb - 0.01, cy, d1 + inset), w.p(ra + 0.01, cy, d1 + inset)],
        w.out,
        z4,
    );
    b.get(&format!("{n} lit room {i}"), back).add(&g, I);
    let sm = 0.5 * (s0 + s1);
    let dm = d0 - depth * 0.55;
    if tv {
        let screen = scene.add_material(Material::emissive(Vec3::new(0.45, 0.65, 1.0), 4.0));
        let fu = b.get(&format!("{n} room furniture"), m.room_furniture);
        fu.add(&w.cube([sm - 0.5, sm + 0.5], [fy, fy + 0.5], [d1 + 0.01, d1 + 0.45]), I);
        fu.add(&w.cube([sm - 0.36, sm + 0.36], [fy + 0.5, fy + 0.95], [d1 + 0.1, d1 + 0.16]), I);
        b.get(&format!("{n} tv {i}"), screen).add(&w.cube([sm - 0.33, sm + 0.33], [fy + 0.53, fy + 0.92], [d1 + 0.16, d1 + 0.165]), I);
    } else {
        let lamp = scene.add_material(Material::emissive(color, strength * 5.0));
        b.get(&format!("{n} ceiling lamp {i}"), lamp).rounded_box(Vec3::new(0.3, 0.04, 0.3), 0.015, 2, at(w.p(sm, cy - 0.03, dm)));
    }
    let fu = b.get(&format!("{n} room furniture"), m.room_furniture);
    let side = if h(2) < 0.5 { ra + 0.05 } else { rb - 0.85 };
    if door {
        fu.add(&w.cube([ra + 0.05, ra + 0.5], [fy, fy + 1.9], [d1 + 0.02, d1 + 0.5]), I);
        for k in 0..4 {
            let y = fy + 0.4 + k as f32 * 0.4;
            fu.add(&w.cube([rb - 0.45, rb - 0.05], [y, y + 0.03], [d1 + 0.05, d1 + 0.4]), I);
        }
        return;
    }
    if h(3) < 0.6 {
        fu.add(&w.cube([side, side + 0.8], [fy, fy + 1.7 + 0.3 * h(4)], [d1 + 0.02, d1 + 0.36]), I);
    }
    let c0 = ra + 0.2 + (rb - ra - 1.6) * h(5);
    fu.add(&w.cube([c0, c0 + 1.2], [fy, fy + 0.45 + 0.4 * h(6)], [d1 + 0.05, d1 + 0.6]), I);
    if h(7) < 0.4 {
        let p = w.p(rb - 0.3, fy, d0 - 0.4);
        fu.lathe(&[Vec2::new(0.0, 0.0), Vec2::new(0.12, 0.0), Vec2::new(0.15, 0.3), Vec2::new(0.0, 0.3)], 12, at(p));
        for k in 0..7 {
            let a = Vec2::from_angle(k as f32 * 2.4);
            fu.tube(&[p + Vec3::Y * 0.28, p + Vec3::new(a.x * 0.3, 0.7 + 0.3 * hash(k, i as i32, 7), a.y * 0.3)], 0.01, 4, false);
        }
    }
}

struct Stroke {
    pts: Vec<Vec2>,
    closed: bool,
    mat: MaterialId,
}

fn text(s: &str, origin: Vec2, size: Vec2, step: Vec2, mat: MaterialId) -> Vec<Stroke> {
    let mut out = Vec::new();
    let mut cursor = 0.0;
    for c in s.chars() {
        let narrow = c == 'I' && step.x != 0.0;
        let o = origin + step * cursor - if narrow { Vec2::new(size.x * 0.3, 0.0) } else { Vec2::ZERO };
        cursor += 1.0;
        for Line { pts, closed, round } in lettering::glyph(c) {
            let p: Vec<Vec2> = pts.iter().map(|q| o + *q * size).collect();
            out.push(Stroke { pts: fillet(&p, closed, (round * size.x).max(0.015)), closed, mat });
        }
    }
    out
}

fn abstract_glyph(seed: u32, origin: Vec2, size: f32, mat: MaterialId) -> Vec<Stroke> {
    let mut rng = rng(seed * 131);
    let mut out = Vec::new();
    for _ in 0..2 + (rng.f() * 2.0) as usize {
        let mut q = (rng.range(0.0, 2.99) as i32, rng.range(0.0, 2.99) as i32);
        let mut pts = vec![q];
        for _ in 0..2 + (rng.f() * 2.0) as usize {
            let d = [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, 1)][(rng.f() * 5.99) as usize];
            let n = ((q.0 + d.0).clamp(0, 2), (q.1 + d.1).clamp(0, 2));
            if !pts.contains(&n) {
                pts.push(n);
                q = n;
            }
        }
        if pts.len() > 1 {
            let p: Vec<Vec2> = pts.iter().map(|&(x, y)| origin + Vec2::new(x as f32, y as f32) * (size * 0.5)).collect();
            out.push(Stroke { pts: fillet(&p, false, 0.03), closed: false, mat });
        }
    }
    out
}

struct Face {
    center: Vec3,
    right: Vec3,
    normal: Vec3,
}

fn neon_face(b: &mut Batch, m: &Mats, name: &str, face: &Face, strokes: &[Stroke], lift: f32) {
    const R: f32 = 0.0075;
    let to3 = |q: Vec2, l: f32| face.center + face.right * q.x + Vec3::Y * q.y + face.normal * l;
    for s in strokes {
        let path: Vec<Vec3> = s.pts.iter().map(|&q| to3(q, lift)).collect();
        b.get(&format!("{name} neon"), s.mat).add(&mesh::tube(&path, R, 8, s.closed), I);
        let ends: Vec<Vec2> = if s.closed { vec![s.pts[0]] } else { vec![s.pts[0], *s.pts.last().expect("stroke points")] };
        let el = b.get(&format!("{name} electrodes"), m.electrode);
        for e in ends {
            el.tube(&[to3(e, lift), to3(e, 0.0)], R * 1.35, 8, false);
            el.add(&Mesh::uv_sphere(R * 1.35, 10, 5), at(to3(e, lift)));
        }
        if lift > 0.02 {
            let so = b.get(&format!("{name} standoffs"), m.standoff);
            let mut acc = 0.12;
            for w in s.pts.windows(2) {
                let len = w[0].distance(w[1]);
                let mut t = acc;
                while t < len {
                    let q = w[0].lerp(w[1], t / len);
                    so.tube(&[to3(q, 0.0), to3(q, lift - R)], 0.004, 6, false);
                    t += 0.28;
                }
                acc = t - len;
            }
        }
    }
}

fn sign_mounts(b: &mut Batch, m: &Mats, name: &str, side: f32, z: f32, y: [f32; 2], x_span: [f32; 2]) {
    let out = -side;
    let wall_x = side * WALL_X;
    let st = b.get(&format!("{name} brackets"), m.steel);
    let far = x_span[1] - out * 0.06;
    st.add(&cube(Vec3::new(wall_x, y[1], z - 0.02), Vec3::new(far, y[1] + 0.05, z + 0.02)), I);
    st.add(&cube(Vec3::new(wall_x, y[0] - 0.05, z - 0.02), Vec3::new(x_span[0] + out * 0.12, y[0], z + 0.02)), I);
    st.tube(&[Vec3::new(wall_x + out * 0.01, y[1] + 0.6, z), Vec3::new(far - out * 0.04, y[1] + 0.05, z)], 0.012, 8, false);
    for yy in [y[1] + 0.03, y[1] + 0.6, y[0] - 0.03] {
        st.add(&cube(Vec3::new(wall_x, yy - 0.09, z - 0.07), Vec3::new(wall_x + out * 0.012, yy + 0.09, z + 0.07)), I);
    }
    let co = b.get(&format!("{name} conduit"), m.galvanized);
    let zc = z + 0.05;
    let path = [
        Vec3::new(x_span[0], y[0] + 0.25, zc),
        Vec3::new(wall_x + out * 0.035, y[0] + 0.25, zc),
        Vec3::new(wall_x + out * 0.035, y[1] + 1.1, zc),
        Vec3::new(wall_x + out * 0.035, y[1] + 1.1, zc + 0.6),
    ];
    co.tube(&fillet3(&path, false, 0.08), 0.012, 8, false);
    co.add(&cube(Vec3::new(wall_x, y[1] + 1.0, zc + 0.55), Vec3::new(wall_x + out * 0.09, y[1] + 1.22, zc + 0.75)), I);
}

#[allow(clippy::too_many_arguments)]
fn blade_sign(b: &mut Batch, m: &Mats, name: &str, side: f32, z: f32, y0: f32, size: Vec2, paint: MaterialId, strokes: &[Stroke]) {
    let out = -side;
    let gap = 0.14;
    let x_in = side * WALL_X + out * gap;
    let cx = x_in + out * size.x * 0.5;
    let c = Vec3::new(cx, y0 + size.y * 0.5, z);
    let t = 0.2;
    b.get(&format!("{name} box"), paint).rounded_box(Vec3::new(size.x, size.y, t), 0.025, 3, at(c));
    let rim = b.get(&format!("{name} trim"), m.aluminum);
    let (hx, hy) = (size.x * 0.5, size.y * 0.5);
    for zf in [1.0f32, -1.0] {
        let zc = z + zf * (t * 0.5 + 0.006);
        for (lo, hi) in [
            (Vec2::new(-hx, hy - 0.03), Vec2::new(hx, hy)),
            (Vec2::new(-hx, -hy), Vec2::new(hx, -hy + 0.03)),
            (Vec2::new(-hx, -hy + 0.03), Vec2::new(-hx + 0.03, hy - 0.03)),
            (Vec2::new(hx - 0.03, -hy + 0.03), Vec2::new(hx, hy - 0.03)),
        ] {
            rim.add(&cube(Vec3::new(cx + lo.x, c.y + lo.y, zc - 0.006), Vec3::new(cx + hi.x, c.y + hi.y, zc + 0.006)), I);
        }
    }
    let front = Face { center: Vec3::new(cx, c.y, z + t * 0.5), right: Vec3::X, normal: Vec3::Z };
    let back = Face { center: Vec3::new(cx, c.y, z - t * 0.5), right: Vec3::NEG_X, normal: Vec3::NEG_Z };
    neon_face(b, m, name, &front, strokes, 0.035);
    neon_face(b, m, name, &back, strokes, 0.035);
    sign_mounts(b, m, name, side, z, [y0, y0 + size.y], [x_in, x_in + out * size.x]);
}

fn signs(b: &mut Batch, m: &Mats) {
    let (w, h) = (0.72, 3.1);
    let mut s = Vec::new();
    for (k, c) in "HOTEL".chars().enumerate() {
        let y = h * 0.5 - 0.62 - k as f32 * 0.58;
        s.extend(text(&c.to_string(), Vec2::new(-0.19, y), Vec2::new(0.38, 0.44), Vec2::ZERO, m.neon_pink));
    }
    let border: Vec<Vec2> = [(-0.29, -1.48), (0.29, -1.48), (0.29, 1.48), (-0.29, 1.48)].iter().map(|&(x, y)| Vec2::new(x, y)).collect();
    s.push(Stroke { pts: fillet(&border, true, 0.08), closed: true, mat: m.neon_cyan });
    blade_sign(b, m, "sign HOTEL", -1.0, -6.0, 2.75, Vec2::new(w, h), m.sign_paint[0], &s);

    round_sign(b, m);

    let mut s = text("BAR", Vec2::new(-0.43, 0.05), Vec2::new(0.24, 0.36), Vec2::new(0.31, 0.0), m.neon_cyan);
    let arrow = [(0.0, -0.15), (0.0, -0.55)].map(|(x, y)| Vec2::new(x, y));
    s.push(Stroke { pts: arrow.to_vec(), closed: false, mat: m.neon_amber });
    let head = [(-0.14, -0.4), (0.0, -0.56), (0.14, -0.4)].map(|(x, y)| Vec2::new(x, y));
    s.push(Stroke { pts: fillet(&head, false, 0.02), closed: false, mat: m.neon_amber });
    blade_sign(b, m, "sign BAR", 1.0, -14.3, 3.05, Vec2::new(1.1, 1.3), m.sign_paint[1], &s);

    let mut s = Vec::new();
    for (k, c) in "OPEN".chars().enumerate() {
        s.extend(text(&c.to_string(), Vec2::new(-0.18, 0.75 - k as f32 * 0.55 - 0.2), Vec2::new(0.36, 0.42), Vec2::ZERO, m.neon_amber));
    }
    s.push(Stroke { pts: vec![Vec2::new(-0.2, -1.25), Vec2::new(0.2, -1.25)], closed: false, mat: m.neon_pink });
    blade_sign(b, m, "sign OPEN", -1.0, -20.9, 4.5, Vec2::new(0.62, 2.7), m.sign_paint[2], &s);

    lightbox(b, m);

    let (cx, y0, size) = (-2.4, 3.6, Vec3::new(0.62, 4.6, 0.18));
    let zc = Z_FAR_FACADE + 0.12 + size.z * 0.5;
    b.get("sign across the street box", m.sign_paint[1]).rounded_box(size, 0.02, 3, at(Vec3::new(cx, y0 + size.y * 0.5, zc)));
    for y in [y0 + 0.4, y0 + size.y - 0.4] {
        b.get("sign across the street brackets", m.steel)
            .add(&cube(Vec3::new(cx - 0.2, y, Z_FAR_FACADE), Vec3::new(cx + 0.2, y + 0.05, zc)), I);
    }
    let mut s = Vec::new();
    for k in 0..5 {
        let mat = if k % 2 == 0 { m.neon_cyan } else { m.neon_pink };
        s.extend(abstract_glyph(7 + k, Vec2::new(-0.2, size.y * 0.5 - 0.65 - k as f32 * 0.86), 0.4, mat));
    }
    let face = Face { center: Vec3::new(cx, y0 + size.y * 0.5, zc + size.z * 0.5), right: Vec3::X, normal: Vec3::Z };
    neon_face(b, m, "sign across the street", &face, &s, 0.03);
}

fn round_sign(b: &mut Batch, m: &Mats) {
    let (side, z, y, r) = (1.0f32, -2.4f32, 3.0f32, 0.38f32);
    let out = -side;
    let x_in = WALL_X + out * 0.14;
    let c = Vec3::new(x_in + out * r, y, z);
    b.get("sign ring box", m.sign_paint[1])
        .add(&Mesh::cylinder(r, 0.18, 48), Affine3A::from_rotation_translation(Quat::from_rotation_x(FRAC_PI_2), c));
    let ring: Vec<Vec3> = mesh::circle(r, 64).iter().map(|q| c + Vec3::new(q.x, q.y, 0.0)).collect();
    for zf in [-0.09f32, 0.09] {
        let pts: Vec<Vec3> = ring.iter().map(|p| *p + Vec3::Z * zf).collect();
        b.get("sign ring trim", m.aluminum).tube(&pts, 0.012, 8, true);
    }
    let circle: Vec<Vec2> = mesh::circle(r - 0.08, 48);
    let wave: Vec<Vec2> =
        (0..=24).map(|k| Vec2::new(-0.19 + 0.38 * k as f32 / 24.0, 0.07 * (k as f32 / 24.0 * TAU * 1.5).sin() - 0.03)).collect();
    let s = vec![
        Stroke { pts: circle, closed: true, mat: m.neon_pink },
        Stroke { pts: wave, closed: false, mat: m.neon_cyan },
        Stroke { pts: vec![Vec2::new(-0.08, 0.14), Vec2::new(0.08, 0.14)], closed: false, mat: m.neon_cyan },
    ];
    neon_face(b, m, "sign ring", &Face { center: c + Vec3::Z * 0.09, right: Vec3::X, normal: Vec3::Z }, &s, 0.035);
    neon_face(b, m, "sign ring", &Face { center: c - Vec3::Z * 0.09, right: Vec3::NEG_X, normal: Vec3::NEG_Z }, &s, 0.035);
    sign_mounts(b, m, "sign ring", side, z, [y - r * 0.8, y + r], [x_in, x_in + out * 2.0 * r]);
}

fn lightbox(b: &mut Batch, m: &Mats) {
    let (side, z, y0, size) = (-1.0f32, -11.3f32, 2.72f32, Vec3::new(1.05, 0.46, 0.16));
    let out = -side;
    let x_in = side * WALL_X + out * 0.14;
    let cx = x_in + out * size.x * 0.5;
    let c = Vec3::new(cx, y0 + size.y * 0.5, z);
    b.get("lightbox DELI frame", m.aluminum).rounded_box(size, 0.015, 2, at(c));
    for zf in [1.0f32, -1.0] {
        let zp = z + zf * (size.z * 0.5 + 0.002);
        let bands = [(-0.5, -0.17, m.lightbox_dim), (-0.17, 0.17, m.lightbox), (0.17, 0.5, m.lightbox)];
        for (a, bb, mat) in bands {
            let (xa, xb) = (cx + zf * a * (size.x - 0.05), cx + zf * bb * (size.x - 0.05));
            b.get("lightbox DELI panels", mat)
                .add(&cube(Vec3::new(xa, c.y - size.y * 0.5 + 0.03, zp - 0.003), Vec3::new(xb, c.y + size.y * 0.5 - 0.03, zp + 0.003)), I);
        }
        let ink = b.get("lightbox DELI letters", m.lightbox_ink);
        for s in text("DELI", Vec2::new(-0.4, -0.13), Vec2::new(0.16, 0.26), Vec2::new(0.22, 0.0), m.lightbox_ink) {
            for w in s.pts.windows(2) {
                let (p, q) = (w[0], w[1]);
                let len = p.distance(q);
                if len < 1e-4 {
                    continue;
                }
                let mid = (p + q) * 0.5;
                let ang = (q - p).to_angle();
                let pos = Vec3::new(cx + zf * mid.x, c.y + mid.y, zp + zf * 0.004);
                let rot = Quat::from_rotation_z(if zf > 0.0 { ang } else { PI - ang });
                ink.add(&Mesh::cuboid(Vec3::new(len + 0.03, 0.03, 0.003)), Affine3A::from_rotation_translation(rot, pos));
            }
        }
    }
    sign_mounts(b, m, "lightbox DELI", side, z, [y0, y0 + size.y], [x_in, x_in + out * size.x]);
}

fn landing_clutter(b: &mut Batch, m: &Mats, k: u32, y: f32) {
    let mut rng = rng(600 + k);
    let pot = |b: &mut Batch, p: Vec3, r: f32, dead: bool, rng: &mut HashRng| {
        b.get("fire escape pots", m.terracotta).lathe(
            &[
                Vec2::new(0.0, 0.0),
                Vec2::new(r * 0.75, 0.0),
                Vec2::new(r, r * 1.6),
                Vec2::new(r * 1.08, r * 1.6),
                Vec2::new(r * 1.08, r * 1.75),
                Vec2::new(r * 0.9, r * 1.75),
                Vec2::new(0.0, r * 1.5),
            ],
            16,
            at(p),
        );
        let mat = if dead { m.dead_plant } else { m.plant };
        let pl = b.get(if dead { "fire escape dead plants" } else { "fire escape plants" }, mat);
        for i in 0..(if dead { 6 } else { 11 }) {
            let a = Vec2::from_angle(i as f32 * 2.4 + rng.f());
            let h = r * rng.range(2.5, 5.0);
            let tip = p + Vec3::new(a.x * r * rng.range(1.0, 2.5), r * 1.5 + h, a.y * r * rng.range(1.0, 2.5));
            let mid = p + Vec3::new(a.x * r * 0.5, r * 1.5 + h * 0.6, a.y * r * 0.5);
            let droop = if dead { Vec3::new(a.x * 0.05, -h * 0.5, a.y * 0.05) } else { Vec3::ZERO };
            pl.tube(&[p + Vec3::Y * r * 1.4, mid, tip + droop], if dead { 0.003 } else { 0.006 }, 4, false);
        }
    };
    let bucket = |b: &mut Batch, p: Vec3, mat: MaterialId| {
        b.get("fire escape buckets", mat).lathe(
            &[
                Vec2::new(0.0, 0.0),
                Vec2::new(0.12, 0.0),
                Vec2::new(0.15, 0.28),
                Vec2::new(0.155, 0.29),
                Vec2::new(0.14, 0.29),
                Vec2::new(0.11, 0.01),
                Vec2::new(0.0, 0.01),
            ],
            20,
            at(p),
        );
    };
    let chair = |b: &mut Batch, p: Vec3, yaw: f32| {
        let xf = at_yaw(p, yaw);
        let c = b.get("fire escape chairs", m.aluminum);
        for s in [-1.0f32, 1.0] {
            c.add(
                &mesh::tube(
                    &[Vec3::new(-0.2, 0.0, s * 0.2), Vec3::new(0.15, 0.45, s * 0.2), Vec3::new(0.22, 0.85, s * 0.2)],
                    0.01,
                    6,
                    false,
                ),
                xf,
            );
            c.add(&mesh::tube(&[Vec3::new(0.2, 0.0, s * 0.2), Vec3::new(-0.18, 0.45, s * 0.2)], 0.01, 6, false), xf);
        }
        let seat = b.get("fire escape chair seats", m.chair_seat);
        seat.add(&cube(Vec3::new(-0.2, 0.44, -0.21), Vec3::new(0.18, 0.46, 0.21)), xf);
        seat.add(
            &mesh::rounded_box(Vec3::new(0.03, 0.22, 0.42), 0.01, 1),
            xf * Affine3A::from_rotation_translation(Quat::from_rotation_z(-0.25), Vec3::new(0.2, 0.72, 0.0)),
        );
    };
    match k {
        1 => {
            pot(b, Vec3::new(1.75, y, -4.15), 0.11, false, &mut rng);
            pot(b, Vec3::new(1.72, y, -4.5), 0.08, true, &mut rng);
            bucket(b, Vec3::new(1.05, y, -9.55), m.bucket);
        }
        2 => {
            chair(b, Vec3::new(1.45, y, -5.4), 0.6);
            b.get("fire escape ashtray", m.galvanized).add(&Mesh::cylinder(0.05, 0.11, 16), at(Vec3::new(1.85, y + 0.055, -5.95)));
            let (a, bb) = (Vec3::new(0.86, y + 1.75, -4.0), Vec3::new(0.86, y + 1.75, -6.6));
            let line = catenary(a, bb, 0.06, 20);
            let st = b.get("fire escape laundry line", m.cable);
            st.tube(&line, 0.003, 4, false);
            for p in [a, bb] {
                st.tube(&[Vec3::new(p.x, y + 0.98, p.z), p], 0.008, 6, false);
            }
            for (i, (z, w, h)) in
                [(-4.35f32, 0.4f32, 0.55f32), (-4.95, 0.5, 0.35), (-5.6, 0.3, 0.6), (-6.15, 0.45, 0.45)].into_iter().enumerate()
            {
                let t = (a.z - z) / (a.z - bb.z);
                let top = a.y - 0.06 * 4.0 * t * (1.0 - t);
                let mut cloth = sheet(Vec2::new(w, h), 0.03, 620 + i as u32);
                world_uvs(&mut cloth);
                let rot = Quat::from_rotation_z(FRAC_PI_2) * Quat::from_rotation_y(FRAC_PI_2);
                b.raw("fire escape laundry", m.laundry[i % 3])
                    .add(&cloth, Affine3A::from_rotation_translation(rot, Vec3::new(0.86, top - h * 0.5, z)));
            }
        }
        3 => {
            pot(b, Vec3::new(1.78, y, -9.5), 0.12, true, &mut rng);
            bucket(b, Vec3::new(1.7, y, -4.2), m.crate_plastic[1]);
        }
        _ => {
            pot(b, Vec3::new(1.75, y, -6.0), 0.1, false, &mut rng);
            pot(b, Vec3::new(1.78, y, -6.35), 0.07, false, &mut rng);
        }
    }
}

fn facade_props(b: &mut Batch, m: &Mats) {
    let z = Z_FAR_FACADE;
    let dish =
        Affine3A::from_rotation_translation(Quat::from_rotation_x(-0.5) * Quat::from_rotation_y(0.4), Vec3::new(-5.0, 8.7, z + 0.55));
    let d = b.get("satellite dish", m.ac);
    let prof: Vec<Vec2> = (0..=8)
        .map(|k| {
            let r = 0.33 * k as f32 / 8.0;
            Vec2::new(r, 0.6 * r * r)
        })
        .collect();
    let mut both = prof.clone();
    both.extend(prof.iter().rev().map(|q| Vec2::new(q.x, q.y - 0.008)));
    d.lathe(&both, 32, dish * Affine3A::from_rotation_x(FRAC_PI_2));
    d.tube(&[dish.transform_point3(Vec3::new(0.0, -0.3, 0.02)), dish.transform_point3(Vec3::new(0.0, 0.0, 0.36))], 0.008, 6, false);
    d.add(
        &Mesh::cylinder(0.025, 0.08, 12),
        dish * Affine3A::from_rotation_translation(Quat::from_rotation_x(FRAC_PI_2), Vec3::new(0.0, 0.0, 0.38)),
    );
    let st = b.get("satellite dish bracket", m.steel);
    st.tube(&[Vec3::new(-5.0, 8.6, z), Vec3::new(-5.0, 8.62, z + 0.5)], 0.02, 8, false);
    st.add(&cube(Vec3::new(-5.12, 8.45, z), Vec3::new(-4.88, 8.8, z + 0.012)), I);
    let sill_y = 3.0 * STORY + 0.88;
    let bx = b.get("window box", m.terracotta);
    bx.add(&cube(Vec3::new(-4.05, sill_y + 0.005, z + 0.02), Vec3::new(-3.15, sill_y + 0.17, z + 0.2)), I);
    let pl = b.get("window box plants", m.plant);
    let mut rng = rng(77);
    for _ in 0..18 {
        let p = Vec3::new(rng.range(-4.0, -3.2), sill_y + 0.15, z + rng.range(0.05, 0.17));
        pl.tube(&[p, p + Vec3::new(rng.range(-0.1, 0.1), rng.range(0.1, 0.3), rng.range(0.0, 0.12))], 0.006, 4, false);
    }
}

fn fire_escape(scene: &mut Scene, b: &mut Batch, m: &Mats) -> rrender::Result<()> {
    let (za, zb) = (-3.8f32, -9.8f32);
    let (xo, xi) = (0.85f32, 1.96f32);
    let (hx0, hx1, hz0, hz1) = (0.92f32, 1.5f32, -7.1f32, -8.7f32);
    let landing_mesh = |bent: bool| -> Mesh {
        let mut l = MeshBuilder::new();
        let mut x = xi - 0.035;
        while x > xo + 0.03 {
            let spans: &[(f32, f32)] = if x > hx0 && x < hx1 { &[(za, hz0), (hz1, zb)] } else { &[(za, zb)] };
            for &(z0, z1) in spans {
                l.add(&cube(Vec3::new(x - 0.006, -0.04, z0), Vec3::new(x + 0.006, 0.0, z1)), I);
            }
            x -= 0.045;
        }
        l.add(&cube(Vec3::new(xo - 0.01, -0.13, za), Vec3::new(xo + 0.02, 0.0, zb)), I);
        l.add(&cube(Vec3::new(xi - 0.02, -0.13, za), Vec3::new(xi, 0.0, zb)), I);
        for z in [za, zb] {
            l.add(&cube(Vec3::new(xo - 0.01, -0.13, z - 0.015), Vec3::new(xi, 0.0, z + 0.015)), I);
        }
        for z in [-5.4, -6.9, -8.95] {
            l.add(&cube(Vec3::new(xo + 0.02, -0.11, z - 0.02), Vec3::new(xi - 0.02, -0.04, z + 0.02)), I);
        }
        for z in [hz0, hz1] {
            l.add(&cube(Vec3::new(xo + 0.02, -0.11, z - 0.015), Vec3::new(hx1 + 0.02, 0.0, z + 0.015)), I);
        }
        l.add(&cube(Vec3::new(hx1, -0.11, hz1), Vec3::new(hx1 + 0.03, 0.0, hz0)), I);
        let top = 0.98;
        let rail = |y: f32| {
            let mut p = vec![Vec3::new(xi - 0.01, y, za), Vec3::new(xo, y, za)];
            if bent && y > 0.9 {
                p.extend([Vec3::new(xo, y, -5.5), Vec3::new(xo - 0.07, y - 0.09, -5.95), Vec3::new(xo - 0.02, y - 0.03, -6.4)]);
            }
            p.extend([Vec3::new(xo, y, zb), Vec3::new(xi - 0.01, y, zb)]);
            fillet3(&p, false, 0.06)
        };
        l.add(&mesh::tube(&rail(top), 0.018, 10, false), I);
        l.add(&mesh::tube(&rail(0.5), 0.01, 8, false), I);
        for z in [za, -5.3, -6.8, -8.3, zb] {
            l.add(&cube(Vec3::new(xo - 0.016, 0.0, z - 0.016), Vec3::new(xo + 0.016, top, z + 0.016)), I);
        }
        for z in [za, zb] {
            l.add(&cube(Vec3::new(xi - 0.045, 0.0, z - 0.016), Vec3::new(xi - 0.013, top, z + 0.016)), I);
        }
        let mut z = za - 0.11;
        while z > zb + 0.05 {
            l.add(&cube(Vec3::new(xo - 0.006, 0.0, z - 0.006), Vec3::new(xo + 0.006, top, z + 0.006)), I);
            z -= 0.11;
        }
        for zz in [za, zb] {
            let mut x = xo + 0.11;
            while x < xi - 0.08 {
                l.add(&cube(Vec3::new(x - 0.006, 0.0, zz - 0.006), Vec3::new(x + 0.006, top, zz + 0.006)), I);
                x += 0.11;
            }
        }
        for z in [za - 0.15, -6.8, zb + 0.15] {
            l.add(&mesh::tube(&[Vec3::new(1.99, -0.95, z), Vec3::new(xo + 0.03, -0.12, z)], 0.018, 6, false), I);
            l.add(&cube(Vec3::new(1.975, -1.05, z - 0.08), Vec3::new(2.0, -0.85, z + 0.08)), I);
        }
        l.build()
    };
    let with_uvs = |mut mesh: Mesh| {
        world_uvs(&mut mesh);
        mesh
    };
    let landing = scene.add_mesh(with_uvs(landing_mesh(false)))?;
    let bent = scene.add_mesh(with_uvs(landing_mesh(true)))?;
    for k in 1..=4 {
        let y = STORY * k as f32 + 0.05;
        let pivot = Vec3::new(WALL_X, y, -6.8);
        let sag = Quat::from_rotation_z(0.0035 + 0.003 * hash(k, 0, 44)) * Quat::from_rotation_x(0.004 * (hash(k, 1, 44) - 0.5));
        let xf = at(pivot) * Affine3A::from_quat(sag) * at(Vec3::new(-WALL_X, 0.0, 6.8));
        place(scene, if k == 3 { bent } else { landing }, m.steel, xf, &format!("fire escape landing {k}"));
        landing_clutter(b, m, k as u32, y);
    }

    let (zs0, zs1) = (-9.4f32, hz0);
    let (run, rise) = (zs1 - zs0, STORY);
    let len = (run * run + rise * rise).sqrt();
    let dir = Vec3::new(0.0, rise, run) / len;
    let perp = Vec3::new(0.0, dir.z, -dir.y);
    let mut s = MeshBuilder::new();
    for x in [0.96f32, 1.46] {
        let center = Vec3::new(x, 0.0, zs0) + dir * (len * 0.5) + perp * 0.06;
        s.add(
            &Mesh::cuboid(Vec3::new(0.012, 0.2, len)),
            Affine3A::from_rotation_translation(Quat::from_rotation_arc(Vec3::Z, dir), center),
        );
        let xr = if x < 1.2 { x - 0.03 } else { x + 0.03 };
        s.tube(&[Vec3::new(xr, 0.9, zs0 + 0.05), Vec3::new(xr, rise + 0.9, zs1)], 0.016, 8, false);
        s.tube(&[Vec3::new(xr, 0.0, zs0 + 0.05), Vec3::new(xr, 0.92, zs0 + 0.05)], 0.014, 8, false);
        s.tube(&[Vec3::new(xr, rise, zs1), Vec3::new(xr, rise + 0.92, zs1)], 0.014, 8, false);
    }
    for i in 1..16 {
        let t = i as f32 / 16.0;
        let (y, z) = (rise * t, zs0 + run * t);
        s.add(&cube(Vec3::new(0.97, y - 0.022, z - 0.1), Vec3::new(1.45, y, z + 0.1)), I);
    }
    let stairs = scene.add_mesh(with_uvs(s.build()))?;
    for k in 1..=3 {
        place(scene, stairs, m.steel, at(Vec3::new(0.0, STORY * k as f32 + 0.05, 0.0)), &format!("fire escape stairs {k}"));
    }
    let across = at(Vec3::new(9.3, 0.0, Z_FAR_FACADE + WALL_X)) * Affine3A::from_rotation_y(FRAC_PI_2);
    for k in 1..=3 {
        let lift = at(Vec3::new(0.0, STORY * k as f32 + 0.05, 0.0));
        place(scene, landing, m.steel, across * lift, &format!("fire escape across the street landing {k}"));
        if k < 3 {
            place(scene, stairs, m.steel, across * lift, &format!("fire escape across the street stairs {k}"));
        }
    }

    let mut d = MeshBuilder::new();
    let y1 = STORY + 0.05;
    for x in [1.0f32, 1.42] {
        d.add(&cube(Vec3::new(x - 0.006, y1 - 1.75, -7.33), Vec3::new(x + 0.006, y1 + 0.95, -7.27)), I);
    }
    let mut y = y1 - 1.6;
    while y < y1 + 0.9 {
        d.tube(&[Vec3::new(1.0, y, -7.3), Vec3::new(1.42, y, -7.3)], 0.01, 6, false);
        y += 0.3;
    }
    for yy in [y1 - 0.15, y1 + 0.85] {
        d.add(&cube(Vec3::new(0.98, yy, -7.3), Vec3::new(1.44, yy + 0.04, -7.1)), I);
    }
    let yr = 4.0 * STORY + 0.05;
    for z in [-4.25f32, -4.75] {
        let path = [
            Vec3::new(1.78, yr, z),
            Vec3::new(1.78, 17.55, z),
            Vec3::new(1.92, 17.82, z),
            Vec3::new(2.3, 17.82, z),
            Vec3::new(2.42, 17.5, z),
        ];
        d.tube(&fillet3(&path, false, 0.12), 0.014, 8, false);
    }
    let mut y = yr + 0.3;
    while y < 17.45 {
        d.tube(&[Vec3::new(1.78, y, -4.25), Vec3::new(1.78, y, -4.75)], 0.01, 6, false);
        y += 0.3;
    }
    let mut y = yr + 1.0;
    while y < 17.3 {
        d.add(&cube(Vec3::new(1.78, y, -4.27), Vec3::new(2.0, y + 0.04, -4.23)), I);
        d.add(&cube(Vec3::new(1.78, y, -4.77), Vec3::new(2.0, y + 0.04, -4.73)), I);
        y += 1.3;
    }
    put(scene, with_uvs(d.build()), m.steel, "fire escape ladders")?;
    Ok(())
}

fn ac_units(scene: &mut Scene, m: &Mats) -> rrender::Result<()> {
    let mut body = MeshBuilder::new();
    body.rounded_box(Vec3::new(0.56, 0.42, 0.66), 0.02, 3, at(Vec3::new(0.32, 0.21, 0.0)));
    for i in 0..9 {
        let y = 0.06 + i as f32 * 0.035;
        body.add(
            &Mesh::cuboid(Vec3::new(0.012, 0.012, 0.58)),
            Affine3A::from_rotation_translation(Quat::from_rotation_z(-0.5), Vec3::new(0.606, y, 0.0)),
        );
    }
    let mut dark = MeshBuilder::new();
    dark.add(&cube(Vec3::new(0.598, 0.04, -0.3), Vec3::new(0.603, 0.38, 0.3)), I);
    for z in [0.33f32, -0.333] {
        dark.add(&cube(Vec3::new(0.15, 0.08, z), Vec3::new(0.55, 0.36, z + 0.003)), I);
    }
    let mut br = MeshBuilder::new();
    for z in [-0.25f32, 0.25] {
        br.add(&cube(Vec3::new(0.0, -0.035, z - 0.02), Vec3::new(0.55, 0.0, z + 0.02)), I);
        br.tube(&[Vec3::new(0.01, -0.42, z), Vec3::new(0.5, -0.035, z)], 0.012, 6, false);
        br.add(&cube(Vec3::new(0.0, -0.5, z - 0.05), Vec3::new(0.012, -0.34, z + 0.05)), I);
    }
    br.tube(&fillet3(&[Vec3::new(0.4, 0.02, 0.28), Vec3::new(0.4, -0.12, 0.28), Vec3::new(0.25, -0.6, 0.3)], false, 0.05), 0.006, 6, false);
    let uv = |mb: MeshBuilder| {
        let mut mesh = mb.build();
        world_uvs(&mut mesh);
        mesh
    };
    let (body, dark, br) = (scene.add_mesh(uv(body))?, scene.add_mesh(uv(dark))?, scene.add_mesh(uv(br))?);
    {
        let y = STORY + 0.88 - 0.68;
        let xf = at_yaw(Vec3::new(-3.55, y, Z_FAR_FACADE + 0.025), -FRAC_PI_2);
        place(scene, body, m.ac, xf, "air conditioner across the street");
        place(scene, dark, m.vent, xf, "air conditioner across the street vents");
        place(scene, br, m.steel, xf, "air conditioner across the street brackets");
    }
    let units: [(f32, f32, u32, f32); 6] = [
        (-1.0, 0.0, 1, 0.1),
        (-1.0, -4.8, 2, -0.15),
        (1.0, 1.2, 1, 0.05),
        (1.0, -10.2, 3, 0.2),
        (-1.0, -13.4, 1, -0.1),
        (1.0, -21.6, 1, 0.0),
    ];
    for (k, &(side, z, floor, dz)) in units.iter().enumerate() {
        let y = STORY * floor as f32 + 0.88 - 0.68 + 0.04 * hash(k as i32, 0, 3);
        let yaw = if side < 0.0 { 0.0 } else { PI };
        let tilt = Quat::from_rotation_x(0.02 * (hash(k as i32, 1, 3) - 0.5));
        let xf = Affine3A::from_rotation_translation(Quat::from_rotation_y(yaw) * tilt, Vec3::new(side * (WALL_X - 0.025), y, z + dz));
        place(scene, body, m.ac, xf, &format!("air conditioner {k}"));
        place(scene, dark, m.vent, xf, &format!("air conditioner {k} vents"));
        place(scene, br, m.steel, xf, &format!("air conditioner {k} brackets"));
    }
    Ok(())
}

fn downpipe(b: &mut Batch, m: &Mats, name: &str, side: f32, z: f32, top: f32, ground: f32) {
    let out = -side;
    let x = side * WALL_X + out * 0.09;
    let g = b.get(name, m.galvanized);
    let path = [
        Vec3::new(x, top, z),
        Vec3::new(x, ground + 0.35, z),
        Vec3::new(x + out * 0.12, ground + 0.12, z),
        Vec3::new(x + out * 0.22, ground + 0.1, z),
    ];
    g.tube(&fillet3(&path, false, 0.12), 0.05, 14, false);
    g.add(&cube(Vec3::new(side * WALL_X, top - 0.05, z - 0.15), Vec3::new(side * WALL_X + out * 0.22, top + 0.3, z + 0.15)), I);
    let mut y = top - 0.6;
    while y > ground + 0.6 {
        let ring: Vec<Vec3> = mesh::circle(0.056, 16).iter().map(|q| Vec3::new(x + q.x, y, z + q.y)).collect();
        g.tube(&ring, 0.008, 6, true);
        g.add(&cube(Vec3::new(side * WALL_X, y - 0.012, z - 0.012), Vec3::new(x - out * 0.05, y + 0.012, z + 0.012)), I);
        y -= 1.9;
    }
}

fn wall_fixtures(b: &mut Batch, m: &Mats) {
    let x = WALL_X;
    b.get("replacement bricks", m.brick_red).add(&cube(Vec3::new(x - 0.004, 2.05, -4.62), Vec3::new(x, 2.95, -3.62)), I);
    b.get("replacement bricks lintel", m.concrete).add(&cube(Vec3::new(x - 0.012, 2.95, -4.7), Vec3::new(x, 3.08, -3.54)), I);
    let co = b.get("conduit R1", m.galvanized);
    co.tube(
        &fillet3(&[Vec3::new(x - 0.03, 2.15, -0.3), Vec3::new(x - 0.03, 6.25, -0.3), Vec3::new(x - 0.03, 6.25, -3.0)], false, 0.1),
        0.014,
        8,
        false,
    );
    co.tube(
        &fillet3(&[Vec3::new(x - 0.03, 1.85, -0.3), Vec3::new(x - 0.03, 1.6, -0.3), Vec3::new(x - 0.03, 1.6, 0.9)], false, 0.06),
        0.012,
        8,
        false,
    );
    b.get("junction box R1", m.ac).rounded_box(Vec3::new(0.08, 0.3, 0.24), 0.01, 2, at(Vec3::new(x - 0.04, 2.0, -0.3)));
    let v = b.get("vent grille R1", m.lamp_housing);
    v.add(&cube(Vec3::new(x - 0.02, 2.0, -3.45), Vec3::new(x, 2.32, -3.1)), I);
    for k in 0..7 {
        let y = 2.03 + k as f32 * 0.042;
        v.add(
            &Mesh::cuboid(Vec3::new(0.03, 0.006, 0.33)),
            Affine3A::from_rotation_translation(Quat::from_rotation_z(0.6), Vec3::new(x - 0.025, y + 0.02, -3.275)),
        );
    }
}

fn pipes(b: &mut Batch, m: &Mats) {
    downpipe(b, m, "downpipe L1", -1.0, -8.6, 13.4, 0.03);
    downpipe(b, m, "downpipe L1 front", -1.0, 0.75, 13.4, 0.03);
    downpipe(b, m, "downpipe R1", 1.0, -11.7, 16.6, CURB_H);
    downpipe(b, m, "downpipe L2", -1.0, -24.85, 10.4, 0.03);
    let g = b.get("gutter L2", m.galvanized);
    g.tube(&[Vec3::new(-WALL_X + 0.12, 10.7, -24.6), Vec3::new(-WALL_X + 0.12, 10.74, -9.1)], 0.065, 14, false);
    let mut z = -24.0;
    while z < -9.2 {
        g.add(&cube(Vec3::new(-WALL_X, 10.78, z - 0.015), Vec3::new(-WALL_X + 0.2, 10.8, z + 0.015)), I);
        z += 0.9;
    }
    let x = WALL_X - 0.07;
    let gas = b.get("gas pipe R2", m.galvanized);
    gas.tube(&[Vec3::new(x, 2.72, -12.1), Vec3::new(x, 2.72, -24.9)], 0.024, 10, false);
    gas.tube(&fillet3(&[Vec3::new(x, 2.72, -20.0), Vec3::new(x, 1.75, -20.0)], false, 0.05), 0.02, 10, false);
    let mut z = -12.6;
    while z > -24.8 {
        gas.add(&cube(Vec3::new(WALL_X - 0.03, 2.7, z - 0.02), Vec3::new(WALL_X, 2.74, z + 0.02)), I);
        z -= 1.55;
    }
    b.get("gas meter", m.ac).rounded_box(Vec3::new(0.2, 0.32, 0.36), 0.02, 2, at(Vec3::new(WALL_X - 0.1, 1.55, -20.0)));
    let co = b.get("conduit L1", m.galvanized);
    co.tube(
        &fillet3(
            &[Vec3::new(-WALL_X + 0.03, 0.9, -6.4), Vec3::new(-WALL_X + 0.03, 5.9, -6.4), Vec3::new(-WALL_X + 0.03, 5.9, -8.4)],
            false,
            0.1,
        ),
        0.014,
        8,
        false,
    );
    co.add(&cube(Vec3::new(-WALL_X, 0.7, -6.55), Vec3::new(-WALL_X + 0.12, 1.0, -6.25)), I);
}

fn catenary(a: Vec3, b: Vec3, sag: f32, n: usize) -> Vec<Vec3> {
    (0..=n)
        .map(|i| {
            let t = i as f32 / n as f32;
            a.lerp(b, t) - Vec3::Y * (sag * 4.0 * t * (1.0 - t))
        })
        .collect()
}

fn cables(b: &mut Batch, m: &Mats) {
    let w = WALL_X - 0.12;
    let spans = [
        (Vec3::new(-w, 8.2, -2.0), Vec3::new(w, 9.0, -3.3), 0.4, 0.011),
        (Vec3::new(-w, 8.0, -2.35), Vec3::new(w, 8.7, -2.6), 0.32, 0.008),
        (Vec3::new(-w, 9.6, -10.5), Vec3::new(w, 8.4, -11.3), 0.5, 0.012),
        (Vec3::new(-w, 7.4, -16.6), Vec3::new(w, 7.15, -15.0), 0.3, 0.009),
        (Vec3::new(-w, 9.1, -6.0), Vec3::new(w, 7.8, -20.0), 0.8, 0.008),
        (Vec3::new(-w, 6.5, -23.0), Vec3::new(w, 6.95, -22.4), 0.22, 0.01),
        (Vec3::new(-w, 10.4, 0.6), Vec3::new(w, 11.3, 1.4), 0.45, 0.01),
        (Vec3::new(-w, 10.6, 0.8), Vec3::new(w, 11.0, -0.1), 0.6, 0.007),
        (Vec3::new(-w, 7.6, -13.0), Vec3::new(w, 9.3, -7.0), 0.55, 0.007),
        (Vec3::new(-w, 6.2, -6.05), Vec3::new(w, 5.9, -5.0), 0.7, 0.009),
    ];
    for (k, &(a, bb, sag, r)) in spans.iter().enumerate() {
        b.get("overhead cables", m.cable).tube(&catenary(a, bb, sag, 40), r, 6, false);
        for (p, side) in [(a, -1.0f32), (bb, 1.0)] {
            let wall = Vec3::new(side * WALL_X, p.y, p.z);
            b.get("cable brackets", m.steel).tube(&[wall, p + Vec3::new(side * 0.02, 0.0, 0.0)], 0.01, 6, false);
            let ins = b.get("cable insulators", m.porcelain);
            ins.lathe(
                &[
                    Vec2::new(0.0, -0.05),
                    Vec2::new(0.03, -0.045),
                    Vec2::new(0.035, -0.01),
                    Vec2::new(0.025, 0.0),
                    Vec2::new(0.032, 0.02),
                    Vec2::new(0.0, 0.03),
                ],
                12,
                at(p + Vec3::new(0.0, 0.0, 0.0)),
            );
            if k % 3 == 0 && side > 0.0 {
                let coil: Vec<Vec3> = (0..=30)
                    .map(|i| {
                        p + Vec3::new(-0.06 + 0.12 * (i as f32 * 0.6).cos() * 0.5, -0.1 - i as f32 * 0.012, 0.06 * (i as f32 * 0.6).sin())
                    })
                    .collect();
                b.get("overhead cables", m.cable).tube(&coil, 0.006, 6, false);
            }
        }
    }
}

fn street_lamp(scene: &mut Scene, b: &mut Batch, m: &Mats) {
    let base = Vec3::new(-2.75, CURB_H, -26.05);
    let xf = at_yaw(base, 1.107);
    let mut pole = MeshBuilder::new();
    let profile = [(0.0, 0.0), (0.16, 0.0), (0.16, 0.05), (0.13, 0.09), (0.11, 0.45), (0.1, 0.5), (0.075, 6.7), (0.0, 6.72)];
    pole.lathe(&profile.map(|(r, y)| Vec2::new(r, y)), 20, I);
    pole.tube(&fillet3(&[Vec3::new(0.0, 6.4, 0.0), Vec3::new(0.35, 6.85, 0.0), Vec3::new(1.35, 6.92, 0.0)], false, 0.3), 0.04, 10, false);
    let mut housing = MeshBuilder::new();
    housing.add(
        &Mesh::uv_sphere(1.0, 24, 12),
        Affine3A::from_scale_rotation_translation(Vec3::new(0.38, 0.11, 0.2), Quat::IDENTITY, Vec3::new(1.5, 6.88, 0.0)),
    );
    b.get("street lamp pole", m.galvanized).add(&pole.build(), xf);
    b.get("street lamp housing", m.lamp_housing).add(&housing.build(), xf);
    scene.add_light(Light::Point {
        position: xf.transform_point3(Vec3::new(1.5, 6.68, 0.0)),
        color: Vec3::new(1.0, 0.6, 0.28),
        intensity: 40.0,
        radius: 0.08,
    });
    scene.add_light(Light::Point { position: Vec3::new(6.0, 6.6, -28.6), color: Vec3::new(1.0, 0.62, 0.3), intensity: 30.0, radius: 0.08 });
    scene.add_light(Light::Point {
        position: Vec3::new(-9.0, 6.6, -30.5),
        color: Vec3::new(0.85, 0.9, 1.0),
        intensity: 22.0,
        radius: 0.08,
    });
}

fn wall_pack(scene: &mut Scene, b: &mut Batch, m: &Mats) {
    let (x, y, z) = (-WALL_X, 3.6, -8.05);
    let h = b.get("wall pack housing", m.lamp_housing);
    h.rounded_box(Vec3::new(0.2, 0.24, 0.3), 0.02, 2, at(Vec3::new(x + 0.1, y, z)));
    h.add(&cube(Vec3::new(x, y - 0.16, z - 0.12), Vec3::new(x + 0.015, y + 0.16, z + 0.12)), I);
    for k in 0..4 {
        let yy = y + 0.04 + k as f32 * 0.02;
        h.add(&cube(Vec3::new(x + 0.2, yy, z - 0.13), Vec3::new(x + 0.205, yy + 0.008, z + 0.13)), I);
    }
    b.get("wall pack lens", m.wallpack).add(&cube(Vec3::new(x + 0.12, y - 0.125, z - 0.11), Vec3::new(x + 0.2, y - 0.115, z + 0.11)), I);
    scene.add_light(Light::Point {
        position: Vec3::new(x + 0.16, y - 0.16, z),
        color: Vec3::new(1.0, 0.55, 0.22),
        intensity: 13.0,
        radius: 0.04,
    });
}

fn door_lamps(scene: &mut Scene, b: &mut Batch, m: &Mats) {
    for (k, &(side, z, y)) in [(1.0f32, -15.15f32, CURB_H + 2.62), (-1.0, 1.7, 2.62)].iter().enumerate() {
        let out = -side;
        let wall = side * WALL_X;
        let c = Vec3::new(wall + out * 0.2, y, z);
        let st = b.get("door lamps", m.steel);
        st.add(&cube(Vec3::new(wall, y + 0.02, z - 0.06), Vec3::new(wall + out * 0.03, y + 0.2, z + 0.06)), I);
        st.tube(&[Vec3::new(wall + out * 0.03, y + 0.12, z), c + Vec3::new(0.0, 0.12, 0.0)], 0.012, 8, false);
        st.add(&Mesh::cylinder(0.06, 0.04, 16), at(c + Vec3::Y * 0.1));
        for i in 0..6 {
            let a = TAU * i as f32 / 6.0;
            let q = Vec3::new(a.cos(), 0.0, a.sin()) * 0.065;
            st.tube(&fillet3(&[c + Vec3::Y * 0.08 + q, c + q * 1.1, c - Vec3::Y * 0.08 + q * 0.6], false, 0.04), 0.0025, 4, false);
        }
        scene.add_light(Light::Point {
            position: c,
            color: Vec3::new(1.0, 0.68, 0.4),
            intensity: if k == 0 { 5.0 } else { 10.0 },
            radius: 0.03,
        });
    }
}

fn dumpster(b: &mut Batch, m: &Mats) {
    let (x0, z0) = (-WALL_X + 0.04, -6.3);
    let casters = [(0.15f32, -0.15f32), (0.85, -0.15), (0.15, -1.75), (0.85, -1.75)];
    let g = casters.iter().map(|&(d, a)| ground_height(x0 + d, z0 + a)).fold(f32::MIN, f32::max);
    let yaw = Quat::from_rotation_y(0.03);
    let xf = Affine3A::from_rotation_translation(yaw, Vec3::new(x0, g, z0));
    let to_local = Affine3A::from_mat3(Mat3::from_cols(Vec3::X, Vec3::NEG_Z, Vec3::Y));
    let outline = [(0.0, 0.14), (0.0, 1.18), (1.04, 1.18), (0.92, 0.14)].map(|(d, y)| Vec2::new(d, y));
    let body = b.get("dumpster", m.dumpster);
    body.add(&mesh::extrude(&outline, 1.9), xf * to_local);
    for (lo, hi) in [
        (Vec3::new(1.0, 1.1, 0.02), Vec3::new(1.08, 1.2, -1.92)),
        (Vec3::new(-0.0, 1.1, 0.02), Vec3::new(1.06, 1.2, 0.0)),
        (Vec3::new(-0.0, 1.1, -1.9), Vec3::new(1.06, 1.2, -1.92)),
        (Vec3::new(0.25, 0.55, 0.05), Vec3::new(0.8, 0.7, 0.0)),
        (Vec3::new(0.25, 0.55, -1.9), Vec3::new(0.8, 0.7, -1.95)),
        (Vec3::new(0.985, 0.88, -0.05), Vec3::new(1.03, 0.95, -1.85)),
    ] {
        body.add(&cube(lo, hi), xf);
    }
    let lid = b.get("dumpster lids", m.lid);
    for (i, ajar) in [(0, 0.0f32), (1, 0.22)] {
        let zc = -0.475 - 0.95 * i as f32;
        let hinge = at(Vec3::new(0.0, 1.2, 0.0)) * Affine3A::from_rotation_z(ajar);
        lid.rounded_box(Vec3::new(1.12, 0.05, 0.93), 0.015, 2, xf * hinge * at(Vec3::new(0.56, 0.025, zc)));
        for k in 0..3 {
            lid.add(
                &cube(Vec3::new(0.1, 0.05, zc - 0.3 + 0.3 * k as f32 - 0.02), Vec3::new(1.05, 0.07, zc - 0.3 + 0.3 * k as f32 + 0.02)),
                xf * hinge,
            );
        }
    }
    for &(d, a) in &casters {
        let local_ground = ground_height(x0 + d, z0 + a) - g;
        let wheel = Affine3A::from_rotation_translation(Quat::from_rotation_z(FRAC_PI_2), Vec3::new(d, local_ground + 0.06, a));
        b.get("dumpster casters", m.rubber).add(&Mesh::cylinder(0.06, 0.04, 16), xf * wheel);
        b.get("dumpster caster forks", m.steel)
            .add(&cube(Vec3::new(d - 0.035, local_ground + 0.06, a - 0.04), Vec3::new(d + 0.035, 0.14, a + 0.04)), xf);
    }
}

fn dumpster_base() -> f32 {
    let (x0, z0) = (-WALL_X + 0.04, -6.3);
    [(0.15f32, -0.15f32), (0.85, -0.15), (0.15, -1.75), (0.85, -1.75)]
        .iter()
        .map(|&(d, a)| ground_height(x0 + d, z0 + a))
        .fold(f32::MIN, f32::max)
}

#[derive(Clone, Copy, PartialEq)]
enum BagStyle {
    Twisted,
    Knot,
    Torn,
    Flat,
}

fn trash_bag(seed: u32, style: BagStyle) -> Mesh {
    let mut m = Mesh::uv_sphere(1.0, 80, 48);
    let n3 = |p: Vec3, s: u32| {
        (noise2(Vec2::new(p.x, p.y), s) + noise2(Vec2::new(p.y + 31.7, p.z), s + 1) + noise2(Vec2::new(p.z + 71.3, p.x), s + 2)) / 3.0
    };
    let folds = |p: Vec3, s: u32| {
        let a = 1.0 - (2.0 * n3(p * 4.5, s) - 1.0).abs() * 3.0;
        let b = 1.0 - (2.0 * n3(p * 9.0 + Vec3::splat(5.0), s + 7) - 1.0).abs() * 3.0;
        0.05 * a.max(0.0).powi(3) + 0.02 * b.max(0.0).powi(3)
    };
    let lean = Vec2::new(hash(seed as i32, 1, 5) - 0.5, hash(seed as i32, 2, 5) - 0.5) * 0.25;
    let (neck_from, neck_lift, pinch) = match style {
        BagStyle::Twisted => (0.72, 0.14, 0.72),
        BagStyle::Knot => (0.8, 0.05, 0.6),
        BagStyle::Torn => (0.7, -0.05, 0.25),
        BagStyle::Flat => (0.8, 0.05, 0.7),
    };
    for p in &mut m.positions {
        let mut q = *p;
        q.y *= if q.y < 0.0 { 0.6 } else { 0.68 };
        let spread = 1.0 + 0.34 * smooth(0.3, -0.45, q.y);
        q.x *= spread;
        q.z *= spread;
        if q.y < -0.4 {
            q.y = -0.4 + (q.y + 0.4) * 0.15;
        }
        for b in 0..2 {
            let d = Vec3::new(hash(seed as i32, b, 40) - 0.5, 0.3 * (hash(seed as i32, b, 41) - 0.3), hash(seed as i32, b, 42) - 0.5)
                .normalize_or(Vec3::X);
            q += d * (p.dot(d) - 0.6).max(0.0) * 0.45;
        }
        let lumps = n3(*p * 1.7, seed);
        let k = 1.0 + 0.22 * (lumps - 0.5) + 0.08 * (n3(*p * 3.4, seed + 3) - 0.5) - folds(*p, seed + 11);
        q.x *= k;
        q.z *= k;
        q.y *= 1.0 + 0.5 * (k - 1.0);
        if p.y > neck_from {
            let t = smooth(neck_from, 1.0, p.y);
            q.x = q.x * (1.0 - pinch * t) + lean.x * t;
            q.z = q.z * (1.0 - pinch * t) + lean.y * t;
            q.y += neck_lift * t;
            if style == BagStyle::Knot {
                q.x += 0.25 * t * t;
                q.y -= 0.12 * t * t;
            }
            if style == BagStyle::Torn {
                q.y -= 0.25 * t * n3(*p * 6.0, seed + 21);
            }
            q = Quat::from_rotation_y(t * 3.0) * q;
        }
        if style == BagStyle::Flat {
            q.y *= 0.45;
            q.x *= 1.15;
            q.z *= 1.1;
        }
        q.x += lean.x * (q.y + 0.4) * 0.4;
        *p = q;
    }
    if style == BagStyle::Torn {
        let pos = m.positions.clone();
        m.indices = m
            .indices
            .as_chunks::<3>()
            .0
            .iter()
            .filter(|t| {
                let c = (pos[t[0] as usize] + pos[t[1] as usize] + pos[t[2] as usize]) / 3.0;
                !(c.y > 0.35 && n3(c * 5.0, seed + 30) > 0.52)
            })
            .flatten()
            .copied()
            .collect();
    }
    weld(&mut m);
    let min = m.positions.iter().map(|p| p.y).fold(f32::INFINITY, f32::min);
    for p in &mut m.positions {
        p.y -= min;
    }
    m.compute_normals();
    let top = m.positions.iter().copied().fold(Vec3::splat(f32::MIN), |a, p| if p.y > a.y { p } else { a });
    let mut mb = MeshBuilder::new();
    mb.add(&m, I);
    let ears: &[f32] = match style {
        BagStyle::Twisted => &[0.4, 2.6],
        BagStyle::Knot => &[1.3],
        _ => &[],
    };
    for (k, a) in ears.iter().enumerate() {
        let d = Vec3::new(a.cos(), 0.9, a.sin()).normalize();
        let ear = Affine3A::from_scale_rotation_translation(
            Vec3::new(0.07, 0.025, 0.035),
            Quat::from_rotation_arc(Vec3::X, d),
            top + d * 0.05 - Vec3::Y * 0.02 * k as f32,
        );
        mb.add(&Mesh::uv_sphere(1.0, 12, 6), ear);
    }
    let mut bag = mb.build();
    world_uvs(&mut bag);
    bag
}

fn weld(m: &mut Mesh) {
    let mut map = std::collections::HashMap::new();
    let mut remap = Vec::with_capacity(m.positions.len());
    let mut pos = Vec::new();
    for p in &m.positions {
        let key = ((p.x * 1e4).round() as i64, (p.y * 1e4).round() as i64, (p.z * 1e4).round() as i64);
        let i = *map.entry(key).or_insert_with(|| {
            pos.push(*p);
            pos.len() as u32 - 1
        });
        remap.push(i);
    }
    m.indices = m.indices.iter().map(|&i| remap[i as usize]).collect();
    m.indices = m.indices.as_chunks::<3>().0.iter().filter(|t| t[0] != t[1] && t[1] != t[2] && t[0] != t[2]).flatten().copied().collect();
    m.positions = pos;
    m.normals.clear();
    m.uvs = vec![Vec2::ZERO; m.positions.len()];
}

type BagPlacement = (f32, f32, Vec3, f32, usize, MaterialId, Option<f32>);

fn trash_bags(scene: &mut Scene, b: &mut Batch, m: &Mats) -> rrender::Result<()> {
    use BagStyle::*;
    let styles = [Twisted, Knot, Torn, Flat, Twisted, Knot];
    let meshes: Vec<(MeshId, f32)> = styles
        .iter()
        .enumerate()
        .map(|(k, &st)| {
            let mesh = trash_bag(200 + k as u32 * 17, st);
            let h = mesh.positions.iter().map(|p| p.y).fold(0.0, f32::max);
            scene.add_mesh(mesh).map(|id| (id, h))
        })
        .collect::<rrender::Result<_>>()?;
    let g_dump = dumpster_base();
    let under_lid = |x: f32| g_dump + 1.2 + (x + WALL_X - 0.04) * 0.22f32.tan() - 0.01;
    let on = |x: f32, z: f32, dy: f32| Some(ground_height(x, z).max(WATER_Y) + dy);
    let bags: Vec<BagPlacement> = vec![
        (-1.58, -0.55, Vec3::new(0.38, 0.32, 0.36), 0.3, 0, m.bag_black, None),
        (-1.22, -0.82, Vec3::new(0.18, 0.16, 0.18), 1.2, 1, m.bag_white, None),
        (-1.78, -0.12, Vec3::new(0.24, 0.22, 0.24), 2.4, 4, m.bag_black, None),
        (-1.5, -0.25, Vec3::new(0.2, 0.17, 0.2), 4.1, 1, m.bag_blue, on(-1.5, -0.25, 0.2)),
        (-1.12, -2.7, Vec3::new(0.2, 0.18, 0.2), 1.2, 1, m.bag_white, None),
        (-1.62, -3.05, Vec3::new(0.3, 0.26, 0.28), 2.1, 4, m.bag_gray, None),
        (-0.5, -6.0, Vec3::new(0.32, 0.28, 0.3), 0.8, 0, m.bag_black, None),
        (-0.78, -5.72, Vec3::new(0.2, 0.18, 0.2), 1.7, 1, m.bag_white, None),
        (-0.3, -5.62, Vec3::new(0.15, 0.13, 0.15), 0.2, 5, m.bag_white, None),
        (-0.62, -5.85, Vec3::new(0.22, 0.18, 0.22), 2.9, 1, m.bag_blue, on(-0.62, -5.85, 0.22)),
        (-0.52, -8.1, Vec3::new(0.3, 0.26, 0.3), 2.6, 2, m.bag_white, None),
        (-0.82, -8.45, Vec3::new(0.26, 0.22, 0.25), 1.4, 4, m.bag_black, None),
        (-1.45, -9.35, Vec3::new(0.34, 0.3, 0.32), 4.0, 0, m.bag_black, None),
        (-0.95, -9.2, Vec3::new(0.25, 0.22, 0.24), 5.1, 1, m.bag_blue, None),
        (-1.25, -9.3, Vec3::new(0.19, 0.17, 0.19), 3.3, 5, m.bag_white, on(-1.25, -9.3, 0.3)),
        (-1.5, -6.8, Vec3::new(0.27, 0.2, 0.28), 0.4, 1, m.bag_black, Some(g_dump + 1.255)),
        (-1.65, -14.2, Vec3::new(0.3, 0.27, 0.29), 0.9, 0, m.bag_black, None),
        (-1.78, -13.8, Vec3::new(0.22, 0.2, 0.22), 2.0, 1, m.bag_white, None),
        (1.72, -24.3, Vec3::new(0.28, 0.26, 0.28), 2.2, 0, m.bag_gray, Some(CURB_H)),
        (1.8, -23.85, Vec3::new(0.18, 0.16, 0.18), 1.1, 5, m.bag_white, Some(CURB_H)),
        (1.78, -13.3, Vec3::new(0.24, 0.21, 0.23), 0.2, 1, m.bag_white, Some(CURB_H)),
        (1.72, 5.6, Vec3::new(0.32, 0.28, 0.3), 0.6, 0, m.bag_black, Some(CURB_H)),
        (1.8, 6.1, Vec3::new(0.22, 0.2, 0.22), 2.2, 1, m.bag_white, Some(CURB_H)),
        (1.62, 5.85, Vec3::new(0.2, 0.17, 0.2), 1.3, 4, m.bag_gray, Some(CURB_H + 0.2)),
    ];
    for (k, &(x, z, size, yaw, st, mat, base)) in bags.iter().enumerate() {
        let g = base.unwrap_or_else(|| ground_height(x, z).max(WATER_Y) - 0.012);
        let tilt = Quat::from_rotation_x(0.12 * (hash(k as i32, 1, 9) - 0.5)) * Quat::from_rotation_z(0.12 * (hash(k as i32, 2, 9) - 0.5));
        let xf = Affine3A::from_scale_rotation_translation(size, Quat::from_rotation_y(yaw) * tilt, Vec3::new(x, g, z));
        place(scene, meshes[st].0, mat, xf, &format!("trash bag {k}"));
    }
    let (x, z) = (-1.35, -7.7);
    let base = g_dump + 1.0;
    let size_y = (under_lid(x) - base) / meshes[0].1;
    let xf = Affine3A::from_scale_rotation_translation(Vec3::new(0.3, size_y, 0.3), Quat::from_rotation_y(1.9), Vec3::new(x, base, z));
    place(scene, meshes[0].0, m.bag_gray, xf, "trash bag propping the dumpster lid");
    let mut s = sheet(Vec2::new(0.45, 0.32), 0.02, 361);
    world_uvs(&mut s);
    let rot = Quat::from_rotation_z(1.05) * Quat::from_rotation_y(0.2);
    b.raw("dumpster overflow cardboard", m.cardboard)
        .add(&s, Affine3A::from_rotation_translation(rot, Vec3::new(-0.98, g_dump + 1.12, -7.35)));
    let spill = b.get("spilled takeaway boxes", m.carton);
    let mut rng = rng(2718);
    for k in 0..6 {
        let p = Vec2::new(-0.35, -8.35) + Vec2::new(rng.range(-0.3, 0.35), rng.range(-0.4, 0.25));
        let g = ground_height(p.x, p.y).max(WATER_Y);
        let size = Vec3::new(rng.range(0.07, 0.12), rng.range(0.05, 0.08), rng.range(0.08, 0.13));
        let rot = Quat::from_rotation_y(rng.range(0.0, TAU)) * Quat::from_rotation_x(if k % 3 == 0 { 1.4 } else { 0.06 });
        spill.rounded_box(size, 0.006, 1, rest_on(&mesh::rounded_box(size, 0.006, 1), rot, Vec3::new(p.x, g - 0.003, p.y)));
    }
    Ok(())
}

fn crate_mesh(hx: f32, hy: f32, hz: f32, broken: bool, solid: bool) -> (Mesh, Mesh) {
    let (mut up, mut low) = (MeshBuilder::new(), MeshBuilder::new());
    let slat = |c: &mut MeshBuilder, lo: Vec3, hi: Vec3| {
        c.rounded_box((hi - lo).abs(), 0.003, 1, at((lo + hi) * 0.5));
    };
    for (sx, sz) in [(-1.0f32, -1.0f32), (1.0, -1.0), (-1.0, 1.0), (1.0, 1.0)] {
        slat(&mut up, Vec3::new(sx * hx, 0.03, sz * hz), Vec3::new(sx * (hx - 0.035), hy, sz * (hz - 0.035)));
        slat(&mut low, Vec3::new(sx * hx, 0.0, sz * hz), Vec3::new(sx * (hx - 0.035), 0.03, sz * (hz - 0.035)));
    }
    let bands = [(0.02, 0.09), (0.12, 0.19), (0.23, hy - 0.01)];
    for sz in [-1.0f32, 1.0] {
        if solid {
            for (y0, y1) in [(0.0, 0.1), (0.1, hy * 0.6), (hy * 0.78, hy)] {
                let c = if y0 < 0.05 { &mut low } else { &mut up };
                slat(c, Vec3::new(-hx, y0, sz * hz), Vec3::new(hx, y1, sz * (hz - 0.01)));
            }
            for sx in [-1.0f32, 1.0] {
                slat(&mut up, Vec3::new(sx * hx, hy * 0.6, sz * hz), Vec3::new(sx * (hx * 0.4), hy * 0.78, sz * (hz - 0.01)));
            }
            continue;
        }
        for (k, &(y0, y1)) in bands.iter().enumerate() {
            if broken && sz > 0.0 && k == 1 {
                continue;
            }
            let x1 = if broken && sz > 0.0 && k == 2 { hx * 0.2 } else { hx };
            let c = if k == 0 { &mut low } else { &mut up };
            slat(c, Vec3::new(-hx, y0, sz * hz), Vec3::new(x1, y1, sz * (hz - 0.012)));
        }
    }
    for sx in [-1.0f32, 1.0] {
        for (k, (y0, y1)) in [(0.02, 0.13), (0.19, hy - 0.01)].into_iter().enumerate() {
            let c = if k == 0 { &mut low } else { &mut up };
            slat(c, Vec3::new(sx * hx, y0, -hz + 0.012), Vec3::new(sx * (hx - 0.012), y1, hz - 0.012));
        }
    }
    for zc in [-0.65f32, 0.0, 0.65] {
        slat(&mut low, Vec3::new(-hx + 0.012, 0.0, zc * hz - 0.035), Vec3::new(hx - 0.012, 0.012, zc * hz + 0.035));
    }
    let (mut a, mut bb) = (up.build(), low.build());
    world_uvs(&mut a);
    world_uvs(&mut bb);
    (a, bb)
}

fn produce_box(size: Vec3, seed: u32) -> Mesh {
    let h = size * 0.5;
    let mut mb = MeshBuilder::new();
    let n = 8;
    let panels = [
        (Vec3::new(-h.x, 0.0, -h.z), Vec3::X * size.x, Vec3::Z * size.z),
        (Vec3::new(-h.x, 0.0, -h.z), Vec3::X * size.x, Vec3::Y * size.y),
        (Vec3::new(-h.x, 0.0, h.z), Vec3::X * size.x, Vec3::Y * size.y),
        (Vec3::new(-h.x, 0.0, -h.z), Vec3::Z * size.z, Vec3::Y * size.y),
        (Vec3::new(h.x, 0.0, -h.z), Vec3::Z * size.z, Vec3::Y * size.y),
    ];
    let corner = Vec3::new(h.x, size.y, h.z);
    for (k, &(o, u, v)) in panels.iter().enumerate() {
        let mut pos = Vec::new();
        for j in 0..=n {
            for i in 0..=n {
                let (fu, fv) = (i as f32 / n as f32, j as f32 / n as f32);
                let mut p = o + u * fu + v * fv;
                let inward = -Vec3::new(p.x, 0.0, p.z).normalize_or(Vec3::X);
                let sag = 0.025 * (fu * (1.0 - fu) * 4.0) * fv * (0.5 + noise2(Vec2::new(fu * 3.0 + k as f32, fv * 3.0), seed));
                if k > 0 {
                    p += inward * sag;
                }
                let d = p.distance(corner);
                let c = smooth(size.y * 0.9, 0.0, d);
                p += (Vec3::NEG_Y * 0.6 + inward * 0.4) * c * size.y * 0.45;
                pos.push(p);
            }
        }
        let w = n + 1;
        let idx = (0..n)
            .flat_map(|j| {
                (0..n).flat_map(move |i| [j * w + i, j * w + i + 1, (j + 1) * w + i + 1, j * w + i, (j + 1) * w + i + 1, (j + 1) * w + i])
            })
            .collect();
        let panel = Mesh::new(pos, idx);
        let mut back = panel.clone();
        for t in back.indices.as_chunks_mut::<3>().0 {
            t.swap(1, 2);
        }
        back.compute_normals();
        mb.add(&panel, I).add(&back, at(Vec3::ZERO));
    }
    let mut m = mb.build();
    world_uvs(&mut m);
    m
}

fn crates(scene: &mut Scene, b: &mut Batch, m: &Mats) -> rrender::Result<()> {
    let (hx, hy, hz) = (0.25f32, 0.31f32, 0.18f32);
    let mut ids = Vec::new();
    for (broken, solid, size) in
        [(false, false, Vec3::new(hx, hy, hz)), (true, false, Vec3::new(hx, hy, hz)), (false, true, Vec3::new(0.3, 0.24, 0.2))]
    {
        let (up, low) = crate_mesh(size.x, size.y, size.z, broken, solid);
        ids.push((scene.add_mesh(up)?, scene.add_mesh(low)?));
    }
    let foot = |x: f32, z: f32| {
        [(-0.2f32, -0.26f32), (0.2, -0.26), (-0.2, 0.26), (0.2, 0.26)]
            .iter()
            .map(|&(dx, dz)| ground_height(x + dx, z + dz))
            .fold(f32::MIN, f32::max)
    };
    let a = foot(-1.62, -1.45);
    let bb = foot(-1.6, -2.0);
    let side = Quat::from_rotation_x(FRAC_PI_2);
    let placements = [
        (0, Vec3::new(-1.62, a, -1.45), Quat::from_rotation_y(FRAC_PI_2 + 0.04)),
        (1, Vec3::new(-1.6, bb, -2.0), Quat::from_rotation_y(FRAC_PI_2 - 0.07)),
        (0, Vec3::new(-1.63, a.max(bb) + hy, -1.74), Quat::from_rotation_y(FRAC_PI_2 + 0.16) * Quat::from_rotation_z(0.03)),
        (1, Vec3::new(1.7, CURB_H + hz, -9.9), Quat::from_rotation_y(0.3) * side),
        (2, Vec3::new(-1.72, ground_height(-1.72, -12.8).max(WATER_Y), -12.8), Quat::from_rotation_y(1.7)),
        (0, Vec3::new(0.55, ground_height(0.55, 11.72).max(WATER_Y) + 0.004, 11.72), Quat::from_rotation_y(0.1)),
    ];
    for (k, &(v, p, rot)) in placements.iter().enumerate() {
        let xf = Affine3A::from_rotation_translation(rot, p);
        place(scene, ids[v].0, m.wood, xf, &format!("wooden crate {k}"));
        place(scene, ids[v].1, m.wood_wet, xf, &format!("wooden crate {k} wet bottom"));
    }
    for (k, &(x, z, size, yaw)) in [
        (-1.7f32, -4.25f32, Vec3::new(0.42, 0.28, 0.32), 0.3f32),
        (0.95, -12.75, Vec3::new(0.5, 0.3, 0.36), 1.2),
        (1.72, -19.6, Vec3::new(0.4, 0.26, 0.3), 2.0),
    ]
    .iter()
    .enumerate()
    {
        let g = if x > WALK_X { CURB_H } else { ground_height(x, z).max(WATER_Y) - 0.004 };
        let mesh = produce_box(size, 400 + k as u32);
        b.raw("soggy cardboard boxes", m.cardboard).add(&mesh, at_yaw(Vec3::new(x, g, z), yaw));
    }
    Ok(())
}

fn bicycle(b: &mut Batch, m: &Mats) {
    let xf = at(Vec3::new(1.64, CURB_H, -1.0)) * Affine3A::from_rotation_y(FRAC_PI_2) * Affine3A::from_rotation_x(-0.1);
    let mut frame = MeshBuilder::new();
    let mut chrome = MeshBuilder::new();
    let mut rubber = MeshBuilder::new();
    let mut dark = MeshBuilder::new();
    let v = Vec3::new;
    for ax in [0.0f32, 1.04] {
        let c = v(ax, 0.34, 0.0);
        let ring = |r: f32| (0..64).map(|k| c + (Vec2::from_angle(TAU * k as f32 / 64.0) * r).extend(0.0)).collect::<Vec<_>>();
        rubber.add(&mesh::tube(&ring(0.32), 0.02, 10, true), I);
        chrome.add(&mesh::tube(&ring(0.298), 0.009, 6, true), I);
        chrome.add(&mesh::tube(&ring(0.285), 0.005, 6, true), I);
        chrome.add(&Mesh::cylinder(0.022, 0.11, 12), Affine3A::from_rotation_translation(Quat::from_rotation_x(FRAC_PI_2), c));
        for k in 0..28 {
            let a = TAU * k as f32 / 28.0;
            let side = if k % 2 == 0 { 0.035 } else { -0.035 };
            let hub = c + v(a.cos() * 0.028, a.sin() * 0.028, side);
            let bb = a + if k % 4 < 2 { 0.4 } else { -0.4 };
            let rim = c + v(bb.cos() * 0.29, bb.sin() * 0.29, 0.0);
            chrome.add(&mesh::tube(&[hub, rim], 0.0012, 3, false), I);
        }
        let (a0, a1) = if ax == 0.0 { (0.3f32, 2.6f32) } else { (0.2, 2.2) };
        let arc: Vec<Vec3> = (0..=24).map(|k| c + (Vec2::from_angle(a0 + (a1 - a0) * k as f32 / 24.0) * 0.36).extend(0.0)).collect();
        let arc: Vec<Vec3> =
            arc.iter().enumerate().map(|(k, p)| *p + Vec3::Z * if ax > 0.5 { 0.03 * (k as f32 / 24.0).powi(2) } else { 0.0 }).collect();
        dark.add(&mesh::tube(&arc, 0.022, 10, false), Affine3A::IDENTITY);
    }
    let bbk = v(0.42, 0.29, 0.0);
    let st = v(0.32, 0.82, 0.0);
    let (ht, hb) = (v(0.895, 0.86, 0.0), v(0.945, 0.66, 0.0));
    frame.tube(&[bbk, st], 0.015, 10, false);
    frame.tube(&[v(0.33, 0.79, 0.0), v(0.9, 0.82, 0.0)], 0.014, 10, false);
    frame.tube(&[bbk, v(0.94, 0.69, 0.0)], 0.019, 10, false);
    frame.tube(&[hb, ht], 0.02, 10, false);
    for z in [-1.0f32, 1.0] {
        frame.tube(&[v(0.42, 0.29, z * 0.025), v(0.0, 0.34, z * 0.06)], 0.009, 8, false);
        frame.tube(&[v(0.33, 0.78, z * 0.02), v(0.0, 0.34, z * 0.06)], 0.008, 8, false);
        frame.tube(&fillet3(&[v(0.945, 0.65, z * 0.03), v(0.99, 0.48, z * 0.05), v(1.04, 0.34, z * 0.05)], false, 0.08), 0.011, 8, false);
    }
    frame.add(&Mesh::cylinder(0.024, 0.08, 12), Affine3A::from_rotation_translation(Quat::from_rotation_x(FRAC_PI_2), bbk));
    chrome.tube(&[ht, v(0.885, 0.96, 0.0), v(0.93, 0.98, 0.0)], 0.013, 8, false);
    let bar: Vec<Vec3> =
        [(0.8, 1.02, -0.3), (0.86, 1.0, -0.24), (0.93, 0.98, -0.1), (0.93, 0.98, 0.1), (0.86, 1.0, 0.24), (0.8, 1.02, 0.3)]
            .map(|(x, y, z)| v(x, y, z))
            .to_vec();
    chrome.tube(&fillet3(&bar, false, 0.05), 0.011, 8, false);
    for z in [-1.0f32, 1.0] {
        rubber.tube(&[v(0.85, 1.003, z * 0.25), v(0.79, 1.022, z * 0.305)], 0.016, 10, false);
        dark.add(&cube(v(0.86, 0.985, z * 0.2), v(0.96, 0.995, z * 0.22)), I);
    }
    chrome.tube(&[st, v(0.3, 0.92, 0.0)], 0.012, 8, false);
    let mut saddle = MeshBuilder::new();
    saddle.add(
        &Mesh::uv_sphere(1.0, 20, 10),
        Affine3A::from_scale_rotation_translation(v(0.13, 0.035, 0.08), Quat::IDENTITY, v(0.27, 0.955, 0.0)),
    );
    saddle.add(
        &Mesh::uv_sphere(1.0, 16, 8),
        Affine3A::from_scale_rotation_translation(v(0.09, 0.025, 0.035), Quat::IDENTITY, v(0.37, 0.95, 0.0)),
    );
    let ring: Vec<Vec3> = (0..48).map(|k| bbk + (Vec2::from_angle(TAU * k as f32 / 48.0) * 0.09).extend(0.065)).collect();
    chrome.tube(&ring, 0.004, 6, true);
    chrome.add(
        &Mesh::cylinder(0.085, 0.004, 32),
        Affine3A::from_rotation_translation(Quat::from_rotation_x(FRAC_PI_2), bbk + v(0.0, 0.0, 0.065)),
    );
    for (z, a) in [(0.078f32, -1.1f32), (-0.078, -1.1 + PI)] {
        let end = bbk + v(a.cos() * 0.17, a.sin() * 0.17, z);
        chrome.tube(&[bbk + v(0.0, 0.0, z), end], 0.011, 8, false);
        dark.add(&cube(end + v(-0.045, -0.01, z.signum() * 0.01), end + v(0.045, 0.012, z.signum() * 0.1)), I);
    }
    dark.add(&Mesh::cylinder(0.035, 0.012, 16), Affine3A::from_rotation_translation(Quat::from_rotation_x(FRAC_PI_2), v(0.0, 0.34, 0.062)));
    let chain = [(0.42, 0.38), (0.0, 0.376), (-0.034, 0.34), (0.0, 0.305), (0.42, 0.2), (0.51, 0.29)].map(|(x, y)| v(x, y, 0.064)).to_vec();
    dark.tube(&fillet3(&chain, true, 0.03), 0.0035, 6, true);
    dark.tube(&[v(0.4, 0.27, -0.035), v(0.28, 0.02, -0.17)], 0.008, 8, false);
    for z in [-1.0f32, 1.0] {
        dark.tube(&[v(-0.16, 0.72, z * 0.06), v(0.26, 0.74, z * 0.06)], 0.007, 6, false);
        dark.tube(&[v(0.0, 0.345, z * 0.068), v(-0.08, 0.72, z * 0.06)], 0.006, 6, false);
        dark.tube(&[v(0.26, 0.74, z * 0.06), v(0.31, 0.79, z * 0.02)], 0.006, 6, false);
    }
    for x in [-0.12f32, -0.02, 0.08, 0.18] {
        dark.tube(&[v(x, 0.725, -0.06), v(x, 0.725, 0.06)], 0.005, 6, false);
    }
    b.get("bicycle frame", m.bike_paint).add(&frame.build(), xf);
    b.get("bicycle chrome", m.chrome).add(&chrome.build(), xf);
    b.get("bicycle tires", m.rubber).add(&rubber.build(), xf);
    b.get("bicycle saddle", m.leather).add(&saddle.build(), xf);
    let bag =
        Affine3A::from_scale_rotation_translation(Vec3::new(0.16, 0.05, 0.1), Quat::from_rotation_z(0.05), Vec3::new(0.29, 0.965, 0.0));
    let mut film = Mesh::uv_sphere(1.0, 24, 12);
    for p in &mut film.positions {
        *p *= 1.0 + 0.12 * (noise2(Vec2::new(p.x * 4.0 + p.z * 3.0, p.y * 5.0), 77) - 0.5);
    }
    film.compute_normals();
    world_uvs(&mut film);
    b.raw("bicycle saddle bag", m.bag_blue).add(&film, xf * bag);
    let (a, c) = (v(0.4, 0.45, 0.0), v(0.36, 0.62, 0.0));
    let axis = (c - a).normalize();
    let ex = axis.cross(Vec3::Z).normalize();
    let coil: Vec<Vec3> = (0..=72)
        .map(|k| {
            let t = k as f32 / 72.0;
            let ang = t * TAU * 4.0;
            a.lerp(c, t) + (ex * ang.cos() + Vec3::Z * ang.sin()) * 0.03
        })
        .collect();
    b.get("bicycle cable lock", m.cable_lock).add(&mesh::tube(&coil, 0.007, 6, false), xf);
    b.get("bicycle drivetrain", m.chain).add(&dark.build(), xf);
}

fn sheet(size: Vec2, crumple: f32, seed: u32) -> Mesh {
    let n = 10;
    let mut f = mesh::heightfield(size, [n, n], |x, z| {
        let p = Vec2::new(x, z) / size.max_element();
        crumple * (noise2(p * 4.0, seed) - 0.5 + 0.5 * (noise2(p * 9.0, seed + 1) - 0.5)) + 0.0
    });
    let min = f.positions.iter().map(|p| p.y).fold(f32::INFINITY, f32::min);
    for p in &mut f.positions {
        p.y -= min;
    }
    let mut under = f.clone();
    for p in &mut under.positions {
        p.y -= 0.0015;
    }
    for t in under.indices.as_chunks_mut::<3>().0 {
        t.swap(1, 2);
    }
    for nrm in &mut under.normals {
        *nrm = -*nrm;
    }
    let mut mb = MeshBuilder::new();
    mb.add(&f, I).add(&under, I);
    mb.build()
}

fn leaf_atlas() -> Texture {
    let colors = [Vec3::new(0.42, 0.24, 0.1), Vec3::new(0.55, 0.4, 0.12), Vec3::new(0.25, 0.15, 0.08), Vec3::new(0.35, 0.32, 0.12)];
    images::texture(512, 512, move |u, v| {
        let k = ((u * 2.0).floor() + 2.0 * (v * 2.0).floor()) as usize;
        let p = Vec2::new((u * 2.0).fract() - 0.5, (v * 2.0).fract() - 0.5) * 2.0;
        let lobes = if k.is_multiple_of(2) { 0.12 * (p.y.atan2(p.x) * 5.0).cos() } else { 0.0 };
        let width = (0.55 + lobes) * (1.0 - p.y * p.y).max(0.0).sqrt() * (1.0 - 0.35 * p.y);
        let inside = p.x.abs() < width && p.y.abs() < 0.95;
        let rib = smooth(0.03, 0.0, p.x.abs()) + 0.5 * smooth(0.02, 0.0, ((p.x.abs() * 3.0 - p.y * 1.5 + 0.3).fract() - 0.5).abs() * 0.3);
        let n = noise2(p * 6.0 + Vec2::splat(k as f32 * 7.0), 160);
        let c = colors[k] * (0.7 + 0.5 * n) * (1.0 - 0.35 * rib.min(1.0));
        let stem = p.y > 0.85 && p.x.abs() < 0.03;
        [c.x, c.y, c.z, if inside || stem { 1.0 } else { 0.0 }]
    })
}

fn leaf(size: f32, curl: f32, k: u32, xf: Affine3A) -> Mesh {
    let (i0, j0) = ((k % 2) as f32 * 0.5, (k / 2 % 2) as f32 * 0.5);
    let mut pos = Vec::new();
    let mut uvs = Vec::new();
    for j in 0..=3 {
        for i in 0..=3 {
            let f = Vec2::new(i as f32, j as f32) / 3.0 - Vec2::splat(0.5);
            pos.push(xf.transform_point3(Vec3::new(f.x * size * 0.7, curl * (f.x * f.x * 2.0 + 0.5 * f.y * f.y), f.y * size)));
            uvs.push(Vec2::new(i0, j0) + (f + Vec2::splat(0.5)) * 0.5);
        }
    }
    let idx = (0..3u32)
        .flat_map(|j| {
            (0..3u32).flat_map(move |i| [j * 4 + i, (j + 1) * 4 + i, (j + 1) * 4 + i + 1, j * 4 + i, (j + 1) * 4 + i + 1, j * 4 + i + 1])
        })
        .collect();
    let mut m = Mesh::new(pos, idx).with_uvs(uvs);
    if m.normals.iter().map(|n| n.y).sum::<f32>() < 0.0 {
        for t in m.indices.as_chunks_mut::<3>().0 {
            t.swap(1, 2);
        }
        m.compute_normals();
    }
    m
}

fn drift_spot(rng: &mut HashRng) -> (f32, f32, f32) {
    let gauss = |rng: &mut HashRng| (rng.f() + rng.f() + rng.f() - 1.5) * 0.8;
    let clump = |rng: &mut HashRng, seed: i32| {
        let c = (rng.f() * 14.0) as i32;
        -24.0 + 35.5 * hash(c, seed, 170) + gauss(rng) * 0.7
    };
    loop {
        let r = rng.f();
        let (x, z) = if r < 0.3 {
            (-WALL_X + 0.03 + (gauss(rng).abs() * 0.18).min(0.5), clump(rng, 1))
        } else if r < 0.52 {
            (CURB_X - 0.02 - (gauss(rng).abs() * 0.12).min(0.35), clump(rng, 2))
        } else if r < 0.62 {
            let a = Vec2::from_angle(rng.range(0.0, TAU)) * rng.range(0.32, 0.8);
            (GRATE.x + a.x, GRATE.y + a.y * 1.3)
        } else if r < 0.7 {
            (rng.range(-1.9, -1.0), rng.range(-8.15, -6.35))
        } else if r < 0.78 {
            (WALL_X - 0.03 - (gauss(rng).abs() * 0.12).min(0.5), clump(rng, 3))
        } else if r < 0.88 {
            let p = PUDDLES[(rng.f() * PUDDLES.len() as f32) as usize % PUDDLES.len()];
            (p.0 + rng.range(-0.5, 0.5) * p.2, p.1 + rng.range(-0.5, 0.5) * p.3)
        } else if r < 0.93 {
            let a = Vec2::from_angle(rng.range(0.0, TAU)) * rng.range(0.42, 0.7);
            (MANHOLE.x + a.x, MANHOLE.y + a.y)
        } else {
            (rng.range(-1.9, CURB_X - 0.05), rng.range(-24.0, 11.3))
        };
        if !(-24.5..11.5).contains(&z) || (x < -1.6 && z > 1.0 && z < 2.45) {
            continue;
        }
        if x > WALK_X {
            let near_bike = z < -0.5 && z > -2.5;
            let by_props = (z < -9.5 && z > -10.4) || (z < -12.2 && z > -13.3) || (z < -15.9 && z > -17.0) || (z > 3.8 && z < 6.5);
            if x < WALL_X - 0.02 && !near_bike && !by_props {
                return (x, z, CURB_H);
            }
            continue;
        }
        if x < -WALL_X + 0.02 || x > CURB_X - 0.01 {
            continue;
        }
        let g = (Vec2::new(x, z) - GRATE).abs() - GRATE_HALF - Vec2::splat(0.06);
        let in_crates = x < -1.3 && z < -1.1 && z > -2.4;
        let under_bags = x < -1.0 && ((z < -0.1 && z > -0.95) || (z < -8.9 && z > -9.75));
        if (g.x > 0.0 || g.y > 0.0) && !in_crates && !under_bags {
            return (x, z, ground_height(x, z).max(WATER_Y));
        }
    }
}

fn litter(scene: &mut Scene, b: &mut Batch, m: &Mats) -> rrender::Result<()> {
    let mut rng = rng(4242);
    let profile = [(0.0, 0.0), (0.026, 0.0), (0.033, 0.008), (0.033, 0.108), (0.027, 0.119), (0.027, 0.122), (0.0, 0.12)];
    let can_mesh = |k: u32, crush: bool| -> Mesh {
        let mut mesh = mesh::lathe(&profile.map(|(r, y)| Vec2::new(r, y)), 24);
        for (p, uv) in mesh.positions.iter_mut().zip(&mut mesh.uvs) {
            uv.y = (k as f32 + (uv.y / 0.15).clamp(0.0, 0.999)) / 4.0;
            if crush {
                let squash = 0.45 + 0.25 * noise2(Vec2::new(p.x * 60.0, p.z * 60.0), 7 + k);
                p.y *= squash;
                p.x *= 1.0 + 0.4 * (0.06 - p.y).max(0.0) * 10.0 * (noise2(Vec2::new(p.y * 80.0, p.z * 40.0), 8 + k) - 0.3);
            } else {
                let n = noise2(Vec2::new(p.y * 50.0, p.x * 40.0 + p.z * 25.0), 9 + k);
                let f = 1.0 - 0.15 * smooth(0.62, 0.85, n);
                p.x *= f;
                p.z *= f;
            }
        }
        mesh.compute_normals();
        mesh
    };
    let cans: Vec<(MeshId, MeshId)> =
        (0..4).map(|k| Ok((scene.add_mesh(can_mesh(k, false))?, scene.add_mesh(can_mesh(k, true))?))).collect::<rrender::Result<_>>()?;
    let mut bottle = MeshBuilder::new();
    let bp = [(0.0, 0.0), (0.032, 0.0), (0.034, 0.01), (0.034, 0.15), (0.028, 0.18), (0.012, 0.22), (0.012, 0.25), (0.0, 0.25)];
    bottle.lathe(&bp.map(|(r, y)| Vec2::new(r, y)), 20, I);
    let bottle = scene.add_mesh(bottle.build())?;
    let cup_profile = [(0.0, 0.0), (0.028, 0.0), (0.04, 0.11), (0.042, 0.112), (0.038, 0.112), (0.026, 0.004), (0.0, 0.004)];
    let crush = |mesh: &mut Mesh, seed: u32| {
        for p in &mut mesh.positions {
            let f = 0.45 + 0.35 * noise2(Vec2::new(p.y * 30.0, seed as f32), seed);
            p.x *= f + (1.0 - f) * (1.0 - p.y / 0.112);
            p.z *= 1.0 + 0.15 * (1.0 - f);
        }
        mesh.compute_normals();
    };
    let mut cups = Vec::new();
    for k in 0..3u32 {
        let mut body = mesh::lathe(&cup_profile.map(|(r, y)| Vec2::new(r, y)), 24);
        let mut band = mesh::lathe(&[Vec2::new(0.0335, 0.04), Vec2::new(0.0385, 0.08)], 24);
        crush(&mut body, 180 + k);
        crush(&mut band, 180 + k);
        let mut mb = MeshBuilder::new();
        mb.add(&body, I);
        if k == 1 {
            mb.lathe(&[Vec2::new(0.0, 0.118), Vec2::new(0.044, 0.114), Vec2::new(0.044, 0.108), Vec2::new(0.0, 0.108)], 24, I);
        }
        cups.push((scene.add_mesh(mb.build())?, scene.add_mesh(band)?));
    }
    let butt = scene.add_mesh(Mesh::cylinder(0.004, 0.028, 8))?;
    let wrappers: Vec<MeshId> =
        (0..3).map(|k| scene.add_mesh(sheet(Vec2::new(0.1, 0.07), 0.025, 300 + k))).collect::<rrender::Result<_>>()?;
    let papers: Vec<MeshId> = (0..2).map(|k| scene.add_mesh(sheet(Vec2::new(0.3, 0.22), 0.05, 310 + k))).collect::<rrender::Result<_>>()?;

    let up = |y: f32, yaw: f32, p: Vec3| at_yaw(p + Vec3::Y * y, yaw);
    let lying = |yaw: f32, roll: f32, r: f32, p: Vec3| {
        Affine3A::from_rotation_translation(
            Quat::from_rotation_y(yaw) * Quat::from_rotation_x(FRAC_PI_2) * Quat::from_rotation_y(roll),
            p + Vec3::Y * r,
        )
    };
    for k in 0..16 {
        let (x, z, g) = drift_spot(&mut rng);
        let p = Vec3::new(x, g - 0.002, z);
        let (can, crushed) = cans[(k * 3 + k / 4) % 4];
        let mat = m.can;
        let (yaw, roll) = (rng.range(0.0, TAU), rng.range(0.0, TAU));
        match k % 3 {
            0 => place(scene, can, mat, lying(yaw, roll, 0.033, p - Vec3::Y * 0.004), &format!("litter can {k}")),
            1 => place(scene, crushed, mat, up(0.0, yaw, p), &format!("litter crushed can {k}")),
            _ => place(scene, crushed, mat, lying(yaw, roll, 0.03, p - Vec3::Y * 0.006), &format!("litter crushed can {k}")),
        }
    }
    for k in 0..4 {
        let (x, z, g) = drift_spot(&mut rng);
        place(scene, bottle, m.bottle, lying(rng.range(0.0, TAU), 0.0, 0.032, Vec3::new(x, g - 0.002, z)), &format!("litter bottle {k}"));
    }
    let cup_at = |scene: &mut Scene, k: usize, p: Vec3, yaw: f32| {
        let (body, band) = cups[k % cups.len()];
        let xf = lying(yaw, 0.3, 0.03, p);
        place(scene, body, m.cup, xf, &format!("litter cup {k}"));
        place(scene, band, m.wrappers[2], xf, &format!("litter cup {k} band"));
    };
    for k in 0..5 {
        let (x, z, g) = drift_spot(&mut rng);
        cup_at(scene, k, Vec3::new(x, g - 0.004, z), rng.range(0.0, TAU));
    }
    cup_at(scene, 5, Vec3::new(1.62, CURB_H - 0.002, -14.05), 0.7);
    place(scene, cans[1].1, m.can, up(0.0, 1.1, Vec3::new(1.85, CURB_H, -13.6)), "litter crushed can on the sidewalk");
    for k in 0..6u32 {
        let (x, z, g) = drift_spot(&mut rng);
        let mut film = sheet(Vec2::new(rng.range(0.15, 0.35), rng.range(0.12, 0.25)), 0.05, 350 + k);
        world_uvs(&mut film);
        let mat = [m.bag_white, m.bag_blue, m.bag_black][k as usize % 3];
        b.raw("plastic film shreds", mat).add(&film, at_yaw(Vec3::new(x, g - 0.01, z), rng.range(0.0, TAU)));
    }
    let (px, pz) = (0.05f32, -9.35f32);
    let pg = ground_height(px, pz).max(WATER_Y);
    let pizza = at_yaw(Vec3::new(px, pg, pz), 0.4);
    let pb = b.get("pizza box", m.cardboard);
    pb.rounded_box(Vec3::new(0.4, 0.035, 0.4), 0.004, 1, pizza * at(Vec3::new(0.0, 0.0175, 0.0)));
    pb.rounded_box(
        Vec3::new(0.4, 0.006, 0.4),
        0.002,
        1,
        pizza * at(Vec3::new(0.0, 0.035, -0.2)) * Affine3A::from_rotation_x(-0.45) * at(Vec3::new(0.0, 0.003, 0.2)),
    );
    let mut butts = Vec::new();
    for _ in 0..70 {
        butts.push(drift_spot(&mut rng));
    }
    for _ in 0..22 {
        let p = Vec2::new(rng.range(WALK_X + 0.05, WALL_X - 0.05), -15.15 + rng.range(-0.9, 0.9) * rng.f());
        butts.push((p.x, p.y, CURB_H));
    }
    for (k, &(x, z, g)) in butts.iter().enumerate() {
        let xf = Affine3A::from_rotation_translation(
            Quat::from_rotation_y(rng.range(0.0, TAU)) * Quat::from_rotation_z(FRAC_PI_2),
            Vec3::new(x, g + 0.003, z),
        );
        place(scene, butt, if k % 3 == 0 { m.paper } else { m.butt_filter }, xf, &format!("litter cigarette butt {k}"));
    }
    for k in 0..20 {
        let (x, z, g) = drift_spot(&mut rng);
        let xf = at_yaw(Vec3::new(x, g - 0.004, z), rng.range(0.0, TAU));
        place(scene, wrappers[k % 3], m.wrappers[k % 3], xf, &format!("litter wrapper {k}"));
    }
    for k in 0..7 {
        let (x, z, g) = drift_spot(&mut rng);
        let xf = at_yaw(Vec3::new(x, g - 0.008, z), rng.range(0.0, TAU));
        place(scene, papers[k % 2], m.paper, xf, &format!("litter paper {k}"));
    }
    let leaves = b.raw("wet leaves", m.leaves);
    for k in 0..260u32 {
        let (x, z, g) = drift_spot(&mut rng);
        let size = rng.range(0.035, 0.09);
        let rot = Quat::from_rotation_y(rng.range(0.0, TAU)) * Quat::from_rotation_x(rng.range(-0.15, 0.15));
        let lift = if g <= WATER_Y + 1e-4 { 0.0012 } else { 0.0025 };
        leaves.add(&leaf(size, rng.range(-0.01, 0.015), k % 4, Affine3A::from_rotation_translation(rot, Vec3::new(x, g + lift, z))), I);
    }
    let shapes: Vec<Mesh> = (0..4).map(|k| pebble(190 + k, 1.0)).collect();
    let peb = b.get("grit and pebbles", m.pebbles);
    for k in 0..240 {
        let (x, z, g) = if k < 50 {
            let a = Vec2::from_angle(rng.range(0.0, TAU)) * rng.range(0.2, 0.45);
            let p = POTHOLE + a;
            (p.x, p.y, ground_height(p.x, p.y))
        } else {
            drift_spot(&mut rng)
        };
        let s = rng.range(0.003, if k < 50 { 0.02 } else { 0.012 });
        peb.add(
            &shapes[k % 4],
            Affine3A::from_scale_rotation_translation(
                Vec3::splat(s),
                Quat::from_rotation_y(rng.range(0.0, TAU)),
                Vec3::new(x, g + s * 0.25, z),
            ),
        );
    }
    for k in 0..36 {
        let (c, spread) = if k < 26 { (Vec2::new(0.95, -6.3), 0.35) } else { (Vec2::new(-1.7, -15.0), 0.25) };
        let p = c + Vec2::new(rng.range(-1.0, 1.0), rng.range(-1.0, 1.0)) * spread * rng.f();
        let g = ground_height(p.x, p.y).max(WATER_Y);
        let rot = Quat::from_rotation_y(rng.range(0.0, TAU)) * Quat::from_rotation_x(rng.range(-0.1, 0.1));
        let mat = m.glass_shards[(k / 26) % 2];
        b.get("broken glass", mat).add(
            &shard(500 + k as u32, rng.range(0.006, 0.028)),
            Affine3A::from_rotation_translation(rot, Vec3::new(p.x, g + 0.0005, p.y)),
        );
    }
    let gum = b.get("chewing gum", m.gum);
    for _ in 0..45 {
        let (x, z) = if rng.f() < 0.6 {
            (rng.range(WALK_X + 0.03, WALL_X - 0.05), rng.range(-24.0, 3.0))
        } else {
            (rng.range(-1.6, 1.0), rng.range(-6.0, 2.5))
        };
        let y = if x > WALK_X { CURB_H + 0.0008 } else { ground_height(x, z) + 0.0015 };
        if y < WATER_Y + 0.002 {
            continue;
        }
        let r = rng.range(0.006, 0.014);
        gum.add(
            &Mesh::cylinder(1.0, 1.0, 10),
            Affine3A::from_scale_rotation_translation(Vec3::new(r, 0.0015, r * rng.range(0.8, 1.2)), Quat::IDENTITY, Vec3::new(x, y, z)),
        );
    }
    let cards = b.raw("flattened cardboard", m.cardboard);
    let lean = [
        (-1.93f32, -10.2f32, 0.25f32, Vec2::new(0.9, 0.7)),
        (1.93, -17.3, -0.2, Vec2::new(0.8, 1.0)),
        (-1.93, -5.6, 0.18, Vec2::new(0.6, 0.5)),
    ];
    for (k, &(x, z, tilt, size)) in lean.iter().enumerate() {
        let side = x.signum();
        let base_y = if side > 0.0 { CURB_H } else { ground_height(x, z).max(WATER_Y) };
        let mut s = sheet(size, 0.01, 330 + k as u32);
        world_uvs(&mut s);
        let rot = Quat::from_rotation_z(-side * (FRAC_PI_2 - tilt.abs())) * Quat::from_rotation_y(0.0);
        let p = Vec3::new(x - side * (size.y * 0.5 * tilt.abs().sin() + 0.01), base_y + size.y * 0.5 * (FRAC_PI_2 - tilt.abs()).sin(), z);
        cards.add(&s, Affine3A::from_rotation_translation(rot * Quat::from_rotation_y(FRAC_PI_2), p));
    }
    for k in 0..3 {
        let (x, z) = [(-0.75f32, -8.7f32), (-1.2, -3.4), (0.9, -12.3)][k];
        let g = ground_height(x, z).max(WATER_Y);
        let s = sheet(Vec2::new(0.7, 0.5), 0.02, 340 + k as u32);
        cards.add(&s, at_yaw(Vec3::new(x, g - 0.006, z), 0.7 * k as f32 + 0.3));
    }
    Ok(())
}

fn drum(b: &mut Batch, m: &Mats) {
    let (x, z) = (-1.45f32, 11.64f32);
    let g = ground_height(x, z).max(WATER_Y) - 0.003;
    let d = b.get("grease drum", m.drum);
    let r = 0.29;
    d.lathe(
        &[
            Vec2::new(0.0, 0.0),
            Vec2::new(r - 0.01, 0.0),
            Vec2::new(r, 0.01),
            Vec2::new(r, 0.87),
            Vec2::new(r - 0.01, 0.88),
            Vec2::new(0.0, 0.875),
        ],
        32,
        Affine3A::from_rotation_translation(Quat::from_rotation_z(0.015), Vec3::new(x, g, z)),
    );
    for y in [0.02f32, 0.3, 0.59, 0.86] {
        let ring: Vec<Vec3> = mesh::circle(r + 0.004, 40).iter().map(|q| Vec3::new(x + q.x, g + y, z + q.y)).collect();
        d.tube(&ring, 0.008, 6, true);
    }
}

fn clutter(scene: &mut Scene, b: &mut Batch, m: &Mats) -> rrender::Result<()> {
    let lean: f32 = 0.25;
    let up = Vec3::new(lean, (1.0 - lean * lean).sqrt(), 0.0);
    let thick = Vec3::new(-up.y, up.x, 0.0);
    let base = Vec3::new(WALL_X - 0.005 - 1.2 * lean, CURB_H, -12.75);
    let frame = Affine3A::from_mat3_translation(Mat3::from_cols(up, thick, Vec3::Z), base);
    let mut p = MeshBuilder::new();
    let board = |p: &mut MeshBuilder, lo: Vec3, hi: Vec3, k: i32| {
        let rot = Quat::from_rotation_y(0.01 * (hash(k, 0, 71) - 0.5)) * Quat::from_rotation_x(0.01 * (hash(k, 1, 71) - 0.5));
        p.rounded_box((hi - lo).abs(), 0.003, 1, Affine3A::from_rotation_translation(rot, (lo + hi) * 0.5));
    };
    for (k, w) in [-0.45f32, 0.0, 0.45].iter().enumerate() {
        board(&mut p, Vec3::new(0.0, 0.022, w - 0.05), Vec3::new(1.2, 0.122, w + 0.05), k as i32);
    }
    for k in 0..7 {
        if k == 4 {
            continue;
        }
        let h = 0.05 + k as f32 * 0.183;
        let short = if k == 2 { 0.25 } else { 0.0 };
        board(&mut p, Vec3::new(h - 0.05, 0.122, -0.5 + short), Vec3::new(h + 0.05, 0.144, 0.5), 10 + k);
    }
    for (k, h) in [0.05f32, 0.6, 1.15].iter().enumerate() {
        board(&mut p, Vec3::new(h - 0.05, 0.0, -0.5), Vec3::new(h + 0.05, 0.022, 0.5), 20 + k as i32);
    }
    let mut mesh = p.build();
    world_uvs(&mut mesh);
    b.raw("pallet", m.wood).add(&mesh, frame);

    let mut c = MeshBuilder::new();
    let (hx, hz, hy) = (0.165f32, 0.165f32, 0.28f32);
    for (sx, sz) in [(-1.0f32, -1.0f32), (1.0, -1.0), (-1.0, 1.0), (1.0, 1.0)] {
        c.add(&cube(Vec3::new(sx * hx, 0.0, sz * hz), Vec3::new(sx * (hx - 0.025), hy, sz * (hz - 0.025))), I);
    }
    for y in [0.0f32, 0.12, 0.25] {
        let t = if y > 0.2 { 0.03 } else { 0.015 };
        for sz in [-1.0f32, 1.0] {
            c.add(&cube(Vec3::new(-hx, y, sz * hz), Vec3::new(hx, y + t, sz * (hz - 0.008))), I);
        }
        for sx in [-1.0f32, 1.0] {
            c.add(&cube(Vec3::new(sx * hx, y, -hz), Vec3::new(sx * (hx - 0.008), y + t, hz)), I);
        }
    }
    for k in 1..6 {
        let f = -1.0 + k as f32 / 3.0;
        for s in [-1.0f32, 1.0] {
            c.add(&cube(Vec3::new(f * hx - 0.006, 0.0, s * hz), Vec3::new(f * hx + 0.006, hy, s * (hz - 0.008))), I);
            c.add(&cube(Vec3::new(s * hx, 0.0, f * hz - 0.006), Vec3::new(s * (hx - 0.008), hy, f * hz + 0.006)), I);
        }
        c.add(&cube(Vec3::new(-hx, 0.0, f * hz - 0.008), Vec3::new(hx, 0.012, f * hz + 0.008)), I);
    }
    let crate_mesh = scene.add_mesh(c.build())?;
    for (k, &(x, z, y, yaw, flip)) in [
        (1.72f32, -16.25f32, CURB_H, 0.2f32, false),
        (1.7, -16.27, CURB_H + hy + 0.004, 0.45, false),
        (1.68, -16.75, CURB_H + hy, -0.3, true),
    ]
    .iter()
    .enumerate()
    {
        let rot = Quat::from_rotation_y(yaw) * if flip { Quat::from_rotation_x(PI) } else { Quat::IDENTITY };
        place(
            scene,
            crate_mesh,
            m.crate_plastic[k % 2],
            Affine3A::from_rotation_translation(rot, Vec3::new(x, y, z)),
            &format!("milk crate {k}"),
        );
    }

    let ring: Vec<Vec3> = mesh::circle(0.26, 40).iter().map(|q| Vec3::new(0.0, q.x, q.y)).collect();
    let mut tire = mesh::tube(&ring, 0.1, 16, true);
    for p in &mut tire.positions {
        let r = Vec2::new(p.y, p.z).length();
        p.x *= 0.8;
        let t = (r - 0.26) * 0.15;
        p.y += p.y / r.max(1e-3) * t;
        p.z += p.z / r.max(1e-3) * t;
    }
    tire.compute_normals();
    let tz = -16.9;
    let tg = ground_height(-1.75, tz).max(WATER_Y);
    let xf = rest_on(&tire, Quat::from_rotation_z(0.2) * Quat::from_rotation_y(0.15), Vec3::new(-1.83, tg, tz));
    b.raw("old tire", m.rubber).add(&tire, xf);

    let mut cone = MeshBuilder::new();
    let prof = [(0.0, 0.03), (0.15, 0.03), (0.035, 0.7), (0.0, 0.7)];
    cone.lathe(&prof.map(|(r, y)| Vec2::new(r, y)), 24, I);
    cone.rounded_box(Vec3::new(0.36, 0.03, 0.36), 0.01, 2, at(Vec3::new(0.0, 0.015, 0.0)));
    let mut band = MeshBuilder::new();
    band.lathe(&[Vec2::new(0.112, 0.25), Vec2::new(0.084, 0.4)], 24, I);
    let cone = cone.build();
    let cone_xf =
        rest_on(&cone, Quat::from_rotation_y(2.3) * Quat::from_rotation_z(1.4), Vec3::new(0.85, ground_height(0.85, -23.2) - 0.003, -23.2));
    b.raw("traffic cone", m.cone).add(&cone, cone_xf);
    b.raw("traffic cone band", m.paint_line).add(&band.build(), cone_xf * Affine3A::from_scale(Vec3::splat(1.01)));
    Ok(())
}

fn rest_on(mesh: &Mesh, rot: Quat, at: Vec3) -> Affine3A {
    let min = mesh.positions.iter().map(|p| (rot * *p).y).fold(f32::INFINITY, f32::min);
    Affine3A::from_rotation_translation(rot, Vec3::new(at.x, at.y - min, at.z))
}

fn ground_mark_atlas() -> Texture {
    images::texture(1024, 1024, |u, v| {
        let (i, j) = ((u * 2.0).floor(), (v * 2.0).floor());
        let k = (i + 2.0 * j) as u32;
        let p = Vec2::new((u * 2.0).fract(), (v * 2.0).fract());
        let fade = smooth(0.5, 0.3, p.distance(Vec2::splat(0.5)) + 0.15 * (noise2(p * 5.0, 120 + k) - 0.5));
        match k {
            0 | 3 => {
                let ridge = 1.0 - (2.0 * fbm2(p * 3.0, 4, 121 + k) - 1.0).abs();
                let tar = smooth(0.93, 0.955, ridge);
                let crack = smooth(0.985, 0.995, ridge);
                let c = Vec3::splat(0.03).lerp(Vec3::splat(0.005), crack);
                [c.x, c.y, c.z, tar.max(crack) * fade]
            }
            1 => {
                let n = fbm2(p * 4.0, 4, 125);
                let a = smooth(0.45, 0.25, p.distance(Vec2::splat(0.5)) + 0.25 * (n - 0.5)) * (0.55 + 0.4 * n);
                [0.012, 0.011, 0.01, a]
            }
            _ => {
                let n = fbm2(p * 6.0, 4, 126);
                let a = smooth(0.45, 0.75, n) * fade;
                [0.09, 0.07, 0.045, a * 0.9]
            }
        }
    })
}

fn ground_decal(mb: &mut MeshBuilder, c: Vec2, size: f32, angle: f32, k: u32) {
    let n = ((size / 0.05) as u32).clamp(10, 60);
    let (i0, j0) = ((k % 2) as f32 * 0.5, (k / 2) as f32 * 0.5);
    let rot = Vec2::from_angle(angle);
    let mut pos = Vec::new();
    let mut uvs = Vec::new();
    for j in 0..=n {
        for i in 0..=n {
            let f = Vec2::new(i as f32, j as f32) / n as f32;
            let q = c + rot.rotate((f - Vec2::splat(0.5)) * size);
            let x = q.x.clamp(-WALL_X + 0.01, CURB_X - 0.01);
            pos.push(Vec3::new(x, ground_height(x, q.y) + 0.0018, q.y));
            uvs.push(Vec2::new(i0, j0) + f * 0.5);
        }
    }
    let w = n + 1;
    let idx = (0..n)
        .flat_map(|j| {
            (0..n).flat_map(move |i| [j * w + i, (j + 1) * w + i, (j + 1) * w + i + 1, j * w + i, (j + 1) * w + i + 1, j * w + i + 1])
        })
        .collect();
    let mut mesh = Mesh::new(pos, idx).with_uvs(uvs);
    if mesh.normals.iter().map(|n| n.y).sum::<f32>() < 0.0 {
        for t in mesh.indices.as_chunks_mut::<3>().0 {
            t.swap(1, 2);
        }
        mesh.compute_normals();
    }
    mb.add(&mesh, I);
}

fn ground_marks(b: &mut Batch, m: &Mats) {
    let mut rng = rng(5150);
    let mb = b.raw("asphalt cracks and stains", m.marks);
    for k in 0..36 {
        let kind = [0, 3, 1, 2][k % 4];
        let c = Vec2::new(rng.range(-1.8, 1.1), rng.range(-25.5, 11.5));
        let size = match kind {
            1 => rng.range(0.5, 1.1),
            2 => rng.range(0.6, 1.4),
            _ => rng.range(1.2, 2.6),
        };
        ground_decal(mb, c, size, rng.range(0.0, TAU), kind);
    }
    for k in 0..16 {
        let kind = [0, 3, 1, 0][k % 4];
        let c = Vec2::new(rng.range(-1.9, 1.15), rng.range(-4.5, 1.5));
        let size = if kind == 1 { rng.range(0.4, 0.9) } else { rng.range(0.9, 1.8) };
        ground_decal(mb, c, size, rng.range(0.0, TAU), kind);
    }
}

#[allow(clippy::too_many_arguments)]
fn decal(mb: &mut MeshBuilder, w: &Wall, s: f32, y: f32, size: Vec2, d: f32, uv: [Vec2; 2], peel: f32) {
    curled_quad(mb, w.out, uv, peel, |dx, dy, curl| w.p(s + dx * size.x, y + dy * size.y, d + curl));
}

fn decals(b: &mut Batch, m: &Mats) {
    let left = Wall { origin: Vec3::new(-WALL_X, 0.0, 0.0), along: Vec3::Z, out: Vec3::X };
    let right = Wall { origin: Vec3::new(WALL_X, 0.0, 0.0), along: Vec3::Z, out: Vec3::NEG_X };
    let far = Wall { origin: Vec3::new(0.0, 0.0, Z_FAR_FACADE), along: Vec3::X, out: Vec3::Z };
    let mut rng = rng(777);
    let streak = |k: u32| [Vec2::new(k as f32 * 0.25, 0.0), Vec2::new(k as f32 * 0.25 + 0.25, 1.0)];
    {
        let st = b.raw("grime streaks", m.streaks);
        for f in facades(m) {
            if f.wall.along != Vec3::Z {
                continue;
            }
            for o in &f.openings {
                if matches!(o.kind, Kind::Door { .. } | Kind::Shutter) {
                    continue;
                }
                let k = (rng.f() * 4.0) as u32 % 4;
                let len = rng.range(0.9, 2.4);
                let w = o.s[1] - o.s[0] + rng.range(0.0, 0.3);
                decal(
                    st,
                    &f.wall,
                    0.5 * (o.s[0] + o.s[1]) + rng.range(-0.1, 0.1),
                    o.y[0] - 0.07 - len * 0.5,
                    Vec2::new(w, len),
                    0.003,
                    streak(k),
                    0.0,
                );
            }
        }
        for &(side, z, floor) in
            &[(-1.0f32, 0.0f32, 1u32), (-1.0, -4.8, 2), (1.0, 1.2, 1), (1.0, -10.2, 3), (-1.0, -13.4, 1), (1.0, -21.6, 1)]
        {
            let w = if side < 0.0 { &left } else { &right };
            let y = STORY * floor as f32 + 0.2 - 0.6 - 1.0;
            decal(st, w, z + 0.2, y, Vec2::new(0.6, 2.0), 0.004, streak((z.abs() * 3.0) as u32 % 4), 0.0);
        }
        for &(side, z) in &[(-1.0f32, -8.6f32), (-1.0, 0.75), (1.0, -11.7), (-1.0, -24.85)] {
            let w = if side < 0.0 { &left } else { &right };
            decal(st, w, z, 6.0, Vec2::new(0.5, 12.0), 0.004, streak(1), 0.0);
        }
    }
    {
        let rs = b.raw("rust streaks", m.rust_streaks);
        for k in 1..=4 {
            let y = STORY * k as f32 - 0.1;
            let mut z = -4.0;
            while z > -9.7 {
                let w = rng.range(0.3, 0.8);
                let len = rng.range(0.8, 2.2);
                decal(rs, &right, z - w * 0.5, y - len * 0.5, Vec2::new(w, len), 0.005, streak((rng.f() * 4.0) as u32 % 4), 0.0);
                z -= w + rng.range(0.1, 0.9);
            }
        }
    }
    {
        let wb = b.raw("splash-back and moss", m.wallbase);
        for (w, base, z0, z1) in [(&left, 0.03f32, Z_MOUTH, Z_BACK), (&right, CURB_H, Z_MOUTH, Z_BACK)] {
            let mut z = z0 + 0.1;
            let openings: &[(f32, f32)] =
                if w.out.x > 0.0 { &[(1.2, 2.2), (-12.2, -11.2)] } else { &[(4.0, 5.0), (-15.65, -14.65), (-22.6, -20.2)] };
            while z < z1 - 0.5 {
                let len = rng.range(1.2, 2.6);
                if let Some(&(_, end)) = openings.iter().find(|&&(a, bb)| z < bb && z + len > a) {
                    z = end + 0.02;
                    continue;
                }
                let h = rng.range(0.28, 0.42);
                let u0 = rng.range(0.0, 0.5);
                decal(wb, w, z + len * 0.5, base + h * 0.5, Vec2::new(len, h), 0.028, [Vec2::new(u0, 0.0), Vec2::new(u0 + 0.5, 0.5)], 0.0);
                z += len - 0.05;
            }
        }
        let moss: [(f32, f32, f32); 8] = [
            (-1.0, -8.6, 0.7),
            (-1.0, 0.75, 0.6),
            (1.0, -11.7, 0.55),
            (-1.0, -24.85, 0.8),
            (-1.0, -4.6, 0.5),
            (-1.0, -12.6, 0.6),
            (1.0, -15.6, 0.45),
            (-1.0, -17.5, 0.9),
        ];
        for &(side, z, wdt) in &moss {
            let (w, base) = if side < 0.0 { (&left, 0.03) } else { (&right, CURB_H) };
            let u0 = rng.range(0.0, 0.6);
            decal(wb, w, z, base + 0.2, Vec2::new(wdt, 0.4), 0.0295, [Vec2::new(u0, 0.5), Vec2::new(u0 + 0.4, 1.0)], 0.0);
        }
    }
    let poster = |k: u32| {
        let (i, j) = ((k % 2) as f32 * 0.5, (k / 2 % 2) as f32 * 0.5);
        [Vec2::new(i, j), Vec2::new(i + 0.5, j + 0.5)]
    };
    {
        let pb = b.raw("posters and stickers", m.posters);
        let spots: [(f32, f32, f32, f32, u32, f32); 12] = [
            (-1.0, -2.95, 1.55, 0.6, 0, 0.08),
            (-1.0, -3.4, 1.4, 0.55, 2, 0.0),
            (-1.0, -3.15, 1.15, 0.5, 1, 0.12),
            (-1.0, -14.8, 1.6, 0.62, 3, 0.05),
            (-1.0, -15.4, 1.5, 0.55, 0, 0.0),
            (1.0, -17.4, CURB_H + 1.65, 0.6, 1, 0.1),
            (1.0, -18.0, CURB_H + 1.5, 0.55, 2, 0.0),
            (1.0, -2.8, CURB_H + 1.6, 0.55, 3, 0.15),
            (-1.0, -23.0, 1.5, 0.6, 2, 0.0),
            (1.0, -7.9, CURB_H + 1.4, 0.5, 0, 0.06),
            (1.0, -3.3, CURB_H + 1.35, 0.45, 1, 0.0),
            (-1.0, -6.6, 1.75, 0.5, 3, 0.1),
        ];
        for (k, &(side, z, y, size, p, peel)) in spots.iter().enumerate() {
            let w = if side < 0.0 { &left } else { &right };
            decal(pb, w, z, y, Vec2::new(size, size * 1.4), 0.006 + 0.0007 * (k % 3) as f32, poster(p), peel);
        }
    }
    {
        let sb = b.raw("stickers", m.stickers);
        let clusters: [(f32, f32, f32, u32); 8] = [
            (1.0, -0.15, CURB_H + 1.55, 6),
            (1.0, -6.05, CURB_H + 1.3, 4),
            (1.0, -14.55, CURB_H + 1.45, 5),
            (1.0, -20.0, 1.25, 3),
            (-1.0, -8.45, 1.45, 4),
            (-1.0, -11.1, 1.5, 4),
            (1.0, -11.55, CURB_H + 1.5, 3),
            (-1.0, 2.25, 1.4, 3),
        ];
        let mut k = 0;
        for &(side, z, y, n) in &clusters {
            let w = if side < 0.0 { &left } else { &right };
            for _ in 0..n {
                let c = (rng.f() * 8.0) as u32 % 8;
                let uv0 = Vec2::new((c % 4) as f32 * 0.25, (c / 4) as f32 * 0.25);
                let sz = rng.range(0.06, 0.11);
                let (dz, dy) = (rng.range(-0.18, 0.18), rng.range(-0.22, 0.22));
                decal(sb, w, z + dz, y + dy, Vec2::splat(sz), 0.008 + 0.0004 * (k % 6) as f32, [uv0, uv0 + Vec2::splat(0.25)], 0.0);
                k += 1;
            }
        }
        let bl = b.raw("efflorescence", m.bloom);
        for &(side, z, w0) in &[(1.0f32, -2.9f32, 1.4f32), (1.0, -7.2, 1.1), (-1.0, -3.6, 1.2), (-1.0, 0.2, 0.9), (1.0, 0.6, 1.0)] {
            let (w, base) = if side < 0.0 { (&left, 0.03) } else { (&right, CURB_H) };
            let u0 = rng.range(0.0, 0.5);
            decal(bl, w, z, base + 0.75, Vec2::new(w0, 0.6), 0.003, [Vec2::new(u0, 0.5), Vec2::new(u0 + 0.5, 1.0)], 0.0);
        }
        let rs = b.raw("rust streaks", m.rust_streaks);
        decal(rs, &right, -2.45, 2.0, Vec2::new(0.35, 1.3), 0.005, [Vec2::new(0.25, 0.0), Vec2::new(0.5, 1.0)], 0.0);
        decal(rs, &right, -2.3, 3.6, Vec2::new(0.25, 0.9), 0.005, [Vec2::new(0.5, 0.0), Vec2::new(0.75, 1.0)], 0.0);
    }
    {
        let gb = b.raw("graffiti", m.graffiti);
        let d = |layer: u32| 0.004 + 0.0008 * layer as f32;
        let dp = |layer: u32| 0.029 + 0.0008 * layer as f32;
        decal(gb, &right, -19.6, CURB_H + 1.3, Vec2::new(2.2, 1.1), d(0), tag(0), 0.0);
        decal(gb, &right, -19.2, CURB_H + 1.2, Vec2::new(1.3, 0.8), d(1), tag(7), 0.0);
        decal(gb, &right, -19.3, CURB_H + 1.25, Vec2::new(1.2, 0.6), d(2), tag(3), 0.0);
        decal(gb, &left, -5.4, 1.5, Vec2::new(1.6, 0.8), d(0), tag(1), 0.0);
        decal(gb, &left, -20.8, 1.2, Vec2::new(1.9, 0.95), d(0), tag(2), 0.0);
        decal(gb, &right, -8.6, CURB_H + 2.0, Vec2::new(1.2, 0.6), d(0), tag(5), 0.0);
        decal(gb, &right, -0.9, CURB_H + 0.95, Vec2::new(1.1, 0.55), d(0), tag(4), 0.0);
        decal(gb, &right, -1.1, CURB_H + 0.85, Vec2::new(0.7, 0.45), d(1), tag(7), 0.0);
        decal(gb, &right, -1.0, CURB_H + 0.88, Vec2::new(0.7, 0.35), d(2), tag(6), 0.0);
        decal(gb, &right, -3.6, CURB_H + 0.22, Vec2::new(0.8, 0.4), dp(0), tag(5), 0.0);
        decal(gb, &right, -2.8, CURB_H + 1.6, Vec2::new(0.6, 0.3), d(3), tag(3), 0.0);
        decal(gb, &right, -4.4, CURB_H + 0.25, Vec2::new(0.7, 0.35), dp(1), tag(2), 0.0);
        decal(gb, &left, -6.2, 2.05, Vec2::new(1.4, 0.7), d(1), tag(6), 0.0);
        decal(gb, &left, -6.5, 1.75, Vec2::new(0.8, 0.5), d(2), tag(7), 0.0);
        decal(gb, &left, -4.3, 0.25, Vec2::new(0.9, 0.42), dp(0), tag(4), 0.0);
        decal(gb, &Wall { origin: right.origin + right.out * -0.104, ..right }, -21.4, CURB_H + 1.3, Vec2::new(2.2, 1.1), 0.0, tag(2), 0.0);
        decal(
            gb,
            &Wall { origin: right.origin + right.out * -0.102, ..right },
            -21.0,
            CURB_H + 0.7,
            Vec2::new(1.1, 0.55),
            0.0,
            tag(6),
            0.0,
        );
        decal(gb, &Wall { origin: far.origin + far.out * -0.104, ..far }, 5.3, CURB_H + 1.2, Vec2::new(2.3, 1.15), 0.0, tag(0), 0.0);
        decal(gb, &Wall { origin: far.origin + far.out * -0.102, ..far }, 5.0, CURB_H + 1.8, Vec2::new(1.0, 0.5), 0.0, tag(5), 0.0);
    }
    {
        let g = dumpster_base();
        let yaw = Quat::from_rotation_y(0.03);
        let origin = Vec3::new(-WALL_X + 0.04, g, -6.3);
        let slope = Vec2::new(1.04 - 0.92, 1.04).normalize();
        let up = yaw * Vec3::new(slope.x, slope.y, 0.0);
        let normal = yaw * Vec3::new(slope.y, -slope.x, 0.0);
        let right_dir = yaw * Vec3::NEG_Z;
        let at = |a: f32, y: f32| origin + yaw * Vec3::new(0.92 + 0.12 * (y - 0.14) / 1.04, y, -a) + normal * 0.004;
        let lb = b.raw("dumpster labels", m.labels);
        decal_basis(lb, at(0.55, 0.62), right_dir, up, normal, Vec2::new(0.42, 0.21), [Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.5)], 0.0);
        decal_basis(lb, at(1.45, 0.78), right_dir, up, normal, Vec2::new(0.16, 0.16), [Vec2::new(0.0, 0.5), Vec2::new(0.5, 1.0)], 0.0);
        decal_basis(lb, at(1.7, 0.5), right_dir, up, normal, Vec2::new(0.09, 0.09), [Vec2::new(0.5, 0.5), Vec2::new(1.0, 1.0)], 0.0);
        let gb = b.raw("graffiti", m.graffiti);
        decal_basis(gb, at(1.15, 0.45), right_dir, up, normal, Vec2::new(0.9, 0.45), tag(1), 0.0);
        decal_basis(gb, at(0.5, 0.35), right_dir, up, normal, Vec2::new(0.6, 0.3), tag(3), 0.0);
    }
}
