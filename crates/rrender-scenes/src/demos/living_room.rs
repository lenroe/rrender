use std::collections::HashMap;
use std::f32::consts::{FRAC_PI_2, PI, TAU};
use std::path::Path;
use std::sync::Arc;

use glam::{Affine3A, EulerRot, Quat, Vec2, Vec3};

use crate::parts::images::{self, from_texels, height_normals, sample_grid};
use crate::parts::materials::{fiber_sheen, mottled, srgb};
use crate::parts::mesh::{self, MeshBuilder, rounded_box, tube};
use crate::parts::noise::{fbm2, hash, noise2, pfbm, pnoise, smooth};
use crate::parts::pbr::polyhaven_map;
use crate::parts::place::{at, at_yaw, at_ypr};
use crate::parts::shapes::{grid_surface, lathe_meters, put, soft_box, spline, tapered_tube, weld_normals};
use rrender::scene::{Camera, Environment, HdrImage, Light, MaterialId, MeshId, Scene};
use rrender_model::{FinishLayer, Mask, Material, Mesh, Rng, Texture, TextureId};

type R<T> = rrender::Result<T>;

const RX: f32 = 2.5;
const RZ: f32 = 2.0;
const RH: f32 = 2.6;
const WALL: f32 = 0.15;
const WIN_Z: [f32; 2] = [-1.35, 0.35];
const WIN_Y: [f32; 2] = [0.85, 2.3];
const RUG_TOP: f32 = 0.012;
const DOOR_X: [f32; 2] = [-1.25, -0.4];
const DOOR_H: f32 = 2.05;
const PLANK_W: f32 = 0.16;
const PLANK_TEX_LEN: f32 = 2.56;
const PLANK_STRIPS: u32 = 16;
const WARM: Vec3 = Vec3::new(1.0, 0.64, 0.36);

pub fn build(assets: &Path, width: u32, height: u32) -> rrender::Result<(Scene, Camera)> {
    let mut r = Room { scene: Scene::new(), rng: Rng::new(0x5eed_d05c) };
    let m = materials(&mut r, assets)?;
    r.scene.set_environment(Environment::Hdri { image: Arc::new(dusk_sky(2048)), intensity: 5.0, rotation: 0.0 });
    shell(&mut r, &m)?;
    window(&mut r, &m)?;
    hallway(&mut r, &m)?;
    street_tree(&mut r)?;
    curtains(&mut r, &m)?;
    rug(&mut r, &m)?;
    sofa(&mut r, &m)?;
    coffee_table(&mut r, &m)?;
    side_table(&mut r, &m)?;
    floor_lamp(&mut r, &m)?;
    bookshelf(&mut r, &m)?;
    fiddle_leaf_fig(&mut r, &m, Vec3::new(-2.13, 0.0, -0.05))?;
    artwork(&mut r, &m)?;
    floor_clutter(&mut r, &m)?;
    armchair(&mut r, &m)?;
    mirror(&mut r, &m)?;

    let eye = Vec3::new(1.05, 1.05, 1.6);
    let target = Vec3::new(-0.01, 0.94, -0.09);
    let camera = Camera::look_at(eye, target, Vec3::Y, 0.85, width, height).with_depth_of_field(0.003, eye.distance(target));
    Ok((r.scene, camera))
}

struct Room {
    scene: Scene,
    rng: Rng,
}

impl Room {
    fn mesh(&mut self, mesh: Mesh) -> R<MeshId> {
        self.scene.add_mesh(mesh)
    }

    fn mat(&mut self, m: Material) -> MaterialId {
        self.scene.add_material(m)
    }

    fn tex(&mut self, t: Texture) -> R<TextureId> {
        self.scene.add_texture(t)
    }

    fn put(&mut self, mesh: MeshId, mat: MaterialId, t: Affine3A, name: &str) {
        put(&mut self.scene, mesh, mat, t, name, 0);
    }

    fn add(&mut self, mesh: Mesh, mat: MaterialId, t: Affine3A, name: &str) -> R<MeshId> {
        let id = self.mesh(mesh)?;
        self.put(id, mat, t, name);
        Ok(id)
    }

    fn f(&mut self, a: f32, b: f32) -> f32 {
        a + (b - a) * self.rng.f32()
    }

    fn j(&mut self, a: f32) -> f32 {
        self.f(-a, a)
    }
}

fn wood_uvs(mesh: &mut Mesh, grain: usize, offset: Vec2) {
    for i in 0..mesh.positions.len() {
        let (p, n) = (mesh.positions[i], mesh.normals[i].abs());
        let k = if n.x >= n.y && n.x >= n.z {
            0
        } else if n.y >= n.z {
            1
        } else {
            2
        };
        let (u, v) = if k == grain { (p[(k + 1) % 3], p[(k + 2) % 3]) } else { (p[3 - k - grain], p[grain]) };
        mesh.uvs[i] = Vec2::new(u, v) + offset;
    }
}

fn board(size: Vec3, radius: f32, offset: Vec2) -> Mesh {
    let mut m = rounded_box(size, radius, 2);
    let grain = if size.x >= size.y && size.x >= size.z {
        0
    } else if size.y >= size.z {
        1
    } else {
        2
    };
    wood_uvs(&mut m, grain, offset);
    m
}

fn smooth_lathe(profile: &[Vec2], segments: u32) -> Mesh {
    let pts: Vec<Vec3> = profile.iter().map(|p| p.extend(0.0)).collect();
    let smooth: Vec<Vec2> = spline(&pts, 6).iter().map(|p| Vec2::new(p.x.max(0.0), p.y.max(profile[0].y))).collect();
    lathe_meters(&smooth, segments)
}

fn lumpy_sphere(radius: f32, amount: f32, freq: f32, seed: u32) -> Mesh {
    let mut m = Mesh::uv_sphere(1.0, 20, 12);
    for p in &mut m.positions {
        let n = fbm2(Vec2::new(p.x * freq + p.z * 0.7, p.y * freq - p.z * 1.3) + Vec2::splat(seed as f32 * 3.1), 3, seed);
        *p *= radius * (1.0 + amount * (n - 0.5) * 2.0);
    }
    weld_normals(&mut m);
    m
}

fn circle3(center: Vec3, radius: f32, n: u32) -> Vec<Vec3> {
    (0..n).map(|k| center + Vec3::new((TAU * k as f32 / n as f32).cos(), 0.0, (TAU * k as f32 / n as f32).sin()) * radius).collect()
}

#[derive(Clone, Copy)]
struct Grain {
    pith: f32,
    depth: f32,
    tilt: f32,
    density: f32,
    seed: u32,
}

impl Grain {
    fn new(seed: u32) -> Self {
        Self {
            pith: (hash(seed as i32, 1, 77) - 0.5) * 0.3,
            depth: 0.015 + hash(seed as i32, 2, 77) * 0.1,
            tilt: (hash(seed as i32, 3, 77) - 0.5) * 0.09,
            density: 160.0 + hash(seed as i32, 4, 77) * 140.0,
            seed,
        }
    }

    fn eval(&self, a: f32, c: f32) -> (f32, f32, f32) {
        let warp = (fbm2(Vec2::new(a * 1.3, c * 9.0), 2, self.seed) - 0.5) * 0.008;
        let y = self.depth + self.tilt * a + (fbm2(Vec2::new(a * 0.45, 3.1), 2, self.seed + 5) - 0.5) * 0.03;
        let x = c - self.pith + warp;
        let ring = ((x * x + y * y).sqrt() * self.density).fract();
        let late = smooth(0.5, 0.85, ring) * (1.0 - smooth(0.9, 1.0, ring));
        let pore = smooth(0.6, 0.85, noise2(Vec2::new(a * 45.0, c * 380.0), self.seed + 9));
        let figure = fbm2(Vec2::new(a * 2.0, c * 30.0), 2, self.seed + 13);
        (late, pore, figure)
    }
}

fn plank_textures() -> (Texture, Texture, Texture) {
    let grains: Vec<Grain> = (0..PLANK_STRIPS).map(|s| Grain::new(s * 31 + 3)).collect();
    let tints: Vec<Vec3> = (0..PLANK_STRIPS as i32)
        .map(|s| {
            let b = 0.62 + 0.6 * hash(s, 9, 5);
            let warm = (hash(s, 10, 5) - 0.5) * 0.24 - if s % 7 == 3 { 0.12 } else { 0.0 };
            Vec3::new(b * (1.0 + warm), b, b * (1.0 - warm * 1.5))
        })
        .collect();
    let at = |u: f32, v: f32| {
        let row = ((v * PLANK_STRIPS as f32).floor() as i32).clamp(0, PLANK_STRIPS as i32 - 1) as usize;
        let c = ((v * PLANK_STRIPS as f32).fract() - 0.5) * PLANK_W;
        let a = u * PLANK_TEX_LEN;
        (row, a, c)
    };
    let color = images::texture(2048, 2048, |u, v| {
        let (row, a, c) = at(u, v);
        let (late, pore, fig) = grains[row].eval(a, c);
        let base = Vec3::new(0.36, 0.215, 0.11) * tints[row];
        let wear = fbm2(Vec2::new(a * 3.0, c * 12.0 + row as f32 * 7.0), 2, 91);
        let col = base.lerp(base * 0.58, late * 0.75) * (1.0 - 0.35 * pore) * (0.86 + 0.26 * fig) * (0.94 + 0.1 * wear);
        srgb(col)
    });
    let texels = sample_grid(1024, 1024, |u, v| {
        let (row, a, c) = at(u, v);
        let (late, pore, _) = grains[row].eval(a, c);
        let scuff = fbm2(Vec2::new(a * 6.0, c * 40.0 + row as f32 * 5.0), 2, 41);
        ((0.38 + 0.25 * pore - 0.08 * late + 0.25 * smooth(0.55, 0.8, scuff)).clamp(0.0, 1.0), -0.6 * pore - 0.3 * late)
    });
    let rough = from_texels(1024, 1024, &texels, |t| [1.0, t.0, 0.0, 1.0]);
    let heights: Vec<f32> = texels.iter().map(|t| t.1).collect();
    (color, rough, height_normals(1024, 1024, 0.0003, &heights, false))
}

fn walnut_texture() -> Texture {
    let g = Grain { density: 120.0, ..Grain::new(404) };
    images::texture(1024, 1024, |u, v| {
        let (late, pore, fig) = g.eval(v * 1.8, u * 1.8);
        let base = Vec3::new(0.2, 0.11, 0.06);
        srgb(base.lerp(base * 0.5, late * 0.8) * (1.0 - 0.3 * pore) * (0.8 + 0.4 * fig))
    })
}

fn weave_textures() -> (Texture, Texture, Texture) {
    let threads = 56.0;
    let height = move |u: f32, v: f32| {
        let (cu, cv) = ((u * threads).floor() as i32, (v * threads).floor() as i32);
        let (fu, fv) = ((u * threads).fract(), (v * threads).fract());
        let slub = pfbm(Vec2::new(u, v * 0.25), [16, 16], 2, 7);
        let h = if (cu + cv).rem_euclid(2) == 0 { (PI * fu).sin() } else { (PI * fv).sin() };
        let pill = smooth(0.8, 0.9, pnoise(Vec2::new(u, v) * 48.0, [48; 2], 8));
        0.75 * h + 0.25 * slub + 0.8 * pill
    };
    let color = images::texture(512, 512, |u, v| {
        let thread = height(u, v);
        let heather = pfbm(Vec2::new(u, v), [8, 8], 3, 3);
        let fleck = pnoise(Vec2::new(u, v) * 256.0, [256; 2], 5);
        let pill = smooth(0.8, 0.9, pnoise(Vec2::new(u, v) * 48.0, [48; 2], 8));
        let g = 0.78 + 0.12 * thread.min(1.0) + 0.12 * (heather - 0.5) + 0.08 * (fleck - 0.5) + 0.06 * pill;
        srgb(Vec3::splat(g.min(1.0)))
    });
    let rough = images::texture(512, 512, |u, v| {
        let worn = pfbm(Vec2::new(u, v), [4, 4], 3, 9);
        [1.0, 0.82 + 0.12 * height(u, v).min(1.0) + 0.06 * worn, 1.0, 1.0]
    });
    let normal = images::normal_map(512, 512, 0.0025, height);
    (color, normal, rough)
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Side {
    Back = 0,
    Front = 1,
    Left = 2,
    Right = 3,
}

impl Side {
    fn span(self) -> (usize, f32) {
        match self {
            Side::Back | Side::Front => (0, RX),
            Side::Left | Side::Right => (2, RZ),
        }
    }
}

fn wall_textures(side: Side) -> (Texture, Texture, Texture) {
    let (_, half) = side.span();
    let width = 800;
    let height = (1024.0 * RH / (2.0 * half)) as u32;
    let seed = side as u32 * 31 + 7;
    let scuffs: Vec<(Vec2, f32, f32)> = (0..18i32)
        .map(|k| {
            let c = Vec2::new((hash(k, 0, seed) * 2.0 - 1.0) * half * 0.95, 0.11 + 0.28 * hash(k, 1, seed).powi(2));
            (c, 0.012 + 0.05 * hash(k, 2, seed), 0.08 + 0.2 * hash(k, 3, seed))
        })
        .collect();
    let patches: &[(Vec2, f32, bool)] = match side {
        Side::Back => &[
            (Vec2::new(-0.52, 1.93), 0.018, true),
            (Vec2::new(-1.47, 1.86), 0.014, false),
            (Vec2::new(0.33, 1.34), 0.016, true),
            (Vec2::new(-0.63, 1.24), 0.012, false),
        ],
        Side::Right => &[(Vec2::new(0.4, 1.7), 0.015, true)],
        _ => &[],
    };
    let at = &move |x: f32, y: f32| -> (f32, f32) {
        let p = Vec2::new(x, y);
        let mut g = 1.0 + 0.12 * (fbm2(p * 0.9, 4, seed) - 0.5) + 0.05 * (fbm2(p * 4.0, 3, seed + 1) - 0.5);
        g *= 1.0 + 0.012 * ((x / 0.23 + 0.4 * fbm2(Vec2::new(y * 0.6, x), 2, seed + 2)).fract() - 0.5);
        let dust = smooth(0.18, 0.1, y) * smooth(0.097, 0.103, y) * (0.3 + fbm2(Vec2::new(x * 25.0, y * 60.0), 3, seed + 3));
        g *= 1.0 - 0.1 * dust;
        for &(c, len, dark) in &scuffs {
            let d = Vec2::new((x - c.x) / len, (y - c.y) / 0.004);
            let s = (1.0 - d.length_squared()).max(0.0);
            if s > 0.0 {
                g *= 1.0 - dark * s.sqrt() * smooth(0.3, 0.7, fbm2(p * 200.0, 2, seed + 4));
            }
        }
        let mut bump = 0.0;
        for &(c, rad, hole) in patches {
            let d = p.distance(c) / (rad * (0.8 + 0.4 * fbm2(p * 300.0, 2, seed + 5)));
            let patch = smooth(1.0, 0.6, d);
            g *= 1.0 + 0.03 * patch;
            bump += 0.4 * patch;
            if hole && p.distance(c) < 0.0018 {
                g *= 0.35;
                bump -= 1.0;
            }
        }
        let blot =
            |c: Vec2, rad: f32, amount: f32| -> f32 { 1.0 - amount * smooth(rad, rad * 0.4, p.distance(c)) * fbm2(p * 40.0, 3, seed + 6) };
        match side {
            Side::Back => {
                let band = smooth(1.12, 0.85, (x + 0.7).abs()) * (-((y - 0.82) / 0.12).powi(2)).exp();
                g *= 1.0 - 0.14 * band * (0.5 + fbm2(p * 7.0, 3, seed + 7));
                g *= blot(Vec2::new(2.34, 1.08), 0.13, 0.2);
                g *= blot(Vec2::new(1.08, 0.28), 0.12, 0.22);
                g *= blot(Vec2::new(-1.86, 0.28), 0.12, 0.2);
                g *= 1.0
                    - 0.1
                        * smooth(1.1, 0.95, (x + 0.7).abs())
                        * smooth(0.04, 0.0, (y - 0.88).abs())
                        * smooth(0.5, 0.7, fbm2(p * 30.0, 2, seed + 10));
                g *= blot(Vec2::new(0.55, 0.6), 0.08, 0.15);
                let ghost = smooth(0.0, 0.004, x - 0.4)
                    * smooth(0.0, 0.004, 0.68 - x)
                    * smooth(0.0, 0.004, y - 1.02)
                    * smooth(0.0, 0.004, 1.38 - y);
                g *= 1.0 + 0.025 * ghost;
                g *= 1.0 - 0.06 * smooth(0.006, 0.0, (y - 1.381).abs()) * smooth(0.0, 0.01, x - 0.4) * smooth(0.0, 0.01, 0.68 - x);
            }
            Side::Left => {
                for z0 in [WIN_Z[0] + 0.04, WIN_Z[1] - 0.05, -0.62] {
                    let streak = (-((x - z0 - 0.01 * (y * 9.0).sin()) / 0.025).powi(2)).exp() * smooth(0.3, 0.8, y) * smooth(0.86, 0.8, y);
                    g *= 1.0 - 0.08 * streak * fbm2(Vec2::new(x * 30.0, y * 4.0), 3, seed + 8);
                }
                let above_rad = smooth(-1.25, -1.1, x) * smooth(-0.15, -0.3, x) * smooth(0.6, 0.66, y) * smooth(0.84, 0.75, y);
                g *= 1.0 - 0.18 * above_rad * (0.5 + fbm2(p * 12.0, 3, seed + 9));
            }
            Side::Right => g *= blot(Vec2::new(0.62, 1.55), 0.25, 0.06),
            Side::Front => {
                g *= blot(Vec2::new(DOOR_X[0] - 0.12, 1.1), 0.12, 0.18);
                g *= blot(Vec2::new(DOOR_X[1] + 0.14, 1.15), 0.1, 0.22);
                g *= blot(Vec2::new(DOOR_X[1] + 0.13, 0.4), 0.09, 0.15);
            }
        }
        (g.clamp(0.0, 1.04), bump)
    };
    let span = 2.0 * half;
    let texels = sample_grid(width, height, move |u, v| {
        let (x, y) = (u * span - half, (1.0 - v) * RH);
        let p = Vec2::new(x, y);
        let (g, bump) = at(x, y);
        let rub = if side == Side::Back { smooth(1.12, 0.85, (x + 0.7).abs()) * (-((y - 0.82) / 0.12).powi(2)).exp() } else { 0.0 };
        let rough = 0.85 + 0.15 * fbm2(p * 20.0, 2, 31) - 0.25 * rub - 0.3 * (1.0 - g).max(0.0);
        (g, fbm2(p * 6.0, 3, 21) + 0.25 * noise2(p * 48.0, 22) + 0.03 * bump, rough)
    });
    let albedo = from_texels(width, height, &texels, |t| srgb(Vec3::splat(t.0 * 0.96)));
    let rough = from_texels(width, height, &texels, |t| [1.0, t.2.clamp(0.0, 1.0), 1.0, 1.0]);
    let heights: Vec<f32> = texels.iter().map(|t| t.1).collect();
    (albedo, height_normals(width, height, 0.0055 / span, &heights, false), rough)
}

fn plaid_texture() -> Texture {
    let band = |x: f32| -> Vec3 {
        let x = x.rem_euclid(1.0);
        if x < 0.32 {
            Vec3::new(0.32, 0.05, 0.03)
        } else if x < 0.36 || (0.62..0.66).contains(&x) {
            Vec3::new(0.65, 0.55, 0.36)
        } else if x < 0.62 {
            Vec3::new(0.04, 0.09, 0.06)
        } else if (0.8..0.82).contains(&x) {
            Vec3::new(0.02, 0.02, 0.05)
        } else {
            Vec3::new(0.26, 0.04, 0.03)
        }
    };
    images::texture(512, 512, |u, v| {
        let twill = ((u * 512.0 + v * 512.0).floor() as i32 / 2).rem_euclid(2) == 0;
        let c = if twill { band(u) } else { band(v) };
        let fuzz = 0.85 + 0.3 * pnoise(Vec2::new(u, v) * 128.0, [128; 2], 4);
        srgb(c.lerp((band(u) + band(v)) * 0.5, 0.35) * fuzz)
    })
}

fn stripe_texture() -> Texture {
    images::texture(512, 512, |u, v| {
        let x = (u * 8.0).fract();
        let c = if x < 0.12 {
            Vec3::new(0.05, 0.07, 0.14)
        } else if (0.5..0.54).contains(&x) {
            Vec3::new(0.4, 0.12, 0.05)
        } else {
            Vec3::new(0.62, 0.57, 0.47)
        };
        let weave = 0.88 + 0.2 * pnoise(Vec2::new(u, v) * 192.0, [192; 2], 9);
        srgb(c * weave)
    })
}

fn rug_textures() -> (Texture, Texture) {
    let (w, d) = (2.4f32, 1.6f32);
    let pattern = move |x: f32, z: f32| -> Vec3 {
        let cream = Vec3::new(0.4, 0.345, 0.27) * (0.9 + 0.2 * fbm2(Vec2::new(x * 1.5, z * 1.5), 3, 21));
        let charcoal = Vec3::new(0.07, 0.06, 0.055);
        let rust = Vec3::new(0.36, 0.1, 0.04);
        let indigo = Vec3::new(0.035, 0.05, 0.12);
        let edge = (w * 0.5 - x.abs()).min(d * 0.5 - z.abs());
        let wob = (fbm2(Vec2::new(x * 1.3, z * 1.3), 3, 3) - 0.5) * 0.07 + (fbm2(Vec2::new(x * 6.0, z * 6.0), 2, 4) - 0.5) * 0.012;
        let e = edge + wob;
        if e < 0.07 {
            return if ((x + z) * 14.0).sin() > 0.6 && e > 0.02 { rust } else { indigo };
        }
        if e < 0.095 {
            return cream;
        }
        if e < 0.11 {
            return rust;
        }
        if e < 0.13 {
            return cream;
        }
        let cell = 0.32;
        let (p, q) = ((x + z + wob * 2.0) / cell, (x - z - wob * 2.0) / cell);
        let (fp, fq) = (p - p.round(), q - q.round());
        let line = fp.abs().min(fq.abs());
        let seg = if fp.abs() < fq.abs() {
            (p.round() as i32, (q * 3.0).floor() as i32)
        } else {
            ((p * 3.0).floor() as i32 + 1000, q.round() as i32)
        };
        if line < 0.016 + 0.035 * fbm2(Vec2::new(x * 4.0, z * 4.0), 2, 12) && hash(seg.0, seg.1, 77) > 0.07 {
            return charcoal;
        }
        let id = (p.floor() as i32, q.floor() as i32);
        let center = ((p.fract() - 0.5).abs() + (q.fract() - 0.5).abs()) < 0.16;
        let h = hash(id.0, id.1, 17);
        if center && h < 0.5 {
            return if h < 0.25 { rust } else { indigo };
        }
        let dist = (p.fract() - 0.5).abs() + (q.fract() - 0.5).abs();
        if dist < 0.08 && h > 0.7 {
            return charcoal;
        }
        if (0.5..0.72).contains(&h) && dist < 0.26 && ((p.fract() - 0.5).abs() < 0.03 || (q.fract() - 0.5).abs() < 0.03) {
            return if h < 0.6 { rust } else { charcoal * 1.5 };
        }
        cream
    };
    let color = images::texture(1800, 1200, move |u, v| {
        let (x, z) = ((u - 0.5) * w, (v - 0.5) * d);
        let c = pattern(x, z);
        let band = (x * 9.0 + 1.5 * fbm2(Vec2::new(x * 2.0, z * 1.5), 2, 5)).floor() as i32;
        let abrash = Vec3::new(
            1.0 + 0.08 * (hash(band, 0, 51) - 0.5),
            1.0 + 0.06 * (hash(band, 1, 51) - 0.5),
            1.0 + 0.1 * (hash(band, 2, 51) - 0.5),
        ) * (0.93 + 0.1 * fbm2(Vec2::new(x * 0.8, z * 9.0), 2, 5));
        let knot = 0.9 + 0.2 * noise2(Vec2::new(x * 400.0, z * 400.0), 6);
        let stain = smooth(0.06, 0.0, Vec2::new(x - 0.55, z - 0.32).length() - 0.05 * fbm2(Vec2::new(x * 20.0, z * 20.0), 2, 8));
        let wine = smooth(0.05, 0.0, Vec2::new(x + 0.42, z - 0.48).length() - 0.04 * fbm2(Vec2::new(x * 25.0, z * 25.0), 2, 9));
        let path =
            smooth(0.22, 0.05, (z + 0.6).abs()) * smooth(1.25, 0.6, x.abs()) * (0.6 + 0.4 * fbm2(Vec2::new(x * 3.0, z * 6.0), 2, 10));
        let walked = 1.0 - 0.08 * smooth(0.3, 0.0, (z - 0.55).abs()) * smooth(1.2, 0.2, x.abs());
        let faded = (c * abrash).lerp(Vec3::splat((c * abrash).dot(Vec3::splat(1.0 / 3.0))), 0.4 * path) * (1.0 - 0.18 * path);
        srgb(faded * knot * walked * (1.0 - 0.25 * stain * Vec3::new(0.6, 0.8, 1.0)) * (Vec3::ONE - wine * Vec3::new(0.15, 0.5, 0.45)))
    });
    let heights = sample_grid(1024, 683, move |u, v| {
        let (x, z) = (u * w, v * d);
        let path = smooth(0.22, 0.05, (z - d * 0.5 + 0.6).abs()) * smooth(1.25, 0.6, (x - w * 0.5).abs());
        (noise2(Vec2::new(x * 300.0, z * 300.0), 2) + 0.5 * (x * 600.0).sin().abs()) * (1.0 - 0.7 * path)
    });
    (color, height_normals(1024, 683, 0.0012, &heights, false))
}

fn marble_texture() -> Texture {
    images::texture(1024, 1024, |u, v| {
        let p = Vec2::new(u, v) * 0.6;
        let t = fbm2(p * 6.0, 5, 33);
        let vein = (1.0 - ((p.x * 9.0 + p.y * 4.0 + 6.0 * t).sin().abs())).powf(10.0);
        let fine = (1.0 - ((p.x * 23.0 - p.y * 11.0 + 9.0 * fbm2(p * 14.0, 4, 34)).sin().abs())).powf(30.0);
        let base = Vec3::new(0.78, 0.77, 0.74) * (0.94 + 0.08 * fbm2(p * 20.0, 3, 35));
        srgb(base * (1.0 - 0.55 * vein - 0.25 * fine))
    })
}

const SPINE_ROWS: u32 = 16;

fn spine_texture() -> Texture {
    let cloth = [
        Vec3::new(0.32, 0.04, 0.035),
        Vec3::new(0.03, 0.045, 0.13),
        Vec3::new(0.035, 0.1, 0.05),
        Vec3::new(0.45, 0.3, 0.06),
        Vec3::new(0.6, 0.55, 0.44),
        Vec3::new(0.02, 0.02, 0.022),
        Vec3::new(0.24, 0.24, 0.23),
        Vec3::new(0.14, 0.065, 0.03),
        Vec3::new(0.035, 0.16, 0.18),
        Vec3::new(0.18, 0.025, 0.05),
        Vec3::new(0.55, 0.38, 0.12),
        Vec3::new(0.7, 0.68, 0.6),
        Vec3::new(0.11, 0.14, 0.24),
        Vec3::new(0.4, 0.14, 0.07),
        Vec3::new(0.5, 0.22, 0.25),
        Vec3::new(0.06, 0.06, 0.09),
    ];
    let light = [Vec3::new(0.82, 0.76, 0.6), Vec3::new(0.72, 0.55, 0.22), Vec3::splat(0.88)];
    let dark = [Vec3::splat(0.03), Vec3::new(0.4, 0.05, 0.03), Vec3::new(0.04, 0.05, 0.12)];
    images::texture(512, 64 * SPINE_ROWS, move |u, v| {
        let row = ((v * SPINE_ROWS as f32).floor() as i32).clamp(0, SPINE_ROWS as i32 - 1);
        let across = (v * SPINE_ROWS as f32).fract();
        let hh = |k: i32| hash(row, k, 97);
        let cover = cloth[(hh(0) * cloth.len() as f32) as usize % cloth.len()];
        let lum = cover.dot(Vec3::new(0.3, 0.6, 0.1));
        let pick = |k: i32, on_light: bool| -> Vec3 {
            let set = if on_light { &dark } else { &light };
            set[(hh(k) * 3.0) as usize % 3]
        };
        let ink = pick(1, lum > 0.2);
        let weave = 0.92 + 0.08 * noise2(Vec2::new(u * 300.0, across * 40.0), row as u32);
        let mut c = cover * weave;
        if u < 0.03 {
            return srgb(c);
        }
        let text = |u0: f32, u1: f32, v0: f32, v1: f32, s: i32| -> bool {
            (u0..u1).contains(&u)
                && (v0..v1).contains(&across)
                && hash((u * 150.0).floor() as i32, row * 7 + s, 3) > 0.3
                && (u * 150.0).fract() > 0.18
        };
        let kind = (hh(3) * 4.0) as i32;
        let (b0, bw) = (0.03 + 0.1 * hh(4), 0.004 + 0.02 * hh(5));
        if kind % 2 == 0 && ((u - b0).abs() < bw || (u - (1.0 - b0)).abs() < bw) {
            c = ink;
        }
        let (l0, ll) = (0.12 + 0.45 * hh(6), 0.1 + 0.25 * hh(7));
        let (lv0, lv1) = (0.1 + 0.15 * hh(8), 0.9 - 0.15 * hh(9));
        let in_label = kind >= 2 && (l0..l0 + ll).contains(&u) && (lv0..lv1).contains(&across);
        if in_label {
            let panel = pick(2, lum > 0.5);
            c = panel;
            if text(l0 + 0.02, l0 + ll - 0.02, 0.42, 0.58, 1) {
                c = pick(10, panel.dot(Vec3::ONE) > 1.2);
            }
        } else {
            let t0 = 0.15 + 0.35 * hh(11);
            let t1 = (t0 + 0.15 + 0.4 * hh(12)).min(0.88);
            let tw = 0.1 + 0.12 * hh(13);
            if text(t0, t1, 0.5 - tw, 0.5 + tw, 2) {
                c = ink;
            }
        }
        if text(0.8, 0.88 + 0.05 * hh(14), 0.42, 0.58, 3) {
            c = ink * 0.9;
        }
        if (0.93..0.97).contains(&u) && (0.3..0.7).contains(&across) && hh(15) > 0.4 {
            c = ink;
        }
        srgb(c)
    })
}

fn printed_texture() -> Texture {
    images::texture(512, 724, |u, v| {
        let paper = Vec3::new(0.82, 0.8, 0.74) * (0.97 + 0.03 * noise2(Vec2::new(u * 40.0, v * 40.0), 3));
        let line = (v * 60.0).floor() as i32;
        let in_line = (v * 60.0).fract() < 0.45;
        let margin = (0.12..0.88).contains(&u) && (0.1..0.9).contains(&v);
        let word = hash((u * 70.0).floor() as i32, line, 4) > 0.18;
        let len = 0.7 + 0.18 * hash(line, 0, 5);
        if margin && in_line && word && u < len && line % 9 != 8 { srgb(Vec3::splat(0.12)) } else { srgb(paper) }
    })
}

fn magazine_texture(seed: u32) -> Texture {
    let palette = [
        Vec3::new(0.5, 0.03, 0.03),
        Vec3::new(0.02, 0.06, 0.25),
        Vec3::new(0.55, 0.35, 0.02),
        Vec3::new(0.03, 0.2, 0.12),
        Vec3::new(0.02, 0.02, 0.02),
    ];
    let bg = palette[seed as usize % palette.len()];
    let accent = palette[(seed as usize + 2) % palette.len()];
    images::texture(512, 680, move |u, v| {
        let p = Vec2::new(u, v);
        let backdrop = bg.lerp(bg * 2.0 + Vec3::splat(0.05), fbm2(p * 3.0, 3, seed) * (1.0 - v * 0.5));
        let figure =
            Vec2::new((u - 0.55) / 0.22, (v - 0.62) / 0.5).length() < 1.0 || Vec2::new((u - 0.55) / 0.1, (v - 0.3) / 0.09).length() < 1.0;
        let skin = Vec3::new(0.55, 0.36, 0.26) * (0.8 + 0.3 * fbm2(p * 9.0, 2, seed + 1));
        let mut c = if figure { if v < 0.4 { skin } else { accent * 1.5 + Vec3::splat(0.04) } } else { backdrop };
        let mast = v < 0.15 && (0.06..0.94).contains(&u) && (u * 7.0).fract() > 0.12 && (v * 7.0).fract() > 0.1;
        if mast {
            c = Vec3::new(0.86, 0.85, 0.8);
        }
        let line = (v * 34.0).floor() as i32;
        if (0.55..0.92).contains(&v)
            && u < 0.4
            && (v * 34.0).fract() < 0.55
            && u < 0.1 + 0.3 * hash(line, 3, seed)
            && hash(line, 4, seed) > 0.3
        {
            c = if hash(line, 5, seed) < 0.3 { Vec3::new(0.9, 0.75, 0.1) } else { Vec3::splat(0.9) };
        }
        if (0.92..0.96).contains(&v) && (0.1..0.5).contains(&u) {
            c = Vec3::splat(0.85);
        }
        srgb(c)
    })
}

fn newspaper_texture() -> Texture {
    images::texture(512, 680, |u, v| {
        let paper = Vec3::new(0.62, 0.6, 0.55) * (0.96 + 0.06 * fbm2(Vec2::new(u * 30.0, v * 30.0), 2, 3));
        let ink = Vec3::splat(0.06);
        let masthead = v < 0.08 && (0.15..0.85).contains(&u) && (u * 24.0).fract() > 0.2;
        let headline = (0.1..0.16).contains(&v) && (0.05..0.95).contains(&u) && (u * 14.0).fract() > 0.18;
        let c = if masthead || headline {
            ink
        } else if (0.19..0.45).contains(&v) && (0.05..0.62).contains(&u) {
            Vec3::splat(0.12 + 0.35 * fbm2(Vec2::new(u * 6.0, v * 6.0), 3, 4))
        } else {
            let col = (u * 5.0).fract();
            let row = (v * 110.0).floor() as i32;
            let text = col > 0.08 && col < 0.92 && (v * 110.0).fract() < 0.5 && hash((u * 90.0) as i32, row, 5) > 0.15 && v > 0.18;
            if text { Vec3::splat(0.2) } else { paper }
        };
        srgb(c)
    })
}

fn leaf_texture(old: bool) -> Texture {
    images::texture(256, 512, move |u, v| {
        let s = (u - 0.5).abs() * 2.0;
        let green = if old { Vec3::new(0.13, 0.09, 0.025) } else { Vec3::new(0.06, 0.14, 0.035) };
        let rib = smooth(0.05, 0.0, s);
        let vein = smooth(0.08, 0.0, ((v - s * 0.35) * 11.0 - ((v - s * 0.35) * 11.0).round()).abs()) * smooth(0.95, 0.2, s);
        let mottle = 0.85 + 0.3 * fbm2(Vec2::new(u * 8.0, v * 12.0), 3, if old { 7 } else { 8 });
        let edge = smooth(0.85, 1.0, s) * if old { 0.9 } else { 0.25 };
        let light = Vec3::new(0.2, 0.32, 0.08);
        let brown = Vec3::new(0.16, 0.09, 0.03);
        srgb(green.lerp(light, rib * 0.8 + vein * 0.35).lerp(brown, edge) * mottle)
    })
}

fn stain_mask() -> Texture {
    let rings = [(0.3, 0.42, 0.041), (0.62, 0.7, 0.04), (0.34, 0.46, 0.038), (0.8, 0.2, 0.034)];
    images::texture(512, 512, move |u, v| {
        let p = Vec2::new(u, v);
        let mut m: f32 = 0.0;
        for (k, &(x, y, rad)) in rings.iter().enumerate() {
            let d = p.distance(Vec2::new(x, y)) * 0.8;
            let arc = smooth(0.3, 0.7, fbm2(p * 18.0 + Vec2::splat(k as f32 * 9.0), 2, 3));
            m = m.max((1.0 - ((d - rad) / 0.0018).abs()).max(0.0) * arc);
        }
        let blot = smooth(0.72, 0.8, fbm2(p * 7.0, 4, 6));
        let v = m.max(blot * 0.7);
        [v, v, v, 1.0]
    })
}

fn art_texture(kind: u32) -> Texture {
    match kind {
        0 => images::texture(1024, 768, |u, v| {
            let brush = fbm2(Vec2::new(u * 60.0, v * 14.0), 3, 2) - 0.5;
            let y = v + brush * 0.02;
            let sky = Vec3::new(0.55, 0.32, 0.18).lerp(Vec3::new(0.12, 0.16, 0.3), smooth(0.45, 0.0, y));
            let sun = smooth(0.075, 0.07, Vec2::new(u - 0.68, (y - 0.36) * 0.75).length());
            let mut c = sky.lerp(Vec3::new(0.85, 0.62, 0.3), sun);
            let hills = [
                (0.5, 0.06, 2.0, Vec3::new(0.25, 0.2, 0.22)),
                (0.6, 0.05, 3.3, Vec3::new(0.12, 0.13, 0.12)),
                (0.72, 0.08, 1.4, Vec3::new(0.05, 0.07, 0.06)),
            ];
            for (k, &(base, amp, f, col)) in hills.iter().enumerate() {
                let top = base + amp * (u * f * TAU + k as f32).sin() + 0.03 * fbm2(Vec2::new(u * 6.0, k as f32), 3, 9);
                if y > top {
                    c = col * (0.9 + 0.2 * brush);
                }
            }
            srgb(c * (1.0 + 0.25 * brush))
        }),
        1 => images::texture(512, 680, |u, v| {
            let paper = Vec3::new(0.76, 0.72, 0.62) * (0.97 + 0.04 * fbm2(Vec2::new(u * 30.0, v * 30.0), 2, 4));
            let (x, y) = ((u - 0.5) * 1.4, (v - 0.55) * 1.2);
            let along = y + 0.3;
            let width = 0.22 * (along.clamp(0.0, 0.75) * PI / 0.75).sin().powf(0.8);
            let off = x - 0.08 * (along * 3.0).sin() * 0.3;
            let inside = (0.0..0.75).contains(&along) && off.abs() < width;
            let stem = off.abs() < 0.006 && (-0.15..0.75).contains(&along);
            let vein = inside && ((along - off.abs() * 0.8) * 22.0).fract() < 0.08;
            let c = if stem || vein {
                Vec3::new(0.06, 0.09, 0.05)
            } else if inside {
                Vec3::new(0.12, 0.22, 0.1) * (0.85 + 0.3 * fbm2(Vec2::new(u * 20.0, v * 20.0), 2, 5))
            } else {
                paper
            };
            srgb(c)
        }),
        _ => images::texture(512, 512, |u, v| {
            let p = Vec2::new(u, v);
            let mut c = Vec3::new(0.62, 0.55, 0.44);
            if p.distance(Vec2::new(0.38, 0.42)) < 0.24 {
                c = Vec3::new(0.42, 0.12, 0.05);
            }
            if (p.y > 0.55 && p.y < 0.85) && p.x > 0.3 && p.x < 0.82 && p.distance(Vec2::new(0.56, 0.85)) < 0.26 {
                c = Vec3::new(0.05, 0.08, 0.16);
            }
            if p.distance(Vec2::new(0.7, 0.3)) < 0.1 {
                c = Vec3::new(0.62, 0.42, 0.08);
            }
            let grain = 0.94 + 0.08 * noise2(p * 300.0, 2);
            srgb(c * grain)
        }),
    }
}

#[derive(Clone, Copy)]
struct Surf {
    color: TextureId,
    rough: TextureId,
    normal: TextureId,
    tile: f32,
}

impl Surf {
    fn on(&self, m: Material) -> Material {
        self.on_tile(m, self.tile)
    }

    fn on_tile(&self, m: Material, tile: f32) -> Material {
        Material {
            base_color_texture: m.base_color_texture.or(Some(self.color)),
            metallic_roughness_texture: Some(self.rough),
            normal_texture: Some(self.normal),
            uv_scale: Vec2::splat(1.0 / tile),
            ..m
        }
    }
}

#[derive(Clone, Copy)]
enum SurfKind {
    Paint,
    Plastic,
    Paper,
    Soil,
    Terracotta,
    Rattan,
    Cork,
    Bark,
    Leather,
    Stone,
}

impl SurfKind {
    fn tile(self) -> f32 {
        match self {
            SurfKind::Paint => 0.5,
            SurfKind::Plastic => 0.1,
            SurfKind::Paper => 0.2,
            SurfKind::Soil => 0.15,
            SurfKind::Terracotta => 0.2,
            SurfKind::Rattan => 0.06,
            SurfKind::Cork => 0.05,
            SurfKind::Bark => 0.12,
            SurfKind::Leather => 0.06,
            SurfKind::Stone => 0.4,
        }
    }

    fn eval(self, uv: Vec2) -> (Vec3, f32, f32) {
        let n = |f: i32, o: u32, s: u32| pfbm(uv, [f, f], o, s);
        match self {
            SurfKind::Paint => {
                let stipple = pnoise(uv * 160.0, [160; 2], 1);
                let drag = pnoise(Vec2::new(uv.x * 6.0, uv.y * 120.0), [6; 2], 2);
                (Vec3::splat(0.95 + 0.05 * n(4, 3, 3)), 0.75 + 0.25 * n(8, 3, 4), 0.6 * stipple + 0.4 * drag)
            }
            SurfKind::Plastic => {
                (Vec3::splat(0.96 + 0.04 * n(6, 3, 5)), 0.7 + 0.3 * n(10, 3, 6), pnoise(uv * 128.0, [128; 2], 7) * 0.5 + 0.5 * n(16, 2, 8))
            }
            SurfKind::Paper => {
                let fiber = pnoise(Vec2::new(uv.x * 200.0, uv.y * 60.0), [200; 2], 9).max(pnoise(
                    Vec2::new(uv.x * 50.0, uv.y * 220.0),
                    [50; 2],
                    10,
                ));
                (Vec3::splat(0.95 + 0.05 * fiber), 0.85 + 0.15 * n(12, 2, 11), fiber + 0.5 * n(24, 2, 12))
            }
            SurfKind::Soil => {
                let clump = n(12, 4, 13);
                let perlite = smooth(0.82, 0.86, pnoise(uv * 90.0, [90; 2], 14));
                let bark = smooth(0.75, 0.8, pnoise(Vec2::new(uv.x * 30.0, uv.y * 60.0), [30; 2], 15));
                let c = (Vec3::new(0.2, 0.15, 0.1) * (0.7 + 0.6 * clump))
                    .lerp(Vec3::new(0.9, 0.9, 0.86), perlite)
                    .lerp(Vec3::new(0.45, 0.3, 0.18), bark * (1.0 - perlite));
                (c, 0.85 + 0.15 * clump, clump + 0.6 * perlite + 0.3 * bark)
            }
            SurfKind::Terracotta => {
                let bloom = smooth(0.62, 0.8, n(6, 4, 16));
                let pits = smooth(0.8, 0.88, pnoise(uv * 120.0, [120; 2], 17));
                let c = (Vec3::new(0.62, 0.3, 0.18) * (0.88 + 0.2 * n(8, 3, 18))).lerp(Vec3::new(0.75, 0.68, 0.6), bloom * 0.45)
                    * (1.0 - 0.3 * pits);
                (c, 0.85 + 0.15 * n(10, 2, 19), n(20, 3, 20) - pits)
            }
            SurfKind::Rattan => {
                let (cu, cv) = ((uv.x * 12.0).floor() as i32, (uv.y * 12.0).floor() as i32);
                let over = (cu + cv).rem_euclid(2) == 0;
                let (fu, fv) = ((uv.x * 12.0).fract(), (uv.y * 12.0).fract());
                let strand = if over { (PI * fv).sin() } else { (PI * fu).sin() };
                let grain =
                    pnoise(if over { Vec2::new(uv.x * 96.0, uv.y * 12.0) } else { Vec2::new(uv.x * 12.0, uv.y * 96.0) }, [96; 2], 21);
                (Vec3::new(0.62, 0.45, 0.25) * (0.75 + 0.25 * strand + 0.1 * (grain - 0.5)), 0.8 + 0.2 * grain, strand)
            }
            SurfKind::Cork => {
                let g = pnoise(uv * 80.0, [80; 2], 22);
                let dark = smooth(0.7, 0.8, pnoise(uv * 40.0, [40; 2], 23));
                (Vec3::new(0.55, 0.38, 0.22) * (0.8 + 0.35 * g) * (1.0 - 0.4 * dark), 0.9 + 0.1 * g, g - dark * 0.5)
            }
            SurfKind::Bark => {
                let fiss = (1.0 - (pfbm(Vec2::new(uv.x * 0.5, uv.y), [3, 3], 3, 24) * 2.0 - 1.0).abs() * 6.0).max(0.0);
                let ridge = pnoise(Vec2::new(uv.x * 8.0, uv.y * 40.0), [8; 2], 25);
                (Vec3::new(0.42, 0.34, 0.26) * (0.8 + 0.3 * ridge) * (1.0 - 0.5 * fiss), 0.85 + 0.15 * ridge, ridge - fiss)
            }
            SurfKind::Leather => {
                let cells = pnoise(uv * 70.0, [70; 2], 26);
                let crease = smooth(0.48, 0.5, pnoise(uv * 35.0, [35; 2], 27)) * smooth(0.52, 0.5, pnoise(uv * 35.0, [35; 2], 27));
                (Vec3::splat(0.92 + 0.08 * cells), 0.75 + 0.25 * cells, cells - 0.6 * crease)
            }
            SurfKind::Stone => {
                let etch = smooth(0.6, 0.75, n(5, 4, 28));
                (Vec3::splat(0.97 + 0.03 * n(8, 2, 29)), 0.6 + 0.4 * etch, 0.3 * n(16, 3, 30) + 0.2 * etch)
            }
        }
    }

    fn relief(self) -> f32 {
        match self {
            SurfKind::Paint => 0.0006,
            SurfKind::Plastic => 0.0004,
            SurfKind::Paper => 0.0008,
            SurfKind::Soil => 0.006,
            SurfKind::Terracotta => 0.0015,
            SurfKind::Rattan => 0.004,
            SurfKind::Cork => 0.002,
            SurfKind::Bark => 0.006,
            SurfKind::Leather => 0.001,
            SurfKind::Stone => 0.0004,
        }
    }

    fn textures(self) -> [Texture; 3] {
        let size = 384;
        let texels = sample_grid(size, size, |u, v| self.eval(Vec2::new(u, v)));
        let color = from_texels(size, size, &texels, |t| srgb(t.0.min(Vec3::ONE)));
        let rough = from_texels(size, size, &texels, |t| [1.0, t.1.clamp(0.0, 1.0), 1.0, 1.0]);
        let heights: Vec<f32> = texels.iter().map(|t| t.2).collect();
        [color, rough, height_normals(size, size, self.relief() * 2.0, &heights, true)]
    }
}

fn surf(r: &mut Room, kind: SurfKind) -> R<Surf> {
    let [c, ro, n] = kind.textures();
    Ok(Surf { color: r.tex(c)?, rough: r.tex(ro)?, normal: r.tex(n)?, tile: kind.tile() })
}

fn polyhaven_material(
    r: &mut Room,
    sets: &mut HashMap<(String, &'static str), Texture>,
    set: &str,
    tile: Vec2,
    fallback: Material,
) -> Material {
    match load_set(r, sets, set) {
        Some([diff, arm, nor]) => Material {
            base_color: Vec3::ONE,
            base_color_texture: diff,
            metallic_roughness_texture: arm,
            normal_texture: nor,
            roughness: 1.0,
            metallic: if arm.is_some() { 1.0 } else { 0.0 },
            uv_scale: Vec2::ONE / tile,
            ..Default::default()
        },
        None => fallback,
    }
}

fn leaf_normal() -> Texture {
    images::normal_map(256, 512, 0.004, |u, v| {
        let s = (u - 0.5).abs() * 2.0;
        let rib = smooth(0.06, 0.0, s);
        let vein = smooth(0.08, 0.0, ((v - s * 0.35) * 11.0 - ((v - s * 0.35) * 11.0).round()).abs()) * smooth(0.95, 0.2, s);
        rib - 0.4 * vein + 0.05 * fbm2(Vec2::new(u * 40.0, v * 60.0), 2, 4)
    })
}

struct Mats {
    weave: TextureId,
    weave_n: TextureId,
    weave_r: TextureId,
    paint_s: Surf,
    plastic_s: Surf,
    paper_s: Surf,
    leather_s: Surf,
    stone_s: Surf,
    cork_s: Surf,
    rattan_s: Surf,
    bark_s: Surf,
    velvet: Material,
    suede: Material,
    jacquard: Material,
    oak: Material,
    cherry_dusty: MaterialId,
    walls: [MaterialId; 4],
    ceiling: MaterialId,
    trim: MaterialId,
    floor: MaterialId,
    subfloor: MaterialId,
    walnut: MaterialId,
    walnut_dusty: MaterialId,
    brass: MaterialId,
    black: MaterialId,
    steel: MaterialId,
    glass: MaterialId,
    shade: MaterialId,
    white_plastic: MaterialId,
    pages: MaterialId,
    wax: MaterialId,
    flame: MaterialId,
    wick: MaterialId,
    soil: MaterialId,
    terracotta: MaterialId,
    leaf: MaterialId,
    leaf_old: MaterialId,
    stem: MaterialId,
    covers: Vec<MaterialId>,
    printed: MaterialId,
    magazines: Vec<MaterialId>,
    glazes: Vec<MaterialId>,
}

impl Mats {
    fn fabric(&self, r: &mut Room, color: Vec3) -> MaterialId {
        r.mat(self.fabric_m(color))
    }

    fn fabric_m(&self, color: Vec3) -> Material {
        mottled(self.woven(Material::plastic(color, 1.0).base_texture(self.weave), 0.08), color)
    }

    fn woven(&self, m: Material, tile: f32) -> Material {
        Material {
            metallic_roughness_texture: Some(self.weave_r),
            metallic: 1.0,
            ..m.normal_map(self.weave_n).uv_scale(Vec2::splat(1.0 / tile))
        }
    }
}

const POLYHAVEN_SETS: [&str; 6] = ["walnut_veneer", "velour_velvet", "scuba_suede", "floral_jacquard", "white_oak_veneer", "cherry_veneer"];

fn decode_sets(assets: &Path) -> HashMap<(String, &'static str), Texture> {
    let jobs: Vec<(String, &'static str)> =
        POLYHAVEN_SETS.iter().flat_map(|s| ["diff", "arm", "nor_gl"].map(|k| (s.to_string(), k))).collect();
    let decoded = rrender_model::par_map(&jobs, |(set, stem)| polyhaven_map(assets, set, stem, 2048));
    jobs.into_iter().zip(decoded).filter_map(|(k, t)| Some((k, t?))).collect()
}

fn load_set(r: &mut Room, sets: &mut HashMap<(String, &'static str), Texture>, name: &str) -> Option<[Option<TextureId>; 3]> {
    let mut take = |stem: &'static str| sets.remove(&(name.to_string(), stem)).and_then(|t| r.tex(t).ok());
    let diff = take("diff")?;
    Some([Some(diff), take("arm"), take("nor_gl")])
}

fn materials(r: &mut Room, assets: &Path) -> R<Mats> {
    let (weave, weave_n, weave_r) = weave_textures();
    let (weave, weave_n, weave_r) = (r.tex(weave)?, r.tex(weave_n)?, r.tex(weave_r)?);
    let paint_s = surf(r, SurfKind::Paint)?;
    let plastic_s = surf(r, SurfKind::Plastic)?;
    let paper_s = surf(r, SurfKind::Paper)?;
    let soil_s = surf(r, SurfKind::Soil)?;
    let terra_s = surf(r, SurfKind::Terracotta)?;
    let leather_s = surf(r, SurfKind::Leather)?;
    let stone_s = surf(r, SurfKind::Stone)?;
    let cork_s = surf(r, SurfKind::Cork)?;
    let rattan_s = surf(r, SurfKind::Rattan)?;
    let bark_s = surf(r, SurfKind::Bark)?;
    let woven = |m: Material, tile: f32| Material {
        metallic_roughness_texture: Some(weave_r),
        metallic: 1.0,
        ..m.normal_map(weave_n).uv_scale(Vec2::splat(1.0 / tile))
    };
    let mut sets = decode_sets(assets);
    let velvet = polyhaven_material(
        r,
        &mut sets,
        "velour_velvet",
        Vec2::new(0.284, 0.273),
        woven(Material::plastic(Vec3::new(0.3, 0.04, 0.05), 1.0).base_texture(weave), 0.08),
    );
    let suede = polyhaven_material(
        r,
        &mut sets,
        "scuba_suede",
        Vec2::new(0.285, 0.279),
        woven(Material::plastic(Vec3::new(0.035, 0.14, 0.15), 1.0).base_texture(weave), 0.08),
    );
    let jacquard = polyhaven_material(
        r,
        &mut sets,
        "floral_jacquard",
        Vec2::new(0.253, 0.384),
        woven(Material::plastic(Vec3::new(0.12, 0.12, 0.14), 1.0).base_texture(weave), 0.08),
    );
    let oak = polyhaven_material(r, &mut sets, "white_oak_veneer", Vec2::splat(0.5), Material::plastic(Vec3::new(0.3, 0.19, 0.1), 0.5));
    let cherry = polyhaven_material(r, &mut sets, "cherry_veneer", Vec2::splat(1.0), Material::plastic(Vec3::new(0.25, 0.1, 0.05), 0.5));
    let mut walls = [MaterialId(0); 4];
    for side in [Side::Back, Side::Front, Side::Left, Side::Right] {
        let (albedo, normal, rough) = wall_textures(side);
        let (albedo, normal, rough) = (r.tex(albedo)?, r.tex(normal)?, r.tex(rough)?);
        walls[side as usize] = r.mat(
            Material { metallic_roughness_texture: Some(rough), metallic: 1.0, ..Material::plastic(Vec3::new(0.62, 0.58, 0.52), 0.9) }
                .base_texture(albedo)
                .normal_map(normal)
                .with_finish(FinishLayer { color: Some(Vec3::new(0.5, 0.46, 0.4)), ..FinishLayer::new(Mask::Noise, 0.5).strength(0.3) }),
        );
    }
    let ceiling = r.mat(paint_s.on(Material::plastic(Vec3::new(0.72, 0.71, 0.68), 0.95)));
    let trim = r.mat(paint_s.on(Material::plastic(Vec3::new(0.76, 0.75, 0.71), 0.5)).worn(0.15, 0.2, 0.5));

    let (pc, pr, pn) = plank_textures();
    let (pc, pr, pn) = (r.tex(pc)?, r.tex(pr)?, r.tex(pn)?);
    let floor = r.mat(
        Material {
            base_color_texture: Some(pc),
            metallic_roughness_texture: Some(pr),
            normal_texture: Some(pn),
            roughness: 1.0,
            ..Material::plastic(Vec3::ONE, 1.0)
        }
        .clearcoat(0.25, 0.18)
        .worn(0.35, 0.25, 0.25),
    );
    let subfloor = r.mat(Material::diffuse(Vec3::splat(0.02)));

    let walnut = match load_set(r, &mut sets, "walnut_veneer") {
        Some([diff, arm, nor]) => Material {
            base_color: Vec3::new(0.62, 0.5, 0.42),
            base_color_texture: diff,
            metallic_roughness_texture: arm,
            normal_texture: nor,
            roughness: 0.9,
            metallic: if arm.is_some() { 1.0 } else { 0.0 },
            uv_scale: Vec2::splat(1.0 / 1.8),
            ..Default::default()
        },
        None => {
            let t = r.tex(walnut_texture())?;
            Material::plastic(Vec3::ONE, 0.5).base_texture(t).uv_scale(Vec2::splat(1.0 / 1.8))
        }
    }
    .clearcoat(0.45, 0.12);
    let stains = r.tex(stain_mask())?;
    let walnut_dusty = r.mat(walnut.clone().worn(0.2, 0.0, 0.9));
    let cherry_dusty = r.mat(Material { base_color: Vec3::new(0.85, 0.7, 0.6), ..cherry }.clearcoat(0.4, 0.15).worn(0.2, 0.0, 0.9));
    let walnut = r.mat(walnut.worn(0.35, 0.4, 0.0).with_finish(FinishLayer {
        threshold: 0.25,
        softness: 0.3,
        roughness: Some(0.6),
        clearcoat: Some(0.1),
        ..FinishLayer::new(Mask::Texture(stains), 0.8)
    }));

    let brass = r.mat(Material::metal(Vec3::new(0.86, 0.64, 0.34), 0.3).worn(0.4, 0.35, 0.1));
    let black = r.mat(plastic_s.on(Material::plastic(Vec3::splat(0.022), 0.55)).worn(0.3, 0.2, 0.3));
    let steel = r.mat(Material::metal(Vec3::new(0.78, 0.77, 0.75), 0.22).worn(0.6, 0.3, 0.0));
    let glass = r.mat(Material::glass(1.52).thin());
    let shade = r.mat(Material {
        base_color: Vec3::new(0.88, 0.74, 0.55),
        base_color_texture: Some(weave),
        normal_texture: Some(weave_n),
        metallic_roughness_texture: Some(weave_r),
        uv_scale: Vec2::splat(1.0 / 0.08),
        transmission: 0.5,
        thin_walled: true,
        roughness: 0.85,
        ior: 1.4,
        ..Default::default()
    });
    let white_plastic = r.mat(plastic_s.on(Material::plastic(Vec3::new(0.75, 0.74, 0.7), 0.45)).worn(0.0, 0.3, 0.3));
    let pages = r.mat(paper_s.on_tile(Material::plastic(Vec3::new(0.74, 0.7, 0.58), 0.9), 0.05).worn(0.0, 0.0, 0.4));
    let wax = r.mat(Material::plastic(Vec3::new(0.8, 0.74, 0.6), 0.45));
    let flame = r.mat(Material::emissive(Vec3::new(1.0, 0.55, 0.18), 90.0));
    let wick = r.mat(Material::diffuse(Vec3::splat(0.02)));
    let soil = r.mat(soil_s.on(Material::diffuse(Vec3::splat(0.3))));
    let terracotta = r.mat(terra_s.on(Material::plastic(Vec3::ONE, 0.9)).worn(0.0, 0.0, 0.4));
    let leaf_t = r.tex(leaf_texture(false))?;
    let leaf_n = r.tex(leaf_normal())?;
    let leaf = r.mat(Material {
        transmission: 0.2,
        thin_walled: true,
        ..Material::plastic(Vec3::ONE, 0.36).base_texture(leaf_t).normal_map(leaf_n).worn(0.0, 0.2, 0.35)
    });
    let leaf_o = r.tex(leaf_texture(true))?;
    let leaf_old = r.mat(Material {
        transmission: 0.15,
        thin_walled: true,
        ..Material::plastic(Vec3::ONE, 0.6).base_texture(leaf_o).normal_map(leaf_n)
    });
    let stem = r.mat(bark_s.on(Material::plastic(Vec3::new(0.3, 0.27, 0.2), 0.8)));

    let spine = r.tex(spine_texture())?;
    let covers = (0..12)
        .map(|k| {
            let glossy = k % 3 == 1;
            let tint = Vec3::new(0.82 + 0.18 * hash(k, 0, 5), 0.82 + 0.18 * hash(k, 1, 5), 0.82 + 0.18 * hash(k, 2, 5));
            let m = Material::plastic(tint, if glossy { 0.35 } else { 0.75 }).base_texture(spine).worn(0.2, 0.15, 0.35);
            r.mat(if glossy { m.clearcoat(0.6, 0.12) } else { m })
        })
        .collect();
    let printed_t = r.tex(printed_texture())?;
    let printed = r.mat(paper_s.on_tile(Material::plastic(Vec3::ONE, 0.85).base_texture(printed_t), 1.0));
    let mut magazines = Vec::new();
    for k in 0..4 {
        let t = r.tex(magazine_texture(k + 11))?;
        magazines
            .push(r.mat(paper_s.on_tile(Material::plastic(Vec3::ONE, 0.35).base_texture(t), 1.0).clearcoat(0.5, 0.15).worn(0.0, 0.3, 0.0)));
    }
    let glazes = [
        Vec3::new(0.7, 0.68, 0.62),
        Vec3::new(0.05, 0.16, 0.17),
        Vec3::new(0.32, 0.12, 0.06),
        Vec3::new(0.08, 0.08, 0.09),
        Vec3::new(0.5, 0.42, 0.28),
        Vec3::new(0.18, 0.24, 0.3),
    ]
    .iter()
    .map(|&c| r.mat(Material::plastic(c, 0.4).clearcoat(0.9, 0.05).worn(0.1, 0.3, 0.2)))
    .collect();
    Ok(Mats {
        weave,
        weave_n,
        weave_r,
        paint_s,
        plastic_s,
        paper_s,
        leather_s,
        stone_s,
        cork_s,
        rattan_s,
        bark_s,
        velvet,
        suede,
        jacquard,
        oak,
        cherry_dusty,
        walls,
        ceiling,
        trim,
        floor,
        subfloor,
        walnut,
        walnut_dusty,
        brass,
        black,
        steel,
        glass,
        shade,
        white_plastic,
        pages,
        wax,
        flame,
        wick,
        soil,
        terracotta,
        leaf,
        leaf_old,
        stem,
        covers,
        printed,
        magazines,
        glazes,
    })
}

fn dusk_sky(width: u32) -> HdrImage {
    let height = width / 2;
    let rows: Vec<u32> = (0..height).collect();
    let data = rrender_model::par_map(&rows, |&y| (0..width).map(|x| sky_radiance(x, y, width, height)).collect::<Vec<_>>()).concat();
    HdrImage { width, height, data }
}

const STREET_D: f32 = 16.0;
const STREET_EYE: f32 = 4.35;
const LAMP_HEAD: Vec3 = Vec3::new(-9.0, 5.6 - STREET_EYE, -6.5);
const SODIUM: Vec3 = Vec3::new(1.0, 0.48, 0.12);

struct House {
    z: [f32; 2],
    top: f32,
    wall: Vec3,
    spacing: f32,
}

const HOUSES: [House; 6] = [
    House { z: [-34.0, -21.0], top: 8.6, wall: Vec3::new(0.05, 0.035, 0.03), spacing: 2.4 },
    House { z: [-20.6, -12.4], top: 7.6, wall: Vec3::new(0.07, 0.065, 0.058), spacing: 2.1 },
    House { z: [-12.0, -2.8], top: 9.4, wall: Vec3::new(0.05, 0.028, 0.02), spacing: 2.6 },
    House { z: [-2.8, 5.5], top: 8.0, wall: Vec3::new(0.075, 0.07, 0.062), spacing: 2.2 },
    House { z: [6.0, 18.0], top: 9.8, wall: Vec3::new(0.05, 0.04, 0.035), spacing: 2.5 },
    House { z: [18.0, 30.0], top: 7.4, wall: Vec3::new(0.06, 0.05, 0.045), spacing: 2.3 },
];

fn sky_radiance(x: u32, y: u32, width: u32, height: u32) -> Vec3 {
    let glow = Vec3::new(-0.62, 0.0, 0.78).normalize();
    let zenith = Vec3::new(0.003, 0.016, 0.07);
    let horizon = Vec3::new(0.022, 0.05, 0.13);
    let glow_col = Vec3::new(0.2, 0.08, 0.025);
    let (u, v) = ((x as f32 + 0.5) / width as f32, (y as f32 + 0.5) / height as f32);
    let (phi, theta) = ((u - 0.5) * TAU, v * PI);
    let d = Vec3::new(theta.sin() * phi.sin(), theta.cos(), -theta.sin() * phi.cos());
    let elev = d.y.clamp(-1.0, 1.0).asin();
    let a = phi + PI;
    let hills = 0.015 + 0.03 * fbm2(Vec2::new(a * 1.7, 0.5), 3, 11);
    let trees = hills + 0.06 * fbm2(Vec2::new(a * 22.0, 1.5), 4, 12).powi(2) * smooth(0.3, 0.6, fbm2(Vec2::new(a * 3.0, 4.0), 2, 13));
    let cell = (a / TAU * 70.0).floor() as i32;
    let f = (a / TAU * 70.0).fract();
    let wall = 0.025 + 0.02 * hash(cell, 1, 5);
    let roof = wall + 0.025 * (1.0 - (2.0 * f - 1.0).abs());
    let house = if hash(cell, 0, 5) < 0.4 && (0.08..0.92).contains(&f) { roof } else { 0.0 };
    let top = trees.max(house);
    let mut c = if elev < top {
        let mut c = Vec3::new(0.0025, 0.003, 0.0045);
        if house > trees && elev < wall && elev > 0.004 {
            let (wx, wy) = ((f * 6.0).fract(), (elev / wall * 3.0).fract());
            if hash(cell, (f * 6.0) as i32 + 10 * (elev / wall * 3.0) as i32, 9) < 0.25
                && (0.3..0.7).contains(&wx)
                && (0.25..0.7).contains(&wy)
            {
                c = Vec3::new(1.0, 0.6, 0.3) * 0.15;
            }
        }
        c
    } else {
        let t = (elev.max(0.0) / FRAC_PI_2).powf(0.5);
        let dh = Vec3::new(d.x, 0.0, d.z).normalize_or(Vec3::X);
        let g = ((dh.dot(glow) + 1.0) * 0.5).powf(5.0) * (-elev.max(0.0) * 6.0).exp();
        horizon.lerp(zenith, t) + glow_col * g
    };
    if d.y < 0.0 {
        c = Vec3::new(0.004, 0.005, 0.007);
    }
    if d.x < -0.02 {
        let t = STREET_D / -d.x;
        let (hz, hy) = (d.z * t, STREET_EYE + d.y * t);
        if hy <= 0.0 {
            let tg = STREET_EYE / -d.y;
            c = street(Vec2::new(d.x * tg, d.z * tg));
        } else if let Some((k, h)) = HOUSES.iter().enumerate().find(|(_, h)| (h.z[0]..h.z[1]).contains(&hz))
            && hy < h.top
        {
            c = facade(k, h, hz, hy);
        } else if d.y < 0.0 {
            let tg = STREET_EYE / -d.y;
            c = street(Vec2::new(d.x * tg, d.z * tg));
        }
        let tp = -LAMP_HEAD.x / -d.x;
        let (pz, py) = (d.z * tp, d.y * tp);
        if (pz - LAMP_HEAD.z).abs() < 0.07 && py < LAMP_HEAD.y && py > -STREET_EYE {
            c = Vec3::new(0.004, 0.004, 0.005) + SODIUM * 0.02;
        }
    } else if d.y < 0.0 {
        let tg = STREET_EYE / -d.y;
        c = street(Vec2::new(d.x * tg, d.z * tg));
    }
    let ang = d.dot(LAMP_HEAD.normalize()).clamp(-1.0, 1.0).acos();
    c + SODIUM * (16.0 * smooth(0.016, 0.011, ang) + 0.1 * (-(ang / 0.06).powi(2)).exp() + 0.012 * (-(ang / 0.25).powi(2)).exp())
}

fn street(g: Vec2) -> Vec3 {
    let foot = Vec2::new(LAMP_HEAD.x, LAMP_HEAD.z);
    let pool = SODIUM * 0.12 * (-(g - foot).length_squared() / 14.0).exp();
    let sidewalk = g.x < -STREET_D + 2.5 || g.x > -3.0;
    let base = if sidewalk { Vec3::new(0.012, 0.012, 0.014) } else { Vec3::new(0.006, 0.0065, 0.008) };
    let lane = !sidewalk && ((g.x + 9.5).abs() < 0.06) && (g.y * 0.33).fract() < 0.5;
    (base + pool * if sidewalk { 0.5 } else { 0.3 }) * if lane { 6.0 } else { 1.0 } * (0.85 + 0.3 * fbm2(g * 0.7, 3, 4))
}

fn facade(k: usize, h: &House, z: f32, y: f32) -> Vec3 {
    let p = Vec2::new(z, y);
    let spill = SODIUM * 0.55 * (-(Vec2::new(z - LAMP_HEAD.z, y - LAMP_HEAD.y - STREET_EYE).length_squared()) / 22.0).exp();
    let albedo = h.wall * 6.0 * (0.85 + 0.3 * fbm2(p * 0.6, 3, k as u32 + 40));
    let ambient = Vec3::new(0.035, 0.06, 0.14);
    let mut c = albedo * ambient + albedo * spill * 0.035;
    if y > h.top - 0.45 {
        return c * 0.6;
    }
    let col = ((z - h.z[0]) / h.spacing).floor() as i32;
    let fz = ((z - h.z[0]) / h.spacing).fract();
    let (ground, storey) = (3.2, 2.9);
    let in_x = (0.28..0.72).contains(&fz);
    let id = k as i32 * 100 + col;
    if y < ground {
        if k == 2 && (0.6..2.7).contains(&y) && (0.1..0.9).contains(&fz) {
            let shelves = if (y * 3.0).fract() < 0.1 { 0.4 } else { 1.0 };
            return Vec3::new(0.9, 0.78, 0.55) * 0.28 * shelves;
        }
        if hash(id, 77, 1) < 0.3 && (0.38..0.62).contains(&fz) && y < 2.3 {
            return Vec3::new(0.01, 0.008, 0.007);
        }
        return c;
    }
    let row = ((y - ground) / storey).floor() as i32;
    let fy = ((y - ground) / storey).fract();
    if y > h.top - 1.0 || !in_x {
        return c;
    }
    if (0.17..0.22).contains(&fy) {
        return c * 1.7;
    }
    if !(0.22..0.8).contains(&fy) {
        return c;
    }
    let (wx, wy) = ((fz - 0.28) / 0.44, (fy - 0.22) / 0.58);
    let bars = (wx - 0.5).abs() < 0.025 || (wy - 0.62).abs() < 0.03 || wx < 0.04 || wx > 0.96 || wy < 0.04 || wy > 0.96;
    let hh = [hash(id, row, 3), hash(id, row, 4), hash(id, row, 5), hash(id, row, 6)];
    c = if hh[0] < 0.48 {
        let tone = if hh[1] < 0.5 {
            Vec3::new(1.0, 0.6, 0.28)
        } else if hh[1] < 0.8 {
            Vec3::new(0.95, 0.8, 0.58)
        } else {
            Vec3::new(0.45, 0.62, 1.0)
        };
        let mut b = (0.4 + 0.55 * hh[2]) * (0.7 + 0.45 * wy) * 0.5;
        if hh[3] < 0.3 {
            let open = (wx - 0.5).abs() < 0.12 * hh[2];
            b *= if open { 1.0 } else { 0.45 + 0.3 * (wx * 30.0 + hh[1] * 9.0).sin().abs() };
        } else if hh[3] < 0.5 {
            b *= if (wy * 16.0).fract() < 0.55 { 0.35 } else { 0.9 };
        } else if hh[3] < 0.65 {
            b *= if wy < 0.45 { 0.3 } else { 1.0 };
        } else if wx < 0.18 || wx > 0.82 {
            b *= 0.35;
        }
        tone * b
    } else {
        Vec3::new(0.006, 0.012, 0.03) + if hh[1] < 0.25 { Vec3::new(0.02, 0.012, 0.005) } else { Vec3::ZERO }
    };
    if bars { albedo * ambient * 0.5 } else { c }
}

fn block(r: &mut Room, min: Vec3, max: Vec3, mat: MaterialId, name: &str) -> R<()> {
    r.add(rounded_box(max - min, 0.002, 1), mat, at((min + max) * 0.5), name)?;
    Ok(())
}

fn wall_block(r: &mut Room, m: &Mats, side: Side, min: Vec3, max: Vec3, name: &str) -> R<()> {
    let c = (min + max) * 0.5;
    let mut mesh = rounded_box(max - min, 0.002, 1);
    let (axis, half) = side.span();
    for (uv, p) in mesh.uvs.iter_mut().zip(&mesh.positions) {
        let w = *p + c;
        *uv = Vec2::new((w[axis] + half) / (2.0 * half), 1.0 - w.y / RH);
    }
    r.add(mesh, m.walls[side as usize], at(c), name)?;
    Ok(())
}

fn shell(r: &mut Room, m: &Mats) -> R<()> {
    let mut floor = MeshBuilder::new();
    let rows = (2.0 * RZ / PLANK_W).round() as i32;
    for row in 0..rows {
        let z = -RZ + (row as f32 + 0.5) * PLANK_W;
        let mut x = -RX - r.f(0.0, 1.6);
        while x < RX {
            let len = r.f(0.9, 2.4);
            let (a, b) = (x.max(-RX), (x + len).min(RX));
            x += len;
            if b - a < 0.04 {
                continue;
            }
            let l = b - a;
            let mut part = rounded_box(Vec3::new(l - 0.0015, 0.014, PLANK_W - 0.0015), 0.0022, 2);
            let strip = r.rng.below(PLANK_STRIPS as usize) as f32;
            let off = r.f(0.0, (PLANK_TEX_LEN - l).max(0.0));
            for (uv, p) in part.uvs.iter_mut().zip(&part.positions) {
                *uv = Vec2::new((p.x + l * 0.5 + off) / PLANK_TEX_LEN, (strip + 0.5 + 0.94 * p.z / PLANK_W) / PLANK_STRIPS as f32);
            }
            let tilt = Quat::from_euler(EulerRot::XYZ, r.j(0.0005), 0.0, r.j(0.0004));
            floor.add(&part, Affine3A::from_rotation_translation(tilt, Vec3::new((a + b) * 0.5, -0.0072 + r.j(0.0004), z)));
        }
    }
    r.add(floor.build(), m.floor, Affine3A::IDENTITY, "oak plank floor")?;
    block(r, Vec3::new(-RX - WALL, -0.12, -RZ - WALL), Vec3::new(RX + WALL, -0.012, RZ + WALL), m.subfloor, "subfloor")?;

    let (y0, y1) = (-0.1, RH + WALL);
    wall_block(r, m, Side::Back, Vec3::new(-RX - WALL, y0, -RZ - WALL), Vec3::new(RX + WALL, y1, -RZ), "back wall")?;
    let [dx0, dx1] = DOOR_X;
    wall_block(r, m, Side::Front, Vec3::new(-RX - WALL, y0, RZ), Vec3::new(dx0, y1, RZ + WALL), "front wall")?;
    wall_block(r, m, Side::Front, Vec3::new(dx1, y0, RZ), Vec3::new(RX + WALL, y1, RZ + WALL), "front wall")?;
    wall_block(r, m, Side::Front, Vec3::new(dx0, DOOR_H, RZ), Vec3::new(dx1, y1, RZ + WALL), "front wall above door")?;
    wall_block(r, m, Side::Right, Vec3::new(RX, y0, -RZ), Vec3::new(RX + WALL, y1, RZ), "right wall")?;
    let (lx0, lx1) = (-RX - WALL, -RX);
    wall_block(r, m, Side::Left, Vec3::new(lx0, -3.4, -RZ), Vec3::new(lx1, WIN_Y[0], RZ), "left wall below window")?;
    wall_block(r, m, Side::Left, Vec3::new(lx0, WIN_Y[1], -RZ), Vec3::new(lx1, y1, RZ), "left wall above window")?;
    wall_block(r, m, Side::Left, Vec3::new(lx0, WIN_Y[0], -RZ), Vec3::new(lx1, WIN_Y[1], WIN_Z[0]), "left wall beside window")?;
    wall_block(r, m, Side::Left, Vec3::new(lx0, WIN_Y[0], WIN_Z[1]), Vec3::new(lx1, WIN_Y[1], RZ), "left wall beside window")?;
    block(r, Vec3::new(-RX - WALL, RH, -RZ - WALL), Vec3::new(RX + WALL, RH + WALL, RZ + WALL), m.ceiling, "ceiling")?;

    let (bh, bt) = (0.1, 0.016);
    for (size, c, name) in [
        (Vec3::new(2.0 * RX, bh, bt), Vec3::new(0.0, bh * 0.5, -RZ + bt * 0.5), "baseboard back"),
        (Vec3::new(DOOR_X[0] - 0.07 + RX, bh, bt), Vec3::new((-RX + DOOR_X[0] - 0.07) * 0.5, bh * 0.5, RZ - bt * 0.5), "baseboard front"),
        (Vec3::new(RX - DOOR_X[1] - 0.07, bh, bt), Vec3::new((RX + DOOR_X[1] + 0.07) * 0.5, bh * 0.5, RZ - bt * 0.5), "baseboard front"),
        (Vec3::new(bt, bh, 2.0 * RZ), Vec3::new(-RX + bt * 0.5, bh * 0.5, 0.0), "baseboard left"),
        (Vec3::new(bt, bh, 2.0 * RZ), Vec3::new(RX - bt * 0.5, bh * 0.5, 0.0), "baseboard right"),
    ] {
        r.add(rounded_box(size, 0.005, 2), m.trim, at(c), name)?;
    }
    let cs = 0.035;
    for (size, c) in [
        (Vec3::new(2.0 * RX, cs, cs), Vec3::new(0.0, RH - cs * 0.5, -RZ + cs * 0.5)),
        (Vec3::new(2.0 * RX, cs, cs), Vec3::new(0.0, RH - cs * 0.5, RZ - cs * 0.5)),
        (Vec3::new(cs, cs, 2.0 * RZ), Vec3::new(-RX + cs * 0.5, RH - cs * 0.5, 0.0)),
        (Vec3::new(cs, cs, 2.0 * RZ), Vec3::new(RX - cs * 0.5, RH - cs * 0.5, 0.0)),
    ] {
        r.add(rounded_box(size, 0.012, 3), m.trim, at(c), "crown molding")?;
    }

    let outlet = r.mesh(rounded_box(Vec3::new(0.08, 0.08, 0.01), 0.004, 2))?;
    let plug = r.mesh(rounded_box(Vec3::new(0.036, 0.046, 0.03), 0.008, 3))?;
    for x in [-1.86, 1.08] {
        r.put(outlet, m.white_plastic, at(Vec3::new(x, 0.28, -RZ + 0.005)), "wall outlet");
        let (dx, roll) = (r.j(0.004), r.j(0.15));
        r.put(plug, m.white_plastic, at_ypr(Vec3::new(x + dx, 0.28, -RZ + 0.024), 0.0, 0.0, roll), "plug");
    }
    r.put(outlet, m.white_plastic, at(Vec3::new(2.34, 1.08, -RZ + 0.005)), "light switch");
    Ok(())
}

fn hallway(r: &mut Room, m: &Mats) -> R<()> {
    let [dx0, dx1] = DOOR_X;
    let (hx0, hx1, hz1) = (-2.0, 0.6, RZ + 1.8);
    block(r, Vec3::new(hx0, -0.12, RZ), Vec3::new(hx1, 0.0, hz1), m.walnut, "hallway floor")?;
    block(r, Vec3::new(hx0 - WALL, -0.12, RZ), Vec3::new(hx0, RH + WALL, hz1 + WALL), m.ceiling, "hallway wall")?;
    block(r, Vec3::new(hx1, -0.12, RZ), Vec3::new(hx1 + WALL, RH + WALL, hz1 + WALL), m.ceiling, "hallway wall")?;
    block(r, Vec3::new(hx0, -0.12, hz1), Vec3::new(hx1, RH + WALL, hz1 + WALL), m.ceiling, "hallway wall")?;
    block(r, Vec3::new(hx0 - WALL, RH, RZ), Vec3::new(hx1 + WALL, RH + WALL, hz1 + WALL), m.ceiling, "hallway ceiling")?;
    let mut casing = MeshBuilder::new();
    for x in [dx0 - 0.035, dx1 + 0.035] {
        casing.rounded_box(Vec3::new(0.07, DOOR_H + 0.07, 0.02), 0.005, 2, at(Vec3::new(x, (DOOR_H + 0.07) * 0.5, RZ - 0.01)));
    }
    casing.rounded_box(Vec3::new(dx1 - dx0 + 0.14, 0.07, 0.02), 0.005, 2, at(Vec3::new((dx0 + dx1) * 0.5, DOOR_H + 0.035, RZ - 0.01)));
    for x in [dx0 + 0.008, dx1 - 0.008] {
        casing.rounded_box(Vec3::new(0.016, DOOR_H, WALL), 0.003, 1, at(Vec3::new(x, DOOR_H * 0.5, RZ + WALL * 0.5)));
    }
    casing.rounded_box(Vec3::new(dx1 - dx0, 0.016, WALL), 0.003, 1, at(Vec3::new((dx0 + dx1) * 0.5, DOOR_H - 0.008, RZ + WALL * 0.5)));
    r.add(casing.build(), m.trim, Affine3A::IDENTITY, "door casing")?;
    let (dw, dt) = (dx1 - dx0 - 0.03, 0.04);
    let mut door = MeshBuilder::new();
    door.rounded_box(Vec3::new(dw, DOOR_H - 0.02, dt), 0.004, 2, at(Vec3::new(-dw * 0.5, (DOOR_H - 0.02) * 0.5, 0.0)));
    for (y, h) in [(0.35, 0.55), (1.3, 0.95)] {
        door.rounded_box(Vec3::new(dw - 0.2, h, dt + 0.008), 0.01, 2, at(Vec3::new(-dw * 0.5, y + h * 0.5 - 0.25, 0.0)));
    }
    let hinge = Vec3::new(dx1 - 0.02, 0.005, RZ + WALL + 0.03);
    let door_pose = at(hinge) * Affine3A::from_rotation_y(1.75);
    r.add(door.build(), m.trim, door_pose, "door")?;
    let mut handle = MeshBuilder::new();
    for side in [-1.0f32, 1.0] {
        handle.tube(
            &[Vec3::new(-dw + 0.07, 1.0, side * 0.02), Vec3::new(-dw + 0.07, 1.0, side * 0.06), Vec3::new(-dw + 0.18, 1.0, side * 0.065)],
            0.009,
            10,
            false,
        );
    }
    r.add(handle.build(), m.brass, door_pose, "door handle")?;
    let mut hook = MeshBuilder::new();
    hook.tube(
        &[Vec3::new(hx0 + 0.005, 1.75, RZ + 1.1), Vec3::new(hx0 + 0.06, 1.75, RZ + 1.1), Vec3::new(hx0 + 0.07, 1.8, RZ + 1.1)],
        0.006,
        8,
        false,
    );
    r.add(hook.build(), m.brass, Affine3A::IDENTITY, "coat hook")?;
    let coat = drape(
        &[Vec2::new(0.0, 1.78), Vec2::new(0.05, 1.76), Vec2::new(0.09, 1.6), Vec2::new(0.1, 1.2), Vec2::new(0.12, 0.85)],
        0.24,
        0.025,
        0.08,
        51,
    );
    let wool = m.fabric(r, Vec3::new(0.09, 0.07, 0.06));
    r.add(coat, wool, at(Vec3::new(hx0 + 0.02, 0.0, RZ + 1.1)), "coat")?;
    let bulb = Vec3::new(-0.75, RH - 0.25, RZ + 0.95);
    let mut cord = MeshBuilder::new();
    cord.tube(&[bulb + Vec3::Y * 0.03, Vec3::new(bulb.x, RH, bulb.z)], 0.003, 6, false);
    cord.lathe(&[Vec2::new(0.0, 0.0), Vec2::new(0.016, 0.0), Vec2::new(0.016, 0.05), Vec2::new(0.0, 0.05)], 16, at(bulb + Vec3::Y * 0.025));
    r.add(cord.build(), m.black, Affine3A::IDENTITY, "hall bulb cord")?;
    r.scene.add_light(Light::Point { position: bulb, color: WARM, intensity: 2.2, radius: 0.03 });
    Ok(())
}

fn window(r: &mut Room, m: &Mats) -> R<()> {
    let [z0, z1] = WIN_Z;
    let [y0, y1] = WIN_Y;
    let (x0, x1) = (-RX - 0.1, -RX - 0.04);
    let xc = (x0 + x1) * 0.5;
    let fw = 0.07;
    let mut frame = MeshBuilder::new();
    let mut bar = |size: Vec3, c: Vec3| {
        frame.rounded_box(size, 0.006, 2, at(c));
    };
    let (zc, yt) = ((z0 + z1) * 0.5, 1.88);
    bar(Vec3::new(x1 - x0, y1 - y0, fw), Vec3::new(xc, (y0 + y1) * 0.5, z0 + fw * 0.5));
    bar(Vec3::new(x1 - x0, y1 - y0, fw), Vec3::new(xc, (y0 + y1) * 0.5, z1 - fw * 0.5));
    bar(Vec3::new(x1 - x0, fw, z1 - z0), Vec3::new(xc, y1 - fw * 0.5, zc));
    bar(Vec3::new(x1 - x0, fw + 0.02, z1 - z0), Vec3::new(xc, y0 + fw * 0.5 + 0.01, zc));
    bar(Vec3::new(x1 - x0 + 0.01, y1 - y0, 0.08), Vec3::new(xc + 0.005, (y0 + y1) * 0.5, zc));
    bar(Vec3::new(x1 - x0 + 0.01, 0.07, z1 - z0), Vec3::new(xc + 0.005, yt, zc));
    for (za, zb) in [(z0 + fw, zc - 0.04), (zc + 0.04, z1 - fw)] {
        let zm = (za + zb) * 0.5;
        bar(Vec3::new(0.04, 0.028, zb - za), Vec3::new(xc + 0.01, (y0 + fw + yt) * 0.5, zm));
        bar(Vec3::new(0.04, yt - y0 - fw, 0.028), Vec3::new(xc + 0.01, (y0 + fw + yt) * 0.5, zm));
        bar(Vec3::new(0.04, y1 - yt - fw, 0.028), Vec3::new(xc + 0.01, (yt + y1 - fw) * 0.5, zm));
        bar(Vec3::new(0.045, 0.04, zb - za), Vec3::new(xc + 0.012, y0 + fw + 0.02, zm));
        bar(Vec3::new(0.045, 0.04, zb - za), Vec3::new(xc + 0.012, yt - 0.055, zm));
    }
    r.add(frame.build(), m.trim, Affine3A::IDENTITY, "window frame")?;
    r.add(Mesh::cuboid(Vec3::new(0.004, y1 - y0, z1 - z0)), m.glass, at(Vec3::new(xc - 0.005, (y0 + y1) * 0.5, zc)), "window glass")?;
    let handle = tube(&spline(&[Vec3::ZERO, Vec3::new(0.03, 0.0, 0.0), Vec3::new(0.035, -0.07, 0.0)], 6), 0.006, 10, false);
    r.add(handle, m.brass, at(Vec3::new(x1 + 0.005, 1.4, zc + 0.08)), "window handle")?;

    let sill = rounded_box(Vec3::new(0.11, 0.035, z1 - z0 + 0.12), 0.006, 2);
    r.add(sill, m.trim, at(Vec3::new(-RX + 0.012, y0 + 0.0, zc)), "window sill")?;
    let top = y0 + 0.0175;
    small_succulent(r, m, Vec3::new(-RX + 0.0, top, z1 - 0.2), 2)?;
    sill_clutter(r, m, top)?;
    radiator(r, m)?;
    candle(r, m, Vec3::new(-RX + 0.005, top, zc - 0.36), 0.035, 0.07, false)?;
    for k in 0..3 {
        let size = Vec3::new(r.f(0.09, 0.11), 0.0012, r.f(0.21, 0.23));
        let mesh = rounded_box(size, 0.0005, 1);
        let pose = at_yaw(Vec3::new(-RX + 0.01 + r.j(0.006), top + 0.0006 + 0.0012 * k as f32, zc + 0.15 + r.j(0.01)), r.j(0.12));
        let mat = if k == 2 { m.printed } else { m.white_plastic };
        r.add(mesh, mat, pose, "envelope")?;
    }
    Ok(())
}

fn street_tree(r: &mut Room) -> R<()> {
    let bark = r.mat(Material::plastic(Vec3::new(0.025, 0.022, 0.02), 0.85));
    let mut mb = MeshBuilder::new();
    let mut stack = vec![(Vec3::new(-7.2, -3.4, -1.1), Vec3::new(0.12, 1.0, 0.1).normalize(), 3.8f32, 0.12f32, 5u32)];
    while let Some((p, dir, len, rad, depth)) = stack.pop() {
        let n = 9;
        let mut pts = vec![p];
        let mut d = dir;
        for _ in 0..n {
            d = (d + Vec3::new(r.j(0.28), r.j(0.12) + 0.04, r.j(0.28))).normalize();
            let mut q = *pts.last().unwrap() + d * len / n as f32;
            q.x = q.x.min(-3.3);
            pts.push(q);
        }
        let r1 = rad * 0.62;
        mb.add(&tapered_tube(&pts, rad, r1, if depth > 2 { 10 } else { 6 }), Affine3A::IDENTITY);
        if depth == 0 {
            for _ in 0..5 {
                let i = 3 + r.rng.below(n - 3);
                let td = (d + Vec3::new(r.j(1.0), r.j(0.6) + 0.3, r.j(1.0))).normalize();
                let tl = r.f(0.12, 0.3);
                let twig: Vec<Vec3> = (0..=4).map(|k| pts[i] + td * tl * k as f32 / 4.0 + Vec3::Y * 0.01 * (k * k) as f32).collect();
                mb.add(&tapered_tube(&twig, r1.max(0.004), 0.0012, 4), Affine3A::IDENTITY);
            }
            continue;
        }
        let children = if depth >= 4 { 3 } else { 2 + r.rng.below(2) };
        for k in 0..children {
            let i = if k == 0 { n } else { 3 + r.rng.below(n - 3) };
            let side = Vec3::new(r.j(1.0), r.j(0.4), r.j(1.0));
            let mut nd = (d + side * 0.9 + Vec3::Y * 0.25).normalize();
            if pts[i].x > -4.2 {
                nd.x = -nd.x.abs();
            }
            let rr = rad + (r1 - rad) * i as f32 / n as f32;
            stack.push((pts[i], nd, len * r.f(0.55, 0.75), (rr * 0.75).max(0.005), depth - 1));
        }
    }
    r.add(mb.build(), bark, Affine3A::IDENTITY, "street tree")?;
    Ok(())
}

fn curtains(r: &mut Room, m: &Mats) -> R<()> {
    let x_rod = -RX + 0.11;
    let y_rod = 2.44;
    let (za, zb) = (WIN_Z[0] - 0.5, WIN_Z[1] + 0.5);
    let rod = tube(&[Vec3::new(x_rod, y_rod, za), Vec3::new(x_rod, y_rod, zb)], 0.012, 16, false);
    r.add(rod, m.brass, Affine3A::IDENTITY, "curtain rod")?;
    let finial = r.mesh(Mesh::uv_sphere(0.024, 20, 12))?;
    let bracket = r.mesh(rounded_box(Vec3::new(0.11, 0.02, 0.02), 0.005, 2))?;
    for z in [za, zb] {
        r.put(finial, m.brass, at(Vec3::new(x_rod, y_rod, z)), "rod finial");
    }
    for z in [za + 0.12, zb - 0.12] {
        r.put(bracket, m.brass, at(Vec3::new(-RX + 0.055, y_rod, z)), "rod bracket");
    }
    let ring = r.mesh(tube(
        &(0..16).map(|k| Vec3::new((TAU * k as f32 / 16.0).cos() * 0.019, (TAU * k as f32 / 16.0).sin() * 0.019, 0.0)).collect::<Vec<_>>(),
        0.0028,
        8,
        true,
    ))?;
    let linen = m.fabric(r, Vec3::new(0.5, 0.43, 0.33));
    for (k, (zc, width)) in [(WIN_Z[0] - 0.2, 0.44), (WIN_Z[1] + 0.24, 0.5)].into_iter().enumerate() {
        let seed = 31 + k as u32;
        let folds = 4.5 + k as f32;
        let phase = r.f(0.0, TAU);
        let mesh = grid_surface(160, 56, |u, v| {
            let y = 2.405 - v * (2.405 - 0.012);
            let wobble = (fbm2(Vec2::new(u * 3.0, v * 1.6), 3, seed) - 0.5) * 2.6;
            let ph = u * folds * TAU + phase + wobble;
            let amp = 0.026 + 0.03 * v + 0.01 * fbm2(Vec2::new(u * 5.0, v * 2.0), 2, seed + 3);
            let flare = 1.0 + 0.16 * v * v;
            Vec3::new(amp * ph.sin(), y, (u - 0.5) * width * flare + 0.012 * (v * 4.0 + u * 7.0).sin() * v)
        });
        let mut mesh = mesh;
        for (uv, p) in mesh.uvs.iter_mut().zip(&mesh.positions) {
            *uv = Vec2::new(uv.x * width * 2.4, p.y);
        }
        r.add(mesh, linen, at(Vec3::new(x_rod, 0.0, zc)), "linen curtain")?;
        let n = 9;
        for i in 0..n {
            let t = (i as f32 + 0.5 + r.j(0.25)) / n as f32;
            let z = zc + (t - 0.5) * width;
            let yaw = FRAC_PI_2 + r.j(0.2);
            r.put(ring, m.brass, at_yaw(Vec3::new(x_rod, y_rod, z), yaw), "curtain ring");
        }
    }
    Ok(())
}

fn rug(r: &mut Room, m: &Mats) -> R<()> {
    let (w, d) = (2.4, 1.6);
    let (color, normal) = rug_textures();
    let (color, normal) = (r.tex(color)?, r.tex(normal)?);
    let wool = r.mat(Material {
        metallic_roughness_texture: Some(m.weave_r),
        metallic: 1.0,
        ..Material::plastic(Vec3::ONE, 1.0).base_texture(color).normal_map(normal).worn(0.0, 0.0, 0.2)
    });
    let fold = 0.16;
    let mut mesh = soft_box(Vec3::new(w, RUG_TOP, d), 0.004, 2, 72, &|p, _| {
        let mut q = p;
        q.y += 0.009 * smooth(0.3, 0.0, (p.z + 0.62).abs()) * smooth(0.6, 0.25, (p.x + 0.1).abs()) * (0.6 + 0.4 * (p.x * 3.0).sin());
        let e = Vec3::new(-1.0, 0.0, 1.0).normalize();
        let s = ((-p.x - (w * 0.5 - fold)) + (p.z - (d * 0.5 - fold))) / std::f32::consts::SQRT_2;
        if s > 0.0 {
            let (rc, theta) = (0.15f32, 0.36f32);
            let (horiz, vert, phi) = if s <= rc * theta {
                (rc * (s / rc).sin(), rc * (1.0 - (s / rc).cos()), s / rc)
            } else {
                let rest = s - rc * theta;
                (rc * theta.sin() + rest * theta.cos(), rc * (1.0 - theta.cos()) + rest * theta.sin(), theta)
            };
            let base = Vec3::new(p.x, 0.0, p.z) - e * s;
            let n = -e * phi.sin() + Vec3::Y * phi.cos();
            q = base + e * horiz + Vec3::Y * vert + n * p.y;
        }
        q
    });
    for (uv, p) in mesh.uvs.iter_mut().zip(&mesh.positions) {
        *uv = Vec2::new(p.x / w + 0.5, p.z / d + 0.5);
    }
    let pose = at_yaw(Vec3::new(-0.72, RUG_TOP * 0.5, -0.25), 0.025);
    r.add(mesh, wool, pose, "kilim rug")?;
    let fringe_mat = m.fabric(r, Vec3::new(0.6, 0.55, 0.45));
    let mut tassels = Vec::new();
    for k in 0..8 {
        let len = r.f(0.028, 0.075);
        let (b1, b2) = (r.j(0.02), r.j(0.03));
        let curl = if k % 3 == 2 { r.f(0.01, 0.025) } else { 0.0 };
        let path = spline(
            &[
                Vec3::new(0.0, 0.003, 0.0),
                Vec3::new(len * 0.45, 0.0026, b1),
                Vec3::new(len * 0.85 - curl, 0.0023, b2),
                Vec3::new(len - curl * 2.0, 0.0022, b2 + curl),
            ],
            4,
        );
        tassels.push(r.mesh(tube(&path, 0.0022, 6, false))?);
    }
    for side in [-1.0f32, 1.0] {
        let n = 52;
        for i in 0..n {
            let z = -d * 0.5 + (i as f32 + 0.5) / n as f32 * d + r.j(0.004);
            if side < 0.0 && z > d * 0.5 - fold - 0.01 {
                continue;
            }
            let local = Vec3::new(side * (w * 0.5 - 0.004), -RUG_TOP * 0.5, z);
            let yaw = if side > 0.0 { 0.0 } else { PI } + r.j(0.35);
            let k = r.rng.below(tassels.len());
            r.put(tassels[k], fringe_mat, pose * at_yaw(local, yaw), "rug fringe");
        }
    }
    Ok(())
}

fn bulge(x: f32, hx: f32) -> f32 {
    (1.0 - (x / hx).powi(2)).max(0.0)
}

fn pillow_mesh(size: Vec3, seed: u32) -> Mesh {
    let h = size * 0.5;
    soft_box(size, h.z * 0.95, 4, 14, &|p, n| {
        let f = (bulge(p.x, h.x) * bulge(p.y, h.y)).powf(0.7);
        let mut q = p;
        q.z *= 0.22 + 0.78 * f;
        q.x *= 1.0 - 0.07 * bulge(p.y, h.y);
        q.y *= 1.0 - 0.07 * bulge(p.x, h.x);
        let crease = fbm2(Vec2::new(p.x * 9.0, p.y * 9.0) + Vec2::splat(seed as f32), 3, seed) - 0.5;
        q + n * 0.008 * crease + Vec3::new(0.0, 0.0, 0.01 * f * (p.x * 3.0 + seed as f32).sin())
    })
}

fn sofa(r: &mut Room, m: &Mats) -> R<()> {
    let (w, d) = (2.1f32, 0.92f32);
    let (hw, hd) = (w * 0.5, d * 0.5);
    let base = at_yaw(Vec3::new(-0.7, 0.0, -1.96 + hd), 0.008);
    let fabric = m.fabric(r, Vec3::new(0.23, 0.27, 0.18));
    let fabric_worn = r.mat(m.fabric_m(Vec3::new(0.23, 0.27, 0.18)).with_finish(FinishLayer {
        color: Some(Vec3::new(0.11, 0.11, 0.08)),
        roughness: Some(0.7),
        upward: 1.0,
        threshold: 0.25,
        softness: 0.4,
        ..FinishLayer::new(Mask::Noise, 0.12).strength(0.6)
    }));
    let leg = r.mesh(lathe_meters(
        &[
            Vec2::new(0.0, 0.0),
            Vec2::new(0.015, 0.0),
            Vec2::new(0.017, 0.004),
            Vec2::new(0.024, 0.098),
            Vec2::new(0.026, 0.1),
            Vec2::new(0.0, 0.1),
        ],
        20,
    ))?;
    for (sx, sz) in [(-1.0, -1.0), (1.0, -1.0), (-1.0, 1.0), (1.0, 1.0)] {
        r.put(leg, m.walnut, base * at(Vec3::new(sx * (hw - 0.09), 0.0, sz * (hd - 0.08))), "sofa leg");
    }
    let frame = soft_box(Vec3::new(w - 0.02, 0.2, d - 0.02), 0.045, 3, 6, &|p, _| p);
    r.add(frame, fabric, base * at(Vec3::new(0.0, 0.2, 0.0)), "sofa base")?;
    for sx in [-1.0f32, 1.0] {
        let arm_h = Vec3::new(0.2, 0.56, d);
        let arm = soft_box(arm_h, 0.085, 4, 8, &|p, _| {
            let mut q = p;
            if p.y > 0.0 {
                q.y += 0.012 * bulge(p.x, 0.1) * bulge(p.z, hd);
            }
            q.x += sx * 0.006 * bulge(p.y, 0.28) * bulge(p.z, hd);
            q
        });
        r.add(arm, fabric_worn, base * at(Vec3::new(sx * (hw - 0.1), 0.38, 0.0)), "sofa arm")?;
    }
    let back = soft_box(Vec3::new(w - 0.36, 0.56, 0.2), 0.07, 4, 8, &|p, _| p);
    r.add(back, fabric, base * at(Vec3::new(0.0, 0.58, -hd + 0.1)), "sofa back")?;

    let piping_mat = m.fabric(r, Vec3::new(0.15, 0.18, 0.11));
    let seat_fabric = r.mat(m.fabric_m(Vec3::new(0.23, 0.27, 0.18)).with_finish(FinishLayer {
        upward: 1.0,
        threshold: 0.3,
        softness: 0.35,
        strength: 0.7,
        color: Some(Vec3::new(0.3, 0.33, 0.24)),
        roughness: Some(0.72),
        ..FinishLayer::new(Mask::Noise, 0.22)
    }));
    let inner = w - 0.4;
    let cw = inner / 3.0 - 0.006;
    let (cd, ct) = (0.72, 0.17);
    for k in 0..3 {
        let used = k == 1;
        let dent = if used { Vec2::new(0.02, 0.06) } else { Vec2::new(r.j(0.12), r.f(0.0, 0.15)) };
        let depth = if used { 0.046 } else { r.f(0.012, 0.024) };
        let seed = 50 + k;
        let size = Vec3::new(cw, ct, cd);
        let h = size * 0.5;
        let deform = |p: Vec3, n: Vec3| {
            let mut q = p;
            if p.y > 0.0 {
                let crown = bulge(p.x, h.x).powf(0.6) * bulge(p.z, h.z).powf(0.6);
                let sit = (-(Vec2::new(p.x, p.z) - dent).length_squared() / 0.035).exp();
                q.y += 0.02 * crown - depth * sit * crown;
            }
            if p.z > 0.0 {
                q.z += 0.012 * bulge(p.x, h.x) * bulge(p.y, h.y);
            }
            let edge = smooth(0.75, 1.0, (p.x / h.x).abs().max((p.z / h.z).abs()));
            let crease = (p.x * 70.0 + p.z * 45.0 + 3.0 * fbm2(Vec2::new(p.x * 5.0, p.z * 5.0), 2, seed + 3)).sin();
            q + n * (0.009 * (fbm2(Vec2::new(p.x * 12.0, p.z * 12.0 + p.y * 5.0), 3, seed) - 0.5) + 0.007 * edge * crease)
        };
        let x = (k as f32 - 1.0) * (cw + 0.006) + r.j(0.008);
        let z = -hd
            + 0.2
            + cd * 0.5
            + if used {
                0.036
            } else if k == 0 {
                0.026
            } else {
                r.f(0.0, 0.01)
            };
        let yaw = if used {
            0.03
        } else if k == 0 {
            -0.028
        } else {
            r.j(0.015)
        };
        let pose = base * at_yaw(Vec3::new(x, 0.3 + ct * 0.5, z), yaw);
        r.add(soft_box(size, 0.05, 4, 16, &deform), seat_fabric, pose, "seat cushion")?;
        r.add(piping(size, 0.05, 1, &deform), piping_mat, pose, "seat cushion piping")?;
    }
    for (k, (slump, pitch, roll, dx)) in
        [(0.006, -0.11, 0.03, -0.01), (0.04, -0.22, -0.05, 0.0), (0.06, -0.26, 0.15, 0.03)].into_iter().enumerate()
    {
        let size = Vec3::new(cw, 0.46, 0.2);
        let h = size * 0.5;
        let seed = 60 + k as u32;
        let deform = |p: Vec3, n: Vec3| {
            let mut q = p;
            if p.z > 0.0 {
                q.z += 0.03 * bulge(p.x, h.x).powf(0.7) * bulge(p.y, h.y).powf(0.7);
            }
            if p.y > 0.0 {
                q.y -= slump * bulge(p.x, h.x);
                q.z += slump * 0.6 * bulge(p.x, h.x) * (p.y / h.y);
            }
            q + n * 0.005 * (fbm2(Vec2::new(p.x * 10.0, p.y * 10.0), 3, seed) - 0.5)
        };
        let x = (k as f32 - 1.0) * (cw + 0.006) + dx + r.j(0.008);
        let pose = base * at_ypr(Vec3::new(x, 0.47 + 0.22 - slump * 0.5, -hd + 0.2 + 0.11 + r.j(0.01)), r.j(0.04), pitch, roll);
        r.add(soft_box(size, 0.07, 4, 12, &deform), fabric, pose, "back cushion")?;
        r.add(piping(size, 0.07, 2, &deform), piping_mat, pose, "back cushion piping")?;
    }

    let velvet = r.mat(Material { base_color: Vec3::new(0.95, 0.75, 0.6), ..m.velvet.clone() });
    let mustard = m.fabric(r, Vec3::new(0.5, 0.33, 0.06));
    let stripes = r.tex(stripe_texture())?;
    let striped = r.mat(m.woven(Material::plastic(Vec3::ONE, 1.0).base_texture(stripes), 0.2));
    let teal = r.mat(m.jacquard.clone());
    let pillows = [
        (Vec3::new(0.48, 0.48, 0.17), velvet, Vec3::new(-0.5, 0.72, -0.02), (0.22, -0.36, 0.1)),
        (Vec3::new(0.42, 0.42, 0.15), mustard, Vec3::new(-0.2, 0.68, 0.06), (-0.12, -0.3, -0.12)),
        (Vec3::new(0.46, 0.46, 0.16), striped, Vec3::new(0.64, 0.71, -0.01), (-0.32, -0.34, -0.08)),
        (Vec3::new(0.4, 0.4, 0.14), teal, Vec3::new(-0.75, 0.64, 0.12), (1.35, -0.22, 0.05)),
    ];
    for (k, (size, mat, pos, (yaw, pitch, roll))) in pillows.into_iter().enumerate() {
        r.add(pillow_mesh(size, 70 + k as u32), mat, base * at_ypr(pos, yaw, pitch, roll), "throw pillow")?;
    }

    let plaid = r.tex(plaid_texture())?;
    let wool = r.mat(m.woven(Material::plastic(Vec3::ONE, 1.0).base_texture(plaid), 0.16));
    let xa = hw - 0.1;
    let o = 0.016;
    let mut path = vec![Vec2::new(xa - 0.44, 0.494), Vec2::new(xa - 0.25, 0.497), Vec2::new(xa - 0.13, 0.5)];
    let (cl, cr, rad) = (Vec2::new(xa - 0.015, 0.575), Vec2::new(xa + 0.015, 0.575), 0.085 + o);
    for s in 0..=8 {
        path.push(cl + Vec2::from_angle(PI - FRAC_PI_2 * s as f32 / 8.0) * rad);
    }
    for s in 0..=8 {
        path.push(cr + Vec2::from_angle(FRAC_PI_2 - FRAC_PI_2 * s as f32 / 8.0) * rad);
    }
    path.extend([Vec2::new(xa + 0.1 + o + 0.006, 0.45), Vec2::new(xa + 0.1 + o + 0.018, 0.3), Vec2::new(xa + 0.1 + o + 0.04, 0.16)]);
    let mut throw = drape(&path, 0.32, 0.04, 0.16, 9);
    for p in &mut throw.positions {
        let bunch = smooth(xa - 0.28, xa - 0.44, p.x) * smooth(-0.05, 0.25, p.z);
        if p.y < 0.53 {
            p.y += bunch
                * (0.02 + 0.018 * (p.x * 55.0 + p.z * 25.0).sin() + 0.03 * smooth(0.2, 0.32, p.z) * smooth(xa - 0.36, xa - 0.44, p.x));
            p.x += bunch * 0.02 * (p.z * 30.0).sin();
        }
    }
    throw.compute_normals();
    let mut fringe = MeshBuilder::new();
    for j in 0..=36usize {
        let a = throw.positions[j * 71 + 70];
        let b = throw.positions[j * 71 + 69];
        let dir = (a - b).normalize_or(Vec3::NEG_Y);
        let len = 0.035 + 0.02 * hash(j as i32, 0, 13);
        fringe.tube(&[a, a + dir * len * 0.5 + Vec3::new(0.0, 0.0, 0.004 * (j as f32).sin()), a + dir * len], 0.002, 4, false);
    }
    let throw_pose = base * at_yaw(Vec3::new(0.0, 0.0, 0.08), 0.06);
    r.add(throw, wool, throw_pose, "plaid throw")?;
    let fringe_wool = m.fabric(r, Vec3::new(0.3, 0.06, 0.04));
    r.add(fringe.build(), fringe_wool, throw_pose, "throw fringe")?;

    open_book(r, m, base * at_yaw(Vec3::new(-0.44, 0.497, 0.22), 0.6))?;
    let phone = rounded_box(Vec3::new(0.072, 0.008, 0.148), 0.006, 3);
    let screen = r.mat(Material::plastic(Vec3::splat(0.01), 0.1).clearcoat(1.0, 0.02).with_finish(FinishLayer::smudges(0.8)));
    r.add(phone, screen, base * at_ypr(Vec3::new(0.36, 0.494, 0.3), 2.2, 0.0, 0.0), "phone")?;
    Ok(())
}

fn piping(size: Vec3, radius: f32, axis: usize, deform: &dyn Fn(Vec3, Vec3) -> Vec3) -> Mesh {
    let h = size * 0.5;
    let r = radius.clamp(1e-4, h.min_element());
    let inner = (h - Vec3::splat(r)).max(Vec3::ZERO);
    let (a, b) = ((axis + 1) % 3, (axis + 2) % 3);
    let k = std::f32::consts::FRAC_1_SQRT_2;
    let mut ring: Vec<(Vec2, Vec2)> = Vec::new();
    for (c, (sa, sb)) in [(1.0f32, 1.0f32), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)].into_iter().enumerate() {
        for s in 0..=5 {
            ring.push((Vec2::new(sa * inner[a], sb * inner[b]), Vec2::from_angle((c as f32 + s as f32 / 5.0) * FRAC_PI_2)));
        }
    }
    let mut mb = MeshBuilder::new();
    for sign in [-1.0f32, 1.0] {
        let mut pts = Vec::new();
        for i in 0..ring.len() {
            let ((c0, d0), (c1, d1)) = (ring[i], ring[(i + 1) % ring.len()]);
            let n = ((c1 - c0).length() / 0.025).ceil().max(1.0) as usize;
            for j in 0..n {
                let t = j as f32 / n as f32;
                let (c, d) = (c0.lerp(c1, t), d0.lerp(d1, t).normalize_or(d0));
                let mut nrm = Vec3::ZERO;
                (nrm[a], nrm[b], nrm[axis]) = (d.x * k, d.y * k, sign * k);
                let mut core = Vec3::ZERO;
                (core[a], core[b], core[axis]) = (c.x, c.y, sign * inner[axis]);
                pts.push(deform(core + nrm * r, nrm) + nrm * 0.0015);
            }
        }
        mb.tube(&pts, 0.0042, 6, true);
    }
    mb.build()
}

fn open_book(r: &mut Room, m: &Mats, pose: Affine3A) -> R<()> {
    let (hw, h, t) = (0.11, 0.18, 0.012);
    let cover = m.covers[r.rng.below(m.covers.len())];
    let half_cover = r.mesh(rounded_box(Vec3::new(hw, 0.0015, h), 0.0007, 1))?;
    let half_pages = r.mesh(rounded_box(Vec3::new(hw - 0.004, t, h - 0.004), 0.001, 1))?;
    for side in [-1.0f32, 1.0] {
        let tilt = Quat::from_rotation_z(side * -0.2);
        let c = Vec3::new(side * hw * 0.5 * 0.98, 0.012 + 0.0, 0.0);
        r.put(half_cover, cover, pose * Affine3A::from_rotation_translation(tilt, c + Vec3::Y * (t + 0.001)), "open book cover");
        r.put(half_pages, m.pages, pose * Affine3A::from_rotation_translation(tilt, c + Vec3::Y * (t * 0.5)), "open book pages");
    }
    Ok(())
}

fn coffee_table(r: &mut Room, m: &Mats) -> R<()> {
    let base = at_yaw(Vec3::new(-0.74, RUG_TOP, -0.27), 0.035);
    let (tw, td, th) = (1.1, 0.6, 0.42);
    r.add(
        board(Vec3::new(tw, 0.035, td), 0.01, Vec2::new(0.3, 0.1)),
        m.walnut,
        base * at(Vec3::new(0.0, th - 0.0175, 0.0)),
        "coffee table top",
    )?;
    let leg = r.mesh(lathe_meters(
        &[Vec2::new(0.0, 0.0), Vec2::new(0.015, 0.0), Vec2::new(0.017, 0.003), Vec2::new(0.024, th - 0.04), Vec2::new(0.0, th - 0.035)],
        20,
    ))?;
    for (sx, sz) in [(-1.0, -1.0), (1.0, -1.0), (-1.0, 1.0), (1.0, 1.0)] {
        r.put(leg, m.walnut, base * at(Vec3::new(sx * (tw * 0.5 - 0.07), 0.0, sz * (td * 0.5 - 0.06))), "coffee table leg");
    }
    for (size, c) in [
        (Vec3::new(tw - 0.16, 0.05, 0.02), Vec3::new(0.0, th - 0.06, td * 0.5 - 0.06)),
        (Vec3::new(tw - 0.16, 0.05, 0.02), Vec3::new(0.0, th - 0.06, -td * 0.5 + 0.06)),
        (Vec3::new(0.02, 0.05, td - 0.14), Vec3::new(tw * 0.5 - 0.07, th - 0.06, 0.0)),
        (Vec3::new(0.02, 0.05, td - 0.14), Vec3::new(-tw * 0.5 + 0.07, th - 0.06, 0.0)),
    ] {
        r.add(board(size, 0.004, Vec2::ZERO), m.walnut, base * at(c), "coffee table apron")?;
    }
    let shelf_y = 0.12;
    r.add(
        board(Vec3::new(tw - 0.17, 0.018, td - 0.14), 0.004, Vec2::new(0.7, 0.0)),
        m.walnut_dusty,
        base * at(Vec3::new(0.0, shelf_y, 0.0)),
        "coffee table shelf",
    )?;
    let shelf = shelf_y + 0.009;

    let mut y = shelf;
    for k in 0..4 {
        let size = Vec3::new(0.21 + r.j(0.01), 0.004, 0.28 + r.j(0.01));
        let mut mesh = rounded_box(size, 0.0015, 1);
        for (uv, p) in mesh.uvs.iter_mut().zip(&mesh.positions) {
            *uv = Vec2::new(p.x / size.x + 0.5, 0.5 - p.z / size.z);
        }
        let mat = m.magazines[k % m.magazines.len()];
        let (dx, dz, yaw) = (r.j(0.03), r.j(0.03), r.j(0.25) + 0.1);
        r.add(mesh, mat, base * at_yaw(Vec3::new(-0.22 + dx, y + 0.002, dz), yaw), "magazine")?;
        y += 0.004;
    }
    let news_t = r.tex(newspaper_texture())?;
    let news = r.mat(m.paper_s.on_tile(Material::plastic(Vec3::ONE, 0.9).base_texture(news_t), 1.0));
    let mut paper = grid_surface(16, 10, |u, v| {
        let open = 0.012 * (1.0 - u) * (1.0 - u);
        Vec3::new((u - 0.5) * 0.3, 0.001 + open * (1.0 - (2.0 * v - 1.0).powi(2)) + 0.002 * (u * 9.0).sin().abs() * u, (v - 0.5) * 0.2)
    });
    for uv in &mut paper.uvs {
        *uv = Vec2::new(uv.x, uv.y * 0.6 + 0.2);
    }
    paper.compute_normals();
    r.add(paper, news, base * at_yaw(Vec3::new(0.2, shelf + 0.004, 0.02), -0.15), "folded newspaper")?;
    let mut top = grid_surface(16, 10, |u, v| Vec3::new((u - 0.5) * 0.3, 0.008 + 0.01 * (1.0 - u).powi(2), (v - 0.5) * 0.2));
    top.compute_normals();
    r.add(top, news, base * at_yaw(Vec3::new(0.2, shelf + 0.004, 0.02), -0.15), "folded newspaper")?;

    let top = th;
    let mut y = top;
    for k in 0..3 {
        let (bw, bd, bt) = (0.3 - k as f32 * 0.04 + r.j(0.01), 0.24 - k as f32 * 0.03, 0.022 + r.f(0.0, 0.015));
        let (cover, pages) = book_meshes(r, bt, bw, bd, k as u32, true)?;
        let mat = m.covers[r.rng.below(m.covers.len())];
        let pose = base * at_yaw(Vec3::new(-0.3 + r.j(0.015), y, 0.02 + r.j(0.015)), r.j(0.18) + 0.05) * flat_book(bt, bw);
        r.put(cover, mat, pose, "coffee table book");
        r.put(pages, m.pages, pose, "coffee table book pages");
        y += bt;
    }
    glasses(r, m, base * at_yaw(Vec3::new(-0.3, y, 0.03), 0.4))?;

    let coaster = lathe_meters(&[Vec2::new(0.0, 0.0), Vec2::new(0.05, 0.0), Vec2::new(0.05, 0.005), Vec2::new(0.0, 0.005)], 32);
    let cork = r.mat(m.cork_s.on(Material::plastic(Vec3::ONE, 1.0)));
    r.add(coaster, cork, base * at(Vec3::new(0.06, top, 0.17)), "cork coaster")?;
    mug(r, base * at_yaw(Vec3::new(0.065, top + 0.005, 0.17), 2.4), m.glazes[1], 0.035)?;

    let plate = lathe_meters(
        &[
            Vec2::new(0.0, 0.0),
            Vec2::new(0.05, 0.0),
            Vec2::new(0.055, 0.004),
            Vec2::new(0.085, 0.012),
            Vec2::new(0.09, 0.016),
            Vec2::new(0.087, 0.017),
            Vec2::new(0.055, 0.009),
            Vec2::new(0.0, 0.008),
        ],
        48,
    );
    let pc = Vec3::new(-0.06, top, -0.15);
    r.add(plate, m.glazes[0], base * at(pc), "plate")?;
    let cookie_mat = r.mat(m.cork_s.on_tile(Material::plastic(Vec3::new(0.95, 0.75, 0.55), 1.0), 0.03));
    let mut cookie = lumpy_sphere(1.0, 0.08, 3.0, 5);
    for p in &mut cookie.positions {
        let bite = Vec2::new(p.x - 0.95, p.z - 0.3).length();
        if bite < 0.45 {
            p.x -= (0.45 - bite) * 0.9;
        }
    }
    weld_normals(&mut cookie);
    r.add(
        cookie,
        cookie_mat,
        base * Affine3A::from_scale_rotation_translation(
            Vec3::new(0.032, 0.007, 0.032),
            Quat::from_rotation_y(0.7),
            pc + Vec3::new(0.01, 0.015, 0.0),
        ),
        "cookie",
    )?;
    let crumb = r.mesh(lumpy_sphere(1.0, 0.35, 2.5, 8))?;
    for k in 0..16 {
        let on_plate = k < 9;
        let (rad, ang) = if on_plate { (r.f(0.01, 0.06), r.f(0.0, TAU)) } else { (r.f(0.1, 0.2), r.f(-0.6, 1.6)) };
        let s = r.f(0.0015, 0.0045);
        let y0 = if on_plate { 0.0085 } else { 0.0 } + s * 0.6;
        let p = pc + Vec3::new(ang.cos() * rad, y0, ang.sin() * rad);
        let yaw = r.f(0.0, TAU);
        r.put(
            crumb,
            cookie_mat,
            base * Affine3A::from_scale_rotation_translation(Vec3::new(s, s * 0.7, s * 1.2), Quat::from_rotation_y(yaw), p),
            "crumb",
        );
    }

    let tray = lathe_meters(
        &[
            Vec2::new(0.0, 0.0),
            Vec2::new(0.13, 0.0),
            Vec2::new(0.14, 0.004),
            Vec2::new(0.142, 0.018),
            Vec2::new(0.136, 0.019),
            Vec2::new(0.133, 0.006),
            Vec2::new(0.0, 0.005),
        ],
        64,
    );
    let tc = Vec3::new(0.26, top, -0.1);
    r.add(tray, m.brass, base * at(tc), "brass tray")?;
    candle(r, m, base.transform_point3(tc) + Vec3::new(-0.05, 0.005, 0.03), 0.032, 0.11, true)?;
    candle(r, m, base.transform_point3(tc) + Vec3::new(0.045, 0.005, 0.045), 0.034, 0.075, true)?;
    candle(r, m, base.transform_point3(tc) + Vec3::new(0.01, 0.005, -0.06), 0.028, 0.05, false)?;

    vase_with_eucalyptus(r, m, base * at(Vec3::new(0.44, top, 0.14)))?;
    keys(r, m, base * at_yaw(Vec3::new(-0.13, top, 0.21), 0.9))?;
    let coin = r.mesh(Mesh::cylinder(0.0115, 0.0019, 28))?;
    let copper = r.mat(Material::metal(Vec3::new(0.85, 0.5, 0.35), 0.3).worn(0.6, 0.4, 0.0));
    for (k, (x, z)) in [(-0.33, 0.24), (-0.305, 0.262), (-0.36, 0.215)].into_iter().enumerate() {
        let mat = if k == 1 { copper } else { m.steel };
        let tilt = if k == 2 { 0.0 } else { r.j(0.01) };
        let yaw = r.f(0.0, TAU);
        r.put(coin, mat, base * at_ypr(Vec3::new(x, top + 0.00095, z), yaw, tilt, 0.0), "coin");
    }
    remote(r, m, base * at_yaw(Vec3::new(-0.02, top, 0.07), 1.25))?;
    let pen = Mesh::cylinder(0.0045, 0.14, 16);
    let pen_mat = r.mat(Material::plastic(Vec3::new(0.02, 0.04, 0.12), 0.3).clearcoat(0.6, 0.1));
    r.add(pen, pen_mat, base * at_ypr(Vec3::new(0.2, top + 0.0045, 0.22), 0.35, 0.0, FRAC_PI_2), "pen")?;
    let mut receipt =
        grid_surface(6, 12, |u, v| Vec3::new((u - 0.5) * 0.075, 0.0006 + 0.006 * (v * 5.0).sin().abs() * v, (v - 0.5) * 0.19));
    for uv in &mut receipt.uvs {
        *uv = Vec2::new(uv.x * 0.6 + 0.2, uv.y * 0.5);
    }
    r.add(receipt, m.printed, base * at_yaw(Vec3::new(0.3, top, 0.2), -1.1), "receipt")?;
    let note = r.mat(m.paper_s.on_tile(Material::plastic(Vec3::new(0.75, 0.62, 0.1), 0.9), 1.0));
    let mut sticky = grid_surface(4, 4, |u, v| Vec3::new((u - 0.5) * 0.076, 0.0004 + 0.008 * v * v, (v - 0.5) * 0.076));
    sticky.compute_normals();
    r.add(sticky, note, base * at_yaw(Vec3::new(-0.5, top, 0.2), 0.3), "sticky note")?;
    let foil = r.mat(Material::metal(Vec3::new(0.85, 0.65, 0.3), 0.25));
    r.add(lumpy_sphere(0.011, 0.45, 2.2, 3), foil, base * at(Vec3::new(0.08, top + 0.008, -0.24)), "crumpled wrapper")?;
    Ok(())
}

fn flat_book(t: f32, h: f32) -> Affine3A {
    at(Vec3::new(-h * 0.5, t * 0.5, 0.0)) * Affine3A::from_rotation_z(-FRAC_PI_2)
}

fn book_meshes(r: &mut Room, t: f32, h: f32, d: f32, design: u32, hard: bool) -> R<(MeshId, MeshId)> {
    let (b, o) = if hard { (0.0025, 0.003) } else { (0.0007, 0.0008) };
    let v_design = (design % SPINE_ROWS) as f32 + 0.5;
    let mut cover = MeshBuilder::new();
    let mut board_mesh = rounded_box(Vec3::new(b, h, d), b * 0.4, 1);
    for uv in &mut board_mesh.uvs {
        *uv = Vec2::new(0.015, v_design / SPINE_ROWS as f32);
    }
    for sx in [-1.0f32, 1.0] {
        cover.add(&board_mesh, at(Vec3::new(sx * (t * 0.5 - b * 0.5), h * 0.5, 0.0)));
    }
    let mut spine = rounded_box(Vec3::new(t, h, b + 0.001), (b * 0.5).max(0.0006), 2);
    for (uv, p) in spine.uvs.iter_mut().zip(&spine.positions) {
        *uv = Vec2::new(p.y / h + 0.5, (v_design + 0.9 * p.x / t) / SPINE_ROWS as f32);
    }
    cover.add(&spine, at(Vec3::new(0.0, h * 0.5, d * 0.5 - (b + 0.001) * 0.5)));
    let mut pages = MeshBuilder::new();
    pages.rounded_box(Vec3::new(t - 2.0 * b, h - 2.0 * o, d - o - b), 0.0008, 1, at(Vec3::new(0.0, h * 0.5, (o - b) * 0.5 - 0.0005)));
    Ok((r.mesh(cover.build())?, r.mesh(pages.build())?))
}

fn mug(r: &mut Room, pose: Affine3A, glaze: MaterialId, fill: f32) -> R<()> {
    let body = lathe_meters(
        &[
            Vec2::new(0.0, 0.0),
            Vec2::new(0.034, 0.0),
            Vec2::new(0.038, 0.004),
            Vec2::new(0.041, 0.03),
            Vec2::new(0.042, 0.092),
            Vec2::new(0.0405, 0.096),
            Vec2::new(0.037, 0.095),
            Vec2::new(0.0365, 0.02),
            Vec2::new(0.03, 0.008),
            Vec2::new(0.0, 0.007),
        ],
        48,
    );
    r.add(body, glaze, pose, "mug")?;
    let handle = spline(
        &[
            Vec3::new(0.038, 0.078, 0.0),
            Vec3::new(0.062, 0.076, 0.0),
            Vec3::new(0.072, 0.05, 0.0),
            Vec3::new(0.062, 0.026, 0.0),
            Vec3::new(0.039, 0.022, 0.0),
        ],
        6,
    );
    r.add(tube(&handle, 0.0065, 12, false), glaze, pose, "mug handle")?;
    let ring = r.mat(Material::plastic(Vec3::new(0.08, 0.04, 0.02), 0.6));
    if fill > 0.0 {
        let coffee = r.mat(Material::plastic(Vec3::new(0.03, 0.012, 0.005), 0.05));
        r.add(lathe_meters(&[Vec2::new(0.0, fill), Vec2::new(0.03665, fill)], 48), coffee, pose, "coffee")?;
        r.add(lathe_meters(&[Vec2::new(0.03655, fill + 0.0155), Vec2::new(0.03665, fill + 0.019)], 48), ring, pose, "coffee ring")?;
    } else {
        r.add(lathe_meters(&[Vec2::new(0.0, 0.0075), Vec2::new(0.029, 0.0079)], 32), ring, pose, "dried coffee")?;
    }
    Ok(())
}

fn candle(r: &mut Room, m: &Mats, base: Vec3, radius: f32, height: f32, lit: bool) -> R<()> {
    let wobble = r.f(0.0, TAU);
    let mut profile = vec![Vec2::new(0.0, 0.0), Vec2::new(radius - 0.002, 0.0), Vec2::new(radius, 0.002)];
    profile.push(Vec2::new(radius * 1.004, height * 0.6));
    profile.push(Vec2::new(radius, height - 0.002));
    profile.push(Vec2::new(radius - 0.003, height));
    profile.push(Vec2::new(radius - 0.006, height - 0.004));
    profile.push(Vec2::new(radius * 0.5, height - 0.008));
    profile.push(Vec2::new(0.0, height - 0.009));
    let mut wax = lathe_meters(&profile, 40);
    for p in &mut wax.positions {
        if p.y > height - 0.006 {
            let a = p.z.atan2(p.x);
            p.y -= 0.003 * (0.5 + 0.5 * (a * 3.0 + wobble).sin());
        }
    }
    weld_normals(&mut wax);
    r.add(wax, m.wax, at(base), "candle")?;
    let top = base + Vec3::Y * (height - 0.009);
    let wick = tube(&[top, top + Vec3::new(0.0005, 0.008, 0.0), top + Vec3::new(0.0015, 0.011, 0.0)], 0.0007, 6, false);
    r.add(wick, m.wick, Affine3A::IDENTITY, "wick")?;
    if lit {
        let flame = lathe_meters(
            &[
                Vec2::new(0.0, 0.0),
                Vec2::new(0.0025, 0.002),
                Vec2::new(0.0042, 0.007),
                Vec2::new(0.0036, 0.013),
                Vec2::new(0.0018, 0.019),
                Vec2::new(0.0, 0.024),
            ],
            16,
        );
        let (pitch, roll) = (r.j(0.05), r.j(0.05));
        r.add(flame, m.flame, at_ypr(top + Vec3::new(0.0, 0.006, 0.0), 0.0, pitch, roll), "candle flame")?;
    }
    Ok(())
}

fn vase_with_eucalyptus(r: &mut Room, m: &Mats, pose: Affine3A) -> R<()> {
    let vase = smooth_lathe(
        &[
            Vec2::new(0.0, 0.0),
            Vec2::new(0.04, 0.0),
            Vec2::new(0.048, 0.006),
            Vec2::new(0.062, 0.06),
            Vec2::new(0.058, 0.12),
            Vec2::new(0.03, 0.18),
            Vec2::new(0.022, 0.2),
            Vec2::new(0.025, 0.215),
            Vec2::new(0.021, 0.216),
            Vec2::new(0.018, 0.2),
            Vec2::new(0.0, 0.19),
        ],
        48,
    );
    let ceramic = r.mat(m.stone_s.on_tile(Material::plastic(Vec3::new(0.55, 0.5, 0.42), 0.85), 0.15).worn(0.0, 0.2, 0.3));
    r.add(vase, ceramic, pose, "ceramic vase")?;
    let leaf = r.mesh(Mesh::uv_sphere(1.0, 14, 7))?;
    let euc = r.mat(Material::plastic(Vec3::new(0.16, 0.24, 0.21), 0.55).worn(0.0, 0.0, 0.3));
    for s in 0..6 {
        let ang = s as f32 * 2.4 + r.j(0.3);
        let lean = r.f(0.15, 0.45);
        let len = r.f(0.32, 0.5);
        let dir = Vec3::new(ang.cos() * lean, 1.0, ang.sin() * lean).normalize();
        let droop = Vec3::new(ang.cos(), 0.0, ang.sin()) * 0.1 - Vec3::Y * 0.05;
        let pts: Vec<Vec3> = (0..=8)
            .map(|i| {
                let t = i as f32 / 8.0;
                Vec3::new(0.0, 0.17, 0.0) + dir * len * t + droop * t * t * len
            })
            .collect();
        r.add(tube(&pts, 0.0016, 6, false), m.stem, pose, "eucalyptus stem")?;
        let mut t = 0.35;
        while t < 1.0 {
            let i = ((t * 8.0) as usize).min(7);
            let f = t * 8.0 - i as f32;
            let p = pts[i].lerp(pts[i + 1], f);
            let tangent = (pts[i + 1] - pts[i]).normalize();
            for side in [-1.0f32, 1.0] {
                let size = r.f(0.012, 0.022) * (1.2 - t * 0.5);
                let out = tangent.cross(Vec3::Y).normalize_or(Vec3::X) * side;
                let normal = (out.cross(tangent) + Vec3::new(r.j(0.4), r.j(0.4), r.j(0.4))).normalize();
                let q = Quat::from_rotation_arc(Vec3::Y, normal);
                let c = p + out * size * 0.9;
                r.put(
                    leaf,
                    euc,
                    pose * Affine3A::from_scale_rotation_translation(Vec3::new(size, 0.0012, size * 0.95), q, c),
                    "eucalyptus leaf",
                );
            }
            t += r.f(0.07, 0.12);
        }
    }
    Ok(())
}

fn keys(r: &mut Room, m: &Mats, pose: Affine3A) -> R<()> {
    let ring = tube(&circle3(Vec3::new(0.0, 0.0012, 0.0), 0.013, 24), 0.0011, 6, true);
    r.add(ring, m.steel, pose, "key ring")?;
    let key_outline: Vec<Vec2> = {
        let mut v: Vec<Vec2> = (0..14).map(|k| Vec2::from_angle(PI * 0.15 + TAU * 0.85 * k as f32 / 13.0) * 0.012).collect();
        v.extend([
            Vec2::new(0.06, 0.004),
            Vec2::new(0.062, 0.0),
            Vec2::new(0.058, -0.003),
            Vec2::new(0.05, -0.003),
            Vec2::new(0.047, -0.0055),
            Vec2::new(0.042, -0.003),
            Vec2::new(0.035, -0.0055),
            Vec2::new(0.03, -0.003),
            Vec2::new(0.012, -0.004),
        ]);
        v
    };
    let key = r.mesh(mesh::extrude(&key_outline, 0.002))?;
    let brass_key = m.brass;
    for (k, ang) in [0.4f32, 2.1, 3.6].into_iter().enumerate() {
        let mat = if k == 1 { brass_key } else { m.steel };
        let dir = Vec3::new(ang.cos(), 0.0, ang.sin());
        let y = 0.0021 * k as f32;
        let roll = r.j(0.02);
        r.put(key, mat, pose * at_ypr(dir * 0.022 + Vec3::Y * y, -ang, 0.0, roll), "key");
    }
    let fob = rounded_box(Vec3::new(0.025, 0.004, 0.05), 0.0018, 2);
    let leather = r.mat(m.leather_s.on(Material::plastic(Vec3::new(0.16, 0.06, 0.025), 0.65)).worn(0.3, 0.4, 0.0));
    r.add(fob, leather, pose * at_yaw(Vec3::new(-0.01, 0.002, -0.04), 0.3), "key fob")?;
    Ok(())
}

fn remote(r: &mut Room, m: &Mats, pose: Affine3A) -> R<()> {
    let body = rounded_box(Vec3::new(0.045, 0.016, 0.17), 0.007, 3);
    r.add(body, m.black, pose * at(Vec3::new(0.0, 0.008, 0.0)), "remote control")?;
    let button = r.mesh(rounded_box(Vec3::new(0.008, 0.003, 0.006), 0.0012, 1))?;
    let rubber = r.mat(m.plastic_s.on(Material::plastic(Vec3::splat(0.05), 0.75)));
    let red = r.mat(Material::plastic(Vec3::new(0.4, 0.03, 0.02), 0.4));
    for row in 0..6 {
        for col in 0..3 {
            let mat = if row == 0 && col == 0 { red } else { rubber };
            r.put(button, mat, pose * at(Vec3::new((col as f32 - 1.0) * 0.012, 0.0165, -0.06 + row as f32 * 0.016)), "remote button");
        }
    }
    Ok(())
}

fn glasses(r: &mut Room, m: &Mats, pose: Affine3A) -> R<()> {
    let tortoise = r.mat(Material::plastic(Vec3::new(0.1, 0.04, 0.015), 0.25).clearcoat(0.8, 0.05));
    let lens_outline = |cx: f32| -> Vec<Vec3> {
        (0..20)
            .map(|k| {
                let a = TAU * k as f32 / 20.0;
                Vec3::new(cx + a.cos() * 0.025, 0.017 + a.sin() * 0.017, 0.0)
            })
            .collect()
    };
    let mut frame = MeshBuilder::new();
    for cx in [-0.03f32, 0.03] {
        frame.tube(&lens_outline(cx), 0.0022, 6, true);
    }
    frame.tube(&spline(&[Vec3::new(-0.006, 0.026, 0.0), Vec3::new(0.0, 0.029, 0.0), Vec3::new(0.006, 0.026, 0.0)], 4), 0.0018, 6, false);
    for (sx, dy) in [(-1.0f32, 0.0f32), (1.0, 0.004)] {
        frame.tube(
            &[Vec3::new(sx * 0.055, 0.025, 0.0), Vec3::new(sx * 0.056, 0.025 + dy, -0.008), Vec3::new(-sx * 0.04, 0.022 + dy, -0.01)],
            0.0016,
            6,
            false,
        );
    }
    let lie = at(Vec3::new(0.0, 0.004, 0.0)) * Affine3A::from_rotation_x(-FRAC_PI_2 + 0.25);
    r.add(frame.build(), tortoise, pose * lie, "reading glasses")?;
    let lens = lathe_meters(&[Vec2::new(0.0, 0.0), Vec2::new(0.024, 0.0)], 24);
    let lens = r.mesh(lens)?;
    for cx in [-0.03f32, 0.03] {
        let t = pose
            * lie
            * Affine3A::from_scale_rotation_translation(
                Vec3::new(1.0, 1.0, 0.68),
                Quat::from_rotation_x(FRAC_PI_2),
                Vec3::new(cx, 0.017, 0.0),
            );
        r.put(lens, m.glass, t, "lens");
    }
    Ok(())
}

fn side_table(r: &mut Room, m: &Mats) -> R<()> {
    let c = Vec3::new(0.8, 0.0, -1.62);
    let marble_t = r.tex(marble_texture())?;
    let marble = r.mat(m.stone_s.on_tile(Material::plastic(Vec3::ONE, 0.25).base_texture(marble_t), 0.6).worn(0.3, 0.5, 0.2));
    let mut top = lathe_meters(
        &[
            Vec2::new(0.0, 0.0),
            Vec2::new(0.232, 0.0),
            Vec2::new(0.24, 0.005),
            Vec2::new(0.24, 0.015),
            Vec2::new(0.233, 0.02),
            Vec2::new(0.0, 0.02),
        ],
        64,
    );
    for (uv, p) in top.uvs.iter_mut().zip(&top.positions) {
        *uv = Vec2::new(p.x, p.z) + Vec2::splat(0.3);
    }
    let ty = 0.53;
    r.add(top, marble, at(c + Vec3::Y * ty), "marble side table top")?;
    let mut legs = MeshBuilder::new();
    for k in 0..3 {
        let a = TAU * k as f32 / 3.0 + 0.3;
        let d = Vec3::new(a.cos(), 0.0, a.sin());
        legs.tube(&[d * 0.12 + Vec3::Y * ty, d * 0.2 + Vec3::Y * 0.006], 0.009, 12, false);
        legs.add(&Mesh::uv_sphere(0.01, 12, 6), at(d * 0.2 + Vec3::Y * 0.007));
    }
    legs.tube(&circle3(Vec3::Y * 0.2, 0.172, 48), 0.006, 10, true);
    legs.add(
        &lathe_meters(&[Vec2::new(0.0, 0.0), Vec2::new(0.14, 0.0), Vec2::new(0.14, 0.008), Vec2::new(0.0, 0.008)], 40),
        at(Vec3::Y * (ty - 0.008)),
    );
    r.add(legs.build(), m.brass, at(c), "side table legs")?;
    let surface = c + Vec3::Y * (ty + 0.02);
    table_lamp(r, m, surface + Vec3::new(0.03, 0.0, -0.07))?;
    let (cover, pages) = book_meshes(r, 0.025, 0.19, 0.125, 3, false)?;
    let pose = at_yaw(surface + Vec3::new(-0.09, 0.0, 0.11), 0.5) * flat_book(0.025, 0.19);
    r.put(cover, m.covers[7], pose, "paperback");
    r.put(pages, m.pages, pose, "paperback pages");
    let mark = rounded_box(Vec3::new(0.0004, 0.05, 0.018), 0.0002, 1);
    r.add(
        mark,
        m.covers[0],
        at_yaw(surface + Vec3::new(-0.09, 0.0, 0.11), 0.5)
            * at(Vec3::new(-0.02, 0.025, -0.062))
            * Affine3A::from_rotation_z(FRAC_PI_2 - 0.1),
        "bookmark",
    )?;
    let balm = Mesh::cylinder(0.008, 0.07, 20);
    r.add(balm, m.white_plastic, at_ypr(surface + Vec3::new(0.12, 0.008, 0.12), 0.8, FRAC_PI_2, 0.0), "lip balm")?;
    let cord = spline(
        &[
            surface + Vec3::new(0.03, 0.006, -0.16),
            surface + Vec3::new(0.035, 0.004, -0.235),
            c + Vec3::new(0.05, 0.4, -0.27),
            c + Vec3::new(0.09, 0.08, -0.31),
            c + Vec3::new(0.16, 0.004, -0.338),
            Vec3::new(1.07, 0.004, -RZ + 0.021),
            Vec3::new(1.075, 0.1, -RZ + 0.021),
            Vec3::new(1.077, 0.105, -RZ + 0.008),
            Vec3::new(1.08, 0.26, -RZ + 0.008),
        ],
        8,
    );
    r.add(tube(&cord, 0.0028, 8, false), m.black, Affine3A::IDENTITY, "table lamp cord")?;
    Ok(())
}

fn lamp_shade(r: &mut Room, m: &Mats, profile: [Vec2; 2], pose: Affine3A, name: &str) -> R<()> {
    let mut shade = lathe_meters(&[profile[0], profile[0].lerp(profile[1], 0.5), profile[1]], 64);
    for (uv, p) in shade.uvs.iter_mut().zip(&shade.positions) {
        *uv = Vec2::new(uv.x, p.y);
    }
    r.add(shade, m.shade, pose, name)?;
    for p in profile {
        r.add(tube(&circle3(Vec3::Y * p.y, p.x, 64), 0.003, 8, true), m.white_plastic, pose, "shade rim")?;
    }
    let top = profile[1];
    let mut spider = MeshBuilder::new();
    for k in 0..3 {
        let a = TAU * k as f32 / 3.0;
        spider.tube(&[Vec3::new(0.0, top.y - 0.012, 0.0), Vec3::new(a.cos() * top.x, top.y - 0.002, a.sin() * top.x)], 0.0015, 6, false);
    }
    spider.add(&Mesh::uv_sphere(0.012, 16, 8), at(Vec3::new(0.0, top.y - 0.004, 0.0)));
    r.add(spider.build(), m.brass, pose, "shade spider")?;
    Ok(())
}

fn table_lamp(r: &mut Room, m: &Mats, base: Vec3) -> R<()> {
    let jar = smooth_lathe(
        &[
            Vec2::new(0.0, 0.0),
            Vec2::new(0.05, 0.0),
            Vec2::new(0.056, 0.008),
            Vec2::new(0.083, 0.07),
            Vec2::new(0.09, 0.13),
            Vec2::new(0.08, 0.2),
            Vec2::new(0.05, 0.25),
            Vec2::new(0.03, 0.265),
            Vec2::new(0.032, 0.28),
            Vec2::new(0.0, 0.28),
        ],
        64,
    );
    r.add(jar, m.glazes[1], at(base), "table lamp base")?;
    let mut metal = MeshBuilder::new();
    metal.lathe(
        &[
            Vec2::new(0.0, 0.28),
            Vec2::new(0.012, 0.28),
            Vec2::new(0.012, 0.36),
            Vec2::new(0.018, 0.365),
            Vec2::new(0.018, 0.4),
            Vec2::new(0.0, 0.4),
        ],
        24,
        Affine3A::IDENTITY,
    );
    for sx in [-1.0f32, 1.0] {
        metal.tube(
            &spline(
                &[
                    Vec3::new(sx * 0.015, 0.37, 0.0),
                    Vec3::new(sx * 0.06, 0.42, 0.0),
                    Vec3::new(sx * 0.06, 0.53, 0.0),
                    Vec3::new(sx * 0.005, 0.572, 0.0),
                ],
                6,
            ),
            0.0022,
            8,
            false,
        );
    }
    r.add(metal.build(), m.brass, at(base), "table lamp neck")?;
    lamp_shade(r, m, [Vec2::new(0.18, 0.33), Vec2::new(0.13, 0.58)], at(base), "table lamp shade")?;
    r.scene.add_light(Light::Point { position: base + Vec3::Y * 0.445, color: WARM, intensity: 1.6, radius: 0.028 });
    Ok(())
}

fn floor_lamp(r: &mut Room, m: &Mats) -> R<()> {
    let c = Vec3::new(-2.05, 0.0, -1.66);
    let foot = lathe_meters(
        &[
            Vec2::new(0.0, 0.0),
            Vec2::new(0.15, 0.0),
            Vec2::new(0.156, 0.006),
            Vec2::new(0.152, 0.02),
            Vec2::new(0.12, 0.03),
            Vec2::new(0.025, 0.036),
            Vec2::new(0.0, 0.036),
        ],
        64,
    );
    r.add(foot, m.black, at(c), "floor lamp base")?;
    let mut metal = MeshBuilder::new();
    metal.tube(&[Vec3::Y * 0.03, Vec3::Y * 1.4], 0.011, 16, false);
    metal.lathe(&[Vec2::new(0.0, 1.38), Vec2::new(0.02, 1.38), Vec2::new(0.02, 1.45), Vec2::new(0.0, 1.45)], 24, Affine3A::IDENTITY);
    metal.lathe(&[Vec2::new(0.0, 0.72), Vec2::new(0.016, 0.72), Vec2::new(0.016, 0.75), Vec2::new(0.0, 0.75)], 24, Affine3A::IDENTITY);
    r.add(metal.build(), m.brass, at(c), "floor lamp pole")?;
    lamp_shade(r, m, [Vec2::new(0.235, 1.3), Vec2::new(0.225, 1.64)], at(c), "floor lamp shade")?;
    r.scene.add_light(Light::Point { position: c + Vec3::Y * 1.49, color: WARM, intensity: 3.5, radius: 0.034 });
    let cord = spline(
        &[
            c + Vec3::new(0.1, 0.034, -0.05),
            c + Vec3::new(0.16, 0.004, -0.09),
            c + Vec3::new(0.2, 0.004, -0.2),
            Vec3::new(-1.83, 0.004, -1.93),
            Vec3::new(-1.85, 0.004, -RZ + 0.021),
            Vec3::new(-1.855, 0.1, -RZ + 0.021),
            Vec3::new(-1.857, 0.105, -RZ + 0.008),
            Vec3::new(-1.86, 0.26, -RZ + 0.008),
        ],
        8,
    );
    r.add(tube(&cord, 0.0028, 8, false), m.black, Affine3A::IDENTITY, "floor lamp cord")?;
    Ok(())
}

#[derive(Clone, Copy)]
struct Book {
    t: f32,
    h: f32,
    d: f32,
    cover: MeshId,
    pages: MeshId,
}

fn bookshelf(r: &mut Room, m: &Mats) -> R<()> {
    let (w, d, h) = (1.0, 0.32, 1.96);
    let x0 = 1.12;
    let zb = -RZ + 0.012;
    let zf = zb + d;
    let p = 0.022;
    let wood = m.cherry_dusty;
    r.add(
        board(Vec3::new(p, h, d), 0.003, Vec2::new(0.1, 0.0)),
        wood,
        at(Vec3::new(x0 + p * 0.5, h * 0.5, zb + d * 0.5)),
        "bookshelf side",
    )?;
    r.add(
        board(Vec3::new(p, h, d), 0.003, Vec2::new(0.6, 0.2)),
        wood,
        at(Vec3::new(x0 + w - p * 0.5, h * 0.5, zb + d * 0.5)),
        "bookshelf side",
    )?;
    r.add(
        board(Vec3::new(w, p, d), 0.003, Vec2::new(0.3, 0.5)),
        wood,
        at(Vec3::new(x0 + w * 0.5, h - p * 0.5, zb + d * 0.5)),
        "bookshelf top",
    )?;
    r.add(
        board(Vec3::new(w - 2.0 * p, 0.07, p), 0.003, Vec2::ZERO),
        wood,
        at(Vec3::new(x0 + w * 0.5, 0.035, zf - 0.03)),
        "bookshelf plinth",
    )?;
    r.add(
        board(Vec3::new(w - 0.02, h - 0.02, 0.006), 0.002, Vec2::new(0.9, 0.0)),
        wood,
        at(Vec3::new(x0 + w * 0.5, h * 0.5, zb + 0.003)),
        "bookshelf back",
    )?;
    let pitch = 0.372;
    let shelves: Vec<f32> = (0..5).map(|k| 0.08 + k as f32 * pitch).collect();
    for (k, &y) in shelves.iter().enumerate() {
        r.add(
            board(Vec3::new(w - 2.0 * p, p, d - 0.012), 0.003, Vec2::new(0.2 * k as f32, 0.3)),
            wood,
            at(Vec3::new(x0 + w * 0.5, y + p * 0.5, zb + 0.006 + (d - 0.012) * 0.5)),
            "shelf",
        )?;
    }

    let mut pool = Vec::new();
    for k in 0..44 {
        let hard = r.rng.chance(0.6);
        let hb = if r.rng.chance(0.2) { r.f(0.25, 0.31) } else { r.f(0.17, 0.25) };
        let t = if hard { r.f(0.018, 0.055) } else { r.f(0.011, 0.035) };
        let db = (hb * r.f(0.62, 0.8)).clamp(0.11, 0.24);
        let (cover, pages) = book_meshes(r, t, hb, db, k % SPINE_ROWS, hard)?;
        pool.push(Book { t, h: hb, d: db, cover, pages });
    }

    let (xa, xb) = (x0 + p, x0 + w - p);
    let tops: Vec<f32> = shelves.iter().map(|y| y + p).collect();
    for (k, &y) in tops.iter().enumerate() {
        let clear = if k + 1 < tops.len() { shelves[k + 1] - y } else { h - p - y };
        fill_shelf(r, m, &pool, (xa, xb), y, clear, zf, k)?;
    }
    pothos(r, m, Vec3::new(x0 + 0.78, h, zb + 0.16))?;
    let mut y = h;
    for k in 0..2 {
        let b = pool[(k * 7 + 3) % pool.len()];
        let pose = at_yaw(Vec3::new(x0 + 0.3 + r.j(0.01), y, zf - b.d * 0.5 - 0.03), r.j(0.1)) * flat_book(b.t, b.h);
        let mat = m.covers[r.rng.below(m.covers.len())];
        r.put(b.cover, mat, pose, "book");
        r.put(b.pages, m.pages, pose, "book pages");
        y += b.t;
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn fill_shelf(r: &mut Room, m: &Mats, pool: &[Book], (xa, xb): (f32, f32), y: f32, clear: f32, zf: f32, shelf: usize) -> R<()> {
    let mut x = xa + r.f(0.0, 0.02);
    let fits: Vec<Book> = pool.iter().copied().filter(|b| b.h < clear - 0.015).collect();
    let mut decor_left = if shelf == 4 { 1 } else { 2 };
    while x < xb - 0.03 {
        let roll = r.rng.f32();
        if roll < 0.8 || decor_left == 0 && roll < 0.93 {
            let n = 5 + r.rng.below(12);
            let mut last: Option<Book> = None;
            let mut run: Vec<(f32, f32, f32)> = Vec::new();
            for _ in 0..n {
                let b = fits[r.rng.below(fits.len())];
                if x + b.t > xb - 0.002 {
                    break;
                }
                let inset = r.f(0.005, 0.04);
                let pose = at_yaw(Vec3::new(x + b.t * 0.5, y, zf - inset - b.d * 0.5), r.j(0.03));
                let mat = m.covers[r.rng.below(m.covers.len())];
                r.put(b.cover, mat, pose, "book");
                r.put(b.pages, m.pages, pose, "book pages");
                run.push((x, x + b.t, b.h));
                x += b.t + r.f(0.0, 0.0015);
                last = Some(b);
            }
            if run.len() >= 4 && r.rng.chance(0.4) {
                let (x0, x1) = (run[0].0, run.last().unwrap().1);
                let tallest = run.iter().map(|b| b.2).fold(0.0, f32::max);
                let flat: Vec<Book> = fits.iter().copied().filter(|b| b.h < x1 - x0 - 0.01 && tallest + b.t < clear - 0.012).collect();
                if !flat.is_empty() {
                    let b = flat[r.rng.below(flat.len())];
                    let cx = (x0 + x1) * 0.5 + r.j(((x1 - x0 - b.h) * 0.5).max(0.0));
                    let top = run.iter().filter(|q| q.1 > cx - b.h * 0.5 && q.0 < cx + b.h * 0.5).map(|q| q.2).fold(0.0, f32::max);
                    let pose = at_yaw(Vec3::new(cx, y + top, zf - b.d * 0.5 - r.f(0.005, 0.03)), r.j(0.06)) * flat_book(b.t, b.h);
                    let mat = m.covers[r.rng.below(m.covers.len())];
                    r.put(b.cover, mat, pose, "book lying on a row");
                    r.put(b.pages, m.pages, pose, "book lying on a row pages");
                }
            }
            if r.rng.chance(0.22) && x < xb - 0.01 {
                let fh = (clear - 0.03).min(r.f(0.22, 0.31));
                let fd = r.f(0.27, 0.31);
                let folder = rounded_box(Vec3::new(0.003, fh, fd), 0.001, 1);
                let col = if r.rng.chance(0.5) { Vec3::new(0.6, 0.45, 0.22) } else { Vec3::new(0.05, 0.12, 0.3) };
                let mat = r.mat(m.paper_s.on(Material::plastic(col, 0.6)));
                let (yaw, roll) = (r.j(0.04), r.j(0.03));
                r.add(folder, mat, at_ypr(Vec3::new(x + 0.002, y + fh * 0.5, zf + 0.035 - fd * 0.5), yaw, 0.0, roll), "folder")?;
                x += 0.005;
            }
            if let Some(nb) = last
                && r.rng.chance(0.45)
            {
                let theta = r.f(0.08, 0.32);
                let lean: Vec<Book> = fits.iter().copied().filter(|b| b.h < nb.h * 0.98).collect();
                if let Some(&b) = lean.get(r.rng.below(lean.len().max(1))) {
                    let px = x + b.h * theta.sin();
                    if px + b.t * theta.cos() < xb - 0.002 {
                        let inset = r.f(0.01, 0.04);
                        let pose = at(Vec3::new(px, y, zf - inset - b.d * 0.5))
                            * Affine3A::from_rotation_z(theta)
                            * at(Vec3::new(b.t * 0.5, 0.0, 0.0));
                        let mat = m.covers[r.rng.below(m.covers.len())];
                        r.put(b.cover, mat, pose, "leaning book");
                        r.put(b.pages, m.pages, pose, "leaning book pages");
                        x = px + b.t * theta.cos();
                    }
                }
            }
            x += r.f(0.002, 0.03);
        } else if roll < 0.85 {
            let n = 2 + r.rng.below(4);
            let mut books: Vec<Book> = (0..n).map(|_| fits[r.rng.below(fits.len())]).collect();
            books.sort_by(|a, b| b.h.total_cmp(&a.h));
            let width = books[0].h;
            if x + width > xb - 0.005 {
                x += 0.02;
                continue;
            }
            let cx = x + width * 0.5;
            let mut yy = y;
            for b in books.iter().take_while(|b| b.t < clear * 0.8) {
                if yy + b.t > y + clear - 0.03 {
                    break;
                }
                let pose = at_yaw(Vec3::new(cx + r.j(0.01), yy, zf - b.d * 0.5 - r.f(0.01, 0.05)), r.j(0.1)) * flat_book(b.t, b.h);
                let mat = m.covers[r.rng.below(m.covers.len())];
                r.put(b.cover, mat, pose, "stacked book");
                r.put(b.pages, m.pages, pose, "stacked book pages");
                yy += b.t;
            }
            if r.rng.chance(0.5) && yy < y + clear - 0.15 {
                small_vase(r, m, Vec3::new(cx, yy, zf - 0.12))?;
            }
            x += width + r.f(0.01, 0.05);
        } else if decor_left > 0 {
            decor_left -= 1;
            let room = xb - x;
            let kind = r.rng.below(5);
            let used = match kind {
                0 if room > 0.13 => {
                    small_succulent(r, m, Vec3::new(x + 0.07, y, zf - 0.14), shelf as u32)?;
                    0.14
                }
                1 if room > 0.17 => {
                    photo_frame(r, m, Vec3::new(x + 0.085, y, zf - 0.2), shelf as u32)?;
                    0.18
                }
                2 if room > 0.1 => {
                    magazine_file(r, m, Vec3::new(x + 0.045, y, zf - 0.28), clear)?;
                    0.095
                }
                3 if room > 0.14 => {
                    odds_bowl(r, m, Vec3::new(x + 0.065, y, zf - 0.12))?;
                    0.14
                }
                _ if room > 0.1 => {
                    small_vase(r, m, Vec3::new(x + 0.05, y, zf - 0.12))?;
                    0.1
                }
                _ => 0.04,
            };
            x += used + r.f(0.005, 0.025);
        } else {
            x += r.f(0.01, 0.04);
        }
    }
    Ok(())
}

fn magazine_file(r: &mut Room, m: &Mats, base: Vec3, clear: f32) -> R<()> {
    let h = (clear - 0.03).min(0.3);
    let side = [Vec2::new(0.0, 0.0), Vec2::new(0.25, 0.0), Vec2::new(0.25, h * 0.4), Vec2::new(0.08, h), Vec2::new(0.0, h)];
    let shell = mesh::extrude(&side, 0.08);
    let frame = Affine3A::from_mat3(glam::Mat3::from_cols(Vec3::Z, Vec3::X, Vec3::Y));
    let col = [Vec3::new(0.05, 0.05, 0.06), Vec3::new(0.55, 0.5, 0.42), Vec3::new(0.08, 0.16, 0.3)][r.rng.below(3)];
    let mat = r.mat(m.paper_s.on(Material::plastic(col, 0.6)).worn(0.1, 0.0, 0.6));
    r.add(shell, mat, at(base + Vec3::new(-0.04, 0.0, 0.0)) * frame, "magazine file")?;
    for k in 0..3 {
        let sheet = rounded_box(Vec3::new(0.002, h * 0.85, 0.2), 0.0008, 1);
        let mat = if k == 1 { m.magazines[k] } else { m.printed };
        let pose =
            at_ypr(base + Vec3::new(-0.025 + 0.02 * k as f32, h * 0.47 + 0.02 * k as f32, 0.11), r.j(0.04), r.f(-0.08, 0.04), r.j(0.05));
        r.add(sheet, mat, pose, "papers")?;
    }
    Ok(())
}

fn odds_bowl(r: &mut Room, m: &Mats, base: Vec3) -> R<()> {
    let bowl = smooth_lathe(
        &[
            Vec2::new(0.0, 0.0),
            Vec2::new(0.03, 0.0),
            Vec2::new(0.05, 0.015),
            Vec2::new(0.06, 0.04),
            Vec2::new(0.056, 0.041),
            Vec2::new(0.046, 0.016),
            Vec2::new(0.0, 0.008),
        ],
        40,
    );
    let glaze = m.glazes[r.rng.below(m.glazes.len())];
    r.add(bowl, glaze, at(base), "bowl of odds and ends")?;
    let inside = base + Vec3::Y * 0.009;
    let coin = r.mesh(Mesh::cylinder(0.011, 0.0018, 20))?;
    for k in 0..3 {
        let a = k as f32 * 2.2;
        r.put(coin, m.steel, at_ypr(inside + Vec3::new(a.cos() * 0.015, 0.002 + k as f32 * 0.0015, a.sin() * 0.015), a, 0.1, 0.05), "coin");
    }
    let mut clips = MeshBuilder::new();
    for k in 0..2 {
        let o = Vec3::new(-0.012 + k as f32 * 0.02, 0.006, 0.01);
        clips.tube(
            &[
                o,
                o + Vec3::new(0.025, 0.0, 0.0),
                o + Vec3::new(0.025, 0.0, 0.006),
                o + Vec3::new(0.003, 0.0, 0.006),
                o + Vec3::new(0.003, 0.0, 0.002),
                o + Vec3::new(0.02, 0.0, 0.002),
            ],
            0.0005,
            4,
            false,
        );
    }
    r.add(clips.build(), m.steel, at_yaw(inside, 0.6), "paper clips")?;
    let battery = r.mat(m.plastic_s.on(Material::plastic(Vec3::new(0.05, 0.05, 0.05), 0.4)));
    r.add(
        Mesh::cylinder(0.007, 0.05, 16),
        battery,
        at_ypr(inside + Vec3::new(0.005, 0.014, -0.012), 0.4, FRAC_PI_2 - 0.2, 0.0),
        "battery",
    )?;
    let band = r.mat(Material::plastic(Vec3::new(0.5, 0.3, 0.12), 0.6));
    r.add(tube(&circle3(inside + Vec3::new(-0.01, 0.003, -0.005), 0.014, 20), 0.0012, 4, true), band, Affine3A::IDENTITY, "rubber band")?;
    Ok(())
}

fn small_vase(r: &mut Room, m: &Mats, base: Vec3) -> R<()> {
    let rad = r.f(0.028, 0.045);
    let hgt = r.f(0.07, 0.16);
    let neck = r.f(0.35, 0.8);
    let profile = [
        Vec2::new(0.0, 0.0),
        Vec2::new(rad * 0.8, 0.0),
        Vec2::new(rad, hgt * 0.15),
        Vec2::new(rad * 1.05, hgt * 0.45),
        Vec2::new(rad * neck, hgt * 0.85),
        Vec2::new(rad * neck * 0.9, hgt),
        Vec2::new(rad * neck * 0.75, hgt),
        Vec2::new(rad * neck * 0.7, hgt * 0.9),
        Vec2::new(0.0, hgt * 0.85),
    ];
    let mat = m.glazes[r.rng.below(m.glazes.len())];
    r.add(smooth_lathe(&profile, 40), mat, at(base), "small vase")?;
    Ok(())
}

fn small_succulent(r: &mut Room, m: &Mats, base: Vec3, seed: u32) -> R<()> {
    let pot = lathe_meters(
        &[
            Vec2::new(0.0, 0.0),
            Vec2::new(0.035, 0.0),
            Vec2::new(0.045, 0.06),
            Vec2::new(0.05, 0.062),
            Vec2::new(0.05, 0.075),
            Vec2::new(0.044, 0.075),
            Vec2::new(0.04, 0.065),
            Vec2::new(0.0, 0.065),
        ],
        32,
    );
    r.add(pot, m.terracotta, at(base), "terracotta pot")?;
    let leaf = r.mesh(Mesh::uv_sphere(1.0, 12, 8))?;
    let mat = r.mat(Material::plastic(Vec3::new(0.12, 0.2, 0.12).lerp(Vec3::new(0.2, 0.15, 0.1), hash(seed as i32, 0, 3) * 0.5), 0.5));
    let n = 22;
    for k in 0..n {
        let t = k as f32 / n as f32;
        let a = k as f32 * 2.39996;
        let out = 0.008 + 0.03 * t;
        let up = 0.9 - 0.75 * t;
        let len = 0.012 + 0.016 * t;
        let dir = Vec3::new(a.cos() * (1.0 - up * 0.6), up, a.sin() * (1.0 - up * 0.6)).normalize();
        let q = Quat::from_rotation_arc(Vec3::Z, dir);
        let c = base + Vec3::new(a.cos() * out, 0.07 + 0.012 * (1.0 - t) + len * dir.y * 0.5, a.sin() * out);
        r.put(leaf, mat, Affine3A::from_scale_rotation_translation(Vec3::new(len * 0.45, len * 0.22, len), q, c), "succulent leaf");
    }
    Ok(())
}

fn photo_frame(r: &mut Room, m: &Mats, base: Vec3, seed: u32) -> R<()> {
    let (w, h, d) = (0.13, 0.18, 0.015);
    let tilt = 0.14;
    let pose = at(base) * Affine3A::from_rotation_x(-tilt) * at(Vec3::new(0.0, h * 0.5, 0.0));
    let mut frame = MeshBuilder::new();
    let b = 0.015;
    frame.rounded_box(Vec3::new(w, b, d), 0.003, 2, at(Vec3::new(0.0, h * 0.5 - b * 0.5, 0.0)));
    frame.rounded_box(Vec3::new(w, b, d), 0.003, 2, at(Vec3::new(0.0, -h * 0.5 + b * 0.5, 0.0)));
    frame.rounded_box(Vec3::new(b, h, d), 0.003, 2, at(Vec3::new(w * 0.5 - b * 0.5, 0.0, 0.0)));
    frame.rounded_box(Vec3::new(b, h, d), 0.003, 2, at(Vec3::new(-w * 0.5 + b * 0.5, 0.0, 0.0)));
    let mat = if seed.is_multiple_of(2) { m.brass } else { m.black };
    r.add(frame.build(), mat, pose, "photo frame")?;
    let photo_t = r.tex(art_texture(seed % 3))?;
    let photo = r.mat(Material::plastic(Vec3::ONE, 0.3).base_texture(photo_t).clearcoat(0.7, 0.03));
    let mut pic = Mesh::cuboid(Vec3::new(w - 2.0 * b, h - 2.0 * b, 0.002));
    for (uv, p) in pic.uvs.iter_mut().zip(&pic.positions) {
        *uv = Vec2::new(p.x / (w - 2.0 * b) + 0.5, 0.5 - p.y / (h - 2.0 * b));
    }
    r.add(pic, photo, pose * at(Vec3::new(0.0, 0.0, 0.002)), "photo")?;
    Ok(())
}

fn leaf_mesh(len: f32, width: f32, fold: f32, droop: f32, heart: bool, wave: f32) -> Mesh {
    let shape = |t: f32| -> f32 {
        if heart {
            (t.powf(0.5) * (1.0 - t).powf(0.9) * 2.2).min(1.0)
        } else {
            (t.powf(0.9) * (1.0 - t).powf(0.3) * 1.9).min(1.0) * (1.0 + 0.12 * (t * 9.0).sin() * t)
        }
    };
    let phase = len * 37.0;
    grid_surface(10, 18, |u, v| {
        let s = u * 2.0 - 1.0;
        let w = shape(v) * width * 0.5;
        let x = s * w;
        let edge = wave * s * s * s.abs() * (v * 17.0 + phase + s * 2.0).sin() * v.sqrt();
        let y = s.abs() * w * fold - droop * v * v * len + 0.004 * (s * 4.0 + v * 9.0).sin() * v + edge;
        Vec3::new(x, y, v * len)
    })
}

fn pot_texture() -> Texture {
    images::texture(512, 512, |u, v| {
        let h = v * 0.8 - 0.15;
        let a = u * TAU;
        let p = Vec2::new(u * 4.0, h * 6.0);
        let mut g = Vec3::new(0.66, 0.64, 0.6) * (0.97 + 0.05 * fbm2(p * 3.0, 3, 2));
        let tide = (-((h - 0.035 - 0.008 * (a * 3.0).sin()) / 0.012).powi(2)).exp() * (0.5 + 0.5 * fbm2(p * 8.0, 2, 3));
        g = g.lerp(Vec3::new(0.52, 0.48, 0.4), tide * 0.7);
        g = g.lerp(Vec3::new(0.56, 0.53, 0.48), smooth(0.05, 0.0, h) * 0.6);
        let lane = (u * 23.0).fract();
        let drip =
            smooth(0.08, 0.0, (lane - 0.5).abs()) * smooth(0.36, 0.33, h) * smooth(0.18 + 0.12 * hash((u * 23.0) as i32, 0, 7), 0.33, h);
        if hash((u * 23.0) as i32, 1, 7) < 0.35 {
            g = g.lerp(Vec3::new(0.5, 0.46, 0.4), drip * 0.5);
        }
        let smudge = smooth(0.62, 0.75, fbm2(Vec2::new(u * 10.0, h * 10.0), 3, 5)) * smooth(0.25, 0.37, h);
        srgb(g.lerp(Vec3::new(0.12, 0.09, 0.06), smudge * 0.5))
    })
}

fn fiddle_leaf_fig(r: &mut Room, m: &Mats, c: Vec3) -> R<()> {
    let saucer = smooth_lathe(
        &[
            Vec2::new(0.0, 0.0),
            Vec2::new(0.17, 0.0),
            Vec2::new(0.2, 0.004),
            Vec2::new(0.215, 0.026),
            Vec2::new(0.208, 0.028),
            Vec2::new(0.19, 0.008),
            Vec2::new(0.0, 0.006),
        ],
        64,
    );
    let saucer_mat = r.mat(m.plastic_s.on(Material::plastic(Vec3::new(0.5, 0.48, 0.44), 0.55)).worn(0.3, 0.3, 0.6));
    r.add(saucer, saucer_mat, at(c), "plant saucer")?;
    let ring = r.mat(Material::plastic(Vec3::new(0.38, 0.35, 0.3), 0.75));
    r.add(lathe_meters(&[Vec2::new(0.155, 0.0068), Vec2::new(0.186, 0.0078)], 64), ring, at(c), "water ring")?;
    let c = c + Vec3::Y * 0.007;
    let mut pot = mesh::lathe(
        &[
            Vec2::new(0.0, 0.0),
            Vec2::new(0.14, 0.0),
            Vec2::new(0.15, 0.012),
            Vec2::new(0.19, 0.36),
            Vec2::new(0.2, 0.375),
            Vec2::new(0.2, 0.385),
            Vec2::new(0.186, 0.385),
            Vec2::new(0.18, 0.37),
            Vec2::new(0.172, 0.33),
            Vec2::new(0.0, 0.33),
        ],
        64,
    );
    for uv in &mut pot.uvs {
        uv.y /= 0.8;
    }
    let pot_t = r.tex(pot_texture())?;
    let pot_mat = r.mat(Material::plastic(Vec3::ONE, 0.6).base_texture(pot_t).worn(0.2, 0.2, 0.5));
    r.add(pot, pot_mat, at(c), "plant pot")?;
    let mut soil = mesh::heightfield(Vec2::splat(0.36), [24, 24], |x, z| 0.006 * fbm2(Vec2::new(x * 30.0, z * 30.0), 3, 4));
    for p in &mut soil.positions {
        let rad = Vec2::new(p.x, p.z).length();
        if rad > 0.172 {
            let k = 0.172 / rad;
            p.x *= k;
            p.z *= k;
        }
    }
    r.add(soil, m.soil, at(c + Vec3::Y * 0.34), "potting soil")?;
    let crumb = r.mesh(lumpy_sphere(1.0, 0.4, 2.0, 12))?;
    for k in 0..16 {
        let (a, rad, y) = if k < 6 { (r.f(0.0, TAU), 0.193, 0.385) } else { (r.f(-0.9, 1.4), r.f(0.24, 0.6), -0.007) };
        let s = r.f(0.002, 0.005);
        let p = c + Vec3::new(a.cos() * rad, y + s * 0.5, a.sin() * rad);
        r.put(
            crumb,
            m.soil,
            Affine3A::from_scale_rotation_translation(Vec3::new(s, s * 0.6, s * 1.3), Quat::from_rotation_y(a), p),
            "soil crumb",
        );
    }

    let bark = r.mat(m.bark_s.on(Material::plastic(Vec3::new(0.6, 0.5, 0.4), 0.9)));
    let trunk = spline(
        &[
            Vec3::new(0.0, 0.33, 0.0),
            Vec3::new(0.035, 0.6, 0.02),
            Vec3::new(0.1, 0.84, -0.01),
            Vec3::new(0.085, 1.12, 0.05),
            Vec3::new(0.14, 1.45, 0.04),
            Vec3::new(0.17, 1.66, 0.01),
        ],
        8,
    );
    let mut wood = MeshBuilder::new();
    wood.tube(&trunk, 0.015, 10, false);
    let branches = [
        spline(&[Vec3::new(0.1, 0.86, -0.01), Vec3::new(0.2, 1.0, 0.1), Vec3::new(0.3, 1.24, 0.16)], 6),
        spline(&[Vec3::new(0.09, 1.1, 0.05), Vec3::new(-0.02, 1.25, 0.12), Vec3::new(-0.06, 1.42, 0.2)], 6),
        spline(&[Vec3::new(0.04, 0.62, 0.02), Vec3::new(0.12, 0.75, -0.14), Vec3::new(0.17, 0.98, -0.24)], 6),
    ];
    for b in &branches {
        wood.tube(b, 0.009, 8, false);
    }
    r.add(wood.build(), bark, at(c), "fig trunk")?;
    let variants: Vec<MeshId> = (0..5)
        .map(|k| {
            let k = k as f32;
            r.mesh(leaf_mesh(0.3, 0.18 + 0.012 * k, 0.15 + 0.04 * k, 0.08 + 0.05 * (k % 3.0), false, 0.008 + 0.003 * k))
        })
        .collect::<R<_>>()?;
    let mut placed = 0;
    let mut place = |r: &mut Room, path: &[Vec3], from: f32, count: usize| -> R<()> {
        for k in 0..count {
            let t = from + (1.0 - from) * r.rng.f32().sqrt();
            let i = ((t * (path.len() - 1) as f32) as usize).min(path.len() - 2);
            let p = path[i].lerp(path[i + 1], t * (path.len() - 1) as f32 - i as f32);
            let mut az = (placed + k) as f32 * 2.39996 + r.j(0.7);
            let elev = 0.6 - 0.9 * (1.0 - t) + r.j(0.3);
            let s = r.f(0.68, 1.4) * (1.05 - 0.25 * t * t);
            let tip = Quat::from_euler(EulerRot::YXZ, az, -elev, 0.0) * Vec3::Z * 0.3 * s;
            if (c + p + tip).x < -RX + 0.05 {
                az = PI - az;
            }
            let q = Quat::from_euler(EulerRot::YXZ, az, -elev, r.j(0.6));
            let old = t < from + 0.15 && r.rng.chance(0.35);
            let mat = if old { m.leaf_old } else { m.leaf };
            let v = r.rng.below(variants.len());
            r.put(variants[v], mat, at(c) * Affine3A::from_scale_rotation_translation(Vec3::splat(s), q, p), "fig leaf");
        }
        placed += count;
        Ok(())
    };
    place(r, &trunk, 0.35, 26)?;
    place(r, &branches[0], 0.25, 11)?;
    place(r, &branches[1], 0.25, 9)?;
    place(r, &branches[2], 0.3, 8)?;
    r.put(variants[0], m.leaf_old, at_ypr(c + Vec3::new(0.36, 0.004, 0.3), 2.1, 0.03, 0.0), "fallen fig leaf");
    Ok(())
}

fn drape(path: &[Vec2], half_w: f32, ripple: f32, hem: f32, seed: u32) -> Mesh {
    let mut arc = vec![0.0f32];
    for w in path.windows(2) {
        arc.push(arc.last().unwrap() + w[0].distance(w[1]));
    }
    let total = *arc.last().unwrap();
    let sample = |s: f32| -> (Vec2, Vec2) {
        let s = s.clamp(0.0, total);
        let i = arc.iter().position(|&a| a >= s).unwrap_or(arc.len() - 1).max(1);
        let t = (s - arc[i - 1]) / (arc[i] - arc[i - 1]).max(1e-6);
        let dir = (path[i] - path[i - 1]).normalize_or(Vec2::X);
        (path[i - 1].lerp(path[i], t), Vec2::new(-dir.y, dir.x))
    };
    let mut mesh = grid_surface(70, 36, |u, v| {
        let z = (v - 0.5) * 2.0 * half_w;
        let cut = hem * ((fbm2(Vec2::new(z * 4.0, seed as f32), 3, seed) - 0.3) * 2.5).clamp(0.0, 1.0);
        let s = u * (total - cut);
        let (p, nrm) = sample(s);
        let (_, n_end) = sample(total);
        let hang = smooth(0.0, 1.0, (s - total * 0.45) / (total * 0.55)) * (1.0 - n_end.y.abs() * 0.0);
        let wav = (z * 23.0 / half_w.max(0.05) * 0.3 + s * 3.0 + 2.5 * fbm2(Vec2::new(s * 4.0, z * 5.0), 2, seed + 1)).sin();
        let a = ripple * (0.15 + hang) * (0.5 + 0.5 * wav);
        let billow = 0.012 * hang * (PI * hang).sin();
        let q = p + nrm * (a + billow);
        Vec3::new(q.x, q.y, z * (1.0 - 0.08 * hang) + 0.015 * (s * 6.0 + seed as f32).sin() * hang)
    });
    for (uv, p) in mesh.uvs.iter_mut().zip(mesh.positions.clone()) {
        *uv = Vec2::new(uv.x * total, p.z);
    }
    mesh
}

fn radiator(r: &mut Room, m: &Mats) -> R<()> {
    let enamel =
        r.mat(m.paint_s.on_tile(Material::plastic(Vec3::new(0.74, 0.73, 0.68), 0.4), 0.2).clearcoat(0.4, 0.2).worn(0.25, 0.3, 0.8));
    let (z0, z1, y0, y1) = (-1.15, -0.27, 0.16, 0.64);
    let (zc, yc) = ((z0 + z1) * 0.5, (y0 + y1) * 0.5);
    let mut mb = MeshBuilder::new();
    for x in [-RX + 0.098, -RX + 0.046] {
        mb.rounded_box(Vec3::new(0.02, y1 - y0, z1 - z0), 0.008, 3, at(Vec3::new(x, yc, zc)));
    }
    let mut z = z0 + 0.02;
    while z < z1 - 0.015 {
        mb.cuboid(Vec3::new(-RX + 0.056, y0 + 0.02, z - 0.0007), Vec3::new(-RX + 0.088, y1 - 0.01, z + 0.0007));
        z += 0.018;
    }
    for zz in [z0 + 0.004, z1 - 0.004] {
        mb.rounded_box(Vec3::new(0.06, y1 - y0 - 0.01, 0.008), 0.003, 2, at(Vec3::new(-RX + 0.072, yc, zz)));
    }
    for zz in [z0 + 0.15, z1 - 0.15] {
        mb.rounded_box(Vec3::new(0.04, 0.03, 0.025), 0.004, 2, at(Vec3::new(-RX + 0.02, y1 - 0.06, zz)));
    }
    let mut zg = z0 + 0.012;
    while zg < z1 - 0.01 {
        mb.rounded_box(Vec3::new(0.07, 0.004, 0.006), 0.0015, 1, at(Vec3::new(-RX + 0.072, y1 + 0.002, zg)));
        zg += 0.014;
    }
    r.add(mb.build(), enamel, Affine3A::IDENTITY, "panel radiator")?;
    let face = grid_surface(240, 6, |u, v| {
        let z = z0 + 0.004 + u * (z1 - z0 - 0.008);
        let groove = ((z - z0) / 0.033 * PI).sin().abs().powf(0.35);
        Vec3::new(-RX + 0.1085 + 0.0035 * groove, y0 + 0.006 + v * (y1 - y0 - 0.012), z)
    });
    r.add(face, enamel, Affine3A::IDENTITY, "radiator front")?;
    let vx = -RX + 0.072;
    let valve_z = z1 + 0.05;
    let mut metal = MeshBuilder::new();
    metal.tube(&[Vec3::new(vx, y0 + 0.03, z1 - 0.01), Vec3::new(vx, y0 + 0.03, valve_z)], 0.009, 12, false);
    metal.tube(&[Vec3::new(vx, y0 + 0.03, valve_z), Vec3::new(vx, -0.01, valve_z)], 0.008, 12, false);
    metal.lathe(
        &[Vec2::new(0.0, 0.0), Vec2::new(0.022, 0.0), Vec2::new(0.022, 0.004), Vec2::new(0.009, 0.006), Vec2::new(0.0, 0.006)],
        24,
        at(Vec3::new(vx, 0.0, valve_z)),
    );
    r.add(metal.build(), m.steel, Affine3A::IDENTITY, "radiator valve and pipe")?;
    let head = smooth_lathe(
        &[
            Vec2::new(0.0, 0.0),
            Vec2::new(0.02, 0.0),
            Vec2::new(0.024, 0.02),
            Vec2::new(0.024, 0.06),
            Vec2::new(0.02, 0.075),
            Vec2::new(0.0, 0.077),
        ],
        24,
    );
    r.add(head, m.white_plastic, at(Vec3::new(vx, y0 + 0.03, valve_z)), "thermostat head")?;

    let top = y1 + 0.003;
    let over = |back: f32, down: f32| -> Vec<Vec2> {
        let mut path = vec![Vec2::new(-RX + 0.035 + back, top + 0.006), Vec2::new(-RX + 0.075, top + 0.01)];
        for k in 0..=6 {
            let a = FRAC_PI_2 - FRAC_PI_2 * k as f32 / 6.0;
            path.push(Vec2::new(-RX + 0.095, top - 0.012) + Vec2::from_angle(a) * 0.022);
        }
        path.extend([Vec2::new(-RX + 0.118, top - 0.08), Vec2::new(-RX + 0.12, top - down)]);
        path
    };
    let sock_mat = m.fabric(r, Vec3::new(0.08, 0.12, 0.2));
    let sock = drape(&over(0.0, 0.2), 0.045, 0.004, 0.0, 3);
    r.add(sock, sock_mat, at(Vec3::new(0.0, 0.0, -0.95)), "drying sock")?;
    let towel_t = r.tex(stripe_texture())?;
    let towel = r.mat(m.woven(Material::plastic(Vec3::ONE, 1.0).base_texture(towel_t), 0.25));
    let cloth = drape(&over(0.01, 0.3), 0.12, 0.024, 0.08, 8);
    r.add(cloth, towel, at(Vec3::new(0.0, 0.0, -0.5)), "tea towel")?;
    Ok(())
}

fn sill_clutter(r: &mut Room, m: &Mats, top: f32) -> R<()> {
    let x = -RX + 0.012;
    mug(r, at_yaw(Vec3::new(x - 0.004, top, -0.63), 0.8), m.glazes[4], 0.0)?;
    let jar = smooth_lathe(
        &[
            Vec2::new(0.0, 0.0),
            Vec2::new(0.032, 0.0),
            Vec2::new(0.034, 0.05),
            Vec2::new(0.035, 0.1),
            Vec2::new(0.031, 0.1),
            Vec2::new(0.03, 0.006),
            Vec2::new(0.0, 0.005),
        ],
        32,
    );
    let jar_c = Vec3::new(x, top, -1.03);
    r.add(jar, m.glazes[3], at(jar_c), "pen jar")?;
    let pen = r.mesh(Mesh::cylinder(0.004, 0.145, 12))?;
    for k in 0..6 {
        let a = k as f32 * 1.9 + 0.3;
        let lean = r.f(0.08, 0.22);
        let col = [
            Vec3::new(0.02, 0.03, 0.1),
            Vec3::new(0.5, 0.05, 0.03),
            Vec3::new(0.55, 0.42, 0.05),
            Vec3::splat(0.03),
            Vec3::new(0.05, 0.2, 0.08),
            Vec3::splat(0.6),
        ][k];
        let mat = r.mat(Material::plastic(col, 0.35).clearcoat(0.4, 0.1));
        let base = jar_c + Vec3::new(a.cos() * 0.012, 0.075, a.sin() * 0.012);
        let q = Quat::from_rotation_arc(Vec3::Y, Vec3::new(a.cos() * lean, 1.0, a.sin() * lean).normalize());
        r.put(pen, mat, Affine3A::from_rotation_translation(q, base), "pen");
    }
    let pot = smooth_lathe(
        &[
            Vec2::new(0.0, 0.0),
            Vec2::new(0.04, 0.0),
            Vec2::new(0.046, 0.09),
            Vec2::new(0.048, 0.1),
            Vec2::new(0.042, 0.1),
            Vec2::new(0.04, 0.085),
            Vec2::new(0.0, 0.085),
        ],
        32,
    );
    let pc = Vec3::new(x, top, -1.24);
    r.add(pot, m.terracotta, at(pc), "snake plant pot")?;
    let blade = r.mesh(leaf_mesh(0.3, 0.045, 0.35, 0.0, false, 0.002))?;
    for k in 0..7 {
        let a = k as f32 * 2.4;
        let q = Quat::from_euler(EulerRot::YXZ, a, -FRAC_PI_2 + r.f(0.05, 0.3), r.j(0.3));
        let s = r.f(0.6, 1.15);
        r.put(
            blade,
            m.leaf,
            at(pc + Vec3::new(a.cos() * 0.012, 0.08, a.sin() * 0.012))
                * Affine3A::from_scale_rotation_translation(Vec3::splat(s), q, Vec3::ZERO),
            "snake plant leaf",
        );
    }
    let bud = r.mesh(lumpy_sphere(0.008, 0.1, 2.0, 3))?;
    let ec = Vec3::new(x, top, -0.12);
    let mut pts = vec![ec + Vec3::new(-0.02, 0.004, -0.03)];
    for k in 0..12 {
        let a = k as f32 * 1.7;
        pts.push(ec + Vec3::new(0.025 * a.cos(), 0.0035 + 0.003 * (k % 3) as f32, 0.03 * a.sin() + 0.002 * k as f32));
    }
    pts.push(ec + Vec3::new(0.02, 0.004, 0.06));
    r.add(tube(&spline(&pts, 5), 0.0012, 5, false), m.white_plastic, Affine3A::IDENTITY, "earbud cable")?;
    r.put(bud, m.white_plastic, at(pts[0] + Vec3::Y * 0.004), "earbud");
    r.put(bud, m.white_plastic, at(*pts.last().unwrap() + Vec3::Y * 0.004), "earbud");
    Ok(())
}

fn pothos(r: &mut Room, m: &Mats, base: Vec3) -> R<()> {
    let pot = lathe_meters(
        &[
            Vec2::new(0.0, 0.0),
            Vec2::new(0.06, 0.0),
            Vec2::new(0.075, 0.11),
            Vec2::new(0.078, 0.12),
            Vec2::new(0.07, 0.12),
            Vec2::new(0.068, 0.105),
            Vec2::new(0.0, 0.105),
        ],
        40,
    );
    r.add(pot, m.glazes[0], at(base), "pothos pot")?;
    let leaf = r.mesh(leaf_mesh(0.065, 0.055, 0.15, 0.02, true, 0.002))?;
    let light = r.mat(Material::plastic(Vec3::new(0.06, 0.14, 0.03), 0.4));
    let vine_ends = [
        (Vec3::new(0.12, 0.0, 0.17), -0.55),
        (Vec3::new(0.24, 0.0, 0.02), -0.4),
        (Vec3::new(-0.05, 0.0, 0.17), -0.3),
        (Vec3::new(0.0, 0.05, -0.05), 0.02),
    ];
    for (k, (out, drop)) in vine_ends.into_iter().enumerate() {
        let edge = Vec3::new(out.x * 0.8, 0.004, out.z.min(0.16));
        let pts = spline(
            &[
                Vec3::new(0.0, 0.11, 0.0),
                Vec3::new(out.x * 0.4, 0.12, out.z * 0.4),
                edge,
                out + Vec3::new(0.01, drop * 0.5, 0.01),
                out + Vec3::new(0.02 * k as f32, drop, 0.02),
            ],
            8,
        );
        r.add(tube(&pts, 0.0018, 6, false), m.stem, at(base), "pothos vine")?;
        for i in (2..pts.len()).step_by(3) {
            let p = pts[i];
            let az = i as f32 * 2.1 + k as f32;
            let q = Quat::from_euler(EulerRot::YXZ, az, -0.3 + r.j(0.4), r.j(0.4));
            let mat = if i % 2 == 0 { m.leaf } else { light };
            let s = r.f(0.7, 1.2);
            r.put(leaf, mat, at(base) * Affine3A::from_scale_rotation_translation(Vec3::splat(s), q, p), "pothos leaf");
        }
    }
    Ok(())
}

fn framed_print(r: &mut Room, m: &Mats, center: Vec3, size: Vec2, art: u32, frame_mat: MaterialId, roll: f32) -> R<()> {
    let (b, d) = (0.03, 0.028);
    let pose = at_ypr(center + Vec3::new(0.0, 0.0, d * 0.5 + 0.002), 0.0, -0.01, roll);
    let mut frame = MeshBuilder::new();
    frame.rounded_box(Vec3::new(size.x, b, d), 0.004, 2, at(Vec3::new(0.0, size.y * 0.5 - b * 0.5, 0.0)));
    frame.rounded_box(Vec3::new(size.x, b, d), 0.004, 2, at(Vec3::new(0.0, -size.y * 0.5 + b * 0.5, 0.0)));
    frame.rounded_box(Vec3::new(b, size.y - 2.0 * b, d), 0.004, 2, at(Vec3::new(size.x * 0.5 - b * 0.5, 0.0, 0.0)));
    frame.rounded_box(Vec3::new(b, size.y - 2.0 * b, d), 0.004, 2, at(Vec3::new(-size.x * 0.5 + b * 0.5, 0.0, 0.0)));
    r.add(frame.build(), frame_mat, pose, "picture frame")?;
    let inner = size - Vec2::splat(2.0 * b);
    let matboard = r.mat(m.paper_s.on_tile(Material::plastic(Vec3::new(0.74, 0.72, 0.66), 0.9), 1.0));
    r.add(Mesh::cuboid(Vec3::new(inner.x, inner.y, 0.004)), matboard, pose * at(Vec3::new(0.0, 0.0, -0.004)), "mat board")?;
    let art_t = r.tex(art_texture(art))?;
    let paint = r.mat(
        m.paper_s
            .on_tile(Material::plastic(Vec3::ONE, 0.7).base_texture(art_t), 1.0)
            .clearcoat(0.8, 0.02)
            .with_finish(FinishLayer::dust(0.3)),
    );
    let opening = inner - Vec2::splat(if art == 0 { 0.05 } else { 0.07 });
    let mut pic = Mesh::cuboid(Vec3::new(opening.x, opening.y, 0.002));
    for (uv, p) in pic.uvs.iter_mut().zip(&pic.positions) {
        *uv = Vec2::new(p.x / opening.x + 0.5, 0.5 - p.y / opening.y);
    }
    r.add(pic, paint, pose * at(Vec3::new(0.0, 0.0, -0.0015)), "print")?;
    Ok(())
}

fn artwork(r: &mut Room, m: &Mats) -> R<()> {
    let oak = r.mat(Material { base_color: Vec3::new(0.6, 0.48, 0.38), ..m.oak.clone() }.clearcoat(0.3, 0.2).worn(0.2, 0.0, 0.6));
    framed_print(r, m, Vec3::new(-0.98, 1.47, -RZ), Vec2::new(0.84, 0.64), 0, m.black, -0.026)?;
    framed_print(r, m, Vec3::new(-0.2, 1.6, -RZ), Vec2::new(0.36, 0.46), 1, oak, 0.006)?;
    framed_print(r, m, Vec3::new(-0.24, 1.15, -RZ), Vec2::new(0.3, 0.3), 2, m.black, 0.033)?;
    wall_clock(r, m, Vec3::new(0.84, 1.62, -RZ))?;
    Ok(())
}

fn wall_clock(r: &mut Room, m: &Mats, c: Vec3) -> R<()> {
    let rad = 0.15;
    let pose = at(c) * Affine3A::from_rotation_x(FRAC_PI_2);
    let bezel = lathe_meters(
        &[
            Vec2::new(rad - 0.006, 0.0),
            Vec2::new(rad + 0.008, 0.0),
            Vec2::new(rad + 0.012, 0.02),
            Vec2::new(rad + 0.006, 0.036),
            Vec2::new(rad - 0.004, 0.034),
            Vec2::new(rad - 0.006, 0.01),
        ],
        72,
    );
    r.add(bezel, m.brass, pose, "clock bezel")?;
    let face = r.mat(m.paper_s.on(Material::plastic(Vec3::new(0.75, 0.72, 0.64), 0.6)).with_finish(FinishLayer::dust(0.4)));
    r.add(lathe_meters(&[Vec2::new(0.0, 0.012), Vec2::new(rad - 0.005, 0.012)], 72), face, pose, "clock face")?;
    let tick = r.mesh(rounded_box(Vec3::new(0.004, 0.014, 0.001), 0.0005, 1))?;
    let tick_big = r.mesh(rounded_box(Vec3::new(0.007, 0.022, 0.001), 0.0005, 1))?;
    let z = c.z + 0.0125;
    for k in 0..12 {
        let a = TAU * k as f32 / 12.0;
        let d = Vec3::new(a.sin(), a.cos(), 0.0);
        let mesh = if k % 3 == 0 { tick_big } else { tick };
        r.put(
            mesh,
            m.black,
            Affine3A::from_rotation_translation(Quat::from_rotation_z(-a), Vec3::new(c.x, c.y, z) + d * (rad - 0.025)),
            "clock tick",
        );
    }
    for (a, len, wdt, dz) in [(TAU * (7.0 + 10.0 / 60.0) / 12.0, 0.075, 0.006, 0.0015), (TAU * 10.0 / 60.0, 0.11, 0.004, 0.0025)] {
        let hand = rounded_box(Vec3::new(wdt, len, 0.0012), 0.0005, 1);
        let d = Vec3::new(a.sin(), a.cos(), 0.0);
        r.add(
            hand,
            m.black,
            Affine3A::from_rotation_translation(Quat::from_rotation_z(-a), Vec3::new(c.x, c.y, z + dz) + d * (len * 0.5 - 0.015)),
            "clock hand",
        )?;
    }
    r.add(Mesh::uv_sphere(0.006, 12, 6), m.brass, at(Vec3::new(c.x, c.y, z + 0.004)), "clock hub")?;
    Ok(())
}

fn strap(pts: &[Vec3], half_w: f32, t: f32) -> Mesh {
    let n = pts.len();
    let mut mb = MeshBuilder::new();
    let mut positions = Vec::new();
    for i in 0..n {
        let tan = (pts[(i + 1).min(n - 1)] - pts[i.saturating_sub(1)]).normalize_or(Vec3::X);
        let side = tan.cross(Vec3::Y).normalize_or(Vec3::Z);
        let twist = 0.3 * (i as f32 * 0.7).sin();
        let side = (side + Vec3::Y * twist).normalize();
        for (w, y) in [(-1.0, 0.0), (1.0, 0.0), (1.0, t), (-1.0, t)] {
            positions.push(pts[i] + side * half_w * w + Vec3::Y * y);
        }
    }
    let mut indices = Vec::new();
    for i in 0..n as u32 - 1 {
        for e in 0..4u32 {
            let (a, b) = (i * 4 + e, i * 4 + (e + 1) % 4);
            let (c, d) = (a + 4, b + 4);
            indices.extend([a, c, d, a, d, b]);
        }
    }
    let mut m = Mesh::new(positions, indices);
    let mut arc = 0.0;
    m.uvs = (0..n)
        .flat_map(|i| {
            if i > 0 {
                arc += pts[i].distance(pts[i - 1]);
            }
            [Vec2::new(arc, 0.0), Vec2::new(arc, 2.0 * half_w), Vec2::new(arc, 2.0 * half_w + t), Vec2::new(arc, 4.0 * half_w + t)]
        })
        .collect();
    mb.add(&m, Affine3A::IDENTITY);
    mb.build()
}

fn shoe_meshes(len: f32, width: f32, height: f32, ankle: f32, opening: f32, seed: u32) -> (Mesh, Mesh, Mesh) {
    let sole_t = 0.012;
    let size = Vec3::new(width, height, len);
    let h = size * 0.5;
    let taper = move |z: f32| 0.82 + 0.18 * bulge(z - len * 0.1, h.z) - 0.1 * smooth(0.0, h.z, -z);
    let upper = soft_box(size, (height * 0.45).min(width * 0.45), 3, 12, &|p, n| {
        let mut q = p;
        let toe = smooth(-0.02, h.z, p.z);
        if p.y > -h.y + 0.01 {
            q.y -= (p.y + h.y) * toe * (0.55 - ankle);
        }
        q.x *= taper(p.z);
        let d = Vec2::new(p.x / (h.x * 0.62 * opening.min(1.2)), (p.z + h.z * 0.38) / (h.z * 0.36 * opening)).length_squared();
        if n.y > 0.3 && d < 1.0 {
            q.y -= height * 0.75 * (1.0 - d).sqrt();
        }
        q + n * 0.0015 * (fbm2(Vec2::new(p.x * 25.0, p.z * 25.0), 2, seed) - 0.5)
    });
    let mut up = MeshBuilder::new();
    up.add(&upper, at(Vec3::new(0.0, sole_t + h.y - 0.003, 0.0)));
    let sole = soft_box(Vec3::new(width * 1.04, sole_t, len * 1.02), 0.005, 2, 8, &|p, _| {
        let mut q = p;
        q.x *= taper(p.z);
        q.y += 0.012 * smooth(h.z * 0.5, h.z * 1.02, p.z);
        q
    });
    let mut so = MeshBuilder::new();
    so.add(&sole, at(Vec3::Y * sole_t * 0.5));
    let mut lining = MeshBuilder::new();
    let insole = lathe_meters(&[Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0)], 24);
    let floor = sole_t + height * 0.25 - 0.002;
    lining.add(
        &insole,
        Affine3A::from_scale_rotation_translation(
            Vec3::new(h.x * 0.55, 1.0, h.z * 0.36 * opening),
            Quat::IDENTITY,
            Vec3::new(0.0, floor, -h.z * 0.38),
        ),
    );
    let tongue = soft_box(Vec3::new(width * 0.42, 0.005, len * 0.22), 0.002, 1, 4, &|p, _| p + Vec3::Y * 0.4 * p.z.max(0.0) * 0.0);
    let front = -h.z * 0.38 + h.z * 0.36 * opening;
    lining.add(
        &tongue,
        Affine3A::from_rotation_translation(
            Quat::from_rotation_x(0.55),
            Vec3::new(0.0, sole_t + height * (0.55 + ankle * 0.2), front - len * 0.06),
        ),
    );
    (up.build(), so.build(), lining.build())
}

fn put_shoe(
    r: &mut Room,
    meshes: (MeshId, MeshId, MeshId),
    mats: (MaterialId, MaterialId, MaterialId),
    pos: Vec3,
    yaw: f32,
    on_side: f32,
    name: &str,
) {
    let lie = if on_side != 0.0 {
        at(Vec3::Y * (on_side + 0.005)) * Affine3A::from_rotation_z(FRAC_PI_2 * 0.93) * at(Vec3::new(0.0, -on_side * 0.9, 0.0))
    } else {
        Affine3A::IDENTITY
    };
    let pose = at_yaw(pos, yaw) * lie;
    r.put(meshes.0, mats.0, pose, name);
    r.put(meshes.1, mats.1, pose, name);
    r.put(meshes.2, mats.2, pose, name);
}

fn knit_height(u: f32, v: f32) -> f32 {
    let (cu, cv) = (u * 5.0, v * 6.0);
    let (fx, fy) = (cu.fract(), cv.fract());
    let lean = if fx < 0.5 { 1.0 } else { -1.0 };
    let lx = (fx * 2.0).fract() - 0.5 + lean * (fy - 0.5) * 0.45;
    let loop_h = (1.0 - (lx * 2.2).powi(2)).max(0.0) * (1.0 - ((fy - 0.5) * 1.6).powi(2)).max(0.0);
    loop_h.sqrt() + 0.15 * pnoise(Vec2::new(u, v) * 64.0, [64; 2], 3)
}

fn floor_overlay() -> Texture {
    let path = [
        Vec2::new(-2.3, 0.95),
        Vec2::new(-1.2, 0.85),
        Vec2::new(-0.2, 0.9),
        Vec2::new(0.75, 0.45),
        Vec2::new(1.5, -0.5),
        Vec2::new(1.65, -1.4),
    ];
    let seg_dist = move |p: Vec2| -> f32 {
        path.windows(2)
            .map(|w| {
                let (a, b) = (w[0], w[1]);
                let t = ((p - a).dot(b - a) / (b - a).length_squared()).clamp(0.0, 1.0);
                p.distance(a + (b - a) * t)
            })
            .fold(f32::MAX, f32::min)
    };
    images::texture(1024, 820, move |u, v| {
        let p = Vec2::new((u - 0.5) * 2.0 * RX, (v - 0.5) * 2.0 * RZ);
        let wall = (RX - p.x.abs()).min(RZ - p.y.abs());
        let n = fbm2(p * 30.0, 3, 61);
        let dust = (smooth(0.07, 0.016, wall) * smooth(0.25, 0.65, n) * 0.9).max(smooth(0.62, 0.8, fbm2(p * 2.0, 3, 65)) * 0.25);
        let wear = smooth(0.4, 0.05, seg_dist(p)) * smooth(0.3, 0.7, fbm2(p * 6.0, 3, 62)) * 0.55;
        let cell = (p * 7.0).floor();
        let h = hash(cell.x as i32, cell.y as i32, 63);
        let local = (p * 7.0).fract() - Vec2::splat(0.5);
        let scuff = if h < 0.3 && seg_dist(p) < 0.25 {
            let d = Vec2::new(local.x / (0.2 + 0.2 * h), (local.y + 0.3 * local.x) / 0.025).length();
            smooth(1.0, 0.6, d) * 0.55
        } else {
            0.0
        };
        let speck = if hash((p.x * 60.0) as i32, (p.y * 60.0) as i32, 64) < 0.006 { 0.9 } else { 0.0 };
        let ring = (1.0 - ((p.distance(Vec2::new(-1.9, 0.2)) - 0.09) / 0.004).abs()).max(0.0) * 0.5
            + smooth(0.12, 0.0, p.distance(Vec2::new(-2.2, -0.6)) - 0.05 * fbm2(p * 10.0, 2, 66)) * 0.3;
        if ring > 0.05 && scuff == 0.0 {
            let mut t = srgb(Vec3::new(0.42, 0.38, 0.32));
            t[3] = ring.min(1.0);
            return t;
        }
        let (c, a) = if scuff > 0.0 {
            (Vec3::new(0.03, 0.028, 0.026), scuff)
        } else if speck > 0.0 {
            (Vec3::new(0.5, 0.47, 0.42), speck)
        } else if dust > wear {
            (Vec3::new(0.36, 0.33, 0.29), dust)
        } else {
            (Vec3::new(0.3, 0.24, 0.17), wear)
        };
        let mut t = srgb(c);
        t[3] = a;
        t
    })
}

fn floor_clutter(r: &mut Room, m: &Mats) -> R<()> {
    let overlay_t = r.tex(floor_overlay())?;
    let overlay = r.mat(Material {
        base_color_texture: Some(overlay_t),
        alpha_mode: rrender_model::AlphaMode::Blend,
        roughness: 0.9,
        ..Default::default()
    });
    let film = grid_surface(1, 1, |u, v| Vec3::new((u - 0.5) * 2.0 * RX, 0.0026, (v - 0.5) * 2.0 * RZ));
    r.add(film, overlay, Affine3A::IDENTITY, "floor dust and wear")?;

    let felt_c = Vec3::new(0.24, 0.05, 0.05);
    let felt =
        r.mat(mottled(m.woven(Material::plastic(felt_c, 1.0), 0.05).sheen(fiber_sheen(felt_c, 0.8), 0.5), felt_c).worn(0.0, 0.0, 0.3));
    let sole_tan = r.mat(m.leather_s.on(Material::plastic(Vec3::new(0.32, 0.22, 0.13), 0.7)).worn(0.3, 0.0, 0.5));
    let fleece = m.fabric(r, Vec3::new(0.62, 0.56, 0.46));
    let (up, so, li) = shoe_meshes(0.27, 0.1, 0.06, 0.4, 1.4, 90);
    let slipper = (r.mesh(up)?, r.mesh(so)?, r.mesh(li)?);
    put_shoe(r, slipper, (felt, sole_tan, fleece), Vec3::new(0.06, RUG_TOP, -0.9), 0.5, 0.0, "slipper");
    put_shoe(r, slipper, (felt, sole_tan, fleece), Vec3::new(0.3, RUG_TOP, -0.78), 1.9, 0.05, "slipper");

    let canvas = r.mat(m.woven(Material::plastic(Vec3::new(0.13, 0.17, 0.27), 1.0).base_texture(m.weave), 0.04).worn(0.2, 0.0, 0.4));
    let sole_white = r.mat(
        m.plastic_s
            .on(Material::plastic(Vec3::new(0.7, 0.68, 0.62), 0.65))
            .worn(0.4, 0.3, 0.9)
            .with_finish(FinishLayer { color: Some(Vec3::new(0.25, 0.22, 0.18)), ..FinishLayer::new(Mask::Noise, 0.03).strength(0.5) }),
    );
    let insole = m.fabric(r, Vec3::new(0.55, 0.52, 0.46));
    let (up, so, li) = shoe_meshes(0.28, 0.1, 0.085, 0.15, 1.0, 91);
    let sneaker = (r.mesh(up)?, r.mesh(so)?, r.mesh(li)?);
    put_shoe(r, sneaker, (canvas, sole_white, insole), Vec3::new(-1.3, RUG_TOP, 0.38), 1.75, 0.0, "sneaker");
    put_shoe(r, sneaker, (canvas, sole_white, insole), Vec3::new(-1.05, RUG_TOP, 0.26), 2.7, 0.052, "sneaker");
    let mut laces = MeshBuilder::new();
    for k in 0..4 {
        let (z, y) = (0.02 + k as f32 * 0.018, 0.082 - k as f32 * 0.004);
        laces.tube(&[Vec3::new(-0.03, y, z), Vec3::new(0.0, y + 0.006, z + 0.004), Vec3::new(0.03, y, z)], 0.0025, 5, false);
    }
    laces.tube(
        &spline(&[Vec3::new(0.0, 0.088, 0.03), Vec3::new(0.05, 0.05, 0.02), Vec3::new(0.08, 0.004, 0.06), Vec3::new(0.1, 0.003, 0.11)], 6),
        0.0025,
        5,
        false,
    );
    r.add(laces.build(), m.white_plastic, at_yaw(Vec3::new(-1.3, RUG_TOP, 0.38), 1.75), "shoelaces")?;

    let size = Vec3::new(0.38, 0.075, 0.32);
    let hb = size * 0.5;
    let tote = soft_box(size, 0.03, 3, 14, &|p, n| {
        let mut q = p;
        q.y *= 0.5 + 0.5 * bulge(p.x, hb.x).powf(0.4) * bulge(p.z, hb.z).powf(0.3);
        let d = Vec2::new(p.x / (hb.x * 0.8), (p.z - hb.z) / (hb.z * 0.45)).length_squared();
        if n.y > 0.2 && d < 1.0 {
            q.y -= 0.05 * (1.0 - d).sqrt();
        }
        q + n * 0.005 * (fbm2(Vec2::new(p.x * 9.0, p.z * 9.0), 3, 95) - 0.5)
    });
    let tote_mat = r.mat(m.woven(Material::plastic(Vec3::new(0.42, 0.37, 0.27), 1.0).base_texture(m.weave), 0.05).worn(0.0, 0.2, 0.3));
    let tote_pose = at_yaw(Vec3::new(-2.12, hb.y * 0.75, 0.5), 1.4);
    r.add(tote, tote_mat, tote_pose, "tote bag")?;
    let lining = m.fabric(r, Vec3::new(0.12, 0.05, 0.04));
    r.add(
        lathe_meters(&[Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0)], 24),
        lining,
        tote_pose
            * Affine3A::from_scale_rotation_translation(Vec3::new(0.13, 1.0, 0.06), Quat::IDENTITY, Vec3::new(0.0, -0.018, hb.z * 0.85)),
        "tote lining",
    )?;
    let scarf = strap(
        &spline(
            &[
                Vec3::new(-0.05, 0.0, 0.1),
                Vec3::new(0.0, 0.0, 0.2),
                Vec3::new(0.06, -0.025, 0.3),
                Vec3::new(0.02, -0.03, 0.42),
                Vec3::new(-0.08, -0.03, 0.5),
            ],
            8,
        ),
        0.045,
        0.006,
    );
    let scarf_mat = m.fabric(r, Vec3::new(0.45, 0.32, 0.1));
    r.add(scarf, scarf_mat, tote_pose, "scarf")?;
    let (cover, pages) = book_meshes(r, 0.02, 0.18, 0.12, 5, false)?;
    let book_pose = at_yaw(tote_pose.transform_point3(Vec3::new(0.08, -hb.y * 0.75, hb.z + 0.08)), 0.6) * flat_book(0.02, 0.18);
    r.put(cover, m.covers[3], book_pose, "paperback");
    r.put(pages, m.pages, book_pose, "paperback pages");
    let mut handles = MeshBuilder::new();
    for (k, x) in [-0.09f32, 0.09].into_iter().enumerate() {
        let k = k as f32;
        let pts = spline(
            &[
                Vec3::new(x, 0.03, 0.12),
                Vec3::new(x - 0.02, 0.025, 0.22 + 0.04 * k),
                Vec3::new(x + 0.02, -0.03, 0.3 + 0.05 * k),
                Vec3::new(x + 0.06, -0.03, 0.22),
                Vec3::new(x + 0.05, 0.03, 0.12),
            ],
            8,
        );
        handles.add(&strap(&pts, 0.014, 0.003), Affine3A::IDENTITY);
    }
    r.add(handles.build(), tote_mat, tote_pose, "tote straps")?;

    let mut pts = vec![
        Vec3::new(-1.83, 0.27, -RZ + 0.03),
        Vec3::new(-1.83, 0.26, -RZ + 0.008),
        Vec3::new(-1.828, 0.105, -RZ + 0.008),
        Vec3::new(-1.826, 0.1, -RZ + 0.021),
        Vec3::new(-1.82, 0.0095, -RZ + 0.024),
        Vec3::new(-1.81, 0.0095, -1.88),
        Vec3::new(-1.815, 0.004, -1.6),
        Vec3::new(-1.8, 0.004, -1.25),
        Vec3::new(-1.83, 0.004, -1.07),
    ];
    let y = RUG_TOP + 0.0025;
    let (a, b) = (Vec2::new(-1.8, -0.95), Vec2::new(-1.3, 0.42));
    let side = (b - a).perp().normalize();
    for k in 1..=20 {
        let t = k as f32 / 20.0;
        let q =
            a.lerp(b, t) + side * (0.07 * (t * 8.5 + 0.7).sin() * (1.0 - 0.5 * t) + 0.025 * (fbm2(Vec2::new(t * 6.0, 2.0), 2, 71) - 0.5));
        pts.push(Vec3::new(q.x, y, q.y));
    }
    let c = Vec2::new(-1.2, 0.5);
    for k in 0..=12 {
        let ang = PI + TAU * k as f32 / 12.0;
        let q = c + Vec2::from_angle(ang) * Vec2::new(0.05, 0.042);
        pts.push(Vec3::new(q.x, y + if k > 8 { 0.0045 } else { 0.0 }, q.y));
    }
    pts.extend([Vec3::new(-1.26, y, 0.47), Vec3::new(-1.33, y, 0.5)]);
    let cable = spline(&pts, 6);
    r.add(tube(&cable, 0.0022, 6, false), m.white_plastic, Affine3A::IDENTITY, "charger cable")?;
    let end = *pts.last().unwrap();
    let dir = (end - pts[pts.len() - 2]).normalize();
    r.add(
        rounded_box(Vec3::new(0.012, 0.007, 0.03), 0.003, 2),
        m.white_plastic,
        Affine3A::from_rotation_translation(Quat::from_rotation_arc(Vec3::Z, dir), end + dir * 0.012),
        "charger plug",
    )?;
    r.add(rounded_box(Vec3::new(0.036, 0.046, 0.03), 0.008, 3), m.white_plastic, at(Vec3::new(-1.83, 0.28, -RZ + 0.024)), "charger plug")?;

    let elastic = r.mat(Material::plastic(Vec3::splat(0.02), 0.6));
    let tie: Vec<Vec3> = (0..24)
        .map(|k| {
            let a = TAU * k as f32 / 24.0;
            Vec3::new(a.cos() * 0.014 * (1.0 + 0.1 * (a * 3.0).sin()), 0.0028 + 0.0008 * (a * 2.0).sin(), a.sin() * 0.012)
        })
        .collect();
    r.add(tube(&tie, 0.0026, 6, true), elastic, at_yaw(Vec3::new(-0.86, RUG_TOP, 0.2), 0.4), "hair tie")?;
    let cap_mat = r.mat(Material::plastic(Vec3::new(0.03, 0.06, 0.25), 0.3).clearcoat(0.5, 0.1));
    r.add(Mesh::cylinder(0.0055, 0.045, 14), cap_mat, at_ypr(Vec3::new(-0.66, RUG_TOP + 0.0055, 0.2), 1.1, FRAC_PI_2, 0.0), "pen cap")?;
    let crumb_mat = r.mat(Material::plastic(Vec3::new(0.36, 0.22, 0.1), 0.85));
    let lint_mat = r.mat(Material::diffuse(Vec3::new(0.4, 0.38, 0.36)));
    let crumb = r.mesh(lumpy_sphere(1.0, 0.35, 2.5, 21))?;
    for (n, x, z, size, name) in
        [(26, (-1.55, 0.3), (0.1, 0.5), 0.004, "crumb"), (18, (-1.2, -0.3), (-0.52, 0.0), 0.0035, "crumb under the table")]
    {
        for k in 0..n {
            let p = Vec3::new(r.f(x.0, x.1), RUG_TOP, r.f(z.0, z.1));
            let s = r.f(0.0015, size);
            let (mat, flat) = if k % 3 == 0 { (lint_mat, 0.35) } else { (crumb_mat, 0.7) };
            let yaw = r.f(0.0, TAU);
            r.put(
                crumb,
                mat,
                Affine3A::from_scale_rotation_translation(
                    Vec3::new(s, s * flat, s * 1.3),
                    Quat::from_rotation_y(yaw),
                    p + Vec3::Y * s * flat * 0.8,
                ),
                name,
            );
        }
    }

    let basket_c = Vec3::new(-2.15, 0.0, -0.8);
    let mut profile = vec![Vec2::new(0.0, 0.0)];
    for k in 0..=24 {
        let y = 0.34 * k as f32 / 24.0;
        profile.push(Vec2::new(0.17 + 0.03 * (y / 0.34) + 0.003 * ((k % 2) as f32), y));
    }
    profile.extend([Vec2::new(0.205, 0.345), Vec2::new(0.19, 0.34), Vec2::new(0.165, 0.02), Vec2::new(0.0, 0.015)]);
    let mut basket = lathe_meters(&profile, 72);
    for p in &mut basket.positions {
        let a = p.z.atan2(p.x);
        let weave = (a * 36.0).sin() * ((p.y * 140.0).sin()).signum() * 0.0025;
        let k = 1.0 + weave / Vec2::new(p.x, p.z).length().max(0.05);
        p.x *= k;
        p.z *= k;
    }
    weld_normals(&mut basket);
    let rattan = r.mat(m.rattan_s.on(Material::plastic(Vec3::ONE, 0.85)).worn(0.0, 0.0, 0.4));
    r.add(basket, rattan, at(basket_c), "woven basket")?;
    let spill_path = [
        Vec2::new(-0.06, 0.2),
        Vec2::new(0.02, 0.27),
        Vec2::new(0.12, 0.335),
        Vec2::new(0.19, 0.362),
        Vec2::new(0.218, 0.356),
        Vec2::new(0.231, 0.33),
        Vec2::new(0.236, 0.25),
        Vec2::new(0.24, 0.1),
        Vec2::new(0.26, 0.03),
        Vec2::new(0.31, 0.006),
        Vec2::new(0.4, 0.004),
        Vec2::new(0.47, 0.012),
        Vec2::new(0.5, 0.004),
    ];
    let mut spill = drape(&spill_path, 0.19, 0.03, 0.08, 31);
    for p in &mut spill.positions {
        p.x += (0.205f32 * 0.205 - p.z * p.z).max(0.0).sqrt() - 0.205;
        p.y = p.y.max(0.003);
    }
    spill.compute_normals();
    let throw_mat = m.fabric(r, Vec3::new(0.12, 0.15, 0.2));
    r.add(spill, throw_mat, at(basket_c) * Affine3A::from_rotation_y(-FRAC_PI_2 - 0.15), "throw spilling from basket")?;
    let roll_h = 0.37;
    let mut roll = smooth_lathe(
        &[
            Vec2::new(0.0, 0.0),
            Vec2::new(0.066, 0.0),
            Vec2::new(0.07, 0.01),
            Vec2::new(0.071, roll_h * 0.5),
            Vec2::new(0.068, roll_h - 0.02),
            Vec2::new(0.05, roll_h - 0.002),
            Vec2::new(0.0, roll_h + 0.006),
        ],
        40,
    );
    for p in &mut roll.positions {
        let a = p.z.atan2(p.x);
        p.y += smooth(roll_h * 0.7, roll_h, p.y) * (0.012 * (a * 2.0 + 1.0).sin() + 0.008 * fbm2(Vec2::new(a * 2.0, p.y * 20.0), 2, 33));
    }
    weld_normals(&mut roll);
    let mustard_knit = m.fabric(r, Vec3::new(0.45, 0.3, 0.08));
    let roll_pose = at(basket_c + Vec3::new(-0.05, 0.016, -0.05)) * Affine3A::from_rotation_z(0.14) * Affine3A::from_rotation_x(-0.08);
    r.add(roll, mustard_knit, roll_pose, "rolled blanket")?;
    let tail = drape(
        &[
            Vec2::new(0.03, roll_h + 0.012),
            Vec2::new(0.06, roll_h + 0.008),
            Vec2::new(0.078, roll_h - 0.02),
            Vec2::new(0.08, roll_h - 0.1),
            Vec2::new(0.086, roll_h - 0.16),
        ],
        0.045,
        0.006,
        0.02,
        34,
    );
    r.add(tail, mustard_knit, roll_pose * Affine3A::from_rotation_y(0.9), "blanket tail")?;

    let mut y = 0.0;
    for k in 0..4 {
        let (t, h, d) = (r.f(0.02, 0.04), r.f(0.2, 0.27) - k as f32 * 0.015, r.f(0.15, 0.19));
        let (cover, pages) = book_meshes(r, t, h, d, k, k % 2 == 0)?;
        let mat = m.covers[(k as usize * 5 + 2) % m.covers.len()];
        let yaw = 1.3 + r.j(0.25);
        let pose = at_yaw(Vec3::new(0.55 + r.j(0.01), y, -1.3 + r.j(0.01)), yaw) * flat_book(t, h);
        r.put(cover, mat, pose, "floor book");
        r.put(pages, m.pages, pose, "floor book pages");
        y += t;
    }
    mug(r, at_yaw(Vec3::new(0.55, y, -1.29), 0.4), m.glazes[2], 0.0)?;

    let (pr, ph) = (0.25f32, 0.36f32);
    let mut pouf = lathe_meters(
        &(0..=64)
            .map(|k| {
                let t = k as f32 / 64.0;
                let a = t * PI;
                let rad = if k == 0 || k == 64 { 0.0 } else { pr * (a.sin().powf(0.25)) };
                Vec2::new(rad, ph * 0.5 * (1.0 - a.cos()))
            })
            .collect::<Vec<_>>(),
        180,
    );
    for p in &mut pouf.positions {
        let a = p.z.atan2(p.x);
        let rad = Vec2::new(p.x, p.z).length();
        let side = smooth(pr * 0.6, pr * 0.95, rad);
        let col = a * 12.0 / TAU;
        let braid = (col.rem_euclid(1.0) - 0.5).abs() * 2.0;
        let twist = ((p.y * 26.0 + if (col.floor() as i32) % 2 == 0 { 0.0 } else { PI }).sin() * 0.5 + 0.5) * 0.3;
        let cable = (1.0 - braid).powf(0.5) * (0.7 + twist) * 0.02 * side + 0.003 * (p.y * TAU / 0.012).sin() * side;
        let sag = 0.025 * smooth(pr * 0.8, 0.0, rad) * smooth(0.2, ph, p.y);
        let k = (rad + cable) / rad.max(1e-4);
        p.x *= k;
        p.z *= k;
        p.y -= sag;
    }
    weld_normals(&mut pouf);
    let knit_n = r.tex(images::normal_map(256, 256, 0.05, knit_height))?;
    let knit_pouf = r.mat(
        Material {
            normal_texture: Some(knit_n),
            ..m.woven(Material::plastic(Vec3::new(0.56, 0.5, 0.42), 1.0).base_texture(m.weave), 0.06)
        }
        .worn(0.0, 0.0, 0.3),
    );
    let pouf_c = Vec3::new(0.95, 0.0, -1.03);
    r.add(pouf, knit_pouf, at_yaw(pouf_c, 0.3), "knitted pouf")?;
    let top = move |rad: f32| -> f32 {
        let s = (rad / pr).min(1.0).powi(4);
        ph * 0.5 * (1.0 + (1.0 - s * s).max(0.0).sqrt()) - 0.025 * smooth(pr * 0.8, 0.0, rad)
    };
    let size = Vec3::new(0.21, 0.005, 0.28);
    let (yaw, offset) = (2.5f32, Vec2::new(0.06, 0.04));
    let rot = Vec2::from_angle(-yaw);
    let mut mag = soft_box(size, 0.0015, 1, 16, &|p, _| {
        let w = offset + rot.rotate(Vec2::new(p.x, p.z));
        let rad = w.length();
        let edge = pr * 0.9;
        let lift = if rad < edge { top(rad) } else { top(edge) - (rad - edge) * 0.9 };
        p + Vec3::Y * (lift + 0.004)
    });
    for (uv, p) in mag.uvs.iter_mut().zip(&mag.positions) {
        let _ = p;
        *uv = Vec2::new(uv.x / size.x + 0.5, 0.5 - uv.y / size.z);
    }
    let mag_m = r.mat(Material { ..r.scene.material(m.magazines[3]).clone() });
    r.add(mag, mag_m, at_yaw(pouf_c + Vec3::new(offset.x, 0.0, offset.y), yaw), "magazine on pouf")?;
    let size = Vec3::new(0.21, 0.004, 0.28);
    let mut mag = rounded_box(size, 0.0015, 1);
    for (uv, p) in mag.uvs.iter_mut().zip(&mag.positions) {
        *uv = Vec2::new(p.x / size.x + 0.5, 0.5 - p.z / size.z);
    }
    r.add(mag, m.magazines[2], at_yaw(Vec3::new(-0.4, RUG_TOP + 0.002, 0.05), -0.7), "dropped magazine")?;
    let fluff = r.mat(Material::diffuse(Vec3::new(0.35, 0.33, 0.3)));
    r.add(
        lumpy_sphere(0.018, 0.6, 1.8, 2),
        fluff,
        at(Vec3::new(1.16, 0.008, -1.4)) * Affine3A::from_scale(Vec3::new(1.0, 0.35, 1.0)),
        "dust bunny",
    )?;
    Ok(())
}

fn armchair(r: &mut Room, m: &Mats) -> R<()> {
    let base = at_yaw(Vec3::new(-1.72, 0.0, 1.42), 2.75);
    let (w, d) = (0.82f32, 0.84f32);
    let (hw, hd) = (w * 0.5, d * 0.5);
    let suede = r.mat(m.suede.clone().worn(0.0, 0.3, 0.3));
    let leg = r.mesh(lathe_meters(&[Vec2::new(0.0, 0.0), Vec2::new(0.013, 0.0), Vec2::new(0.02, 0.15), Vec2::new(0.0, 0.15)], 16))?;
    for (sx, sz) in [(-1.0f32, -1.0f32), (1.0, -1.0), (-1.0, 1.0), (1.0, 1.0)] {
        r.put(leg, m.walnut, base * at_ypr(Vec3::new(sx * (hw - 0.07), 0.0, sz * (hd - 0.07)), 0.0, sz * 0.08, -sx * 0.08), "armchair leg");
    }
    r.add(soft_box(Vec3::new(w, 0.16, d), 0.04, 3, 6, &|p, _| p), suede, base * at(Vec3::new(0.0, 0.22, 0.0)), "armchair base")?;
    for sx in [-1.0f32, 1.0] {
        r.add(
            soft_box(Vec3::new(0.14, 0.42, d), 0.06, 3, 6, &|p, _| p),
            suede,
            base * at(Vec3::new(sx * (hw - 0.07), 0.43, 0.0)),
            "armchair arm",
        )?;
    }
    r.add(
        soft_box(Vec3::new(w - 0.2, 0.5, 0.16), 0.06, 3, 6, &|p, _| p),
        suede,
        base * at_ypr(Vec3::new(0.0, 0.62, -hd + 0.1), 0.0, -0.12, 0.0),
        "armchair back",
    )?;
    let h = Vec3::new(w - 0.29, 0.14, d - 0.2) * 0.5;
    let seat = soft_box(h * 2.0, 0.045, 3, 10, &|p, _| {
        let mut q = p;
        if p.y > 0.0 {
            q.y += 0.015 * bulge(p.x, h.x) * bulge(p.z, h.z) - 0.02 * (-(p.x * p.x + (p.z - 0.05).powi(2)) / 0.03).exp();
        }
        q
    });
    r.add(seat, suede, base * at(Vec3::new(0.0, 0.37, 0.08)), "armchair cushion")?;
    let mut path = vec![Vec2::new(-0.17, 0.462), Vec2::new(-0.152, 0.5)];
    for s in 0..=10 {
        path.push(Vec2::new(-0.07, 0.58) + Vec2::from_angle(PI - PI * s as f32 / 10.0) * 0.082);
    }
    path.extend([Vec2::new(0.014, 0.48), Vec2::new(0.018, 0.33), Vec2::new(0.034, 0.24)]);
    let cardigan = drape(&path, 0.22, 0.014, 0.08, 41);
    let wool = m.fabric(r, Vec3::new(0.3, 0.28, 0.25));
    r.add(cardigan, wool, base * at(Vec3::new(hw, 0.0, 0.05)), "cardigan")?;
    Ok(())
}

fn mirror(r: &mut Room, m: &Mats) -> R<()> {
    let (w, h) = (0.55, 0.95);
    let c = Vec3::new(RX - 0.015, 1.4, -0.35);
    let pose = at(c) * Affine3A::from_rotation_y(-FRAC_PI_2) * Affine3A::from_rotation_z(0.004);
    let mut frame = MeshBuilder::new();
    let b = 0.025;
    frame.rounded_box(Vec3::new(w, b, 0.025), 0.006, 2, at(Vec3::new(0.0, h * 0.5 - b * 0.5, 0.0)));
    frame.rounded_box(Vec3::new(w, b, 0.025), 0.006, 2, at(Vec3::new(0.0, -h * 0.5 + b * 0.5, 0.0)));
    frame.rounded_box(Vec3::new(b, h - 2.0 * b, 0.025), 0.006, 2, at(Vec3::new(w * 0.5 - b * 0.5, 0.0, 0.0)));
    frame.rounded_box(Vec3::new(b, h - 2.0 * b, 0.025), 0.006, 2, at(Vec3::new(-w * 0.5 + b * 0.5, 0.0, 0.0)));
    r.add(frame.build(), m.brass, pose, "mirror frame")?;
    let glass = r.mat(Material::metal(Vec3::splat(0.9), 0.02).with_finish(FinishLayer::smudges(0.08)));
    r.add(
        Mesh::cuboid(Vec3::new(w - 2.0 * b + 0.004, h - 2.0 * b + 0.004, 0.006)),
        glass,
        pose * at(Vec3::new(0.0, 0.0, -0.004)),
        "mirror",
    )?;
    Ok(())
}
